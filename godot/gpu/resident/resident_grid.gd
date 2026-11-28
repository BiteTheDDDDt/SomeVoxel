extends RefCounted

const PAGE_THRESHOLD := 0x10000000
const TILE := 8
const PAGE_CELLS := 512
var directory_prefix := PackedInt32Array()
var initial_pages := 0
var reserve_pages := 0
var storage_bytes := 0
var directory_size := Vector3i.ZERO
var page_data_start := 0
var floor_end := 0

func configure(shape: Vector3i, seed: Dictionary) -> void:
	directory_size = (shape + Vector3i.ONE * (TILE - 1)) / TILE
	floor_end = int(seed.get("floor_layers", 0)) * shape.x * shape.z
	var directory := PackedInt32Array()
	directory.resize(directory_size.x * directory_size.y * directory_size.z)
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	for i in range(0, boxes.size(), 8):
		var lo := Vector3i(boxes[i], boxes[i+1], boxes[i+2]) / TILE
		var hi := (Vector3i(boxes[i+3], boxes[i+4], boxes[i+5]) + Vector3i.ONE * (TILE-1)) / TILE
		for y in range(lo.y, hi.y):
			for z in range(lo.z, hi.z):
				var row := directory_size.x * (z + directory_size.z * y)
				for x in range(lo.x, hi.x):
					if directory[row+x] == 0:
						initial_pages += 1
						directory[row+x] = initial_pages
	var positions: PackedInt32Array = seed.get("positions", PackedInt32Array())
	for p in positions:
		if p < 0 or p >= shape.x * shape.y * shape.z:
			continue
		var row := p / shape.x
		var q := Vector3i(p % shape.x, row / shape.z, row % shape.z) / TILE
		var tile := q.x + directory_size.x * (q.z + directory_size.z * q.y)
		if directory[tile] == 0:
			initial_pages += 1
			directory[tile] = initial_pages
	# The initial pages have permanent shelf space. Dynamic pages are published
	# with a compare-and-swap of their tile tags; never lock a competing GPU lane.
	reserve_pages = nearest_po2(maxi(initial_pages, 8192))
	var tag_start := 8 + directory.size()
	page_data_start = tag_start + reserve_pages
	storage_bytes = (page_data_start + (initial_pages + reserve_pages) * PAGE_CELLS) * 4
	directory_prefix = PackedInt32Array([directory_size.x, directory_size.z, floor_end, tag_start,
		page_data_start, initial_pages, reserve_pages, 0])
	directory_prefix.append_array(directory)

func read_probe(rd: RenderingDevice, buffer: RID, shape: Vector3i, index: int) -> int:
	if index < floor_end:
		return -3
	var row := index / shape.x
	var p := Vector3i(index % shape.x, row / shape.z, row % shape.z)
	var q := p / TILE
	var tile := q.x + directory_size.x * (q.z + directory_size.z * q.y)
	var page := rd.buffer_get_data(buffer, (8 + tile) * 4, 4).decode_s32(0)
	if page == 0:
		return 0
	var offset := (p.x & 7) + 8 * ((p.z & 7) + 8 * (p.y & 7))
	return rd.buffer_get_data(buffer, (page_data_start + (page-1)*PAGE_CELLS + offset)*4, 4).decode_s32(0)
