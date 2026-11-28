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
var editable_floor := false
const FLOOR_QUEUE_SIZE := 4096

static func floor_extra_words(shape: Vector3i) -> int:
	return shape.x*shape.z + FLOOR_QUEUE_SIZE + 2

static func floor_storage_words(base: int, shape: Vector3i) -> int:
	# Godot binds storage buffers rounded up to 16 bytes. Align explicitly so
	# the CPU and the shader agree on the tail offsets returned by .length().
	return (base+floor_extra_words(shape)+3)&~3
var device: RenderingDevice
var recycle_shader := RID()
var recycle_pipeline := RID()
var recycle_set := RID()

func prepare_recycling(rd: RenderingDevice, grid: RID) -> bool:
	device = rd
	var source: RDShaderFile = preload("reclaim_pages.glsl")
	var spirv := source.get_spirv()
	if not spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty():
		return false
	recycle_shader = rd.shader_create_from_spirv(spirv)
	if not recycle_shader.is_valid():
		return false
	recycle_pipeline = rd.compute_pipeline_create(recycle_shader)
	var occupancy := RDUniform.new()
	occupancy.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
	occupancy.binding = 0
	occupancy.add_id(grid)
	recycle_set = rd.uniform_set_create([occupancy], recycle_shader, 0)
	return recycle_pipeline.is_valid() and recycle_set.is_valid()

func recycle() -> void:
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list, recycle_pipeline)
	device.compute_list_bind_uniform_set(list, recycle_set, 0)
	device.compute_list_set_push_constant(list, PackedInt32Array([0, 0, 0, 0]).to_byte_array(), 16)
	device.compute_list_dispatch(list, ceili(reserve_pages / 64.0), 1, 1)
	device.compute_list_add_barrier(list)
	device.compute_list_set_push_constant(list, PackedInt32Array([1, 0, 0, 0]).to_byte_array(), 16)
	device.compute_list_dispatch(list, 1, 1, 1)
	device.compute_list_end()

func release() -> void:
	for rid: RID in [recycle_set, recycle_pipeline, recycle_shader]:
		if rid.is_valid():
			device.free_rid(rid)

func configure(shape: Vector3i, seed: Dictionary) -> void:
	directory_size = (shape + Vector3i.ONE * (TILE - 1)) / TILE
	floor_end = int(seed.get("floor_layers", 0)) * shape.x * shape.z
	editable_floor = bool(seed.get("editable_floor", false))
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
	if editable_floor:
		storage_bytes = 4*floor_storage_words(storage_bytes/4,shape)
	directory_prefix = PackedInt32Array([directory_size.x, directory_size.z, -floor_end if editable_floor else floor_end, tag_start,
		page_data_start, initial_pages, reserve_pages, 0])
	directory_prefix.append_array(directory)

func read_probe(rd: RenderingDevice, buffer: RID, shape: Vector3i, index: int) -> int:
	if index < floor_end:
		if not editable_floor: return -3
		var layer := shape.x*shape.z
		var mask_at := storage_bytes/4-floor_extra_words(shape)+index%layer
		var bits := rd.buffer_get_data(buffer,mask_at*4,4).decode_u32(0)
		if (bits & (1<<(index/layer)))==0: return -3
	var row := index / shape.x
	var p := Vector3i(index % shape.x, row / shape.z, row % shape.z)
	var q := p / TILE
	var tile := q.x + directory_size.x * (q.z + directory_size.z * q.y)
	var page := rd.buffer_get_data(buffer, (8 + tile) * 4, 4).decode_s32(0)
	if page == 0:
		return 0
	var offset := (p.x & 7) + 8 * ((p.z & 7) + 8 * (p.y & 7))
	return rd.buffer_get_data(buffer, (page_data_start + (page-1)*PAGE_CELLS + offset)*4, 4).decode_s32(0)
