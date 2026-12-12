extends RefCounted

const PAGE_THRESHOLD := 0x10000000
const TILE := 8
const PAGE_CELLS := 512
# Larger than any valid row-major position (the grid limit is 2^30 cells).
const COLUMN_FLOOR := 0x7fffffff
var directory_prefix := PackedInt32Array()
var initial_pages := 0
var reserve_pages := 0
var storage_bytes := 0
const FLOOR_QUEUE_SIZE := 4096

static func valid_columns(shape:Vector3i, seed:Dictionary) -> bool:
	if shape.x*shape.y*shape.z < PAGE_THRESHOLD or seed.has("floor_layers") or seed.has("editable_floor"):
		return false
	if typeof(seed.floor_columns) != TYPE_PACKED_INT32_ARRAY: return false
	var columns:PackedInt32Array = seed.floor_columns
	if columns.size() != shape.x*shape.z: return false
	for height:int in columns:
		if height<0 or height>shape.y: return false
	return true

func upload_columns(rd:RenderingDevice, grid:RID, columns:PackedInt32Array) -> bool:
	# Last X*Z words, indexed by x + X*z. The tail starts after any
	# alignment padding, beyond all initial pages and recycling slots.
	var bytes := columns.to_byte_array()
	return rd.buffer_update(grid,storage_bytes-bytes.size(),bytes.size(),bytes)==OK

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

func include_pages(directory: PackedInt32Array, directory_size: Vector3i, lo: Vector3i, hi: Vector3i) -> void:
	for y in range(lo.y, hi.y):
		for z in range(lo.z, hi.z):
			var row := directory_size.x * (z + directory_size.z * y)
			for x in range(lo.x, hi.x):
				if directory[row+x] == 0:
					initial_pages += 1
					directory[row+x] = initial_pages

func configure(shape: Vector3i, seed: Dictionary) -> void:
	var directory_size := (shape + Vector3i.ONE * (TILE - 1)) / TILE
	var floor_end := int(seed.get("floor_layers", 0)) * shape.x * shape.z
	var editable_floor := bool(seed.get("editable_floor", false))
	var directory := PackedInt32Array()
	directory.resize(directory_size.x * directory_size.y * directory_size.z)
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	for i in range(0, boxes.size(), 8):
		var lo := Vector3i(boxes[i], boxes[i+1], boxes[i+2]) / TILE
		var hi := (Vector3i(boxes[i+3], boxes[i+4], boxes[i+5]) + Vector3i.ONE * (TILE-1)) / TILE
		include_pages(directory,directory_size,lo,hi)
	var positions: PackedInt32Array = seed.get("positions", PackedInt32Array())
	var kinds: PackedInt32Array = seed.get("kinds", PackedInt32Array())
	for id in positions.size():
		var p := positions[id]
		if p < 0 or p >= shape.x * shape.y * shape.z:
			continue
		var row := p / shape.x
		var origin := Vector3i(p % shape.x, row / shape.z, row % shape.z)
		var q := origin / TILE
		# A moving cube can be restored at a non-tile-aligned origin.
		# Keep every initial page out of the dynamic growth pool.
		var k := kinds[id] if id < kinds.size() else 0
		if k >= 18 and k <= 20:
			var after := origin + Vector3i.ONE*(2 << (k-18))
			# The seed shader rejects a footprint leaving the world.
			if after.x <= shape.x and after.y <= shape.y and after.z <= shape.z:
				include_pages(directory,directory_size,q,(after+Vector3i.ONE*(TILE-1))/TILE)
			continue
		var tile := q.x + directory_size.x * (q.z + directory_size.z * q.y)
		if directory[tile] == 0:
			initial_pages += 1
			directory[tile] = initial_pages
	# The initial pages have permanent shelf space. Dynamic pages are published
	# with a compare-and-swap of their tile tags; never lock a competing GPU lane.
	reserve_pages = nearest_po2(maxi(initial_pages, 8192))
	var tag_start := 8 + directory.size()
	var page_data_start := tag_start + reserve_pages
	storage_bytes = (page_data_start + (initial_pages + reserve_pages) * PAGE_CELLS) * 4
	var floor_code := -floor_end if editable_floor else floor_end
	if seed.has("floor_columns"):
		floor_code = COLUMN_FLOOR
		storage_bytes = (storage_bytes+4*shape.x*shape.z+15)&~15
	elif editable_floor:
		storage_bytes = 4*floor_storage_words(storage_bytes/4,shape)
	directory_prefix = PackedInt32Array([directory_size.x, directory_size.z, floor_code, tag_start,
		page_data_start, initial_pages, reserve_pages, 0])
	directory_prefix.append_array(directory)
