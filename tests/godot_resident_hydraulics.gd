extends SceneTree

const Heads = preload("res://addons/somevoxel/gpu/resident/hydraulic_heads.gd")
const Pages = preload("res://addons/somevoxel/gpu/resident/resident_grid.gd")
const Stone = preload("res://addons/somevoxel/gpu/resident/stone_support.gd")
const GRID := Vector3i(16,12,4)
const PLANE := 64
var failures := PackedStringArray()

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	RenderingServer.call_on_render_thread(verify)
	RenderingServer.force_sync()
	for message in failures:
		push_error(message)
	print("GPU hydraulic connectivity, mineral support and occupied-page recycling: ", failures.is_empty())
	quit(0 if failures.is_empty() else 1)

func verify() -> void:
	var rd := RenderingServer.get_rendering_device()
	if rd == null:
		failures.append("This regression needs a real rendering device")
		return
	pipe(rd,true)
	pipe(rd,false)
	pipe(rd,true,true)
	# The horizontal pipe starts above both column bottoms. Its western
	# connection can only be discovered from the higher run looking back.
	pipe(rd,true,false,2)
	pipe(rd,false,false,2)
	recycle(rd)
	suspended_shelf(rd)

func pipe(rd: RenderingDevice, connected: bool, side_outlet := false, pipe_y := 1) -> void:
	var positions := PackedInt32Array()
	var occupancy := PackedInt32Array()
	occupancy.resize(PLANE*GRID.y)
	occupancy.fill(-3)
	for y in range(1,GRID.y):
		occupancy[2+16+PLANE*y] = 0
		occupancy[8+16+PLANE*y] = 0
		if side_outlet:
			occupancy[9+16+PLANE*y] = 0
	for x in range(2,9):
		var bottom := 1 if x == 2 or x == 8 else pipe_y
		for y in range(bottom, (7 if x == 2 else 3 if x == 8 else pipe_y + 1)):
			var at := x+16+PLANE*y
			if not connected and x == 5:
				occupancy[at] = -3
			else:
				positions.append(at)
				occupancy[at] = positions.size()
	var kinds := PackedInt32Array()
	kinds.resize(positions.size())
	kinds.fill(2)
	var shared: Array[RID] = []
	for data: PackedByteArray in [positions.to_byte_array(), PackedByteArray(), PackedByteArray(), occupancy.to_byte_array(),
			PackedInt32Array([positions.size(),0,positions.size(),0,0,0,0,0]).to_byte_array(), positions.to_byte_array(), kinds.to_byte_array()]:
		if data.is_empty():
			data.resize(positions.size()*12)
		shared.append(rd.storage_buffer_create(data.size(),data))
	var heads := Heads.new()
	if heads.prepare(rd,shared,GRID,positions.size()):
		for tick in range(4,21,4):
			heads.step(tick,0,positions.size())
		var result := rd.buffer_get_data(shared[0]).to_int32_array()
		var cells := rd.buffer_get_data(shared[3]).to_int32_array()
		var target := 8+16+4*PLANE
		if side_outlet:
			if cells[9+16+PLANE] <= 0:
				failures.append("Connected pressure failed to feed a dry neighbouring channel")
		elif connected:
			if cells[target] <= 0 or cells[2+16+4*PLANE] <= 0 or cells[2+16+5*PLANE] != 0:
				failures.append("An open U-tube failed to equalise the two exposed surfaces below its solid ceiling")
		elif result != positions:
			failures.append("A solid plug allowed water to cross disconnected components")
		for id in result.size():
			if cells[result[id]] != id+1:
				failures.append("Pressure transfer lost a stable water ID")
				break
	else:
		failures.append("Failed to bind the hydraulic compute shader")
	heads.release()
	for buffer in shared:
		rd.free_rid(buffer)

func recycle(rd: RenderingDevice) -> void:
	var pages := Pages.new()
	pages.reserve_pages = 2
	var cells := PackedInt32Array([2,1,0,10,12,0,2,1,1,2,1,2])
	cells.resize(12+1024)
	cells[12+512+511] = 19
	var storage := rd.storage_buffer_create(cells.size()*4,cells.to_byte_array())
	if pages.prepare_recycling(rd,storage):
		pages.recycle()
		var after := rd.buffer_get_data(storage).to_int32_array()
		if after[7] != 0 or after[8] != 0 or after[10] != 0 or after[9] != 2 or after[11] != 2 or after[-1] != 19:
			failures.append("Page pressure must evict empty tiles and retain every live occupant")
	else:
		failures.append("Failed to bind the page reclamation shader")
	pages.release()
	rd.free_rid(storage)

func suspended_shelf(rd: RenderingDevice) -> void:
	var pos := PackedInt32Array()
	for y in range(1,5):
		pos.append(3+16+PLANE*y)
	for x in range(4,9):
		pos.append(x+16+PLANE*4)
	var occupancy := PackedInt32Array()
	occupancy.resize(PLANE*GRID.y)
	occupancy[3+16] = -3
	var kinds := PackedInt32Array()
	kinds.resize(pos.size())
	kinds.fill(3)
	for id in pos.size():
		occupancy[pos[id]] = id+1
	var shared: Array[RID] = []
	for data: PackedByteArray in [pos.to_byte_array(),PackedInt32Array([0]).to_byte_array(),PackedInt32Array([0]).to_byte_array(),
			occupancy.to_byte_array(),PackedInt32Array([pos.size(),0,0,pos.size()]).to_byte_array(),
			pos.to_byte_array(),kinds.to_byte_array()]:
		shared.append(rd.storage_buffer_create(data.size(),data))
	var feedback := rd.storage_buffer_create(64)
	rd.buffer_clear(feedback,0,64)
	var parents := rd.storage_buffer_create(pos.size()*4)
	var support := Stone.new()
	if support.prepare(rd,shared,feedback,parents,GRID,true):
		support.step(1)
		if rd.buffer_get_data(shared[6]).to_int32_array() != kinds:
			failures.append("A stone ledge cantilevered from its only post must stay attached")
		rd.buffer_update(shared[6],4,4,PackedInt32Array([8]).to_byte_array())
		rd.buffer_update(feedback,15*4,4,PackedInt32Array([1]).to_byte_array())
		support.step(6)
		var detached := rd.buffer_get_data(shared[6]).to_int32_array()
		if detached[0]!=3 or detached.count(8)!=pos.size()-1:
			failures.append("The support pass must use the current fracture count without a six-tick delay")
		support.step(12)
		var result := rd.buffer_get_data(shared[6]).to_int32_array()
		var counters := rd.buffer_get_data(support.counters).to_int32_array()
		if result!=detached or counters!=PackedInt32Array([0,1,pos.size()-2,2]):
			failures.append("Severing one post must detach its whole shelf once, while the bedrock-connected foot stays fixed")
	else:
		failures.append("Failed to bind the GPU stone support pipeline")
	support.release()
	for buffer in shared+[feedback,parents]:
		rd.free_rid(buffer)
