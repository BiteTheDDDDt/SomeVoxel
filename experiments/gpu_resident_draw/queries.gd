extends "res://bench.gd"

# Coordinates are crop-local cells. A point or DDA hit returns the exact raw
# material/stable grain ID + local index. Empty/outside are distinct outcomes.
const TESTS := [
	["sand",0,300,30,200,0,0,0,0], ["air",0,50,65,30,0,0,0,0],
	["stone",0,50,16,30,0,0,0,0], ["bedrock",0,50,0,30,0,0,0,0],
	["outside_low",0,-1,18,25,0,0,0,0], ["outside_high",0,487,10,25,0,0,0,0],
	["moving_a",0,105,30,88,0,0,0,0], ["moving_b",0,150,30,182,0,0,0,0],
	["down_to_floor",1,45,68,27,0,-1,0,120], ["down_to_sand",1,260,203,246,0,-1,0,220],
	["short_clear_ray",1,55,185,55,2,1,3,18], ["ray_exit",1,0,200,0,-3,0,-1,8],
	["oblique_cast",1,375,147,277,-3,-5,-2,285], ["stand_transition",2,100,18,24,21,148,0,0],
	["stand_clear",2,48,18,26,21,148,0,0], ["stand_in_pile",2,250,18,250,21,148,0,0],
	["stand_in_floor",2,48,16,41,21,148,0,0], ["stand_crosses_crop",2,8,18,46,21,148,0,0]
]
const OUTSIDE := -2147483647

class QueryWork extends RefCounted:
	var device: RenderingDevice
	var base: DeviceWork
	var mode: String
	var shape: Vector3i
	var gpu_query: RID
	var gpu_out: RID
	var shader: RID
	var pipe: RID
	var bindings: RID
	var requests: Array
	var read_call_us := {}
	var mutex := Mutex.new()
	var ready: Array = []
	var peak_outstanding := 0
	var outstanding := 0
	var fault := ""

	func prepare() -> void:
		device = base.rd
		shape = Vector3i(base.fixture.size[0],base.fixture.size[1],base.fixture.size[2])
		var packed := PackedInt32Array()
		for q: Array in requests:
			packed.append_array(PackedInt32Array([q[2],q[3],q[4],q[1],q[5],q[6],q[7],q[8]]))
		gpu_query = device.storage_buffer_create(packed.size()*4,packed.to_byte_array())
		gpu_out = device.storage_buffer_create(requests.size()*16)
		var code := RDShaderSource.new()
		code.source_compute = FileAccess.get_file_as_string("res://query.glsl.txt")
		var spv := device.shader_compile_spirv_from_source(code)
		fault = spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not fault.is_empty():
			return
		shader = device.shader_create_from_spirv(spv)
		pipe = device.compute_pipeline_create(shader)
		var uniforms: Array[RDUniform] = []
		for rid: RID in [base.buffers[3],gpu_query,gpu_out]:
			uniforms.append(base.binding(uniforms.size(),rid,RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER))
		bindings = device.uniform_set_create(uniforms,shader,0)

	func index(p: Vector3i) -> int:
		return p.x+shape.x*(p.z+shape.z*p.y)

	func inside(p: Vector3i) -> bool:
		return p.x>=0 and p.x<shape.x and p.y>=0 and p.y<shape.y and p.z>=0 and p.z<shape.z

	func cpu(data: PackedByteArray, q: Array) -> Vector2i:
		var p := Vector3i(q[2],q[3],q[4])
		if not inside(p):
			return Vector2i(OUTSIDE,-1)
		if q[1] == 0:
			return Vector2i(data.decode_s32(index(p)*4),index(p))
		if q[1] == 1:
			var direction := Vector3i(q[5],q[6],q[7])
			var delta := direction.abs()
			var crossed := Vector3i.ZERO
			for j in q[8]:
				if not inside(p):
					return Vector2i(OUTSIDE,-1)
				var at := index(p)
				var cell := data.decode_s32(4*at)
				if cell != 0:
					return Vector2i(cell,at)
				var axis := -1
				var distance := INF
				for a in 3:
					if delta[a] > 0:
						var candidate := (crossed[a]+0.5)/delta[a]
						if candidate < distance:
							distance = candidate
							axis = a
				if axis < 0:
					break
				p[axis] += signi(direction[axis])
				crossed[axis] += 1
			return Vector2i(0,-1)
		var r: int = q[5]
		var h: int = q[6]
		if not inside(p-Vector3i(r,0,r)) or not inside(p+Vector3i(r,h-1,r)):
			return Vector2i(OUTSIDE,-1)
		# Check horizontal disk-to-voxel overlap. Ascending linear address
		# returns the same witness as the GPU reduction, independently.
		for y in range(p.y,p.y+h):
			for z in range(p.z-r,p.z+r+1):
				var dz := maxf(abs(z-p.z)-0.5,0.0)
				if dz*dz >= r*r:
					continue
				var reach := sqrt(r*r-dz*dz)
				var lo := maxi(-r, floori(-reach-0.5)+1)
				var hi := mini(r, ceili(reach+0.5)-1)
				var begin := index(Vector3i(p.x+lo,y,z))
				for at in range(begin,begin+hi-lo+1):
					var cell := data.decode_s32(at*4)
					if cell != 0 and cell != -3 and cell != -11 and cell != -13:
						return Vector2i(cell,at)
		return Vector2i(0,-1)

	func accept(bytes: PackedByteArray, item: Dictionary) -> void:
		var done := Time.get_ticks_usec()
		item["available"] = done
		item["answers"] = Array(bytes.to_int32_array())
		mutex.lock()
		ready.append(item)
		outstanding -= 1
		mutex.unlock()

	func drain() -> Array:
		mutex.lock()
		var list := ready
		ready = []
		mutex.unlock()
		return list

	func execute_step(tick: int, event_us: int) -> void:
		base.dispatch(tick-1)
		var begin := Time.get_ticks_usec()
		var commands := requests.duplicate(true)
		# A moving cursor, aim direction and requested foot position change each tick.
		commands[7][2] += tick % 5 - 2
		commands[12][7] -= tick % 2
		commands[14][2] += tick % 9
		var words := PackedInt32Array()
		for q: Array in commands:
			words.append_array(PackedInt32Array([q[2],q[3],q[4],q[1],q[5],q[6],q[7],q[8]]))
		var incoming := words.to_byte_array()
		if device.buffer_update(gpu_query,0,incoming.size(),incoming) != OK:
			fault = "Could not upload gameplay requests"
			return
		var list := device.compute_list_begin()
		device.compute_list_bind_compute_pipeline(list,pipe)
		device.compute_list_bind_uniform_set(list,bindings,0)
		var pc := PackedInt32Array([shape.x,shape.y,shape.z,tick]).to_byte_array()
		device.compute_list_set_push_constant(list,pc,pc.size())
		device.compute_list_dispatch(list,requests.size(),1,1)
		device.compute_list_end()
		var recorded := Time.get_ticks_usec()
		var slot := {"tick":tick, "issued":event_us, "encode_us":recorded-begin, "read_start":recorded}
		mutex.lock()
		outstanding += 1
		peak_outstanding = maxi(peak_outstanding,outstanding)
		var backlog := outstanding
		mutex.unlock()
		if backlog > 8:
			fault = "Unbounded async readback queue"
			return
		if mode == "async":
			if device.buffer_get_data_async(gpu_out,accept.bind(slot)) != OK:
				fault = "Asynchronous result copy failed"
		elif mode == "sync":
			accept(device.buffer_get_data(gpu_out),slot)
		else:
			var data := device.buffer_get_data(base.buffers[3])
			slot["full_read_us"] = Time.get_ticks_usec()-recorded
			var answers := PackedInt32Array()
			for i in requests.size():
				var response := cpu(data,commands[i])
				answers.append_array(PackedInt32Array([i,tick,response.x,response.y]))
			slot["cpu_lookup_us"] = Time.get_ticks_usec()-recorded-int(slot.full_read_us)
			accept(answers.to_byte_array(),slot)
		read_call_us[tick] = Time.get_ticks_usec()-recorded

	func release() -> void:
		for rid: RID in [bindings,pipe,shader,gpu_query,gpu_out]:
			if rid.is_valid(): device.free_rid(rid)

var query := QueryWork.new()
var records: Array = []

func collect_at(tick: int) -> void:
	for item: Dictionary in query.drain():
		var consumed := Time.get_ticks_usec()
		item["frontend_ms"] = (consumed-int(item.issued))/1000.0
		item["available_ms"] = (int(item.available)-int(item.issued))/1000.0
		item["read_to_available_ms"] = (int(item.available)-int(item.read_start))/1000.0
		item["frame_age"] = tick-int(item.tick)
		records.append(item)

func start() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size()!=3 or args[2] not in ["async","sync","full"]:
		fail("Expected map-1 fixture directory, output directory, sync|async|full")
		return
	worker.directory=args[0]
	output_dir=args[1]
	query.mode=args[2]
	DirAccess.make_dir_recursive_absolute(output_dir)
	worker.fixture = JSON.parse_string(FileAccess.get_file_as_string(worker.directory.path_join("fixture.json")))
	if not RenderingServer.get_rendering_device() or int(worker.fixture.get("map",0))!=1:
		fail("Expected Vulkan and the exported map-1 sand crop")
		return
	RenderingServer.call_on_render_thread(worker.prepare)
	RenderingServer.force_sync()
	if not worker.error.is_empty():
		fail(worker.error)
		return
	query.base=worker
	query.requests=TESTS
	RenderingServer.call_on_render_thread(query.prepare)
	RenderingServer.force_sync()
	if not query.fault.is_empty():
		fail(query.fault)
		return
	wrapper.texture_rd_rid=worker.textures[0]
	prepare_scene()
	var callbacks := []
	var previous_frame := 0
	for frame in range(FIRST_TICK+1,LAST_TICK+9):
		await process_frame
		var start_us:=Time.get_ticks_usec()
		if frame<=LAST_TICK:
			RenderingServer.call_on_render_thread(query.execute_step.bind(frame,start_us))
			if frame>=FIRST_TICK+WARMUP+1:
				callbacks.append((start_us-previous_frame)/1000.0)
		previous_frame=start_us
		await RenderingServer.frame_post_draw
		collect_at(frame)
	RenderingServer.force_sync()
	if not query.fault.is_empty() or records.size()!=LAST_TICK-FIRST_TICK:
		fail("Incomplete GPU responses %d: %s" % [records.size(),query.fault])
		return
	for item: Dictionary in records:
		item["read_call_us"] = query.read_call_us[item.tick]
	var file := FileAccess.open(output_dir.path_join("queries.json"),FileAccess.WRITE)
	file.store_string(JSON.stringify({"mode":query.mode,"queries":TESTS,"frames":records,"frame_intervals_ms":callbacks,
		"peak_outstanding":query.peak_outstanding, "reply_bytes":TESTS.size()*16, "input_bytes":TESTS.size()*32,
		"grid_bytes":query.shape.x*query.shape.y*query.shape.z*4, "contact_shader_sha256":worker.contact_sha256}))
	file.close()
	material.set_shader_parameter("cells",null)
	wrapper.texture_rd_rid=RID()
	RenderingServer.force_sync()
	RenderingServer.call_on_render_thread(query.release)
	RenderingServer.call_on_render_thread(worker.release)
	RenderingServer.force_sync()
	print("Complete ",query.mode," query batches: ",records.size())
	quit()
