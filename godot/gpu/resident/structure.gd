extends Node
## GPU rigid-voxel solver. Batched steps keep contacts, fracture, chips and
## chassis state on the render device. Each published packet belongs to a
## single substep, including both sides of all vehicle contacts.

signal state_updated(data: Dictionary)
const Assembly = preload("solid_assembly.gd")
const SOURCE = preload("structure.glsl")
const HZ := 720
const MAX_BODIES := 4096
const HEADER := 48*4
var operational := false
var last_error := ""
var tick := 0
var _epoch := 0
var _work: DeviceWork

class DeviceWork extends RefCounted:
	var rd: RenderingDevice
	var shader := RID()
	var pipeline := RID()
	var sets: Array[RID]=[]
	var buffers: Array[RID]=[]
	var error := ""
	var bodies := 0
	var links := 0
	var tiles := 0
	var time := 0
	var feedback: Callable
	var pending := 0
	var closed := false
	var snapshot: Dictionary

	func storage(size:int,bytes:=PackedByteArray()) -> void:
		var rid:=rd.storage_buffer_create(size,bytes)
		if not rid.is_valid():
			error="Structure buffer allocation failed."
		elif bytes.is_empty():
			rd.buffer_clear(rid,0,size)
		buffers.append(rid)

	func prepare(seed:Assembly) -> void:
		rd=RenderingServer.get_rendering_device()
		if not rd:
			error="A RenderingDevice is required for rigid voxels."
			return
		var spv:=SOURCE.get_spirv()
		error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not error.is_empty(): return
		shader=rd.shader_create_from_spirv(spv)
		if shader.is_valid(): pipeline=rd.compute_pipeline_create(shader)
		if not pipeline.is_valid():
			error="Rigid voxel shader initialization failed."
			return
		bodies=seed.bodies.size()/Assembly.STRIDE
		links=seed.links.size()/Assembly.LINK
		tiles=ceili(bodies/32.)
		var ranges:=seed.adjacency().to_byte_array()
		storage(bodies*96,seed.bodies.to_byte_array())
		storage(bodies*96)
		storage(maxi(1,links)*80,seed.links.to_byte_array())
		storage(ranges.size(),ranges)
		storage(bodies*3*32)
		storage((HEADER+48*bodies)*4)
		storage(bodies*tiles*4)
		storage(bodies*3*64)
		if not error.is_empty(): return
		rd.buffer_update(buffers[5],0,HEADER*4,seed.vehicle.to_byte_array())
		for parity in 2:
			var inputs:Array[RDUniform]=[]
			for i in buffers.size():
				var u:=RDUniform.new()
				u.binding=i
				u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
				u.add_id(buffers[i^parity if i<2 else i])
				inputs.append(u)
			var group:=rd.uniform_set_create(inputs,shader,0)
			if not group.is_valid():
				error="Structure descriptor creation failed."
				return
			sets.append(group)

	func advance(steps:int,publish:bool) -> void:
		var list:=rd.compute_list_begin()
		rd.compute_list_bind_compute_pipeline(list,pipeline)
		var groups:=PackedInt32Array([ceili(maxi(links,bodies*tiles)/64.),ceili(bodies/64.),1])
		var params:=PackedInt32Array([bodies,links,0,0,0,tiles,0,0])
		for i in steps:
			rd.compute_list_bind_uniform_set(list,sets[time&1],0)
			time+=1
			params[2]=time
			params[3]=int(i==steps-1)
			for phase in 3:
				params[4]=phase
				rd.compute_list_set_push_constant(list,params.to_byte_array(),32)
				rd.compute_list_dispatch(list,groups[phase],1,1)
				if i+1<steps or phase<2: rd.compute_list_add_barrier(list)
		rd.compute_list_end()
		if publish and pending<=rd.get_frame_delay():
			if rd.buffer_get_data_async(buffers[5],_receive.bind(time))==OK: pending+=1

	func decode(bytes:PackedByteArray,stamp:int) -> Dictionary:
		var f:=bytes.to_float32_array()
		var end:=HEADER+bodies*Assembly.STRIDE
		return {"tick":stamp,"car":f.slice(0,HEADER),"bodies":f.slice(HEADER,end),"spalls":f.slice(end)}

	func _receive(bytes:PackedByteArray,stamp:int) -> void:
		pending-=1
		if not closed: feedback.call_deferred(decode(bytes,stamp))

	func inspect(full:bool) -> void:
		snapshot=decode(rd.buffer_get_data(buffers[5]),time)
		if time==0: snapshot.bodies=rd.buffer_get_data(buffers[0]).to_float32_array()
		if full:
			snapshot.links=rd.buffer_get_data(buffers[2]).to_float32_array().slice(0,links*Assembly.LINK)
			snapshot.chips=rd.buffer_get_data(buffers[7]).to_float32_array()

	func close() -> void:
		closed=true

	func release() -> void:
		for rid in sets+buffers+[pipeline,shader]:
			if rid.is_valid(): rd.free_rid(rid)

func initialize(seed:Assembly) -> bool:
	shutdown()
	last_error=""
	tick=0
	if seed==null or not seed.valid_layout() or seed.bodies.is_empty() or seed.bodies.size()>MAX_BODIES*Assembly.STRIDE:
		last_error="Expected a valid assembly of 1 to %d rigid voxels."%MAX_BODIES
		return false
	_work=DeviceWork.new()
	_work.feedback=_accept.bind(_epoch)
	RenderingServer.call_on_render_thread(_work.prepare.bind(seed))
	RenderingServer.force_sync()
	if not _work.error.is_empty():
		last_error=_work.error
		shutdown()
		return false
	operational=true
	return true

func step(steps:int,publish:=true) -> void:
	if not operational or steps<=0: return
	tick+=steps
	RenderingServer.call_on_render_thread(_work.advance.bind(steps,publish))

func _accept(data:Dictionary,epoch:int) -> void:
	if operational and epoch==_epoch: state_updated.emit(data)

func debug_snapshot(full:=false) -> Dictionary:
	if not operational: return {"error":last_error}
	RenderingServer.call_on_render_thread(_work.inspect.bind(full))
	RenderingServer.force_sync()
	return _work.snapshot

func shutdown() -> void:
	operational=false
	_epoch+=1
	if not _work: return
	RenderingServer.call_on_render_thread(_work.close)
	RenderingServer.force_sync()
	if _work.pending>0:
		# Retire asynchronous transfers while both callback and source exist.
		for i in _work.rd.get_frame_delay()+2:
			RenderingServer.force_draw(false)
			RenderingServer.force_sync()
			if _work.pending==0: break
	RenderingServer.call_on_render_thread(_work.release)
	RenderingServer.force_sync()
	_work=null

func _exit_tree() -> void:
	shutdown()
