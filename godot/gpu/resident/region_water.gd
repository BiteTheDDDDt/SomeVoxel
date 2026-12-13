extends RefCounted
## Isolated reservoirs run the common water sweeps and flight integrator.
## Their only mutable command is the region mask on the owning solver.
const Source = preload("region_water.glsl")
var device: RenderingDevice
var shader: RID
var pipeline: RID
var bindings: RID
var push := PackedByteArray()
var water_loops: Array[PackedByteArray] = []
var history: RID
var error := ""

# Resolve world metres to storage cells once. The solver has already
# verified each region's material, slab, origin and exclusive ID bound.
static func pack_water_loops(seed: Dictionary, grid: Vector3i, pitch: float, dt: float,
		out: Array[PackedByteArray]) -> bool:
	if not seed.water_loops is Array or not seed.has("region_ends"): return false
	var ends: PackedInt32Array = seed.region_ends
	var depth := grid.z / ends.size()
	for entry in seed.water_loops:
		if not entry is Dictionary or not entry.has_all(["first","end","source","size","drain_y","velocity"]):
			return false
		if not entry.first is int or not entry.end is int or not entry.size is Vector3i: return false
		var first: int = entry.first
		var end: int = entry.end
		if first < 0 or first >= end or end > ends[-1] or seed.kinds[first] != 2: return false
		var region := ends.bsearch(first+1)
		if end > ends[region]: return false
		for other in out:
			if first < other.decode_s32(28) and end > other.decode_s32(20): return false
		var source: Variant = entry.get("source")
		var velocity: Variant = entry.get("velocity")
		var spread: Variant = entry.get("spread",Vector3.ZERO)
		var delay: Variant = entry.get("delay",.1)
		if not source is Vector3 or not velocity is Vector3 or not spread is Vector3: return false
		if not source.is_finite() or not velocity.is_finite() or not spread.is_finite() or spread != spread.abs():
			return false
		if typeof(entry.drain_y) not in [TYPE_FLOAT,TYPE_INT] or typeof(delay) not in [TYPE_FLOAT,TYPE_INT]:
			return false
		if not is_finite(entry.drain_y) or not is_finite(delay) or delay < 0. or delay/dt > 2147483647.:
			return false
		var origin: Vector3 = seed.regions[region]
		var size: Vector3i = entry.size
		var extent := Vector3i(grid.x,grid.y,depth)
		if size.min(Vector3i.ONE) != Vector3i.ONE or size.max(extent) != extent: return false
		var corner: Vector3 = ((source-origin)/pitch - Vector3(size)*.5).round()
		var drain := floorf((entry.drain_y-origin.y)/pitch - .5)
		if not corner.is_finite() or corner.min(Vector3.ZERO) != Vector3.ZERO or (corner+Vector3(size)).max(Vector3(extent)) != Vector3(extent):
			return false
		if drain < 0. or drain >= corner.y: return false
		var base := Vector3i(corner) + Vector3i(0,0,region*depth)
		var push := PackedInt32Array([grid.x,grid.y,grid.z,26, 0,first,ceili(delay/dt),end]).to_byte_array()
		push.append_array(PackedFloat32Array([velocity.x,velocity.y,velocity.z,0.,
			spread.x,spread.y,spread.z,0.]).to_byte_array())
		push.append_array(PackedInt32Array([base.x,base.y,base.z,int(drain),size.x,size.y,size.z,0]).to_byte_array())
		out.append(push)
	return true

func prepare(rd: RenderingDevice, shared: Array[RID], grid: Vector3i, pitch: float, dt: float,
		capacity: int, events: RID) -> bool:
	device=rd
	var spirv:=Source.get_spirv()
	error=spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	shader=rd.shader_create_from_spirv(spirv)
	if not shader.is_valid(): return false
	pipeline=rd.compute_pipeline_create(shader)
	var bytes:=8 if water_loops.is_empty() else 8*capacity
	history=rd.storage_buffer_create(bytes)
	if not pipeline.is_valid() or not history.is_valid(): return false
	rd.buffer_clear(history,0,bytes)
	var buffers:=shared.duplicate()
	buffers.append_array([events,history])
	var uniforms:Array[RDUniform]=[]
	for rid:RID in buffers:
		var u:=RDUniform.new()
		u.binding=uniforms.size()
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(rid)
		uniforms.append(u)
	bindings=rd.uniform_set_create(uniforms,shader,0)
	push=PackedInt32Array([grid.x,grid.y,grid.z,0,0,0,int(not water_loops.is_empty()),0]).to_byte_array()
	push.resize(96)
	push.encode_float(44,pitch)
	push.encode_float(60,dt)
	return bindings.is_valid()

func bind(list: int) -> void:
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,bindings,0)

func dispatch(list:int,constants:PackedByteArray,phase:int,count:int) -> void:
	constants.encode_s32(12,phase)
	device.compute_list_set_push_constant(list,constants,constants.size())
	var groups:=(count+127)>>7
	var rows:=ceili(groups/65535.)
	device.compute_list_dispatch(list,ceili(groups/float(rows)),rows,1)
	device.compute_list_add_barrier(list)

# The clock is global, even when all reservoirs sleep.
func clock(list:int,tick:int) -> void:
	bind(list)
	push.encode_s32(16,tick)
	dispatch(list,push,0,1)

func advance(first:int,end:int,tick:int,hydraulics:RefCounted) -> void:
	push.encode_s32(16,tick)
	push.encode_s32(20,first)
	push.encode_s32(28,end)
	var list:=device.compute_list_begin()
	bind(list)
	for phase in range(8,11): dispatch(list,push,phase,end-first)
	device.compute_list_end()
	hydraulics.step(tick,first,end)
	list=device.compute_list_begin()
	bind(list)
	dispatch(list,push,25,end-first)
	for loop in water_loops:
		var begin:=loop.decode_s32(20)
		if begin<first or begin>=end: continue
		loop.encode_s32(16,tick)
		dispatch(list,loop,26,loop.decode_s32(28)-begin)
	device.compute_list_end()

func release() -> void:
	if not device: return
	for rid:RID in [bindings,pipeline,shader,history]:
		if rid.is_valid(): device.free_rid(rid)
	device=null
