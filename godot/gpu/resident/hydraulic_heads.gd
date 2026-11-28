extends RefCounted
## Reconstruct the connected runs in the current GPU occupancy and level their
## exposed surfaces. Call between particle passes on the rendering thread.

const SOURCE = preload("hydraulic_heads.glsl")
var device: RenderingDevice
var dimensions := Vector3i.ZERO
var slots := 0
var period := 4
var shader := RID()
var pipeline := RID()
var uniform_set := RID()
var parents := RID()
var transfers := RID()
var max_groups_x := 0

func prepare(rd: RenderingDevice, shared: Array[RID], size: Vector3i, capacity: int) -> bool:
	device = rd
	dimensions = size
	slots = clampi(nearest_po2(ceili(capacity / 8.0)), 256, 65536)
	period = 24 if capacity > 1000000 else 4
	max_groups_x = mini(65535, rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X))
	var spirv: RDShaderSPIRV = SOURCE.get_spirv()
	if not spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty():
		return false
	shader = rd.shader_create_from_spirv(spirv)
	if not shader.is_valid():
		return false
	pipeline = rd.compute_pipeline_create(shader)
	parents = rd.storage_buffer_create(capacity * 4)
	transfers = rd.storage_buffer_create(slots * 16)
	if not pipeline.is_valid() or not parents.is_valid() or not transfers.is_valid():
		return false
	var resources: Array[RID] = shared.slice(0, 7)
	resources.append_array([parents, transfers])
	var uniforms: Array[RDUniform] = []
	for i in resources.size():
		var u := RDUniform.new()
		u.binding = i
		u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(resources[i])
		uniforms.append(u)
	uniform_set = rd.uniform_set_create(uniforms,shader,0)
	return uniform_set.is_valid()

func step(tick: int, first: int, end: int) -> void:
	if tick % period != 0 or end <= first:
		return
	device.buffer_clear(transfers,0,slots*16)
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,uniform_set,0)
	for phase in 6:
		var params := PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,phase,first,end,slots,tick/period]).to_byte_array()
		var groups := ceili((slots if phase == 3 else end-first)/128.0)
		var rows := ceili(groups/float(max_groups_x))
		device.compute_list_set_push_constant(list,params,params.size())
		device.compute_list_dispatch(list,ceili(groups/float(rows)),rows,1)
		if phase < 5:
			device.compute_list_add_barrier(list)
	device.compute_list_end()

func release() -> void:
	if device == null:
		return
	for rid: RID in [uniform_set,pipeline,shader,parents,transfers]:
		if rid.is_valid():
			device.free_rid(rid)
	device = null
