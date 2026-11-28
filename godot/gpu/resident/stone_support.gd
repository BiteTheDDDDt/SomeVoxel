extends RefCounted
## The fracture counter selects the dispatch size on the GPU. Runs share the
## hydraulic solver's transient component buffer in non-overlapping passes.

const SOURCE = preload("stone_support.glsl")
var device: RenderingDevice
var dimensions := Vector3i.ZERO
var shader := RID()
var pipeline := RID()
var uniform_set := RID()
var indirect := RID()
var max_groups_x := 0

func prepare(rd: RenderingDevice, shared: Array[RID], feedback: RID, parents: RID, size: Vector3i, initial_check := false) -> bool:
	device = rd
	dimensions = size
	max_groups_x = mini(65535, rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X))
	var spirv: RDShaderSPIRV = SOURCE.get_spirv()
	if not spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty():
		return false
	shader = rd.shader_create_from_spirv(spirv)
	if not shader.is_valid():
		return false
	pipeline = rd.compute_pipeline_create(shader)
	var initial := PackedInt32Array([0,1,1,-1 if initial_check else 0,0,0]).to_byte_array()
	indirect = rd.storage_buffer_create(initial.size(),initial,RenderingDevice.STORAGE_BUFFER_USAGE_DISPATCH_INDIRECT)
	if not pipeline.is_valid() or not indirect.is_valid():
		return false
	var inputs: Array[RID] = [shared[0],shared[3],shared[6],shared[4],feedback,parents,indirect]
	var uniforms: Array[RDUniform] = []
	for i in inputs.size():
		var u := RDUniform.new()
		u.binding = i
		u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(inputs[i])
		uniforms.append(u)
	uniform_set = rd.uniform_set_create(uniforms,shader,0)
	return uniform_set.is_valid()

func step(tick: int) -> void:
	if tick != 1 and tick % 6 != 0:
		return
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,uniform_set,0)
	for phase in 4:
		var params := PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,phase,max_groups_x,0,0,0]).to_byte_array()
		device.compute_list_set_push_constant(list,params,params.size())
		if phase == 0:
			device.compute_list_dispatch(list,1,1,1)
		else:
			device.compute_list_dispatch_indirect(list,indirect,0)
		if phase < 3:
			device.compute_list_add_barrier(list)
	device.compute_list_end()

func release() -> void:
	if device == null:
		return
	for rid: RID in [uniform_set,pipeline,shader,indirect]:
		if rid.is_valid():
			device.free_rid(rid)
	device = null
