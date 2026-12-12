extends RefCounted
## Optional positive-X impactor for small resident masonry tests. Its pose
## and reactions stay on the GPU, in the same tick as the stone contacts.

const SOURCE = preload("linear_impact.glsl")
const STATE_START := 200
var device: RenderingDevice
var shader := RID()
var pipeline := RID()
var bindings := RID()
var params := PackedByteArray()

func prepare(rd: RenderingDevice, buffers: Array[RID], feedback: RID, grid: Vector3i,
		pitch: float, dt: float, spec: Dictionary) -> bool:
	device = rd
	var origin: Vector3 = spec.get("front",Vector3.ZERO)
	var initial := float(spec.get("speed",0.0))
	var mass := float(spec.get("mass",0.0))
	var length := float(spec.get("length",0.0))
	var brake := float(spec.get("brake",0.0))
	var crush := float(spec.get("max_crush",0.0))
	var density := float(spec.get("density",1000.0))
	var work := float(spec.get("fracture_work",60.0))
	var bands: Array = spec.get("bands",[])
	if not origin.is_finite() or bands.is_empty() or bands.size()>3: return false
	for value: float in [initial,mass,length,brake,crush,density,work]:
		if not is_finite(value) or value<0.: return false
	if initial<=0. or mass<=0. or length<=crush or density<=0.: return false
	params = PackedInt32Array([grid.x,grid.y,grid.z,0]).to_byte_array()
	var values := PackedFloat32Array([origin.x,origin.y,origin.z,initial,mass,length,brake,crush,
		pitch,dt,density*pitch*pitch*pitch,work])
	for band: Vector4 in bands:
		if not band.is_finite() or band.x>=band.y or band.z<=0. or band.w<0. or band.w>=length:
			return false
		values.append_array(PackedFloat32Array([band.x,band.y,band.z,band.w]))
	values.resize(24)
	params.append_array(values.to_byte_array())
	var spv := SOURCE.get_spirv()
	if not spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty(): return false
	shader = rd.shader_create_from_spirv(spv)
	if not shader.is_valid(): return false
	pipeline = rd.compute_pipeline_create(shader)
	if not pipeline.is_valid(): return false
	var uniforms: Array[RDUniform] = []
	for rid: RID in [buffers[0],buffers[1],buffers[2],buffers[4],buffers[6],feedback]:
		var u := RDUniform.new()
		u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.binding = uniforms.size()
		u.add_id(rid)
		uniforms.append(u)
	bindings = rd.uniform_set_create(uniforms,shader,0)
	return bindings.is_valid()

func advance(tick: int) -> void:
	params.encode_s32(12,tick)
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,bindings,0)
	device.compute_list_set_push_constant(list,params,params.size())
	device.compute_list_dispatch(list,1,1,1)
	device.compute_list_end()

func decode(bytes: PackedByteArray, data: Dictionary) -> void:
	const BASE := STATE_START*4
	data.impact_front = bytes.decode_float(BASE)
	data.impact_speed = bytes.decode_float(BASE+4)
	data.impact_crush = bytes.decode_float(BASE+8)
	data.impact_tick = bytes.decode_s32(BASE+12)
	data.impact_broken = bytes.decode_s32(BASE+16)
	data.impact_work = bytes.decode_float(BASE+20)

func release() -> void:
	for rid: RID in [bindings,pipeline,shader]:
		if rid.is_valid(): device.free_rid(rid)
