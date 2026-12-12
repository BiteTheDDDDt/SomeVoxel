extends RefCounted
## Owns compacted membership lists. The shared occupancy stays authoritative
## for every cell of both authored cubes and pressure-formed cubes.
const SOURCE := preload("mixed_grains.glsl")
const PRESSURE := preload("grain_pressure.glsl")
const SLOTS := 512
const STRIDE := 644
const HISTORY_WORDS := 66 + 8192*4 + 1 + 8192*11
const ACTIONS := {"compact":1,"release":2,"launch":3,"impact":4}
var device: RenderingDevice
var dimensions: Vector3i
var pitch: float
var shader: RID
var pipeline: RID
var uniform_set: RID
var members: RID
var pressure_history: RID
var pressure_shader: RID
var pressure_pipeline: RID
var pressure_set: RID
var error := ""
var authored: Array[Vector3i] = []
var may_have_formed := false
var clock:=0

# Explicit arrays use the same reserved IDs as a box: the root is
# followed by e^3-1 hidden donors. A split can create a new root at
# every eighth ID relative to the original, regardless of its alignment.
static func particle_spans(pos: PackedInt32Array, kinds: PackedInt32Array, spans: Array[Vector3i]) -> bool:
	var first := PackedInt32Array()
	var end := PackedInt32Array()
	first.resize(8)
	end.resize(8)
	first.fill(kinds.size())
	for k in range(18,21):
		var units := 8 << (3*(k-18))
		var id := kinds.find(k)
		while id >= 0:
			var after := id+units
			if after > kinds.size(): return false
			for donor in range(id+1,after):
				if kinds[donor] != 0 or pos[donor] != -1: return false
			var lane := id & 7
			first[lane] = mini(first[lane],id)
			end[lane] = maxi(end[lane],after)
			id = kinds.find(k,after)
	# At most eight disjoint strides. The shader ignores intervening IDs
	# unless they still hold an authored cube or one of its children.
	for lane in 8:
		if end[lane] > first[lane]:
			spans.append(Vector3i(first[lane],8,(end[lane]-first[lane]) >> 3))
	return true

func prepare(rd: RenderingDevice, shared: Array[RID], feedback: RID, shape: Vector3i, h: float, seed: Dictionary, element_history: RID) -> bool:
	device=rd
	dimensions=shape
	pitch=h
	var boxes: PackedInt32Array=seed.get("boxes",PackedInt32Array())
	for i in range(0,boxes.size(),8):
		if boxes[i+6] not in [18,19,20]: continue
		var count := (boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])/8
		# An authored cube may fracture repeatedly into eight smaller cubes.
		# Every possible child root lies at an 8-ID boundary in its original range.
		var first := boxes[i+7]
		# Adjacent volumes use the same 8-ID lattice even when their
		# root sizes differ. Never bridge a gap or another material.
		if not authored.is_empty() and authored[-1].x+8*authored[-1].z == first:
			authored[-1].z += count
		else:
			authored.append(Vector3i(first,8,count))
	var spirv := SOURCE.get_spirv()
	error=spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	shader=rd.shader_create_from_spirv(spirv)
	if not shader.is_valid(): return false
	pipeline=rd.compute_pipeline_create(shader)
	members=rd.storage_buffer_create(SLOTS*STRIDE*4)
	pressure_history=rd.storage_buffer_create(HISTORY_WORDS*4)
	if not pipeline.is_valid() or not members.is_valid() or not pressure_history.is_valid(): return false
	rd.buffer_clear(members,0,SLOTS*STRIDE*4)
	rd.buffer_clear(pressure_history,0,HISTORY_WORDS*4)
	var resources: Array[RID]=shared.duplicate()
	resources.append(members)
	resources.append(feedback)
	resources.append(pressure_history)
	resources.append(element_history)
	var uniforms: Array[RDUniform]=[]
	for i in resources.size():
		var u:=RDUniform.new()
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.binding=i
		u.add_id(resources[i])
		uniforms.append(u)
	uniform_set=rd.uniform_set_create(uniforms,shader,0)
	if not uniform_set.is_valid(): return false
	spirv=PRESSURE.get_spirv()
	error=spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	pressure_shader=rd.shader_create_from_spirv(spirv)
	if not pressure_shader.is_valid(): return false
	pressure_pipeline=rd.compute_pipeline_create(pressure_shader)
	uniforms.clear()
	for rid: RID in [shared[3],shared[6],pressure_history]:
		var u:=RDUniform.new()
		u.binding=uniforms.size();u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER;u.add_id(rid);uniforms.append(u)
	pressure_set=rd.uniform_set_create(uniforms,pressure_shader,0)
	return pressure_set.is_valid() and pressure_pipeline.is_valid()

# Mirror grain_pressure.glsl's upper bound. For a sample at distance d,
# d * (1 - d² / span²) peaks at 2 / (3 * sqrt(3)) of span. The elastic
# multiplier is at most 1. Support adds gravity, while opposing grains
# may be up to round(.18 / pitch) cells farther from the focus.
func below_yield(strength: float, span: float) -> bool:
	var reach := maxf(pitch,.18+.51*pitch)
	var margin := .00001*maxf(1.,pitch*dimensions[dimensions.max_axis_index()])
	var elastic := 94.*absf(strength)
	var upper := elastic*(.39*span+margin)+maxf(13.,elastic*reach)
	return 1600.*.18*upper < 13990. # Allow for rounding below the 14 kPa threshold.

func automatic_pressure(tick: int, cmd: Dictionary, field: Vector3, pull: bool, dt: float) -> void:
	var formed:=int(cmd.get("form_style",0)) in [1,2] and int(cmd.get("form_kind",1))==1
	if not formed and not pull: return
	var focus: Vector3=cmd.get("form_point",field) if formed else field
	if not focus.is_finite(): return
	var strength:=float(cmd.get("form_strength",1.)) if formed else float(cmd.get("field_strength",1.))
	if formed:
		# The shaped spring includes native form_confinement in addition to
		# the drive toward its anchor. Pressure samples use its elastic work.
		var gather:=maxf(clampf((strength-1.)/9.,0.,1.),clampf(float(cmd.get("charge",0.)),0.,1.))
		strength*=110./94.*(1.+1.7*gather)
	var radius:=float(cmd.get("field_radius",2.4))
	var span:=clampf(.32*radius/2.4,.12,.64)
	# Once compaction is possible, weak pulls still age pressure history.
	if not may_have_formed and below_yield(strength,span): return
	may_have_formed=true
	var radius_cells:=ceili(span/(2.*pitch))+1
	var side:=2*radius_cells+1
	var aligned:=Vector3i((focus/(pitch*2.)).floor())*2
	var push:=PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,tick,aligned.x,aligned.y,aligned.z,0]).to_byte_array()
	push.append_array(PackedFloat32Array([focus.x,focus.y,focus.z,span,pitch,dt,strength,radius]).to_byte_array())
	var list:=device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pressure_pipeline)
	device.compute_list_bind_uniform_set(list,pressure_set,0)
	for phase in 2:
		push.encode_s32(28,phase)
		device.compute_list_set_push_constant(list,push,push.size())
		var groups:=ceili(side*side*side/64.) if phase else (128 if tick%120==0 else 1)
		var y:=ceili(groups/65535.)
		device.compute_list_dispatch(list,ceili(groups/float(y)),y,1)
		device.compute_list_add_barrier(list)
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,uniform_set,0)
	var c:=constants(cmd,field,pull,dt)
	c.encode_s32(12,5)
	device.compute_list_set_push_constant(list,c,c.size())
	device.compute_list_dispatch(list,1,1,1)
	device.compute_list_end()

func constants(cmd: Dictionary, field: Vector3, pull: bool, dt: float) -> PackedByteArray:
	var e:=int(cmd.get("compact_extent",2))
	var p: Vector3=cmd.get("point",Vector3.ZERO)
	var d: Vector3=cmd.get("direction",Vector3.ZERO)
	var aim: Vector3=cmd.get("launch_target",Vector3.INF)
	var targeted:=aim.is_finite()
	if not targeted: aim=Vector3.ZERO
	var bytes:=PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,0,0,0,1,0,
		ACTIONS.get(cmd.get("action",""),0),cmd.get("action_id",0),e if e in [2,4,8] else 2,clock]).to_byte_array()
	bytes.append_array(PackedFloat32Array([pitch,dt,cmd.get("field_radius",2.4),clampf(float(cmd.get("impulse_scale",1.)),.25,6.)*clampf(float(cmd.get("form_strength",1.)),.1,10.),
		field.x,field.y,field.z,cmd.get("field_strength",1.) if pull else 0.,
		p.x,p.y,p.z,clampf(float(cmd.get("radius",.35)),pitch,.85),
		d.x,d.y,d.z,cmd.get("charge",cmd.get("strength",0.)),aim.x,aim.y,aim.z,float(targeted)]).to_byte_array())
	return bytes

func begin() -> int:
	var list:=device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,uniform_set,0)
	return list

func action(cmd: Dictionary, dt: float) -> void:
	if not ACTIONS.has(cmd.get("action","")) or int(cmd.get("action_id",0))<=0: return
	if cmd.action in ["compact","launch"]: may_have_formed=true
	var list:=begin()
	var bytes:=constants(cmd,Vector3.ZERO,false,dt)
	device.compute_list_set_push_constant(list,bytes,bytes.size())
	device.compute_list_dispatch(list,1,1,1)
	device.compute_list_end()

func schedule(list: int, bytes: PackedByteArray, r: Vector3i, formed: bool) -> void:
	bytes.encode_s32(16,r.x)
	bytes.encode_s32(20,r.y)
	bytes.encode_s32(24,r.z)
	bytes.encode_s32(28,int(formed))
	device.compute_list_set_push_constant(list,bytes,bytes.size())
	var groups:=ceili(r.z/64.0)
	var y:=ceili(groups/65535.0)
	device.compute_list_dispatch(list,ceili(groups/float(y)),y,1)

func motion(cmd: Dictionary, field: Vector3, pull: bool, dt: float) -> void:
	if authored.is_empty() and not may_have_formed: return
	var list:=begin()
	var bytes:=constants(cmd,field,pull,dt)
	for phase in range(1,5):
		if phase>=2 and pull and may_have_formed:
			bytes.encode_s32(12,phase+4)
			device.compute_list_set_push_constant(list,bytes,bytes.size())
			device.compute_list_dispatch(list,1,1,1)
			device.compute_list_add_barrier(list)
		bytes.encode_s32(12,phase)
		for r in authored: schedule(list,bytes,r,false)
		if may_have_formed: schedule(list,bytes,Vector3i(0,0,SLOTS),true)
		device.compute_list_add_barrier(list)
	bytes.encode_s32(12,9)
	device.compute_list_set_push_constant(list,bytes,bytes.size())
	device.compute_list_dispatch(list,8192/64,1,1)
	device.compute_list_end()

func release() -> void:
	if device:
		for rid: RID in [pressure_set,uniform_set,pressure_pipeline,pipeline,pressure_shader,shader,pressure_history,members]:
			if rid.is_valid(): device.free_rid(rid)
		device=null

func export_members() -> Dictionary:
	var result:={}
	if not may_have_formed: return result
	var slots:=device.buffer_get_data(members).to_int32_array()
	for i in range(0,SLOTS*STRIDE,STRIDE):
		if slots[i]>0:
			result[slots[i]-1]=slots.slice(i+4,i+4+slots[i+1])
	return result
