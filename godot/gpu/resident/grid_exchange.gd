extends RefCounted
## Render-thread component of a resident world. The material solver owns
## stable grid IDs. The structure solver owns the rigid body poses. Both
## sides consume the same contact impulses before the next grid tick.

const Structure=preload("structure.gd")
const Source=preload("grid_exchange.glsl")
const GRID_RATIO:=6
var work:=Structure.DeviceWork.new()
var device:RenderingDevice
var pipeline:=RID()
var shader:=RID()
var workspace:=RID()
var bindings:=RID()
var push:=PackedByteArray()
var groups:=PackedInt32Array()
var error:=""
var packet_bytes:=0

static func valid(seed:Dictionary) -> bool:
	var solid=seed.get("structure")
	if not solid is Structure.Assembly or not solid.valid_layout(): return false
	if not seed.get("grid_origin",Vector3.ZERO) is Vector3 or not seed.get("coupling",Vector4.ONE) is Vector4: return false
	if solid.bodies.size()>Structure.MAX_BODIES*solid.STRIDE: return false
	var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
	var media:Vector4=seed.get("coupling",Vector4(1550.,1000.,2450.,5.))
	return origin.is_finite() and media.is_finite() and media[media.min_axis_index()]>0.

func prepare(rd:RenderingDevice,grid:Vector3i,pitch:float,capacity:int,shared:Array[RID],
		interaction,motion:RID,seed:Dictionary,region_table:RID) -> bool:
	device=rd
	# Preserve sub-millinewton-second impulses at centimetre resolution.
	work.impulse_scale=65536 if pitch<.025 else 4096
	work.prepare(seed.structure)
	error=work.error
	if not error.is_empty(): return false
	packet_bytes=(Structure.HEADER+48*work.bodies+Structure.DIAGNOSTICS)*4
	var spv:=Source.get_spirv()
	error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	shader=rd.shader_create_from_spirv(spv)
	if not shader.is_valid(): return false
	pipeline=rd.compute_pipeline_create(shader)
	workspace=rd.storage_buffer_create((capacity+Structure.DIAGNOSTICS)*4)
	if not pipeline.is_valid() or not workspace.is_valid(): return false
	rd.buffer_clear(workspace,0,(capacity+Structure.DIAGNOSTICS)*4)
	var values:Array[RDUniform]=[]
	# Each grid step contains exactly six solid steps, so buffer 0
	# always holds the live input on entry, even across frame batches.
	var resources:=shared.duplicate()
	resources.append_array([interaction.feedback,motion,work.buffers[0],work.buffers[5],
		work.buffers[8],work.buffers[9],workspace,interaction.scratch,region_table])
	for item:RID in resources:
		var u:=RDUniform.new()
		u.binding=values.size()
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(item)
		values.append(u)
	bindings=rd.uniform_set_create(values,shader,0)
	if not bindings.is_valid(): return false
	var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
	var medium:Vector4=seed.get("coupling",Vector4(1550.,1000.,2450.,5.))
	var colliders:=work.bodies+1+work.parts
	var slots:=work.bodies+Structure.LOAD_COUNT
	var particles:=ceili(capacity/64.)
	# Split the much larger swept profile across independent workgroups.
	var extra:=0
	var config:PackedFloat32Array=seed.structure.compound.config
	if config[4]>0.:
		var size:=Vector3(config[12]-config[8],config[13]-config[9],config[14]-config[10])
		size=size/pitch
		extra=clampi(ceili(size.x*size.y*size.z/256.),0,4096)
	groups=PackedInt32Array([maxi(particles,ceili(slots/64.)),colliders+extra,particles,particles,1])
	var base:int=2*interaction.PACK_LIMIT+interaction.column_side*interaction.column_side*interaction.column_height
	push=PackedInt32Array([grid.x,grid.y,grid.z,0]).to_byte_array()
	push.append_array(PackedFloat32Array([origin.x,origin.y,origin.z,pitch]).to_byte_array())
	push.append_array(PackedInt32Array([work.bodies,colliders,slots,0]).to_byte_array())
	push.append_array(PackedFloat32Array([medium.x,medium.y,medium.z,medium.w]).to_byte_array())
	push.append_array(PackedInt32Array([base+4*interaction.Techniques.FORM_LIMIT,interaction.Techniques.HASH_SIZE-1,work.impulse_scale,extra]).to_byte_array())
	return true

func exchange(list:int,emit:bool) -> void:
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,bindings,0)
	for phase in (5 if emit else 4):
		var n:=groups[phase]
		var width:=mini(65535,n)
		push.encode_s32(12,phase)
		push.encode_s32(44,width)
		device.compute_list_set_push_constant(list,push,push.size())
		device.compute_list_dispatch(list,width,ceili(float(n)/width),1)
		device.compute_list_add_barrier(list)

func advance(emit:bool,commands:Dictionary) -> void:
	work.advance(GRID_RATIO,false,emit,commands.get("controls",PackedVector3Array()),
		commands.get("force",Vector3.ZERO),commands.get("torque",Vector3.ZERO),
		commands.get("strikes",PackedVector4Array()))

func release() -> void:
	if not device: return
	for rid:RID in [bindings,workspace,pipeline,shader]:
		if rid.is_valid(): device.free_rid(rid)
	work.release()
	device=null
