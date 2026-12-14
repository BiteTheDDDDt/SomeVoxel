extends RefCounted
## Render-thread component of a resident world. The material solver owns
## stable grid IDs. The structure solver owns the rigid body poses. Both
## sides consume the same contact impulses before the next grid tick.

const Structure=preload("structure.gd")
const Source=preload("grid_exchange.glsl")
const SurfaceSource=preload("sand_surface.glsl")
const GRID_RATIO:=6
const MAX_KINEMATICS:=64
const BOX_GROUPS:=32
var work:=Structure.DeviceWork.new()
var device:RenderingDevice
var pipeline:=RID()
var shader:=RID()
var workspace:=RID()
var bindings:=RID()
var push:=PackedByteArray()
var load_groups:=0
var gather_groups:=0
var id_capacity:=0
var region_count:=1
var surface_mask:=0
var surface_groups:=0
var surface_shader:=RID()
var surface_pipeline:=RID()
var surface_bindings:=RID()
var surface_columns:=RID()
var surface_push:=PackedByteArray()
var error:=""
var box_offset:=0

static func valid(seed:Dictionary) -> bool:
	var count=seed.get("kinematic_count",0)
	if not count is int or count<0 or count>MAX_KINEMATICS: return false
	var solid=seed.get("structure")
	if not solid is Structure.Assembly or not solid.valid_layout(): return false
	if not seed.get("grid_origin",Vector3.ZERO) is Vector3 or not seed.get("coupling",Vector4.ONE) is Vector4: return false
	if solid.bodies.size()>Structure.MAX_BODIES*solid.STRIDE: return false
	var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
	var media:Vector4=seed.get("coupling",Vector4(1550.,1000.,2450.,5.))
	return origin.is_finite() and media.is_finite() and media[media.min_axis_index()]>0.

func _bind_buffers(program:RID,resources:Array[RID]) -> RID:
	var values:Array[RDUniform]=[]
	for item:RID in resources:
		var u:=RDUniform.new()
		u.binding=values.size()
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(item)
		values.append(u)
	return device.uniform_set_create(values,program,0)

func prepare(rd:RenderingDevice,grid:Vector3i,pitch:float,capacity:int,shared:Array[RID],
		events:RID,motion:RID,seed:Dictionary,region_table:RID,owners:RID,lookup:Vector2i) -> bool:
	device=rd
	# Preserve sub-millinewton-second impulses at centimetre resolution.
	work.impulse_scale=65536 if pitch<.025 else 4096
	work.kinematic_count=seed.get("kinematic_count",0)
	work.prepare(seed.structure)
	error=work.error
	if not error.is_empty(): return false
	var spv:=Source.get_spirv()
	error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	shader=rd.shader_create_from_spirv(spv)
	if not shader.is_valid(): return false
	pipeline=rd.compute_pipeline_create(shader)
	workspace=rd.storage_buffer_create((capacity+Structure.DIAGNOSTICS)*4)
	if not pipeline.is_valid() or not workspace.is_valid(): return false
	rd.buffer_clear(workspace,0,(capacity+Structure.DIAGNOSTICS)*4)
	# Each grid step contains exactly six solid steps, so buffer 0
	# always holds the live input on entry, even across frame batches.
	var resources:=shared.duplicate()
	resources.append_array([events,motion,work.buffers[0],work.buffers[5],
		work.buffers[8],work.buffers[9],workspace,owners,region_table])
	bindings=_bind_buffers(shader,resources)
	if not bindings.is_valid(): return false
	var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
	var medium:Vector4=seed.get("coupling",Vector4(1550.,1000.,2450.,5.))
	var colliders:=work.bodies+1+work.parts
	var box_start:=work.bodies+Structure.LOAD_COUNT
	var slots:=box_start+work.kinematic_count
	box_offset=slots*32
	id_capacity=capacity
	var regions:PackedVector3Array=seed.get("regions",PackedVector3Array())
	region_count=maxi(1,regions.size())
	# Split the much larger swept profile across independent workgroups.
	var extra:=0
	var config:PackedFloat32Array=seed.structure.compound.config
	if config[4]>0.:
		var size:=Vector3(config[12]-config[8],config[13]-config[9],config[14]-config[10])
		size=size/pitch
		extra=clampi(ceili(size.x*size.y*size.z/256.),0,4096)
	load_groups=(slots+63)>>6
	gather_groups=colliders+extra+BOX_GROUPS*work.kinematic_count
	push=PackedInt32Array([grid.x,grid.y,grid.z,0]).to_byte_array()
	push.append_array(PackedFloat32Array([origin.x,origin.y,origin.z,pitch]).to_byte_array())
	push.append_array(PackedInt32Array([work.bodies,colliders,slots,0]).to_byte_array())
	push.append_array(PackedFloat32Array([medium.x,medium.y,medium.z,medium.w]).to_byte_array())
	push.append_array(PackedInt32Array([lookup.x,lookup.y,work.impulse_scale,extra]).to_byte_array())
	push.resize(96)
	push.append_array(PackedInt32Array([work.kinematic_count,box_start,0,BOX_GROUPS]).to_byte_array())
	surface_mask=seed.get("sand_surface_mask",0)
	if surface_mask==0: return true
	var terrain:PackedFloat32Array=seed.structure.terrain
	var vertices:=int(terrain[0])*int(terrain[1])
	var surface_spv:=SurfaceSource.get_spirv()
	error=surface_spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty(): return false
	surface_shader=rd.shader_create_from_spirv(surface_spv)
	if not surface_shader.is_valid(): return false
	surface_pipeline=rd.compute_pipeline_create(surface_shader)
	surface_columns=rd.storage_buffer_create(vertices*4)
	if not surface_pipeline.is_valid() or not surface_columns.is_valid(): return false
	surface_bindings=_bind_buffers(surface_shader,[shared[3],region_table,work.buffers[12],surface_columns])
	surface_push=push.slice(0,32)
	surface_push.encode_s32(12,surface_mask)
	surface_push.append_array(PackedInt32Array([grid.z/region_count,vertices,0,0]).to_byte_array())
	surface_groups=(vertices+63)>>6
	return surface_bindings.is_valid()

func sample_surface(list:int,build:bool,active_mask:int) -> void:
	if (surface_mask&active_mask)==0: return
	device.compute_list_bind_compute_pipeline(list,surface_pipeline)
	device.compute_list_bind_uniform_set(list,surface_bindings,0)
	surface_push.encode_s32(40,int(build))
	surface_push.encode_s32(44,surface_mask&active_mask)
	device.compute_list_set_push_constant(list,surface_push,surface_push.size())
	var rows:=ceili(surface_groups/65535.)
	device.compute_list_dispatch(list,ceili(float(surface_groups)/rows),rows,1)
	device.compute_list_add_barrier(list)

func _dispatch(list:int,phase:int,n:int,span:=Vector4i.ZERO) -> void:
	# Balance the two dispatch dimensions when the ID span exceeds 65535
	# groups. The shader rejects padding beyond n and the final partial ID group.
	var rows:=ceili(n/65535.)
	push.encode_s32(12,phase)
	push.encode_s32(44,n)
	push.encode_s32(80,span.x)
	push.encode_s32(84,span.y)
	push.encode_s32(88,span.z)
	push.encode_s32(92,span.w)
	device.compute_list_set_push_constant(list,push,push.size())
	device.compute_list_dispatch(list,ceili(float(n)/rows),rows,1)

## Four vec4s per box. Upload once per submission. Missing or malformed
## records are inactive for the whole submission, never reused by accident.
func begin_batch(commands:Dictionary) -> void:
	if work.kinematic_count==0: return
	var data:Variant=commands.get("kinematics")
	var boxes:=PackedVector4Array()
	boxes.resize(4*work.kinematic_count)
	if data is PackedVector4Array:
		for i in range(0,mini(boxes.size(),data.size()-3),4):
			var p:Vector4=data[i]
			var q:Vector4=data[i+1]
			var v:Vector4=data[i+2]
			var e:Vector4=data[i+3]
			if not p.is_finite() or p.w<=0. or not q.is_normalized() or not v.is_finite(): continue
			if not e.is_finite() or minf(e.x,minf(e.y,e.z))<=0.: continue
			boxes[i]=p
			boxes[i+1]=q
			boxes[i+2]=v
			boxes[i+3]=e
	var bytes:=boxes.to_byte_array()
	device.buffer_update(work.buffers[9],box_offset,bytes.size(),bytes)
	push.encode_s32(104,0)

func exchange(list:int,emit:bool,region_ends:=PackedInt32Array(),active_mask:=-1) -> void:
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,bindings,0)
	# Clear the entire external load buffer even when no patch is awake.
	_dispatch(list,0,load_groups)
	device.compute_list_add_barrier(list)
	# One half-open ID interval and one physical slab interval per dispatch.
	var spans:Array[Vector4i]=[]
	if region_ends.is_empty() or active_mask==-1:
		spans.append(Vector4i(0,id_capacity,0,region_count))
	else:
		var first:=0
		for i in mini(region_count,region_ends.size()):
			var after:=clampi(region_ends[i],first,id_capacity)
			if after>first and (active_mask&(1<<i))!=0:
				spans.append(Vector4i(first,after,i,i+1))
			first=after
	if not spans.is_empty():
		# Finish every gather and all mass sums before applying any response.
		for phase in range(1,4):
			for span:Vector4i in spans:
				var n:=gather_groups if phase==1 else ((span.y-span.x+63)>>6)
				_dispatch(list,phase,n,span)
			device.compute_list_add_barrier(list)
	if emit or work.kinematic_count>0:
		_dispatch(list,4,1)
		device.compute_list_add_barrier(list)
	if work.kinematic_count>0: push.encode_s32(104,push.decode_s32(104)+1)
	sample_surface(list,false,active_mask)

func inspect(full:bool) -> void:
	work.inspect(full)
	if full and surface_mask!=0:
		work.snapshot.terrain=device.buffer_get_data(work.buffers[12]).to_float32_array()

func advance(emit:bool,commands:Dictionary) -> void:
	work.advance(GRID_RATIO,false,emit,commands.get("controls",PackedVector3Array()),
		commands.get("force",Vector3.ZERO),commands.get("torque",Vector3.ZERO),
		commands.get("strikes",PackedVector4Array()))

func release() -> void:
	if not device: return
	for rid:RID in [surface_bindings,surface_columns,surface_pipeline,surface_shader,bindings,workspace,pipeline,shader]:
		if rid.is_valid(): device.free_rid(rid)
	work.release()
	device=null
