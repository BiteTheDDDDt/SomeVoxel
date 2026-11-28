extends Node3D

const COMPUTE = preload("authoritative_sand.glsl")
const SURFACE = preload("authoritative_sand.gdshader")
const WIDTH := 2048
const BATCH := 32
var drawn_count := 0
var operational := false
var last_error := ""
var uploaded_bytes := 0
var _revision := -1
var _source := 0
var _epoch := 0
var _culled := false
var _fine := 0
var _coarse := 0
var _capacity := 0
var _coarse_capacity := 0
var _shape := Vector3i.ZERO
var _pitch := 0.0
var _material: ShaderMaterial
var _mesh: ArrayMesh
var _wrapper: Texture2DRD
var _multi: RID
var _instance: RID
var _worker: DeviceWork

class DeviceWork extends RefCounted:
	var rd: RenderingDevice
	var shape: Vector3i
	var capacity: int
	var coarse_capacity: int
	var mask_bytes: int
	var dispatch_width: int
	var buffers: Array[RID]=[]
	var texture: RID
	var shader: RID
	var pipeline: RID
	var uniform_set: RID
	var command: RID
	var on_count: Callable
	var waiting := false
	var closed := false
	var error := ""
	var inspected := 0
	var inspected_records := PackedByteArray()

	func prepare(multi: RID) -> void:
		rd=RenderingServer.get_rendering_device()
		command=RenderingServer.multimesh_get_command_buffer_rd_rid(multi)
		if not command.is_valid():
			error="Godot indirect MultiMesh is unavailable."
			return
		var spv: RDShaderSPIRV=COMPUTE.get_spirv()
		error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not error.is_empty(): return
		shader=rd.shader_create_from_spirv(spv)
		if not shader.is_valid():
			error="Could not create the authoritative sand compute shader."
			return
		pipeline=rd.compute_pipeline_create(shader)
		var groups: int=ceili(capacity/128.0)
		dispatch_width=rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X)
		if ceili(groups/float(dispatch_width))>rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_Y):
			error="The active sand inventory exceeds this device's two-dimensional dispatch size."
			return
		var blocks: int=ceili(groups/128.0)
		mask_bytes=((shape.x*shape.y*shape.z+31)/32)*4
		var sizes := [capacity*4,capacity*4,maxi(4,coarse_capacity*4),mask_bytes,groups*24,blocks*4,4]
		var uniforms: Array[RDUniform]=[]
		for size: int in sizes:
			var b := rd.storage_buffer_create(size)
			if not b.is_valid():
				error="Could not allocate %d bytes for sand presentation."%size
				return
			buffers.append(b)
			uniforms.append(binding(uniforms.size(),b))
		uniforms.append(binding(7,command))
		var fmt:=RDTextureFormat.new()
		fmt.format=RenderingDevice.DATA_FORMAT_R32G32B32A32_SFLOAT
		fmt.width=WIDTH
		fmt.height=ceili(capacity/float(WIDTH))
		fmt.texture_type=RenderingDevice.TEXTURE_TYPE_2D
		fmt.usage_bits=RenderingDevice.TEXTURE_USAGE_STORAGE_BIT|RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT|RenderingDevice.TEXTURE_USAGE_CAN_COPY_FROM_BIT
		texture=rd.texture_create(fmt,RDTextureView.new())
		if not texture.is_valid():
			error="The device cannot store and sample the sand endpoint texture."
			return
		uniforms.append(binding(8,texture,true))
		uniform_set=rd.uniform_set_create(uniforms,shader,0)
		if not uniform_set.is_valid() or not pipeline.is_valid():
			error="Could not bind the authoritative sand pipeline."

	func binding(slot:int,rid:RID,image:=false)->RDUniform:
		var u:=RDUniform.new()
		u.binding=slot
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_IMAGE if image else RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(rid)
		return u

	func update(packet:Array,cull:bool,revision:int)->void:
		if closed: return
		var fine:int=packet[1]
		var count:int=fine+int(packet[2])
		var groups:=ceili(count/128.0)
		var blocks:=ceili(groups/128.0)
		for i in 3:
			var data:PackedByteArray=packet[3+i]
			if not data.is_empty(): rd.buffer_update(buffers[i],0,data.size(),data)
		if cull: rd.buffer_clear(buffers[3],0,mask_bytes)
		var push:=PackedInt32Array([shape.x,shape.y,shape.z,fine,count,groups,blocks,0,WIDTH,BATCH,int(cull),0]).to_byte_array()
		var list:=rd.compute_list_begin()
		rd.compute_list_bind_compute_pipeline(list,pipeline)
		rd.compute_list_bind_uniform_set(list,uniform_set,0)
		for phase in range(0 if cull else 3,5):
			push.encode_u32(28,phase)
			rd.compute_list_set_push_constant(list,push,push.size())
			var dispatch:=groups
			if phase==2: dispatch=ceili(blocks/128.0)
			elif phase==3: dispatch=1
			var width:=mini(dispatch,dispatch_width)
			rd.compute_list_dispatch(list,width,ceili(dispatch/float(width)),1)
			if phase<4: rd.compute_list_add_barrier(list)
		rd.compute_list_end()
		if not waiting:
			waiting=true
			if rd.buffer_get_data_async(buffers[6],_receive.bind(revision))!=OK: waiting=false

	func _receive(data:PackedByteArray,revision:int)->void:
		waiting=false
		if not closed and data.size()==4: on_count.call_deferred(data.decode_u32(0),revision)

	func inspect(records:bool)->void:
		inspected=rd.buffer_get_data(buffers[6]).decode_u32(0)
		inspected_records=rd.texture_get_data(texture,0).slice(0,inspected*16) if records else PackedByteArray()

	func release()->void:
		closed=true
		if not rd: return
		# The owner releases the MultiMesh first. In Godot 4.7.2 its indirect
		# command buffer can survive; a valid dependent set detects that case.
		if command.is_valid() and uniform_set.is_valid() and rd.uniform_set_is_valid(uniform_set):
			rd.free_rid(command)
		if uniform_set.is_valid() and rd.uniform_set_is_valid(uniform_set): rd.free_rid(uniform_set)
		for rid: RID in [pipeline,shader,texture]:
			if rid.is_valid(): rd.free_rid(rid)
		for rid: RID in buffers:
			if rid.is_valid(): rd.free_rid(rid)

func initialize(world:Object,cell_size:float)->bool:
	shutdown()
	last_error=""
	if not is_inside_tree() or cell_size<=0 or not world or not world.has_method("sand_draw_state") or not RenderingServer.get_rendering_device():
		last_error="A native sand presentation stream and main RenderingDevice are required."
		return false
	_pitch=cell_size
	_material=ShaderMaterial.new()
	_material.shader=SURFACE
	_material.set_shader_parameter("cell_size",cell_size)
	_material.set_shader_parameter("batch_size",BATCH)
	var palette:=Image.create_from_data(256,8,false,Image.FORMAT_RGBAF,world.sand_palette())
	_material.set_shader_parameter("grain_palette",ImageTexture.create_from_image(palette))
	_mesh=_cube_batch()
	_mesh.surface_set_material(0,_material)
	operational=true
	present(world,1.0,true)
	return operational

func present(world:Object,alpha:float,cull:bool)->int:
	if not operational: return 0
	_material.set_shader_parameter("interpolation",clampf(alpha,0,1))
	var version:int=world.particle_motion(2)
	var source:=world.get_instance_id()
	if _source==source and _revision==version and _culled==cull: return 0
	var start:=Time.get_ticks_usec()
	var packet:Array=world.sand_draw_state()
	if packet.size()!=6:
		last_error="Unable to extract the native sand inventory."
		operational=false
		return 0
	_fine=packet[1]; _coarse=packet[2]
	var total:=_fine+_coarse
	var shape:Vector3i=packet[0]
	_source=source; _revision=version; _culled=cull
	uploaded_bytes=total*8+_coarse*4
	if total==0:
		drawn_count=0
		if _instance.is_valid(): RenderingServer.instance_set_visible(_instance,false)
		return Time.get_ticks_usec()-start
	if total>_capacity or _coarse>_coarse_capacity or _shape!=shape:
		_release_storage()
		_shape=shape
		_capacity=(total+maxi(256,total/16)+127)&~127
		_coarse_capacity=_coarse+maxi(64,_coarse/8)
		if not _allocate_storage():
			operational=false
			_release_storage()
			return Time.get_ticks_usec()-start
	RenderingServer.instance_set_visible(_instance,is_visible_in_tree())
	RenderingServer.call_on_render_thread(_worker.update.bind(packet,cull,version))
	return Time.get_ticks_usec()-start

func _allocate_storage()->bool:
	_multi=RenderingServer.multimesh_create()
	var batches:=ceili(_capacity/float(BATCH))
	RenderingServer.multimesh_allocate_data(_multi,batches,RenderingServer.MULTIMESH_TRANSFORM_3D,false,false,true)
	RenderingServer.multimesh_set_mesh(_multi,_mesh.get_rid())
	var transforms:=PackedFloat32Array()
	transforms.resize(batches*12)
	for i in range(0,transforms.size(),12):
		transforms[i]=1; transforms[i+5]=1; transforms[i+10]=1
	RenderingServer.multimesh_set_buffer(_multi,transforms)
	RenderingServer.multimesh_set_custom_aabb(_multi,AABB(Vector3.ZERO,Vector3(_shape)*_pitch))
	_worker=DeviceWork.new()
	_worker.capacity=_capacity; _worker.coarse_capacity=_coarse_capacity; _worker.shape=_shape
	_worker.on_count=_accept_count.bind(_epoch)
	RenderingServer.call_on_render_thread(_worker.prepare.bind(_multi))
	RenderingServer.force_sync()
	if not _worker.error.is_empty():
		last_error=_worker.error
		return false
	_wrapper=Texture2DRD.new()
	_wrapper.texture_rd_rid=_worker.texture
	_material.set_shader_parameter("endpoints",_wrapper)
	_material.set_shader_parameter("grid_size",_shape)
	_instance=RenderingServer.instance_create2(_multi,get_world_3d().scenario)
	return true

func _accept_count(n:int,_version:int,generation:int)->void:
	if operational and _epoch==generation and _fine+_coarse>0: drawn_count=n

func debug_snapshot(records:=false)->Dictionary:
	if not operational: return {"gpu_draw":false,"error":last_error}
	if _worker and _fine+_coarse>0:
		RenderingServer.call_on_render_thread(_worker.inspect.bind(records))
		RenderingServer.force_sync()
		drawn_count=_worker.inspected
	var result:={"gpu_draw":true,"drawn":drawn_count,"fine":_fine,"coarse":_coarse,"revision":_revision,
		"culled":_culled,"grid_size":_shape,"uploaded_bytes":uploaded_bytes}
	if records: result["records"]=_worker.inspected_records if _worker and _fine+_coarse>0 else PackedByteArray()
	return result

func _release_storage()->void:
	_epoch+=1
	if _instance.is_valid():
		RenderingServer.free_rid(_instance); _instance=RID()
	if _wrapper:
		_material.set_shader_parameter("endpoints",null)
		_wrapper.texture_rd_rid=RID(); _wrapper=null
	if _multi.is_valid():
		RenderingServer.free_rid(_multi); _multi=RID()
	if _worker:
		RenderingServer.force_sync()
		RenderingServer.call_on_render_thread(_worker.release)
		RenderingServer.force_sync()
		_worker=null
	_capacity=0; _coarse_capacity=0

func shutdown()->void:
	operational=false
	_release_storage()
	_revision=-1; _source=0; _fine=0; _coarse=0; drawn_count=0
	_material=null; _mesh=null

func _notification(what:int)->void:
	if what==NOTIFICATION_VISIBILITY_CHANGED and _instance.is_valid():
		RenderingServer.instance_set_visible(_instance,is_visible_in_tree() and _fine+_coarse>0)

func _exit_tree()->void:
	shutdown()

func _cube_batch()->ArrayMesh:
	var box:=BoxMesh.new()
	box.size=Vector3.ONE
	var source:=box.get_mesh_arrays()
	var vertices:=PackedVector3Array(); var normals:=PackedVector3Array()
	var slots:=PackedVector2Array(); var indices:=PackedInt32Array()
	var base:PackedVector3Array=source[Mesh.ARRAY_VERTEX]
	for slot in BATCH:
		var first:=vertices.size()
		vertices.append_array(base); normals.append_array(source[Mesh.ARRAY_NORMAL])
		for i in base.size(): slots.append(Vector2(slot,0))
		for i in source[Mesh.ARRAY_INDEX]: indices.append(first+i)
	var arrays:=[]
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX]=vertices; arrays[Mesh.ARRAY_NORMAL]=normals
	arrays[Mesh.ARRAY_TEX_UV2]=slots; arrays[Mesh.ARRAY_INDEX]=indices
	var result:=ArrayMesh.new()
	result.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays)
	return result
