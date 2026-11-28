extends Node3D

signal state_updated(data: Dictionary)

const CONTACT = preload("solver.glsl")
const SEED = preload("seed_layout.glsl")
const PagedGrid = preload("resident_grid.gd")
const PACK = preload("pack.glsl")
const PARTICLES = preload("particles.gdshader")
const INTERACTIONS = preload("interactions.gd")
const WIDTH := 2048
const BATCH := 32
const DT := 1.0/120.0
var latest_state: Dictionary = {}
var last_error := ""
var operational := false
var capacity := 0
var tick := 0
var grid_size := Vector3i.ZERO
var cell_size := 0.0
var _epoch := 0
var _work: DeviceWork
var _mesh: ArrayMesh
var _material: ShaderMaterial
var _texture: Texture2DRD
var _multimesh: RID
var _instance: RID

# All methods touching the main RenderingDevice execute on Godot's render thread.
class DeviceWork extends RefCounted:
	var rd: RenderingDevice
	var shape: Vector3i
	var pitch: float
	var maximum: int
	var groups: int
	var contact_groups: int
	var tick_id := 0
	var error := ""
	var shared: Array[RID] = []
	var shaders: Array[RID] = []
	var pipelines: Array[RID] = []
	var sets: Array[RID] = []
	var texture: RID
	var visible_count: RID
	var draw_command: RID
	var interaction
	var feedback: Callable
	var awaiting_reply := false
	var previous_request := -4
	var closed := false
	var snapshot: Dictionary
	var particle_snapshot: Array[Dictionary]=[]
	var export_data: Dictionary
	var paged: RefCounted
	var dispatch_x := 65535

	func binding(index: int, rid: RID, image := false) -> RDUniform:
		var u := RDUniform.new()
		u.binding=index
		u.uniform_type=RenderingDevice.UNIFORM_TYPE_IMAGE if image else RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(rid)
		return u

	func allocate(bytes: int, data: PackedByteArray = PackedByteArray(), clear := false) -> RID:
		if data.size()==bytes:
			return rd.storage_buffer_create(bytes,data)
		var rid := rd.storage_buffer_create(bytes)
		if rid.is_valid():
			if clear: rd.buffer_clear(rid,0,bytes)
			if not data.is_empty(): rd.buffer_update(rid,0,data.size(),data)
		return rid

	func program(file: RDShaderFile) -> void:
		var spv := file.get_spirv()
		var reason := spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not reason.is_empty():
			error=reason
			return
		var shader := rd.shader_create_from_spirv(spv)
		if not shader.is_valid():
			error="Could not create a compute shader."
			return
		shaders.append(shader)
		var pipe := rd.compute_pipeline_create(shader)
		if not pipe.is_valid(): error="Could not create a compute pipeline."
		pipelines.append(pipe)

	func prepare(seed: Dictionary, multi: RID) -> void:
		rd=RenderingServer.get_rendering_device()
		if not rd:
			error="GPU simulation requires Godot Forward+ or Mobile with a RenderingDevice."
			return
		draw_command=RenderingServer.multimesh_get_command_buffer_rd_rid(multi)
		groups=ceili(maximum/128.0)
		dispatch_x = mini(65535, rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X))
		program(CONTACT)
		if not error.is_empty(): return
		program(PACK)
		if not error.is_empty(): return
		var pos: PackedInt32Array=seed.get("positions", PackedInt32Array())
		var kinds: PackedInt32Array=seed.get("kinds", PackedInt32Array())
		var boxes: PackedInt32Array=seed.get("boxes", PackedInt32Array())
		var initialized := int(seed.get("id_count", pos.size()))
		contact_groups = groups
		var initial_velocity: PackedFloat32Array=seed.get("velocities",PackedFloat32Array())
		var terrain: PackedInt32Array=seed.get("static_cells",PackedInt32Array())
		shared.append(allocate(maximum*4,pos.to_byte_array()))
		shared.append(allocate(maximum*12,initial_velocity.to_byte_array(),true))
		shared.append(allocate(maximum*12,PackedByteArray(),true))
		if shape.x * shape.y * shape.z >= PagedGrid.PAGE_THRESHOLD:
			paged = PagedGrid.new()
			paged.configure(shape, seed)
			shared.append(allocate(paged.storage_bytes, paged.directory_prefix.to_byte_array(), true))
			paged.directory_prefix = PackedInt32Array()
		else:
			shared.append(allocate(shape.x*shape.y*shape.z*4, terrain.to_byte_array(), true))
			var floor_count := int(seed.get("floor_layers", 0)) * shape.x * shape.z
			if floor_count > 0 and shared[3].is_valid():
				var slab := PackedInt32Array()
				slab.resize(mini(262144, floor_count))
				slab.fill(-3)
				var bytes := slab.to_byte_array()
				for offset in range(0, floor_count, slab.size()):
					rd.buffer_update(shared[3], offset*4, mini(slab.size(), floor_count-offset)*4, bytes)
		shared.append(allocate(32,PackedInt32Array([initialized,0,0,0,0,0,0,0]).to_byte_array()))
		shared.append(allocate(maximum*4))
		shared.append(allocate(maximum*4,kinds.to_byte_array()))
		var inputs: Array[RDUniform]=[]
		for i in shared.size():
			if not shared[i].is_valid():
				error="GPU material storage allocation failed at binding %d." % i
				return
			inputs.append(binding(i,shared[i]))
		sets.append(rd.uniform_set_create(inputs,shaders[0],0))
		var fmt := RDTextureFormat.new()
		fmt.format=RenderingDevice.DATA_FORMAT_R16G16B16A16_UINT
		fmt.width=WIDTH
		fmt.height=ceili(maximum/float(WIDTH))
		fmt.texture_type=RenderingDevice.TEXTURE_TYPE_2D
		fmt.usage_bits=RenderingDevice.TEXTURE_USAGE_STORAGE_BIT | RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT
		texture=rd.texture_create(fmt,RDTextureView.new())
		visible_count=allocate(4)
		if not texture.is_valid() or not visible_count.is_valid() or not draw_command.is_valid():
			error="GPU draw setup failed (texture %s, count %s, indirect command %s)." % [texture.is_valid(),visible_count.is_valid(),draw_command.is_valid()]
			return
		var draw_inputs: Array[RDUniform]=[]
		for rid: RID in [shared[0],shared[5],shared[6],shared[3],shared[4],visible_count,draw_command]:
			draw_inputs.append(binding(draw_inputs.size(),rid))
		draw_inputs.append(binding(7,texture,true))
		sets.append(rd.uniform_set_create(draw_inputs,shaders[1],0))
		if not sets[0].is_valid() or not sets[1].is_valid():
			error="Material compute bindings are incompatible with this renderer."
			return
		if not interaction.prepare(rd,shared,shape,pitch,maximum):
			error="GPU material interaction setup failed. " + str(interaction.error)
			return
		if not boxes.is_empty():
			# A stable ID's water membership never changes. Before a shattering
			# action, only IDs originally seeded as sand can be granular.
			var sand_end := 0
			interaction.water_start = initialized
			interaction.water_end = 0
			for i in range(0, boxes.size(), 8):
				var after := boxes[i+7]+(boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])
				if boxes[i+6] == 1:
					sand_end = after
				elif boxes[i+6] == 2:
					interaction.water_start = mini(interaction.water_start, boxes[i+7])
					interaction.water_end = after
			if interaction.water_end == 0:
				interaction.water_start = 0
			contact_groups = ceili(sand_end/128.0)
			program(SEED)
			if not error.is_empty(): return
			var seed_bindings: Array[RDUniform] = [binding(0, shared[0]), binding(1, shared[6])]
			sets.append(rd.uniform_set_create(seed_bindings, shaders[2], 0))
			if not sets[2].is_valid():
				error = "Could not bind the GPU box seed buffers."
				return
			var init := rd.compute_list_begin()
			bind_program(init, 2)
			for i in range(0, boxes.size(), 8):
				var extent := Vector3i(boxes[i+3]-boxes[i], boxes[i+4]-boxes[i+1], boxes[i+5]-boxes[i+2])
				var push := PackedInt32Array([boxes[i],boxes[i+1],boxes[i+2],boxes[i+6], extent.x,extent.y,extent.z,boxes[i+7],shape.x,shape.y,shape.z,0]).to_byte_array()
				dispatch(init, push, ceili(extent.x*extent.y*extent.z/128.0))
			rd.compute_list_end()
		var list := rd.compute_list_begin()
		bind_program(list,0)
		dispatch(list,contact_push(8,Vector3.ZERO,false),groups)
		rd.compute_list_add_barrier(list)
		pack(list)
		rd.compute_list_end()
		var meta := rd.buffer_get_data(shared[4]).to_int32_array()
		if meta[7]!=0:
			error="Initial material layout contains %d occupied, invalid or overlapping cells." % meta[7]

	func bind_program(list: int, index: int) -> void:
		rd.compute_list_bind_compute_pipeline(list,pipelines[index])
		rd.compute_list_bind_uniform_set(list,sets[index],0)

	func dispatch(list: int,push: PackedByteArray,n: int) -> void:
		rd.compute_list_set_push_constant(list,push,push.size())
		var y := ceili(n/float(dispatch_x))
		rd.compute_list_dispatch(list, ceili(n/float(y)), y, 1)

	func contact_push(phase: int, field: Vector3, pull: bool, radius := 2.4, strength := 1.0) -> PackedByteArray:
		var bytes := PackedInt32Array([shape.x,shape.y,shape.z,phase]).to_byte_array()
		bytes.append_array(PackedFloat32Array([field.x,field.y,field.z,strength if pull else 0.0,pitch,DT,radius,float(maximum)]).to_byte_array())
		return bytes

	func pack(list: int) -> void:
		bind_program(list,1)
		for phase in 3:
			var b := PackedInt32Array([shape.x,shape.y,shape.z,phase,WIDTH,BATCH,maximum,0]).to_byte_array()
			dispatch(list,b,groups if phase==1 else 1)
			if phase<2: rd.compute_list_add_barrier(list)

	func advance(steps: int,cmd: Dictionary,field: Vector3,pull: bool) -> void:
		if closed: return
		if cmd.get("action", "") in ["impact", "launch"]:
			contact_groups = groups
		var constants: Array[PackedByteArray]=[]
		for phase in 7:
			constants.append(contact_push(phase,field,pull,cmd.get("field_radius",2.4),cmd.get("field_strength",1.0)))
		for step_index in steps:
			tick_id+=1
			interaction.dispatch(cmd,tick_id,DT)
			var list := rd.compute_list_begin()
			if contact_groups > 0:
				bind_program(list,0)
				dispatch(list,constants[0],contact_groups)
				for pass_index in 4:
					for phase in range(1,7):
						rd.compute_list_add_barrier(list)
						dispatch(list,constants[phase],contact_groups)
			if step_index+1==steps:
				rd.compute_list_add_barrier(list)
				pack(list)
			rd.compute_list_end()
		if not awaiting_reply and tick_id-previous_request>=4:
			previous_request=tick_id
			awaiting_reply=true
			var err: Error=interaction.readback(_on_reply.bind(tick_id))
			if err!=OK: awaiting_reply=false
			rd.buffer_get_data_async(shared[4],_on_meta.bind(tick_id))
			rd.buffer_get_data_async(visible_count,_on_visible.bind(tick_id))

	func _on_reply(bytes: PackedByteArray, stamp: int) -> void:
		awaiting_reply=false
		if closed: return
		var data: Dictionary=interaction.decode(bytes)
		data["request_tick"]=stamp
		data["gpu_tick"]=data.get("tick",0)
		feedback.call_deferred(data)

	func inventory(bytes: PackedByteArray) -> Dictionary:
		var a := bytes.to_int32_array()
		return {"allocated":a[0],"sand":a[1],"water":a[2],"stone":a[3],"wood":a[4],"ice":a[5],"packed_sand":a[6]}

	func _on_meta(bytes: PackedByteArray,stamp: int) -> void:
		if closed or bytes.size()<32: return
		var data := inventory(bytes)
		data["inventory_tick"]=stamp
		feedback.call_deferred(data)

	func _on_visible(bytes: PackedByteArray,stamp: int) -> void:
		if not closed and bytes.size()>=4:
			feedback.call_deferred({"drawn":bytes.decode_u32(0),"draw_tick":stamp})

	func inspect(probes: PackedInt32Array) -> void:
		var actual_inventory := inventory(rd.buffer_get_data(shared[4]))
		snapshot = actual_inventory.duplicate()
		snapshot["tick"]=tick_id
		snapshot["capacity"]=maximum
		snapshot["drawn"]=rd.buffer_get_data(visible_count).decode_u32(0)
		snapshot["occupancy_bytes"] = paged.storage_bytes if paged else shape.x*shape.y*shape.z*4
		if paged:
			snapshot["initial_pages"] = paged.initial_pages
			snapshot["reserve_pages"] = paged.reserve_pages
		var contents := PackedInt32Array()
		var materials := PackedInt32Array()
		for p in probes:
			var token := 0
			if p>=0 and p<shape.x*shape.y*shape.z:
				token = paged.read_probe(rd,shared[3],shape,p) if paged else rd.buffer_get_data(shared[3],p*4,4).decode_s32(0)
			contents.append(token)
			materials.append(rd.buffer_get_data(shared[6],(token-1)*4,4).decode_u32(0) if token>0 else -token)
		snapshot["probe_cells"]=contents
		snapshot["probe_kinds"]=materials
		if interaction.has_method("snapshot"):
			snapshot.merge(interaction.snapshot(),true)
			snapshot["gpu_tick"]=snapshot["tick"]
		if paged:
			snapshot["occupancy_exhausted"] = rd.buffer_get_data(shared[3],28,4).decode_u32(0) != 0
		snapshot.merge(actual_inventory, true)

	func read_export() -> void:
		var state: Dictionary = interaction.snapshot()
		state.merge(inventory(rd.buffer_get_data(shared[4])), true)
		if paged:
			state["occupancy_exhausted"] = rd.buffer_get_data(shared[3],28,4).decode_u32(0) != 0
		var count := int(state.allocated)
		var velocity := rd.buffer_get_data(shared[1], 0, count*12).to_float32_array() if count else PackedFloat32Array()
		if state.get("flying",false):
			var root := int(state.get("packed_id",-1))
			if root>=0 and root<count:
				var speed: Vector3 = state.packed_velocity
				for axis in 3: velocity[root*3+axis] = speed[axis]
		export_data = state
		export_data["initialized"] = count
		export_data["positions"] = rd.buffer_get_data(shared[0],0,count*4).to_int32_array() if count else PackedInt32Array()
		export_data["kinds"] = rd.buffer_get_data(shared[6],0,count*4).to_int32_array() if count else PackedInt32Array()
		export_data["velocities"] = velocity
		export_data["travel"] = rd.buffer_get_data(shared[2],0,count*12).to_float32_array() if count else PackedFloat32Array()

	func inspect_particles(ids: PackedInt32Array) -> void:
		particle_snapshot.clear()
		for id in ids:
			if id<0 or id>=maximum: continue
			var p := rd.buffer_get_data(shared[0],id*4,4).decode_s32(0)
			var k := rd.buffer_get_data(shared[6],id*4,4).decode_u32(0)
			var v := rd.buffer_get_data(shared[1],id*12,12).to_float32_array()
			var center := (Vector3(p%shape.x,p/(shape.x*shape.z),p/shape.x%shape.z)+Vector3.ONE*0.5)*pitch
			particle_snapshot.append({"id":id,"cell":p,"kind":k,"position":center,"velocity":Vector3(v[0],v[1],v[2])})

	func release() -> void:
		closed=true
		if not rd: return
		if interaction: interaction.release()
		# 4.7.2 clears the indirect command handle during MultiMesh destruction.
		# A live dependent set after destruction proves this particular buffer survived.
		if draw_command.is_valid() and sets.size()>1 and rd.uniform_set_is_valid(sets[1]):
			rd.free_rid(draw_command)
		for rid: RID in sets:
			if rid.is_valid() and rd.uniform_set_is_valid(rid): rd.free_rid(rid)
		for group: Array in [pipelines,shaders,[texture,visible_count],shared]:
			for rid: RID in group:
				if rid.is_valid(): rd.free_rid(rid)

func initialize(grid: Vector3i, pitch: float, count: int, seed: Dictionary) -> bool:
	shutdown()
	last_error=""
	var pos: PackedInt32Array=seed.get("positions",PackedInt32Array())
	var kinds: PackedInt32Array=seed.get("kinds",PackedInt32Array())
	var terrain: PackedInt32Array=seed.get("static_cells",PackedInt32Array())
	var velocities: PackedFloat32Array=seed.get("velocities",PackedFloat32Array())
	var volume := grid.x*grid.y*grid.z
	if not is_inside_tree() or grid.x<=0 or grid.y<=0 or grid.z<=0 or volume>0x40000000 or pitch<=0 or count<=0 or pos.size()>count or kinds.size()!=pos.size() or (not terrain.is_empty() and terrain.size()!=volume) or (not velocities.is_empty() and velocities.size()!=pos.size()*3):
		last_error="Invalid GPU world dimensions, seed buffers or particle capacity."
		return false
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	var initialized := int(seed.get("id_count", pos.size()))
	var floor_layers := int(seed.get("floor_layers", 0))
	if initialized > count or floor_layers < 0 or floor_layers > grid.y or boxes.size() % 8 != 0 or (volume >= PagedGrid.PAGE_THRESHOLD and not terrain.is_empty()):
		last_error = "Invalid GPU occupancy seed."
		return false
	if not boxes.is_empty():
		var next := 0
		for i in range(0, boxes.size(), 8):
			var lo := Vector3i(boxes[i],boxes[i+1],boxes[i+2])
			var hi := Vector3i(boxes[i+3],boxes[i+4],boxes[i+5])
			var d := hi-lo
			if lo.x<0 or lo.y<floor_layers or lo.z<0 or hi.x>grid.x or hi.y>grid.y or hi.z>grid.z or d.x<=0 or d.y<=0 or d.z<=0 or boxes[i+6]<1 or boxes[i+6]>5 or boxes[i+7]!=next:
				last_error = "Invalid material rectangle or stable ID range."
				return false
			next += d.x*d.y*d.z
		if next != initialized or not pos.is_empty():
			last_error = "The resident box seed must account for every initialized particle."
			return false
	elif initialized != pos.size():
		last_error = "The resident particle seed does not match its ID count."
		return false
	if not RenderingServer.get_rendering_device():
		last_error="This demo needs a Vulkan, D3D12 or Metal RenderingDevice."
		return false
	grid_size=grid; cell_size=pitch; capacity=count; tick=0
	_mesh=make_cube_batch()
	_texture=Texture2DRD.new()
	_material=ShaderMaterial.new()
	_material.shader=PARTICLES
	_material.set_shader_parameter("grid_size",grid)
	_material.set_shader_parameter("cell_size",pitch)
	_material.set_shader_parameter("texture_width",WIDTH)
	_material.set_shader_parameter("batch_size",BATCH)
	_mesh.surface_set_material(0,_material)
	_multimesh=RenderingServer.multimesh_create()
	var batches := ceili(count/float(BATCH))
	RenderingServer.multimesh_allocate_data(_multimesh,batches,RenderingServer.MULTIMESH_TRANSFORM_3D,false,false,true)
	RenderingServer.multimesh_set_mesh(_multimesh,_mesh.get_rid())
	var transforms := PackedFloat32Array()
	transforms.resize(batches*12)
	for i in range(0,transforms.size(),12):
		transforms[i]=1; transforms[i+5]=1; transforms[i+10]=1
	RenderingServer.multimesh_set_buffer(_multimesh,transforms)
	RenderingServer.multimesh_set_custom_aabb(_multimesh,AABB(Vector3.ZERO,Vector3(grid)*pitch).grow(pitch*2))
	_work=DeviceWork.new()
	_work.shape=grid; _work.pitch=pitch; _work.maximum=count; _work.interaction=INTERACTIONS.new()
	_work.feedback=_accept_state.bind(_epoch)
	RenderingServer.call_on_render_thread(_work.prepare.bind(seed,_multimesh))
	RenderingServer.force_sync()
	if not _work.error.is_empty():
		last_error=_work.error
		shutdown()
		return false
	_texture.texture_rd_rid=_work.texture
	_material.set_shader_parameter("cells",_texture)
	_instance=RenderingServer.instance_create2(_multimesh,get_world_3d().scenario)
	RenderingServer.instance_set_transform(_instance,global_transform)
	RenderingServer.instance_geometry_set_cast_shadows_setting(_instance,RenderingServer.SHADOW_CASTING_SETTING_OFF)
	set_notify_transform(true)
	operational=true
	latest_state={"tick":0,"capacity":count}
	return true

func step(steps: int, commands: Dictionary, field: Vector3, pull: bool) -> void:
	if not operational or steps<=0: return
	tick+=steps
	RenderingServer.call_on_render_thread(_work.advance.bind(steps,commands.duplicate(true),field,pull))

func _accept_state(data: Dictionary,epoch: int) -> void:
	if not operational or epoch!=_epoch: return
	latest_state.merge(data,true)
	state_updated.emit(latest_state.duplicate())

func debug_snapshot(probes: PackedInt32Array=PackedInt32Array()) -> Dictionary:
	if not operational: return {"error":last_error}
	RenderingServer.call_on_render_thread(_work.inspect.bind(probes))
	RenderingServer.force_sync()
	var result := latest_state.duplicate()
	result.merge(_work.snapshot,true)
	return result

func export_state() -> Dictionary:
	if not operational: return {"error":last_error}
	RenderingServer.call_on_render_thread(_work.read_export)
	RenderingServer.force_sync()
	var result := _work.export_data
	_work.export_data = {}
	return result

func debug_particles(ids: PackedInt32Array) -> Array[Dictionary]:
	if not operational: return []
	RenderingServer.call_on_render_thread(_work.inspect_particles.bind(ids))
	RenderingServer.force_sync()
	return _work.particle_snapshot.duplicate(true)

func shutdown() -> void:
	_epoch+=1
	operational=false
	if _instance.is_valid():
		RenderingServer.free_rid(_instance)
		_instance=RID()
	if _texture:
		_material.set_shader_parameter("cells",null)
		_texture.texture_rd_rid=RID()
	if _multimesh.is_valid():
		RenderingServer.free_rid(_multimesh)
		_multimesh=RID()
	if _work:
		RenderingServer.force_sync()
		RenderingServer.call_on_render_thread(_work.release)
		RenderingServer.force_sync()
		_work=null
	_texture=null; _material=null; _mesh=null
	latest_state={}

func _notification(what: int) -> void:
	if what==NOTIFICATION_TRANSFORM_CHANGED and _instance.is_valid():
		RenderingServer.instance_set_transform(_instance,global_transform)
	if what==NOTIFICATION_VISIBILITY_CHANGED and _instance.is_valid():
		RenderingServer.instance_set_visible(_instance,is_visible_in_tree())

func _exit_tree() -> void:
	shutdown()

func make_cube_batch() -> ArrayMesh:
	var box := BoxMesh.new()
	box.size=Vector3.ONE
	var source := box.get_mesh_arrays()
	var base_vertices: PackedVector3Array=source[Mesh.ARRAY_VERTEX]
	var base_normals: PackedVector3Array=source[Mesh.ARRAY_NORMAL]
	var base_indices: PackedInt32Array=source[Mesh.ARRAY_INDEX]
	var vertices := PackedVector3Array()
	var normals := PackedVector3Array()
	var coordinates := PackedVector2Array()
	var indices := PackedInt32Array()
	for slot in BATCH:
		var first := vertices.size()
		vertices.append_array(base_vertices)
		normals.append_array(base_normals)
		for i in base_vertices.size(): coordinates.append(Vector2(slot,0))
		for i in base_indices: indices.append(first+i)
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX]=vertices; arrays[Mesh.ARRAY_NORMAL]=normals
	arrays[Mesh.ARRAY_TEX_UV2]=coordinates; arrays[Mesh.ARRAY_INDEX]=indices
	var result := ArrayMesh.new()
	result.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays)
	return result
