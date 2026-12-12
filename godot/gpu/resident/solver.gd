extends Node3D

signal state_updated(data: Dictionary)

const CONTACT = preload("solver.glsl")
const SEED = preload("seed_layout.glsl")
const SeedLayout = preload("seed_layout.gd")
const PagedGrid = preload("resident_grid.gd")
const GridExchange = preload("grid_exchange.gd")
const Readback = preload("readback.gd")
const PACK = preload("pack.glsl")
const PARTICLES = preload("particles.gdshader")
const INTERACTIONS = preload("interactions.gd")
const MIXED = preload("mixed_grains.gd")
const ELEMENTS = preload("elements.gd")
const HYDRAULICS = preload("hydraulic_heads.gd")
const STONE_SUPPORT = preload("stone_support.gd")
const LinearImpact = preload("linear_impact.gd")
const FloorSurface = preload("floor_surface.gd")
const TEXTURE_SHIFT := 11
const WIDTH := 1<<TEXTURE_SHIFT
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
var _floor_texture: Texture2DRD
var _floor_material: ShaderMaterial
var _multimesh: RID
var _instance: RID
var _draw_camera: Camera3D
var _view_planes := PackedFloat32Array()
var _last_camera_transform: Transform3D
var _last_projection: Projection
var _last_world_transform: Transform3D
var _last_view_mode := 0.0

# All methods touching the main RenderingDevice execute on Godot's render thread.
class DeviceWork extends RefCounted:
	const CONTACT_WORKERS := 16384
	var rd: RenderingDevice
	var shape: Vector3i
	var pitch: float
	var maximum: int
	var groups: int
	var sand_prefix := 0
	var contact_groups: int
	var integration_workers: int
	var schedule_contacts := false
	var workspace := RID()
	var tick_id := 0
	var error := ""
	var shared: Array[RID] = []
	var shaders: Array[RID] = []
	var pipelines: Array[RID] = []
	var sets: Array[RID] = []
	var texture: RID
	var region_table: RID
	var region_ends:=PackedInt32Array()
	var region_kinds:=PackedInt32Array()
	var visible_count: RID
	var draw_command: RID
	var view_planes := PackedFloat32Array()
	var interaction
	var mixed := MIXED.new()
	var elements := ELEMENTS.new()
	var hydraulics := HYDRAULICS.new()
	var stone_support := STONE_SUPPORT.new()
	var coupling: GridExchange
	var impactor: LinearImpact
	var floor_surface: RefCounted
	var floor_layers := 0
	var feedback: Callable
	var readback := Readback.new()
	var pending_readbacks := 0
	var max_readbacks := 1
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

	static func box_core(d: Vector3i) -> int:
		return maxi(0,d.x-2)*maxi(0,d.y-2)*maxi(0,d.z-2)

	# Half-open group range, rounded outwards. Validated boxes account for
	# every ID, including the hidden donors of authored coarse grains.
	# Lava can quench to rock, mud can dry to sand. A water donor reused
	# after drying reappears as steam. New ice needs a fracture to join.
	static func granular_span(boxes: PackedInt32Array, capacity_groups: int) -> Vector2i:
		if boxes.is_empty(): return Vector2i(0,capacity_groups)
		var first := capacity_groups
		var end := 0
		for i in range(0,boxes.size(),8):
			if boxes[i+6] not in [1,14,16,18,19,20]: continue
			var volume := (boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])
			first = mini(first,boxes[i+7]>>7)
			end = (boxes[i+7]+volume+127)>>7
		return Vector2i(mini(first,end),end)

	# Only fine sand can occupy this prefix. Authored mud or coarse
	# grains could create new fine sand IDs elsewhere when they dry or
	# split, so a matching live count would no longer prove purity.
	static func fine_sand_prefix(boxes: PackedInt32Array) -> int:
		var end := 0
		for i in range(0,boxes.size(),8):
			var k := boxes[i+6]
			if k in [16,18,19,20]: return 0
			if k!=1: continue
			if boxes[i+7]!=end: return 0
			end+=(boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])
		return end

	# First stone ID, number of surface IDs, number of interior IDs.
	# Only replace a contiguous interval. Each box keeps its own boundary,
	# including faces touching other boxes or an editable floor.
	static func stone_shell(boxes: PackedInt32Array) -> Vector3i:
		var first := -1
		var end := -1
		var core := 0
		for i in range(0,boxes.size(),8):
			if boxes[i+6]!=3: continue
			if first<0: first=boxes[i+7]
			elif boxes[i+7]!=end: return Vector3i.ZERO
			var d := Vector3i(boxes[i+3]-boxes[i],boxes[i+4]-boxes[i+1],boxes[i+5]-boxes[i+2])
			end=boxes[i+7]+d.x*d.y*d.z
			core+=box_core(d)
		var surface := end-first-core
		if core==0 or core<=surface: return Vector3i.ZERO
		return Vector3i(first,surface,core)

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
		floor_layers=int(seed.get("floor_layers",0))
		var edit_floor:=bool(seed.get("editable_floor",false))
		shared.append(allocate(maximum*4,pos.to_byte_array()))
		shared.append(allocate(maximum*12,PackedByteArray(),true))
		# The empty travel buffer doubles as staging for interleaved seed velocities.
		shared.append(allocate(maximum*12,initial_velocity.to_byte_array(),true))
		if shape.x * shape.y * shape.z >= PagedGrid.PAGE_THRESHOLD:
			paged = PagedGrid.new()
			paged.configure(shape, seed)
			if paged.storage_bytes>0xffffffff:
				error="GPU occupancy storage exceeds the addressable buffer size."
				return
			shared.append(allocate(paged.storage_bytes, paged.directory_prefix.to_byte_array(), true))
			paged.directory_prefix = PackedInt32Array()
			if seed.has("floor_columns") and shared[3].is_valid():
				if not paged.upload_columns(rd,shared[3],seed.floor_columns):
					error="Could not upload the static column floor."
					return
		else:
			var words:=shape.x*shape.y*shape.z
			if edit_floor: words=PagedGrid.floor_storage_words(words,shape)
			shared.append(allocate(words*4, terrain.to_byte_array(), true))
			var floor_count := int(seed.get("floor_layers", 0)) * shape.x * shape.z
			if floor_count > 0 and shared[3].is_valid():
				var slab := PackedInt32Array()
				slab.resize(mini(262144, floor_count))
				slab.fill(-3)
				var bytes := slab.to_byte_array()
				for offset in range(0, floor_count, slab.size()):
					rd.buffer_update(shared[3], offset*4, mini(slab.size(), floor_count-offset)*4, bytes)
		if edit_floor and shared[3].is_valid():
			var storage_size:=int(paged.storage_bytes) if paged else PagedGrid.floor_storage_words(shape.x*shape.y*shape.z,shape)*4
			rd.buffer_update(shared[3],storage_size-4,4,PackedInt32Array([floor_layers]).to_byte_array())
			floor_surface=FloorSurface.new()
			if not floor_surface.prepare(rd,shared[3],Vector3i(shape.x,floor_layers,shape.z)):
				error="Could not prepare the editable stone floor."
				return
		var shell := stone_shell(boxes)
		sand_prefix = fine_sand_prefix(boxes)
		var span := granular_span(boxes,groups)
		# If the range expands on the device, the same workers stride over
		# additional groups. An initially empty interval must still dispatch.
		integration_workers = mini(groups,maxi(CONTACT_WORKERS,span.y-span.x))
		var inventory_words := PackedInt32Array()
		# The private tail holds motion stride, the group span, and the
		# authored and currently usable sand cutoffs for the draw pass.
		# Legacy interleaved buffers can also have a capacity at word 28.
		inventory_words.resize(Readback.INVENTORY_WORDS+5)
		inventory_words[0] = initialized
		inventory_words[28] = maximum
		inventory_words[29] = shell.z
		inventory_words[32] = maximum
		inventory_words[33] = span.x
		inventory_words[34] = span.y
		# A sorted sand/water/stone seed can derive material from the ID
		# until its live inventory changes or damage invalidates the shell.
		inventory_words[35] = sand_prefix
		var last_material := 1
		for i in range(6,boxes.size(),8):
			if boxes[i]<last_material or boxes[i]>3:
				inventory_words[35] = -1
				break
			last_material=boxes[i]
		shared.append(allocate(inventory_words.size()*4,inventory_words.to_byte_array()))
		shared.append(allocate(maximum*4))
		shared.append(allocate(maximum*4,kinds.to_byte_array()))
		var inputs: Array[RDUniform]=[]
		for i in shared.size():
			if not shared[i].is_valid():
				error="GPU material storage allocation failed at binding %d." % i
				return
			inputs.append(binding(i,shared[i]))
		if paged and not paged.prepare_recycling(rd,shared[3]):
			error="Could not prepare GPU occupancy page recycling."
			return
		# At the default lab size, skipping inactive 128-ID groups already
		# offsets the cost of building the worklist for the 24 face passes.
		schedule_contacts = groups >= 1024
		# Water connectivity, stone support and contacts run in order. Each
		# rebuilds its own data before reading it, so one word per ID suffices.
		# Export also needs word zero and up to two words of padding.
		workspace = allocate((maximum+3)*4)
		if not workspace.is_valid():
			error="Could not allocate the shared material workspace."
			return
		inputs.append(binding(7,workspace))
		var fmt := RDTextureFormat.new()
		fmt.format=RenderingDevice.DATA_FORMAT_R16G16B16A16_UINT
		fmt.width=WIDTH
		# Slot zero stores the batch boundary. Opposite ends of the texture
		# have independent partial batches of 32 cubes and 96 single faces.
		fmt.height=ceili((maximum+4*BATCH-1)/float(WIDTH))
		fmt.texture_type=RenderingDevice.TEXTURE_TYPE_2D
		fmt.usage_bits=RenderingDevice.TEXTURE_USAGE_STORAGE_BIT | RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT
		texture=rd.texture_create(fmt,RDTextureView.new())
		# The display packet still reads just word zero. For large pools
		# reserve up to 1 MiB for debris and the new walls of excavations.
		var reserve := mini(shell.z,clampi(shell.y>>2,4096,262144)) if schedule_contacts else 0
		var end := shell.x+shell.y+shell.z if reserve>0 else 0
		var header := PackedInt32Array([0,shell.x,shell.x+shell.y,end,0,0,0,0])
		visible_count=allocate((header.size()+shell.y+reserve)*4,header.to_byte_array())
		if not texture.is_valid() or not visible_count.is_valid() or not draw_command.is_valid():
			error="GPU draw setup failed (texture %s, count %s, indirect command %s)." % [texture.is_valid(),visible_count.is_valid(),draw_command.is_valid()]
			return
		if not elements.prepare(rd,shared,shape,pitch,maximum,seed):
			error="GPU element setup failed. "+elements.error
			return
		if not interaction.prepare(rd,shared,shape,pitch,maximum,elements.motion_pages(),boxes):
			error="GPU material interaction setup failed. " + str(interaction.error)
			return
		var regions:PackedVector3Array=seed.get("regions",PackedVector3Array())
		var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
		if regions.is_empty(): regions.append(origin)
		var offsets:=PackedVector4Array()
		var depth:=shape.z/regions.size()
		for i in regions.size():
			var shift:Vector3=(regions[i]-origin)/pitch-Vector3(0,0,i*depth)
			offsets.append(Vector4(shift.x,shift.y,shift.z,depth))
		region_table=allocate(offsets.size()*16,offsets.to_byte_array())
		region_ends=seed.get("region_ends",PackedInt32Array())
		for last_id in region_ends: region_kinds.append(kinds[last_id-1])
		if seed.has("structure"):
			coupling=GridExchange.new()
			if not coupling.prepare(rd,shape,pitch,maximum,shared,interaction,elements.motion_pages(),seed,region_table):
				error="GPU structure exchange setup failed. "+coupling.error
				return
		if not readback.prepare(rd,shape,shared,interaction.feedback,elements.feedback_buffer(),visible_count,coupling):
			error="GPU state transfer setup failed."
			return
		max_readbacks=rd.get_frame_delay()+1
		if not mixed.prepare(rd,shared,interaction.feedback,shape,pitch,seed,elements.structural_history()):
			error="GPU mixed grain setup failed. "+mixed.error
			return
		if not hydraulics.prepare(rd,shared,shape,maximum,elements.motion_pages(),workspace):
			error="GPU connected water pass setup failed."
			return
		if not stone_support.prepare(rd,shared,interaction.feedback,workspace,shape,edit_floor):
			error="GPU structural stone support setup failed."
			return
		if seed.has("linear_impactor"):
			impactor = LinearImpact.new()
			if not impactor.prepare(rd,shared,interaction.feedback,shape,pitch,DT,seed.linear_impactor):
				error="Invalid linear impactor or unavailable compute pipeline."
				return
		inputs.append(binding(8,interaction.feedback))
		inputs.append(binding(9,stone_support.counters))
		sets.append(rd.uniform_set_create(inputs,shaders[0],0))
		var draw_inputs: Array[RDUniform]=[]
		for rid: RID in [shared[0],shared[5],shared[6],shared[3],shared[4],visible_count,draw_command]:
			draw_inputs.append(binding(draw_inputs.size(),rid))
		draw_inputs.append(binding(7,texture,true))
		draw_inputs.append(binding(8,interaction.feedback))
		draw_inputs.append(binding(9,stone_support.counters))
		draw_inputs.append(binding(10,region_table))
		sets.append(rd.uniform_set_create(draw_inputs,shaders[1],0))
		if not sets[0].is_valid() or not sets[1].is_valid():
			error="Material compute bindings are incompatible with this renderer."
			return
		if not boxes.is_empty():
			# The initial support pass can detach authored stone before the
			# first player action. Include those IDs even in a sand-free box seed.
			contact_groups = span.y
			if edit_floor:
				for i in range(0, boxes.size(), 8):
					if boxes[i+6] != 3: continue
					var after := boxes[i+7]+(boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])
					contact_groups = maxi(contact_groups,(after+127)>>7)
			program(SEED)
			if not error.is_empty(): return
			var seed_bindings: Array[RDUniform] = [binding(0, shared[0]), binding(1, shared[6]), binding(2, visible_count)]
			sets.append(rd.uniform_set_create(seed_bindings, shaders[2], 0))
			if not sets[2].is_valid():
				error = "Could not bind the GPU box seed buffers."
				return
			var init := rd.compute_list_begin()
			bind_program(init, 2)
			var shell_offset := 0
			var sand_width := SeedLayout.TILE.x if seed.get("tiled_sand",false) else 0
			for i in range(0, boxes.size(), 8):
				var extent := Vector3i(boxes[i+3]-boxes[i], boxes[i+4]-boxes[i+1], boxes[i+5]-boxes[i+2])
				var volume := extent.x*extent.y*extent.z
				var base := shell_offset if shell.z>0 and boxes[i+6]==3 else -1
				if base>=0: shell_offset+=volume-box_core(extent)
				var tile_width := sand_width if boxes[i+6]==1 else 0
				var push := PackedInt32Array([boxes[i],boxes[i+1],boxes[i+2],boxes[i+6],extent.x,extent.y,extent.z,boxes[i+7],
					shape.x,shape.z,base,tile_width]).to_byte_array()
				dispatch(init, push, ceili(volume/128.0))
			rd.compute_list_end()
		var list := rd.compute_list_begin()
		bind_program(list,0)
		if not initial_velocity.is_empty():
			dispatch(list,contact_push(10,Vector3.ZERO,false),ceili(initialized/128.0))
			rd.compute_list_add_barrier(list)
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
		bytes.append_array(PackedFloat32Array([field.x,field.y,field.z,strength if pull else 0.0,pitch,DT,radius]).to_byte_array())
		bytes.append_array(PackedInt32Array([sand_prefix,groups,int(schedule_contacts),0,0,0,0,0,0]).to_byte_array())
		return bytes

	func pack(list: int) -> void:
		bind_program(list,1)
		var push := PackedInt32Array([shape.x,shape.y,shape.z,0]).to_byte_array()
		push.append_array(view_planes.to_byte_array())
		push.resize(128)
		for phase in 3:
			push.encode_s32(12,phase)
			# The final dispatch needs only the batch size, not the view.
			if phase==2: push.encode_float(16,BATCH)
			dispatch(list,push,groups if phase==1 else 1)
			if phase<2: rd.compute_list_add_barrier(list)

	func set_view(planes: PackedFloat32Array, repack: bool) -> void:
		view_planes=planes
		if repack and not closed:
			var list := rd.compute_list_begin()
			pack(list)
			rd.compute_list_end()

	# Each isolated deposit owns a contiguous ID range. Keep positions
	# resident while dormant. Only the draw pass needs distant regions.
	func advance_beds(steps:int,cmd:Dictionary,field:Vector3,pull:bool) -> void:
		var active:=int(cmd.get("active_regions",-1))
		var input:PackedByteArray=interaction.begin_batch(cmd,tick_id+1,DT)
		var constants:=contact_push(0,field,pull)
		for step_index in steps:
			tick_id+=1
			if tick_id%64==0: paged.recycle()
			var last:=step_index+1==steps
			var wet_tick:=false
			for i in region_ends.size():
				if (active&(1<<i))==0 or region_kinds[i]!=2: continue
				var first:=region_ends[i-1] if i>0 else 0
				wet_tick=true
				interaction.water_start=first
				interaction.water_end=region_ends[i]
				interaction.dispatch_tick(cmd,input,tick_id,DT)
				hydraulics.step(tick_id,first,region_ends[i])
				elements.move_water(first,region_ends[i],tick_id,DT)
			if not wet_tick:
				# The interaction header publishes the GPU clock even when
				# no water IDs are active. Otherwise async poses look stale.
				interaction.water_start=0
				interaction.water_end=0
				interaction.dispatch_tick(cmd,input,tick_id,DT)
			var list:=rd.compute_list_begin()
			for i in region_ends.size():
				if (active&(1<<i))==0 or region_kinds[i]!=1: continue
				var first:=region_ends[i-1] if i>0 else 0
				var jobs:=ceili((region_ends[i]-first+first%128)/128.)
				constants.encode_s32(64,first)
				constants.encode_s32(68,region_ends[i])
				bind_program(list,0)
				constants.encode_s32(12,9)
				dispatch(list,constants,1)
				rd.compute_list_add_barrier(list)
				constants.encode_s32(12,0)
				dispatch(list,constants,jobs)
				for pass_index in 4:
					constants.encode_s32(60,pass_index)
					for phase in range(1,7):
						constants.encode_s32(12,phase)
						rd.compute_list_add_barrier(list)
						dispatch(list,constants,mini(jobs,CONTACT_WORKERS >> pass_index))
				rd.compute_list_add_barrier(list)
			if coupling: coupling.exchange(list,last,region_ends,active)
			if last: pack(list)
			rd.compute_list_end()
			if coupling: coupling.advance(last,cmd)
		if pending_readbacks < max_readbacks and readback.request_state(_on_reply.bind(tick_id)) == OK:
			pending_readbacks+=1

	func advance(steps: int,cmd: Dictionary,field: Vector3,pull: bool) -> void:
		if closed: return
		if not region_ends.is_empty():
			advance_beds(steps,cmd,field,pull)
			return
		# Water freezing and melting in an ordinary reservoir retains its ID.
		# Authored ice/steam and atmospheric droplets can add different IDs.
		if elements.seeded_elements:
			interaction.water_start = 0
			interaction.water_end = maximum
		elif elements.extra_water or cmd.get("condense", false):
			interaction.water_end = maximum
		# The dense path has no GPU worklist reset. A held form can crack a
		# wall before launch, including a form made of water.
		if impactor or coupling or int(cmd.get("form_style",0)) != 0:
			contact_groups=groups
		if cmd.get("action", "") in ["impact", "launch", "launch_form", "earth_wave"]:
			contact_groups = groups
			if floor_surface: floor_surface.may_change=true
		var constants := contact_push(0,field,pull,cmd.get("field_radius",2.4),cmd.get("field_strength",1.0))
		var input: PackedByteArray = interaction.begin_batch(cmd,tick_id+1,DT)
		for step_index in steps:
			tick_id+=1
			if paged and tick_id%64==0: paged.recycle()
			mixed.clock=tick_id
			mixed.action(cmd,DT)
			interaction.dispatch_tick(cmd,input,tick_id,DT)
			hydraulics.step(tick_id,interaction.water_start,interaction.water_end)
			if impactor: impactor.advance(tick_id)
			stone_support.step(tick_id)
			elements.dispatch(cmd,tick_id,DT)
			mixed.automatic_pressure(tick_id,cmd,field,pull,DT)
			mixed.motion(cmd,field,pull,DT)
			# A falling authored or pressure-formed grain can detach stone,
			# wood or ice outside the seed sand range without a player action.
			if not mixed.authored.is_empty() or mixed.may_have_formed:
				contact_groups=groups
				if floor_surface: floor_surface.may_change=true
			var list := rd.compute_list_begin()
			if schedule_contacts or contact_groups > 0:
				bind_program(list,0)
				if schedule_contacts:
					constants.encode_s32(12,9)
					dispatch(list,constants,1)
					rd.compute_list_add_barrier(list)
				constants.encode_s32(12,0)
				dispatch(list,constants,integration_workers if schedule_contacts else contact_groups)
				for pass_index in 4:
					# Later rounds revisit only groups with unspent crossings.
					# Reduce idle workers while retaining the entire worklist.
					var solve_groups := mini(groups,CONTACT_WORKERS >> pass_index) if schedule_contacts else contact_groups
					constants.encode_s32(60,pass_index)
					for phase in range(1,7):
						constants.encode_s32(12,phase)
						rd.compute_list_add_barrier(list)
						dispatch(list,constants,solve_groups)
			var last:=step_index+1==steps
			if coupling:
				rd.compute_list_add_barrier(list)
				coupling.exchange(list,last)
			if last:
				rd.compute_list_add_barrier(list)
				pack(list)
			rd.compute_list_end()
			if coupling: coupling.advance(last,cmd)
		if floor_surface: floor_surface.update()
		# Limit outstanding callbacks to the frame ring. The next frame can
		# submit a newer pose without waiting for the previous one to arrive.
		if pending_readbacks < max_readbacks and readback.request_state(_on_reply.bind(tick_id)) == OK:
			pending_readbacks += 1

	func _on_reply(bytes: PackedByteArray, stamp: int) -> void:
		pending_readbacks -= 1
		if closed or bytes.size() < Readback.HEADER_BYTES: return
		var data:=decode_state(bytes,stamp)
		if coupling:
			data.structure=coupling.work.decode(bytes.slice(Readback.HEADER_BYTES),stamp*GridExchange.GRID_RATIO)
		feedback.call_deferred(data)

	func decode_state(bytes: PackedByteArray, stamp: int) -> Dictionary:
		var data := INTERACTIONS.decode(bytes)
		if impactor: impactor.decode(bytes,data)
		decode_body(bytes, data)
		data.merge(inventory(bytes.slice(Readback.INVENTORY_AT, Readback.ELEMENTS_AT)), true)
		data.merge(ELEMENTS.decode(bytes.slice(Readback.ELEMENTS_AT, Readback.DRAW_AT)), true)
		data["request_tick"] = stamp
		data["gpu_tick"] = data.tick
		data["inventory_tick"] = stamp
		data["draw_tick"] = stamp
		data["drawn"] = bytes.decode_u32(Readback.DRAW_AT)
		if paged: data["occupancy_exhausted"] = bytes.decode_u32(Readback.DRAW_AT+4) != 0
		return data

	func decode_body(bytes: PackedByteArray, data: Dictionary) -> void:
		if bytes.size()<169*4: return
		var id:=bytes.decode_s32(160*4)-1
		data["coarse_packed_id"]=id
		if bytes.size()>=174*4:
			data["coarse_hit_kind"]=bytes.decode_s32(169*4)
			data["coarse_hit_cell"]=bytes.decode_s32(170*4)
			data["coarse_launch_origin"]=INTERACTIONS.get_vector(bytes,171)
		if id>=0:
			data["packed_id"]=id
			data["packed_mass"]=bytes.decode_s32(161*4)
			data["flying"]=bytes.decode_s32(162*4)!=0
			data["packed_position"]=INTERACTIONS.get_vector(bytes,163)
			data["packed_velocity"]=INTERACTIONS.get_vector(bytes,166)

	func inventory(bytes: PackedByteArray) -> Dictionary:
		var a := bytes.to_int32_array()
		var data := {"allocated":a[0],"sand":a[1],"water":a[2],"stone":a[3],"wood":a[4],"ice":a[5],"packed_sand":a[6]}
		var names := ["grass","ash","steam","lava","vine","mud","char_cells"]
		for n in names.size(): data[names[n]]=a[11+n]
		data.blocks_9=a[18]+a[22]
		data.blocks_18=a[19]+a[23]
		data.blocks_36=a[20]+a[24]
		data.gravel=data.blocks_9+data.blocks_18+data.blocks_36
		data.sand_volume=a[1]+a[6]+a[16]+8*data.blocks_9+64*data.blocks_18+512*data.blocks_36
		data.sand_mass=data.sand_volume+a[21]
		data.water_volume=a[2]+a[5]+a[13]+a[16]
		data.sand_mass_units=data.sand_mass
		data.packed_sand_blocks=a[22]+a[23]+a[24]
		data.coarse_moved=a[25]
		data.coarse_split=a[26]
		data.coarse_launched=a[27]
		data.stone_interior_skipped=a[29]
		data.floor_detached=a[31]
		if floor_surface: data.stone_with_base=a[3]+shape.x*shape.z*(floor_layers-1)-a[31]
		return data

	func inspect(probes: PackedInt32Array) -> void:
		var bytes := readback.snapshot(probes)
		snapshot = decode_state(bytes, tick_id)
		if coupling:
			coupling.work.inspect(false)
			snapshot.structure=coupling.work.snapshot
		snapshot["capacity"]=maximum
		snapshot["occupancy_bytes"] = paged.storage_bytes if paged else (PagedGrid.floor_storage_words(shape.x*shape.y*shape.z,shape) if floor_surface else shape.x*shape.y*shape.z)*4
		if paged:
			snapshot["initial_pages"] = paged.initial_pages
			snapshot["reserve_pages"] = paged.reserve_pages
		var contents := PackedInt32Array()
		var materials := PackedInt32Array()
		contents.resize(probes.size())
		materials.resize(probes.size())
		for i in probes.size():
			contents[i] = bytes.decode_s32(Readback.HEADER_BYTES + 8*i)
			materials[i] = bytes.decode_s32(Readback.HEADER_BYTES + 8*i + 4)
		snapshot["probe_cells"] = contents
		snapshot["probe_kinds"] = materials
		snapshot["element_storage_bytes"] = elements.storage_bytes
		snapshot["element_page_schedule"] = elements.use_schedule
		snapshot["contact_groups_used"]=contact_groups
		if schedule_contacts:
			snapshot["contact_groups_used"]=rd.buffer_get_data(workspace,0,4).decode_u32(0) if tick_id else 0
		snapshot["contact_group_capacity"]=groups

	func read_export() -> void:
		var state := decode_state(readback.snapshot(), tick_id)
		var count := int(state.allocated)
		var velocity := export_motion(11, count)
		if state.get("flying",false):
			var root := int(state.get("packed_id",-1))
			if root>=0 and root<count:
				var speed: Vector3 = state.packed_velocity
				for axis in 3: velocity[root*3+axis] = speed[axis]
		export_data = state
		export_data["initialized"] = count
		export_data["coarse_members"] = mixed.export_members()
		export_data["positions"] = rd.buffer_get_data(shared[0],0,count*4).to_int32_array() if count else PackedInt32Array()
		export_data["kinds"] = rd.buffer_get_data(shared[6],0,count*4).to_int32_array() if count else PackedInt32Array()
		export_data["velocities"] = velocity
		export_data["travel"] = export_motion(12, count)

	func export_motion(phase: int, count: int) -> PackedFloat32Array:
		# Only explicit snapshots cross the device boundary. Leave the live
		# contact count in word zero and stage XYZ triples in at most 3 reads.
		var result := PackedFloat32Array()
		var batch := ceili(maximum/3.0)
		var constants := contact_push(phase,Vector3.ZERO,false)
		for start in range(0,count,batch):
			var size := mini(batch,count-start)
			constants.encode_s32(48,size)
			constants.encode_s32(60,start)
			var list := rd.compute_list_begin()
			bind_program(list,0)
			dispatch(list,constants,ceili(size/128.0))
			rd.compute_list_end()
			result.append_array(rd.buffer_get_data(workspace,4,size*12).to_float32_array())
		return result

	func inspect_particles(ids: PackedInt32Array) -> void:
		particle_snapshot.clear()
		var bytes := readback.particles(ids)
		for i in ids.size():
			var offset := i * Readback.PARTICLE_BYTES
			var e := bytes.decode_s32(offset)
			if e == 0: continue
			var p := bytes.decode_s32(offset+4)
			var k := bytes.decode_s32(offset+8)
			var v := Vector3(bytes.decode_float(offset+12), bytes.decode_float(offset+16), bytes.decode_float(offset+20))
			var center := (Vector3(p%shape.x,p/(shape.x*shape.z),p/shape.x%shape.z)+Vector3.ONE*.5*e)*pitch if p>=0 else Vector3.INF
			particle_snapshot.append({"id":ids[i],"cell":p,"kind":k,"extent":e,"position":center,"velocity":v})

	func stop_feedback() -> void:
		closed=true

	func release() -> void:
		closed=true
		if not rd: return
		# Check before freeing any of the pack set's other dependencies.
		# Godot 4.7.2 clears the indirect command handle during MultiMesh
		# destruction. A live dependent set proves this buffer survived.
		if draw_command.is_valid() and sets.size()>1 and rd.uniform_set_is_valid(sets[1]):
			rd.free_rid(draw_command)
		readback.release()
		if coupling: coupling.release()
		if paged: paged.release()
		if floor_surface: floor_surface.release()
		mixed.release()
		stone_support.release()
		if impactor: impactor.release()
		hydraulics.release()
		if interaction: interaction.release()
		elements.release()
		for rid: RID in sets:
			if rid.is_valid() and rd.uniform_set_is_valid(rid): rd.free_rid(rid)
		for group: Array in [pipelines,shaders,[texture,visible_count,workspace,region_table],shared]:
			for rid: RID in group:
				if rid.is_valid(): rd.free_rid(rid)

# Sleeping keeps the ID, occupancy, travel and velocity in place.
# Only sealed single-material slabs admit a fixed scheduling interval.
static func valid_beds(grid:Vector3i,count:int,pos:PackedInt32Array,kinds:PackedInt32Array,
		regions:int,ends:PackedInt32Array) -> bool:
	if regions<=0 or count<131072 or count!=pos.size() or ends.size()!=regions or ends[-1]!=count: return false
	var first:=0
	var plane:=grid.x*grid.z
	var slab:=plane/regions
	for i in regions:
		var end:=ends[i]
		if end<=first or end>count: return false
		var material:=kinds[first]
		if material!=1 and material!=2: return false
		for id in range(first,end):
			if kinds[id]!=material or (pos[id]%plane)/slab!=i: return false
		first=end
	return true

func initialize(grid: Vector3i, pitch: float, count: int, seed: Dictionary) -> bool:
	shutdown()
	last_error=""
	if seed.has("structure") and not GridExchange.valid(seed):
		last_error="Invalid resident structure, origin or coupling coefficients."
		return false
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
	var particle_spans: Array[Vector3i] = []
	var floor_layers := int(seed.get("floor_layers", 0))
	if seed.has("regions") and not seed.regions is PackedVector3Array:
		last_error="Expected a PackedVector3Array of region origins."
		return false
	var regions:PackedVector3Array=seed.get("regions",PackedVector3Array())
	if not regions.is_empty():
		if regions.size()>16 or grid.z%regions.size()!=0 or not seed.has("floor_columns"):
			last_error="Regions need equal depth slabs with solid floor columns."
			return false
		for offset in regions:
			if not offset.is_finite():
				last_error="Invalid region origin."
				return false
	if seed.has("floor_columns") and not PagedGrid.valid_columns(grid,seed):
		last_error = "Expected a paged world with one floor_columns height per XZ cell, exclusive of uniform or editable floors."
		return false
	if regions.size()>1:
		# The occupancy solver sees consecutive slabs. A solid boundary
		# prevents ordinary flow between nonadjacent physical regions.
		var columns:PackedInt32Array=seed.floor_columns
		for i in range(1,regions.size()):
			var first:=i*grid.x*(grid.z/regions.size())
			for x in grid.x:
				if columns[first+x]<grid.y and columns[first+x-grid.x]<grid.y:
					last_error="Region slabs must be separated by a full-height wall."
					return false
	if seed.has("region_ends"):
		if not seed.region_ends is PackedInt32Array or not valid_beds(grid,count,pos,kinds,regions.size(),seed.region_ends):
			last_error="Expected one ordered, nonempty ID interval of sand or water per isolated slab."
			return false
	var water_loops: Array[PackedByteArray] = []
	if seed.has("water_loops") and not ELEMENTS.pack_water_loops(seed,grid,pitch,DT,water_loops):
		last_error="Expected disjoint water ID ranges and an in-region outlet above each drain."
		return false
	if initialized > count or floor_layers < 0 or floor_layers > grid.y or boxes.size() % 8 != 0 or (volume >= PagedGrid.PAGE_THRESHOLD and not terrain.is_empty()) or (seed.get("editable_floor",false) and (floor_layers<1 or floor_layers>32)):
		last_error = "Invalid GPU occupancy seed."
		return false
	if not boxes.is_empty():
		var next := 0
		for i in range(0, boxes.size(), 8):
			var lo := Vector3i(boxes[i],boxes[i+1],boxes[i+2])
			var hi := Vector3i(boxes[i+3],boxes[i+4],boxes[i+5])
			var d := hi-lo
			var material := boxes[i+6]
			var e := 2<<(material-18) if material in [18,19,20] else 1
			if lo.x<0 or lo.y<floor_layers or lo.z<0 or hi.x>grid.x or hi.y>grid.y or hi.z>grid.z or d.x<=0 or d.y<=0 or d.z<=0 or (material not in [1,2,3,4,5,11,12,13,14,15,16,17,18,19,20]) or ((lo.x|lo.y|lo.z|hi.x|hi.y|hi.z)&(e-1))!=0 or boxes[i+7]!=next:
				last_error = "Invalid material rectangle or stable ID range."
				return false
			next += d.x*d.y*d.z
		if next != initialized or not pos.is_empty():
			last_error = "The resident box seed must account for every initialized particle."
			return false
	elif initialized != pos.size():
		last_error = "The resident particle seed does not match its ID count."
		return false
	elif not MIXED.particle_spans(pos,kinds,particle_spans):
		last_error = "An authored grain needs a contiguous block of hidden donor IDs."
		return false
	if not RenderingServer.get_rendering_device():
		last_error="This demo needs a Vulkan, D3D12 or Metal RenderingDevice."
		return false
	grid_size=grid; cell_size=pitch; capacity=count; tick=0
	_texture=Texture2DRD.new()
	_material=ShaderMaterial.new()
	_material.shader=PARTICLES
	_material.set_shader_parameter("interpolation",1.0)
	_material.set_shader_parameter("grid_size",grid)
	_material.set_shader_parameter("cell_size",pitch)
	_material.set_shader_parameter("texture_shift",TEXTURE_SHIFT)
	_material.set_shader_parameter("batch_size",BATCH)
	_mesh=make_cube_batch(_material)
	_mesh.surface_set_material(0,_material)
	_multimesh=RenderingServer.multimesh_create()
	var batches := ceili(count/float(BATCH))+1
	RenderingServer.multimesh_allocate_data(_multimesh,batches,RenderingServer.MULTIMESH_TRANSFORM_3D,false,false,true)
	RenderingServer.multimesh_set_mesh(_multimesh,_mesh.get_rid())
	var transforms := PackedFloat32Array()
	transforms.resize(batches*12)
	for i in range(0,transforms.size(),12):
		transforms[i]=1; transforms[i+5]=1; transforms[i+10]=1
	RenderingServer.multimesh_set_buffer(_multimesh,transforms)
	var bounds:=AABB(Vector3.ZERO,Vector3(grid)*pitch)
	if not regions.is_empty():
		var origin:Vector3=seed.get("grid_origin",Vector3.ZERO)
		var depth:=grid.z/regions.size()
		var offsets:=PackedVector3Array()
		offsets.resize(16)
		bounds=AABB(regions[0]-origin,Vector3.ZERO)
		for i in regions.size():
			offsets[i]=(regions[i]-origin)/pitch-Vector3(0,0,i*depth)
			bounds=bounds.merge(AABB(regions[i]-origin,Vector3(grid.x,grid.y,depth)*pitch))
		_material.set_shader_parameter("region_shift",offsets)
		_material.set_shader_parameter("region_depth",depth)
	RenderingServer.multimesh_set_custom_aabb(_multimesh,bounds.grow(pitch*2))
	_work=DeviceWork.new()
	_work.elements.water_loops=water_loops
	_work.mixed.authored=particle_spans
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
	if _work.floor_surface:
		_floor_texture=Texture2DRD.new()
		_floor_texture.texture_rd_rid=_work.floor_surface.texture
		_floor_material=ShaderMaterial.new()
		_floor_material.shader=FloorSurface.MATERIAL
		# Two sets of 12 triangles. The GPU collapses the unused set in
		# every view, including shadow passes, before fragment shading.
		var solid:=ShaderMaterial.new()
		solid.shader=FloorSurface.SOLID
		_floor_material.next_pass=solid
		for surface: ShaderMaterial in [_floor_material,solid]:
			surface.set_shader_parameter("cuts",_floor_texture)
			surface.set_shader_parameter("dimensions",Vector3i(grid.x,floor_layers,grid.z))
			surface.set_shader_parameter("pitch",pitch)
	_instance=RenderingServer.instance_create2(_multimesh,get_world_3d().scenario)
	RenderingServer.instance_set_transform(_instance,global_transform)
	RenderingServer.instance_geometry_set_cast_shadows_setting(_instance,RenderingServer.SHADOW_CASTING_SETTING_OFF)
	set_notify_transform(true)
	operational=true
	latest_state={"tick":0,"capacity":count}
	return true

func step(steps: int, commands: Dictionary, field: Vector3, pull: bool) -> void:
	if not operational or steps<=0: return
	if is_instance_valid(_draw_camera) or not _view_planes.is_empty(): _sync_camera(false)
	tick+=steps
	RenderingServer.call_on_render_thread(_work.advance.bind(steps,commands.duplicate(true),field,pull))

func floor_material() -> ShaderMaterial:
	return _floor_material

## Blend the most recent step for slow-motion playback. Collision positions
## and feedback still refer to the end of the step.
func set_step_fraction(fraction: float) -> void:
	if operational:
		_material.set_shader_parameter("interpolation",clampf(fraction,0.,1.))

func set_fine_surface(enabled:bool) -> void:
	if operational: _material.set_shader_parameter("fine_surface",enabled)

func set_water_tint(side:Color,top:Color) -> void:
	if not operational: return
	_material.set_shader_parameter("water_side",Vector3(side.r,side.g,side.b))
	_material.set_shader_parameter("water_top",Vector3(top.r,top.g,top.b))

## Use for small scenes with no camera culling, so the light can see all
## exposed faces. A positive course height enables a running bond pattern.
func set_masonry(color: Color, course_height: float, cast_shadows := true) -> void:
	if not operational: return
	_material.set_shader_parameter("stone_tint",Vector3(color.r,color.g,color.b))
	_material.set_shader_parameter("course_height",maxf(0.,course_height))
	RenderingServer.instance_geometry_set_cast_shadows_setting(_instance,
		RenderingServer.SHADOW_CASTING_SETTING_ON if cast_shadows else RenderingServer.SHADOW_CASTING_SETTING_OFF)

# Explicit opt-in for games presenting a world through one active viewport.
# Without a current camera all exposed grains remain available to every view.
func set_draw_camera(camera: Camera3D) -> void:
	_draw_camera=camera
	if not RenderingServer.frame_pre_draw.is_connected(_sync_camera):
		RenderingServer.frame_pre_draw.connect(_sync_camera)

func _sync_camera(repack := true) -> void:
	if not operational: return
	# A step packs its own draw list. A paused world or a camera that moved
	# after the step needs a new draw list without advancing the simulation.
	var planes := PackedFloat32Array()
	if is_instance_valid(_draw_camera) and _draw_camera.is_inside_tree() and _draw_camera.is_current():
		var pose := _draw_camera.get_camera_transform()
		var projection := _draw_camera.get_camera_projection()
		var orthographic := _draw_camera.projection == Camera3D.PROJECTION_ORTHOGONAL
		# Overlapping opaque neighbours cover faces only at the current
		# positions. Interpolation still uses the entire swept frustum.
		var mode := 2.0 if orthographic else 1.0
		if _material.get_shader_parameter("interpolation") != 1.0: mode = -1.0
		# A static view can outlive many physics ticks and draw callbacks.
		# Projection includes the viewport aspect, clipping and lens offsets.
		var world := global_transform
		if not _view_planes.is_empty() and pose == _last_camera_transform and projection == _last_projection \
				and world == _last_world_transform and mode == _last_view_mode:
			return
		_last_camera_transform = pose
		_last_projection = projection
		_last_world_transform = world
		_last_view_mode = mode
		var local := world.affine_inverse()
		pose = local * pose
		var eye := pose.basis.z if orthographic else pose.origin/cell_size
		planes.append_array(PackedFloat32Array([eye.x,eye.y,eye.z,mode]))
		for plane: Plane in _draw_camera.get_frustum():
			var p := local * plane
			planes.append(p.normal.x)
			planes.append(p.normal.y)
			planes.append(p.normal.z)
			planes.append(p.d/cell_size)
	if planes == _view_planes: return
	_view_planes=planes
	RenderingServer.call_on_render_thread(_work.set_view.bind(planes,repack))

func _accept_state(data: Dictionary,epoch: int) -> void:
	if not operational or epoch!=_epoch: return
	if data.gpu_tick <= latest_state.get("gpu_tick", -1): return
	latest_state.merge(data,true)
	state_updated.emit(latest_state.duplicate())

func debug_snapshot(probes: PackedInt32Array=PackedInt32Array()) -> Dictionary:
	if not operational: return {"error":last_error}
	RenderingServer.call_on_render_thread(_work.inspect.bind(probes))
	RenderingServer.force_sync()
	var result := latest_state.duplicate()
	result.merge(_work.snapshot,true)
	return result

## Full joint, chip and plasticity state. Ordinary frames carry both
## domains together through state_updated and require no extra readback.
func debug_structure(full:=true) -> Dictionary:
	if not operational or not _work.coupling: return {}
	var solids:=_work.coupling.work
	RenderingServer.call_on_render_thread(solids.inspect.bind(full))
	RenderingServer.force_sync()
	return solids.snapshot

## Set only the carrier's COM and orientation, at rest. The result
## supersedes pending packets up through the returned structure tick.
func place_compound(center_world:Vector3,q:Quaternion) -> Dictionary:
	if not operational or not _work.coupling: return {}
	return _work.coupling.work.place(center_world,q)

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
	if RenderingServer.frame_pre_draw.is_connected(_sync_camera):
		RenderingServer.frame_pre_draw.disconnect(_sync_camera)
	_draw_camera=null
	_view_planes=PackedFloat32Array()
	_epoch+=1
	operational=false
	if _work:
		RenderingServer.call_on_render_thread(_work.stop_feedback)
		RenderingServer.force_sync()
		if _work.pending_readbacks>0 and _work.rd:
			# A submission fence alone does not deliver callbacks held in RD's
			# frame ring. Retire those frames while their GDScript target and
			# source buffers still exist, before either RS or ObjectDB shuts down.
			for frame in _work.rd.get_frame_delay()+2:
				RenderingServer.force_draw(false)
				RenderingServer.force_sync()
				if _work.pending_readbacks==0: break
	if _instance.is_valid():
		RenderingServer.free_rid(_instance)
		_instance=RID()
	if _texture:
		_material.set_shader_parameter("cells",null)
		_texture.texture_rd_rid=RID()
	if _floor_texture:
		_floor_material.next_pass=null
		_floor_material.set_shader_parameter("cuts",null)
		_floor_texture.texture_rd_rid=RID()
		_floor_texture=null
		_floor_material=null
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

func make_cube_batch(surface: ShaderMaterial = null) -> ArrayMesh:
	# Each quad can either belong to one of 32 cubes or draw an independent
	# surface particle. Preserve BoxMesh's exact winding and diagonal on all
	# three axes so switching between these paths changes no triangle.
	var box := BoxMesh.new()
	box.size=Vector3.ONE
	var source := box.get_mesh_arrays()
	var base_vertices: PackedVector3Array=source[Mesh.ARRAY_VERTEX]
	var base_normals: PackedVector3Array=source[Mesh.ARRAY_NORMAL]
	var base_indices: PackedInt32Array=source[Mesh.ARRAY_INDEX]
	var positive := [[],[],[]]
	for i in base_indices:
		if base_normals[i].dot(Vector3.ONE)>0.0:
			positive[base_normals[i].max_axis_index()].append(i)
	var corners := PackedVector3Array()
	var codes := PackedInt32Array([0,0,0,0])
	for side in 3:
		var face: Array = positive[side]
		# Two shared diagonal endpoints and one unique corner per triangle.
		var a := 0
		var b := 3
		while face.count(face[a])>1: a+=1
		while face.count(face[b])>1: b+=1
		var order := [face[(a+2)%3],face[a],face[(a+1)%3],face[b]]
		for j in 4:
			var p := base_vertices[order[j]]
			corners.append(p)
			var xyz := int(p.x>0.0) | (int(p.y>0.0)<<1) | (int(p.z>0.0)<<2)
			codes[j] |= xyz<<(side*3)
	var vertices := PackedVector3Array()
	var indices := PackedInt32Array()
	for slot in BATCH:
		var first := vertices.size()
		vertices.append_array(corners)
		for side in 3:
			for i in [0,1,2,0,2,3]: indices.append(first+4*side+i)
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX]=vertices
	arrays[Mesh.ARRAY_INDEX]=indices
	# The shader decodes four consecutive vertices per face. Only their
	# corner signs for independent quads need to be shared with it.
	if surface:
		surface.set_shader_parameter("corner_codes",Vector4i(codes[0],codes[1],codes[2],codes[3]))
	var result := ArrayMesh.new()
	result.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays)
	return result
