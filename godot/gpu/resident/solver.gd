extends "regions.gd"
## General material world. Isolated beds use the same restricted stepping
## path as the standalone Regions module, including when every bed sleeps.
const RegionBase = preload("regions.gd")
const SEED = preload("seed_layout.glsl")
const SeedLayout = preload("seed_layout.gd")
const FloorSurface = preload("floor_surface.gd")
const INTERACTIONS = preload("interactions.gd")
const MIXED = preload("mixed_grains.gd")
const ELEMENTS = preload("elements.gd")
const STONE_SUPPORT = preload("stone_support.gd")
const LinearImpact = preload("linear_impact.gd")

class WorldWork extends RegionBase.DeviceWork:
	var interaction := INTERACTIONS.new()
	var mixed := MIXED.new()
	var elements := ELEMENTS.new()
	var stone_support := STONE_SUPPORT.new()
	var impactor: LinearImpact

	func seed_boxes(seed:Dictionary,boxes:PackedInt32Array,shell:Vector3i,span:Vector2i,edit_floor:bool) -> void:
		# The initial support pass can detach authored stone before the
		# first applied load. Include those IDs even in a sand-free box seed.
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

	func prepare_materials(seed:Dictionary,boxes:PackedInt32Array,edit_floor:bool) -> void:
		if seed.has("region_ends"):
			super.prepare_materials(seed,boxes,edit_floor)
			return
		if not elements.prepare(rd,shared,shape,pitch,maximum,seed):
			error="GPU element setup failed. "+elements.error
			return
		if not interaction.prepare(rd,shared,shape,pitch,maximum,elements.motion_pages(),boxes):
			error="GPU material interaction setup failed. " + str(interaction.error)
			return
		if not mixed.prepare(rd,shared,interaction.feedback,shape,pitch,seed,elements.structural_history()):
			error="GPU mixed grain setup failed. "+mixed.error
			return
		if not stone_support.prepare(rd,shared,interaction.feedback,workspace,shape,edit_floor):
			error="GPU structural stone support setup failed."
			return
		if seed.has("linear_impactor"):
			impactor = LinearImpact.new()
			if not impactor.prepare(rd,shared,interaction.feedback,shape,pitch,DT,seed.linear_impactor):
				error="Invalid linear impactor or unavailable compute pipeline."
				return
		events=interaction.feedback
		motion_pages=elements.motion_pages()
		material_stats=elements.feedback_buffer()
		support_flags=stone_support.counters
		owners=interaction.scratch
		owner_lookup=interaction.owner_lookup()
		material_storage_bytes=elements.storage_bytes
		page_schedule=elements.use_schedule

	func advance(steps: int,cmd: Dictionary,field: Vector3,pull: bool) -> void:
		if closed: return
		if not region_ends.is_empty():
			super.advance(steps,cmd,field,pull)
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
		if coupling: coupling.begin_batch(cmd)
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

	func decode_materials(bytes:PackedByteArray) -> Dictionary:
		var data:=INTERACTIONS.decode(bytes)
		if impactor: impactor.decode(bytes,data)
		decode_body(bytes,data)
		data.merge(ELEMENTS.decode(bytes.slice(Readback.ELEMENTS_AT,Readback.DRAW_AT)),true)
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

	func coarse_members() -> Dictionary:
		return mixed.export_members()

	func release_materials() -> void:
		super.release_materials()
		mixed.release()
		stone_support.release()
		if impactor: impactor.release()
		interaction.release()
		elements.release()

func _make_work(seed:Dictionary) -> DeviceWork:
	var job:=WorldWork.new()
	if seed.get("editable_floor",false): job.floor_surface=FloorSurface.new()
	if not seed.has("region_ends") and seed.get("boxes",PackedInt32Array()).is_empty():
		if not MIXED.particle_spans(seed.get("positions",PackedInt32Array()),seed.get("kinds",PackedInt32Array()),job.mixed.authored):
			last_error="An authored grain needs a contiguous block of hidden donor IDs."
			return null
	return job
