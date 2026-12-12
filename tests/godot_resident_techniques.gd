extends "res://godot_resident_interactions.gd"

func particle_center(id: int) -> Vector3:
	var index := device.buffer_get_data(shared[0], id * 4, 4).decode_s32(0)
	var row := floori(index / float(shape.x))
	return (Vector3(index % shape.x, floori(row / float(shape.z)), row % shape.z) + Vector3.ONE * 0.5) * pitch

func verify_form(style: int, material: int) -> void:
	reset_fixture(Vector3i(80, 54, 54), 0.04)
	fill_box(Vector3i.ZERO, Vector3i(80, 2, 54), -3)
	fill_box(Vector3i(13, 2, 20), Vector3i(10, 5, 10), material)
	fill_box(Vector3i(43, 2, 10), Vector3i(2, 34, 34), 4)
	if not upload():
		return
	var center := Vector3(.72,.25,.99)
	var hand := Vector3(.55,.43,.98)
	var cmd := {"form_style":style,"form_kind":material,"form_point":center,"form_origin":hand,
			"form_direction":Vector3.RIGHT,"form_radius":.74,"form_strength":2.0}
	var state: Dictionary
	for i in 10:
		state = step(cmd)
	var member_count := int(state.form_count)
	expect(member_count > 16 and state.form_kind == material, "Did not recruit actual source particles")
	if member_count == 0:
		release_fixture()
		return
	var id := int(state.form_probe_ids[0])
	var start := particle_center(id)
	cmd.form_point = Vector3(1.18, .86, 1.00)
	for i in 72:
		state = step(cmd)
	var raised := particle_center(id)
	expect(raised.y > start.y + .24, "Held member did not leave the source pile")
	expect(state.form_center.distance_to(center) > .23, "Aggregate center did not move")
	# Check that aim can see through a real member towards the wood beyond.
	cmd.ray_origin = raised
	cmd.ray_direction = Vector3.RIGHT
	cmd.ray_length = 2.5
	cmd.ignore_formed = true
	state = step(cmd)
	expect(state.ray_kind == 4, "Form-ignoring aim did not acquire the far wall")
	var destination := Vector3(1.76, .87, 1.)
	cmd.action = "launch_form"
	cmd.action_id = 1
	cmd.direction = Vector3.RIGHT
	cmd.launch_target = destination
	cmd.charge = .7
	if style == 3:
		cmd.form_point = destination - Vector3(.15,0,0)
	state = step(cmd)
	cmd.erase("action")
	cmd.erase("action_id")
	if style == 3:
		expect(state.whip_strikes == 1 and state.form_count > 0, "Water whip failed to transmit its first stroke")
		var tip0: Vector3 = state.form_tip
		for i in 75:
			state = step(cmd)
		expect(state.form_tip.x > tip0.x + .20 and state.form_hits > 0, "Whip failed to physically strike timber")
	else:
		expect(state.form_launched > 16 and state.form_count == 0, "Shape release did not launch the held IDs")
		for i in 48:
			state = step({})
		expect(state.form_hits > 0 and state.fractured > 0, "Flying shape did not impact the target")
		if material == 2:
			var bits := device.buffer_get_data(rules.private_pages).decode_u32((id>>10)*8)
			expect((bits & (1<<26)) != 0, "Water impact recoil did not wake the motion page")
	var final_kinds := device.buffer_get_data(shared[6]).to_int32_array().slice(0, counts[0])
	expect(final_kinds.count(7) > 0 and final_kinds.count(7) == state.fractured, "No actual fractured wall IDs")
	check_inventory()
	print("GPU form ",style," kind ",material,": ",member_count," recruited, rise ",raised.y-start.y,"m, ",state.fractured," timber IDs fractured")
	release_fixture()

func verify_wave() -> void:
	reset_fixture(Vector3i(72, 32, 30), .04)
	fill_box(Vector3i.ZERO, Vector3i(72,2,30), -3)
	fill_box(Vector3i(12,2,5), Vector3i(34,1,17), 3)
	if not upload():
		return
	var cmd := {"action":"earth_wave","action_id":1,"point":Vector3(.52,.12,.56),
			"direction":Vector3(1.12,0,0),"radius":.23,"strength":1.4}
	var state := step(cmd)
	expect(state.earth_wave.active and state.earth_wave.serial == 1, "Grounded wave did not start")
	for i in 42:
		state = step({})
	var wave: Dictionary = state.earth_wave
	var materials := device.buffer_get_data(shared[6]).to_int32_array().slice(0,counts[0])
	expect(not wave.active and wave.trail.size() >= 4 and wave.travelled > 1.0, "Wave failed to travel across the actual ground")
	expect(wave.ejected > 0 and wave.ejected == materials.count(8) and materials.count(3)+materials.count(8) == counts[3], "Invalid earth-wave rock inventory")
	check_inventory()
	print("GPU earth wave: ",wave.travelled,"m, ",wave.ejected," ejected rock IDs, ",wave.trail.size()," trail marks")
	release_fixture()

func verify_loose_cast() -> void:
	reset_fixture(Vector3i(32,36,32),.04)
	fill_box(Vector3i(8,12,10),Vector3i(4,4,5),1)
	fill_box(Vector3i(12,9,7),Vector3i(1,9,12),4)
	if not upload(): return
	var p := Vector3(.40,.55,.49)
	# The previous CPU-side hit lies behind the caster. The event must use the
	# current GPU ray (from the opposite side of the wall) to find the actual target.
	var state := step({"action":"launch","action_id":1,"point":p,"direction":Vector3.LEFT,
			"radius":.48,"launch_target":Vector3(.02,.55,.49),"charge":.7,"launch_use_ray":true,
			"ray_origin":Vector3(.78,.55,.49),"ray_direction":Vector3.LEFT,"ray_length":.7})
	var mass := float(counts[1])*1600.*pow(pitch,3)
	expect(state.free_launched==counts[1] and is_equal_approx(state.free_mass,mass) and state.packed_mass==0,
			"Loose release changed the sand into a packed projectile or lost payload mass")
	expect(state.fractured>0 and device.buffer_get_data(shared[1],0,4).decode_float(0)>5.,
			"Loose particles had neither actual launch momentum nor kinetic fracture")
	expect(state.action_ray_id==1 and state.action_ray_kind==4 and absf(state.action_ray_position.x-.52)<.001,
			"The release used stale CPU input instead of current GPU occupancy")
	check_inventory()
	print("GPU loose release: ",state.free_launched," independent grains, ",state.free_mass," kg, ",state.fractured," wood IDs")
	release_fixture()

func verify_overhead(material: int, extent: int) -> Dictionary:
	reset_fixture(Vector3i(36,64,36),.045)
	fill_box(Vector3i.ZERO,Vector3i(36,2,36),-3)
	var roof := Vector3i(15,35,15)
	if extent == 1:
		fill_box(roof, Vector3i(4,1,4), material)
	else:
		# Coarse grains reserve all their cells under one stable root ID.
		positions.append(flat(roof))
		kinds.append(material)
		counts.resize(32)
		counts[0] = 1
		for z in extent:
			for y in extent:
				for x in extent: cells[flat(roof+Vector3i(x,y,z))] = 1
	if not upload():
		return {}
	var feet := Vector3(.82,.09,.82)
	var state := step({"body":feet})
	expect(state.body_accepted, "Original stance with overhead load was rejected")
	var before := device.buffer_get_data(shared[3])
	state = step({"body":feet+Vector3.UP*.025,"body_mass":70.0,"body_vertical_speed":4.0})
	var answer := {"speed":state.body_head_speed,"rise":state.body_position.y-feet.y}
	if material == 3:
		expect(not state.body_accepted and answer.rise < .0001 and before == device.buffer_get_data(shared[3]), "Fixed stone roof was altered")
	else:
		expect(state.body_accepted and answer.speed > 0.0 and answer.speed < 4.0 and answer.rise > .018,
				"Movable ceiling failed to share upward momentum")
		var from := device.buffer_get_data(shared[0],0,4).decode_s32(0)
		expect(from == flat(roof+Vector3i.UP), "Overhead particle did not rise one complete cell")
		var velocity := device.buffer_get_data(shared[1],4,4).decode_float(0)
		expect(is_equal_approx(velocity,answer.speed), "Head and lifted particle have different contact speeds")
		if extent > 1:
			var raw := device.buffer_get_data(shared[3]).to_int32_array()
			for z in extent:
				for y in extent:
					for x in extent:
						expect(raw[flat(roof+Vector3i(x,y+1,z))] == 1, "Coarse footprint lost a cell")
	release_fixture()
	return answer

func verify_packed_form() -> void:
	reset_fixture(Vector3i(32,42,32),.045)
	counts.resize(32)
	fill_box(Vector3i.ZERO,Vector3i(32,2,32),-3)
	var root_cell:=Vector3i(13,8,14)
	positions.append(flat(root_cell))
	kinds.append(22)
	counts[0]=1
	for z in 2:
		for y in 2:
			for x in 2: cells[flat(root_cell+Vector3i(x,y,z))]=1
	if not upload(): return
	var origin:=(Vector3(root_cell)+Vector3.ONE)*pitch
	var state:=step({"form_style":2,"form_kind":1,"form_point":origin+Vector3.UP*.18,"form_radius":.5})
	expect(state.form_count==1 and state.form_held_blocks==1 and state.form_center.distance_to(origin)<.001 and
			is_equal_approx(state.form_mass,10.*1600.*pow(pitch,3)), "Packed cube was treated as a single fine cell")
	expect(device.buffer_get_data(shared[1],4,4).decode_float(0)>0.5 and device.buffer_get_data(shared[3]).to_int32_array()==cells,
			"Form did not accelerate the intact pressure-formed root")
	release_fixture()

func execute() -> void:
	device = RenderingServer.create_local_rendering_device()
	if not device:
		push_error("A Vulkan RenderingDevice is required for the GPU technique regression")
		quit(1)
		return
	for material in [1, 2]:
		for style in [1, 2]:
			verify_form(style, material)
	verify_form(3, 2)
	verify_wave()
	verify_loose_cast()
	verify_packed_form()
	var fine := verify_overhead(1,1)
	var stone := verify_overhead(3,1)
	var coarse := verify_overhead(20,8)
	expect(fine.get("speed",0) > coarse.get("speed",4) and stone.get("speed",-1) == 0.0, "Ceiling load ordering is wrong")
	print("GPU upward ceiling: fine ",fine,", static ",stone,", 36cm grain ",coarse)
	device.free()
	quit(int(failed))
