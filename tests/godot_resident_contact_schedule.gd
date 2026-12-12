extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SHAPE := Vector3i(36, 28, 36)
const PITCH := 0.04
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func fixture(last: int) -> Array:
	var sim := Solver.new()
	root.add_child(sim)
	var pos := PackedInt32Array()
	var kinds := PackedInt32Array()
	var speed := PackedFloat32Array()
	pos.resize(last)
	pos.fill(-1)
	kinds.resize(last)
	speed.resize(last * 3)
	# The upper particle traverses five empty cells and hits its resting
	# neighbour on round four. Only the negative face is scheduled.
	var left := 8 + SHAPE.x * (9 + SHAPE.z * 12)
	pos[0] = left
	pos[last-1] = left + 6
	kinds[0] = 1
	kinds[last-1] = 1
	speed[(last-1)*3] = -31.2
	var seed := {"positions": pos, "kinds": kinds, "velocities": speed, "floor_layers": 1, "counts": {1: 2}}
	if not sim.initialize(SHAPE, PITCH, last+1, seed):
		check(false, sim.last_error)
		sim.queue_free()
		return []
	sim.step(1, {}, Vector3.ZERO, false)
	var pair := sim.debug_particles(PackedInt32Array([0, last-1]))
	var hit := sim.debug_snapshot(PackedInt32Array([left, left+1, left+6]))
	check(hit.probe_cells == PackedInt32Array([1,last,0]) and hit.sand == 2,
		"The negative crossing lost, duplicated or swapped a grain")
	check(hit.contact_groups_used == 1, "A resting group should receive a collision without being scheduled")
	check(pair.size() == 2 and is_equal_approx(pair[0].velocity.x, -15.6)
		and is_equal_approx(pair[1].velocity.x, -15.6), "The fourth-round collision lost momentum")
	var result := []
	for grain in pair:
		result.append([grain.cell, grain.velocity])

	# Exercise a previously unused ID in the very last partial group.
	var focus := (Vector3(28,12,28) + Vector3.ONE * 0.5) * PITCH
	var cmd := {"pull_mask":Solver.ELEMENTS.Pull.WATER, "field_active": true, "condense": true, "field_point": focus,
		"field_radius": 0.12, "field_strength": 0.1}
	sim.step(11, cmd, focus, false)
	var wet := sim.debug_snapshot()
	check(wet.allocated == last+1 and wet.water == 1 and wet.sand == 2,
		"Condensation must consume the one remaining ID")
	sim.step(1, {"field_active": true, "field_point": focus,
		"field_radius": 0.4, "heat_delta": -220.0}, focus, false)
	var probe := PackedInt32Array([last])
	var ice := sim.debug_particles(probe)
	check(ice.size() == 1 and ice[0].kind == 5, "The final ID must change from water to ice")
	if not ice.is_empty():
		var impact := {"action": "impact", "action_id": 17, "point": ice[0].position,
			"direction": Vector3.RIGHT, "strength": 2.0, "radius": 0.06}
		sim.step(3, impact, ice[0].position, false)
		var shard := sim.debug_particles(probe)
		check(shard.size() == 1 and shard[0].kind == 9 and shard[0].cell != ice[0].cell,
			"Newly fractured ice must move in the same batch")
		if not shard.is_empty():
			result.append([ice[0].cell, shard[0].cell, shard[0].velocity])
	sim.shutdown()
	sim.queue_free()
	return result

func check_unsupported_stone() -> void:
	# The box seed has no sand prefix. The first support pass must still
	# enroll a detached stone in dense contacts without a fracture command.
	var sim := Solver.new()
	root.add_child(sim)
	var seed := {"boxes": PackedInt32Array([
		6, 2, 6, 7, 3, 7, 3, 0,
		24, 15, 24, 25, 16, 25, 3, 1]),
		"id_count": 2, "counts": {3: 2}, "floor_layers": 2, "editable_floor": true}
	if not sim.initialize(SHAPE, PITCH, 32, seed):
		check(false, sim.last_error)
		sim.queue_free()
		return
	var supported := 6 + SHAPE.x * (6 + SHAPE.z * 2)
	var suspended := 24 + SHAPE.x * (24 + SHAPE.z * 15)
	var ids := PackedInt32Array([0, 1])
	sim.step(1, {}, Vector3.ZERO, false)
	var first := sim.debug_particles(ids)
	check(first.size() == 2 and first[0].kind == 3 and first[1].kind == 8,
		"Initial support check must detach only the floating stone")
	sim.step(11, {}, Vector3.ZERO, false)
	var after := sim.debug_particles(ids)
	check(after.size() == 2 and after[0].cell == supported and after[1].kind == 8
		and after[1].cell >= 0 and after[1].cell <= suspended - SHAPE.x * SHAPE.z and after[1].velocity.y < 0.0,
		"The detached stone did not fall in the sand-free dense world")
	if after.size() == 2 and after[1].cell >= 0:
		var state := sim.debug_snapshot(PackedInt32Array([supported, suspended, after[1].cell]))
		check(state.probe_cells == PackedInt32Array([1, 0, 2]) and state.stone == 2 and state.sand == 0,
			"Falling stone lost its stable ID, duplicated occupancy or changed inventory")
	sim.shutdown()
	sim.queue_free()

func traffic_seed() -> Dictionary:
	var pos := PackedInt32Array()
	var kinds := PackedInt32Array()
	var speed := PackedFloat32Array()
	var rng := RandomNumberGenerator.new()
	rng.seed = 0x52494e47
	# A stationary 8x16 sheet and a second group approaching its two faces
	# in a checkerboard pattern. Each incident grain must cross five cells.
	for group in 2:
		for i in 128:
			var sign_x := 1 if (i+i/16)%2 == 0 else -1
			var x := 18 - group * sign_x * 6
			pos.append(x + SHAPE.x * (9 + i%16 + SHAPE.z * (8 + i/16)))
			speed.append_array(PackedFloat32Array([group*sign_x*31.2, 0, 0]))
	# Adjacent IDs are scattered across four active workgroups. Include
	# simultaneous multi-axis crossings and a partial final group.
	for i in 499:
		var j := (i*73)%512
		pos.append(10 + j%16 + SHAPE.x * (9 + j/16%8 + SHAPE.z * (18 + j/128)))
		for axis in 3:
			speed.append(rng.randf_range(-32.0, 32.0))
	# Unobstructed diagonals exercise all six signs with nonzero residuals.
	pos.append(4 + SHAPE.x * (3 + SHAPE.z * 12))
	pos.append(31 + SHAPE.x * (31 + SHAPE.z * 9))
	speed.append_array(PackedFloat32Array([29,20,15, -29,-20,-15]))
	# A head-on row spans the last workgroup boundary, away from the sheet.
	for x in [12,23]:
		for z in 16:
			pos.append(x + SHAPE.x * (9 + z + SHAPE.z * 4))
			speed.append_array(PackedFloat32Array([31.2 if x == 12 else -31.2, 0, 0]))
	kinds.resize(pos.size())
	kinds.fill(1)
	return {"positions": pos, "kinds": kinds, "velocities": speed, "floor_layers": 1, "counts": {1:pos.size()}}

func compare_traffic() -> void:
	var seed := traffic_seed()
	var count := int(seed.positions.size())
	var dense := Solver.new()
	var scheduled := Solver.new()
	root.add_child(dense)
	root.add_child(scheduled)
	# Only the allocation limit differs. Matching stable IDs make every
	# entry of the handoff buffers directly comparable, even after a swap.
	if not dense.initialize(SHAPE, PITCH, count, seed) or not scheduled.initialize(SHAPE, PITCH, 4096*128+1, seed):
		check(false, dense.last_error + scheduled.last_error)
	else:
		var previous: PackedInt32Array = seed.positions
		for tick in range(1, 13):
			dense.step(1, {}, Vector3.ZERO, false)
			scheduled.step(1, {}, Vector3.ZERO, false)
			var a := dense.export_state()
			var b := scheduled.export_state()
			var label := "Traffic tick %d" % tick
			check(a.initialized == count and b.initialized == count and a.sand_mass == count and b.sand_mass == count,
				label + " changed the active ID count or mass")
			check(a.kinds == seed.kinds and b.kinds == seed.kinds, label + " changed a particle material")
			if failed: break
			var probes: PackedInt32Array = a.positions.duplicate()
			probes.append_array(previous)
			var tokens := {}
			for id in count:
				if a.positions[id] != b.positions[id]:
					check(false, "%s ID %d cell %d vs %d" % [label, id, a.positions[id], b.positions[id]])
					break
				tokens[a.positions[id]] = id+1
			if failed: break
			var expected := PackedInt32Array()
			for p in probes:
				expected.append(tokens.get(p, 0))
			check(tokens.size() == count and dense.debug_snapshot(probes).probe_cells == expected
				and scheduled.debug_snapshot(probes).probe_cells == expected, label + " duplicated or lost occupancy")
			for i in count*3:
				# Travel is measured in metres, including near zero after a contact.
				if is_equal_approx(a.velocities[i], b.velocities[i]) and absf(a.travel[i]-b.travel[i]) <= 0.000001:
					continue
				check(false, "%s ID %d axis %d velocity %.8f vs %.8f travel %.8f vs %.8f" %
					[label, i/3, i%3, a.velocities[i], b.velocities[i], a.travel[i], b.travel[i]])
				break
			if tick == 1:
				var diagonal := 6 + SHAPE.x * (3 + SHAPE.z * 4)
				check(a.positions[count-34] == previous[count-34]+diagonal
					and a.positions[count-33] == previous[count-33]-diagonal, "An axis lost a multi-cell crossing")
				check(is_equal_approx(a.velocities[0], 15.6) and is_equal_approx(a.velocities[3], -15.6),
					"The idle sheet missed an incoming grain")
				check(a.positions[count-32] == previous[count-32]+5 and a.positions[count-16] == previous[count-16]-5
					and is_zero_approx(a.velocities[(count-32)*3]) and is_zero_approx(a.velocities[(count-16)*3]),
					"The approaching rows did not meet and exchange momentum")
			previous = a.positions
			if failed: break
	dense.shutdown()
	scheduled.shutdown()
	dense.queue_free()
	scheduled.queue_free()

func check_motion_handoff() -> void:
	# Cross both export batch boundaries, including a short final batch.
	# Use different signs and magnitudes so no two components can alias.
	for capacity in [1, 2, 389]:
		var size: int = capacity if capacity < 3 else capacity - 2
		var pos := PackedInt32Array()
		var kinds := PackedInt32Array()
		var speeds := PackedFloat32Array()
		var zero := PackedFloat32Array()
		zero.resize(size*3)
		for id in size:
			pos.append(SHAPE.x * SHAPE.z * 8 + id)
			kinds.append(1)
			speeds.append_array(PackedFloat32Array([id+0.25, -id-0.5, id+0.75]))
		var sim := Solver.new()
		root.add_child(sim)
		if sim.initialize(SHAPE, PITCH, capacity, {"positions":pos, "kinds":kinds, "velocities":speeds}):
			var state := sim.export_state()
			check(state.velocities == speeds and state.travel == zero,
				"Motion upload/export reordered XYZ or leaked staging data at capacity %d" % capacity)
			var last := size-1
			var particles := sim.debug_particles(PackedInt32Array([last]))
			check(particles.size() == 1 and particles[0].velocity == Vector3(last+0.25,-last-0.5,last+0.75),
				"Particle probe and export disagree at capacity %d" % capacity)
		else:
			check(false, sim.last_error)
		sim.shutdown()
		sim.queue_free()

func check_slopes(capacity: int) -> void:
	# Exercise every combination of open sides on a supported sand grain.
	# Block some paths at head height, others only at the lower neighbour.
	var plane := SHAPE.x * SHAPE.z
	var side := PackedInt32Array([1,SHAPE.x,-1,-SHAPE.x])
	var dirs := [Vector3.RIGHT,Vector3.BACK,Vector3.LEFT,Vector3.FORWARD]
	var cells := PackedInt32Array()
	cells.resize(plane*SHAPE.y)
	var positions := PackedInt32Array()
	var kinds := PackedInt32Array()
	var speeds := PackedFloat32Array()
	var expected := PackedVector3Array()
	for mask in 16:
		var p := 3+6*(mask%4)+SHAPE.x*(3+6*(mask/4))+2*plane
		positions.append(p)
		kinds.append(1)
		speeds.append_array(PackedFloat32Array([0.0,-0.12 if mask==0 else 0.0,0.0]))
		cells[p-plane]=-3
		for i in 4:
			if (mask & (1<<i))==0:
				cells[p+side[i]-(plane if i%2==0 else 0)]=-3
		# Independent scalar reference for the original four-way tie break.
		var key := ((p^(p>>16))*0x7feb352d)&0xffffffff
		key = ((key^(key>>15))*0x846ca68b)&0xffffffff
		var start := (key^(key>>16))&3
		var velocity := Vector3.ZERO
		for turn in 4:
			var axis := (start+turn)%4
			if (mask & (1<<axis))!=0:
				velocity=dirs[axis]*(1.55*13.0/120.0)
				break
		expected.append(velocity)
	var sim := Solver.new()
	root.add_child(sim)
	if sim.initialize(SHAPE,PITCH,capacity,{"positions":positions,"kinds":kinds,"velocities":speeds,"static_cells":cells}):
		sim.step(1,{},Vector3.ZERO,false)
		var state := sim.export_state()
		check(state.positions==positions,"A supported grain crossed a cell on its first tick")
		for i in 16:
			var v := Vector3(state.velocities[3*i],state.velocities[3*i+1],state.velocities[3*i+2])
			check(v.is_equal_approx(expected[i]),"Slope mask %d produced %s, expected %s" % [i,v,expected[i]])
	else:
		check(false,sim.last_error)
	sim.shutdown()
	sim.queue_free()

func check_strided_rounds() -> void:
	# One active ID per group. The last group holds just one ID, and the
	# fourth round needs three trips through a 2,048-worker dispatch.
	const GRID := Vector3i(24, 136, 68)
	const GROUPS := 4097
	const COUNT := (GROUPS - 1) * 128 + 1
	const H := 0.025
	var positions := PackedInt32Array()
	var kinds := PackedInt32Array()
	var speeds := PackedFloat32Array()
	positions.resize(COUNT)
	positions.fill(-1)
	kinds.resize(COUNT)
	speeds.resize(3 * COUNT)
	for group in GROUPS:
		var id := group * 128
		var x := 4 if group % 2 == 0 else 17
		positions[id] = x + GRID.x * (2 + group % 64 + GRID.z * (2 + 2 * (group / 64)))
		kinds[id] = 1
		speeds[3 * id] = 30.0 if x == 4 else -30.0
	var sim := Solver.new()
	root.add_child(sim)
	var seed := {"positions": positions, "kinds": kinds, "velocities": speeds}
	if sim.initialize(GRID, H, COUNT, seed):
		sim.step(1, {}, Vector3.ZERO, false)
		var stats := sim.debug_snapshot()
		check(stats.contact_groups_used == GROUPS and stats.sand_mass == GROUPS,
			"Strided contacts lost a group or changed mass")
		var state := sim.export_state()
		for group in GROUPS:
			var id := group * 128
			var direction := 1 if group % 2 == 0 else -1
			# Ten cells of travel, two crossings per round. Both signs
			# must leave exactly two cells of displacement for the next tick.
			if state.positions[id] != positions[id] + direction * 8 \
					or not is_equal_approx(state.velocities[3 * id], speeds[3 * id]) \
					or absf(state.travel[3 * id] - direction * 2 * H) > 0.000001:
				check(false, "Contact group %d skipped or repeated work" % group)
				break
	else:
		check(false, sim.last_error)
	sim.shutdown()
	sim.queue_free()

func check_page_retry(capacity: int) -> void:
	# A's first X step enters a missing tile. Z then carries it to a row
	# with a valid X page, where it meets B in round two. The hit consumes
	# A's entire X residual. Only C wants to cross on the following row.
	const GRID := Vector3i(1296, 648, 1008)
	const A := 647 + GRID.x * (31 + GRID.z * 420)
	const B := A + GRID.x + 3
	const C := A + 2 * GRID.x + 5
	const D := A + 3 * GRID.x - 1 # Keeps the new Z page open.
	var sim := Solver.new()
	root.add_child(sim)
	var seed := {"positions": PackedInt32Array([A, B, C, D]), "kinds": PackedInt32Array([1, 1, 1, 1]),
		"velocities": PackedFloat32Array([9.6,0,2.64, -3.84,0,0, -7.2,0,0, 0,0,0])}
	if sim.initialize(GRID, 0.01, capacity, seed):
		RenderingServer.call_on_render_thread(func() -> void:
			# Expose just one, already occupied overflow bucket.
			var rd: RenderingDevice = sim._work.rd
			var cells: RID = sim._work.shared[3]
			var tags := rd.buffer_get_data(cells, 3 * 4, 4).decode_s32(0)
			var one := PackedInt32Array([1]).to_byte_array()
			rd.buffer_update(cells, 6 * 4, 4, one)
			rd.buffer_update(cells, tags * 4, 4, one))
		RenderingServer.force_sync()
		sim.step(1, {}, Vector3.ZERO, false)
		var state := sim.export_state()
		var final := PackedInt32Array([A + 2 * GRID.x, B - 2, C - 4, D])
		check(state.occupancy_exhausted and state.sand_mass == 4 and state.positions == final
			and sim.debug_snapshot(final).probe_cells == PackedInt32Array([1, 2, 3, 4]),
			"A failed allocation lost the subsequent face or changed occupancy")
		# A and B share (9.6 - 3.84) / 2. C reaches A one row later.
		check(is_equal_approx(state.velocities[0], -2.16) and is_equal_approx(state.velocities[3], 2.88)
			and is_equal_approx(state.velocities[6], -2.16)
			and state.travel[0] == 0.0 and state.travel[3] == 0.0 and state.travel[6] == 0.0,
			"Retry or a later impact exchanged the wrong momentum")
	else:
		check(false, sim.last_error)
	sim.shutdown()
	sim.queue_free()

func run() -> void:
	check_page_retry(4)
	check_page_retry(4096 * 128)
	check_strided_rounds()
	check_slopes(16)
	check_slopes(4096*128)
	check_motion_handoff()
	var dense := fixture(3)
	# The last free ID starts workgroup 1024. The moving grain is still
	# in group 1023, while its resting neighbour is in the first group.
	check(dense == fixture(1023 * 128), "The first scheduled pool diverged from the dense GPU pass")
	var scheduled := fixture(4096 * 128 + 1)
	check(dense == scheduled, "Scheduled contacts diverged from the dense GPU pass")
	check_unsupported_stone()
	compare_traffic()
	print("resident_contact_schedule passed=", not failed, " contacts=", scheduled)
	quit(int(failed))
