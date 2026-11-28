extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SHAPE := Vector3i(48, 24, 32)
const PITCH := 0.04
const WALL_X := 24
const WALL_COUNT := 2 * 5 * 8
const WALL_NAMES := {3: "stone", 4: "wood", 5: "ice"}
const DEBRIS := {3: 8, 4: 7, 5: 9}
var solver := Solver.new()
var failures := 0

func check(ok: bool, reason: String) -> void:
	if not ok:
		failures += 1
		push_error(reason)

func flat(p: Vector3i) -> int:
	return p.x + SHAPE.x * (p.z + SHAPE.z * p.y)

func xyz(at: int) -> Vector3i:
	return Vector3i(at % SHAPE.x, at / (SHAPE.x * SHAPE.z), at / SHAPE.x % SHAPE.z)

func step(n: int, cmd: Dictionary = {}) -> Dictionary:
	solver.step(n, cmd, Vector3.ZERO, false)
	return solver.debug_snapshot()

func populate(material: int, y: int, open_back := false) -> bool:
	var boxes := PackedInt32Array([
		12,y,12, 14,y+2,14, 1,0,
		11,y,12, 12,y+1,14, 1,8])
	if material:
		boxes.append_array(PackedInt32Array([WALL_X,2,9, WALL_X+1,7,17, material,10]))
		var rear := WALL_X + (10 if open_back else 1)
		boxes.append_array(PackedInt32Array([rear,2,9, rear+1,7,17, material,10+WALL_COUNT/2]))
	var n := 10 + (WALL_COUNT if material else 0)
	return solver.initialize(SHAPE, PITCH, n, {"boxes": boxes, "id_count": n, "floor_layers": 2})

func pack(y: int) -> Dictionary:
	var state := step(1, {"action": "compact", "action_id": 1, "compact_extent": 2,
			"point": Vector3(13,y+1,13) * PITCH, "radius": 0.14})
	check(state.packed_mass == 10 and state.sand_mass == 10 and state.packed_sand_blocks == 1,
			"Compaction must put the original ten grains into a single cube")
	return state

func launch(state: Dictionary, seq: int, direction: Vector3) -> Dictionary:
	return step(1, {"action": "launch", "action_id": seq, "point": state.packed_position,
			"radius": 0.13, "direction": direction, "charge": 0.04, "impulse_scale": 1.0})

func wait_for_hit(state: Dictionary, hits: int) -> Dictionary:
	for i in 15:
		if state.projectile_hits > hits: break
		state = step(1)
	check(state.projectile_hits == hits+1, "No unique collision at the expected solver step")
	return state

func check_body(id: int, state: Dictionary) -> void:
	var members: PackedInt32Array = state.coarse_members.get(id, PackedInt32Array())
	members.sort()
	check(members == PackedInt32Array([0,1,2,3,4,5,6,7,8,9]),
			"Impact changed the ten stable IDs belonging to the cube")
	if state.kinds[id] != 22:
		check(false, "Moderate contact fractured the projectile")
		return
	var probes := PackedInt32Array()
	var p := xyz(state.positions[id])
	for y in 2:
		for z in 2:
			for x in 2: probes.append(flat(p + Vector3i(x,y,z)))
	var footprint := solver.debug_snapshot(probes)
	check(footprint.probe_cells.count(id+1) == 8, "The projectile no longer owns all eight cells")

func changed_wall(material: int, before: Dictionary, after: Dictionary, expected: int,
		incoming: float, pulses := 1, open_back := false) -> float:
	var changed := 0
	var forward := 0.0
	var outward_momentum := 0.0
	var squared_speed := 0.0
	var outside: Array[Vector3i] = []
	for id in range(10, 10+WALL_COUNT):
		var p := xyz(before.positions[id])
		var on_face := p.x == WALL_X and p.y in [2,3] and p.z in [12,13]
		var kind: int = after.kinds[id]
		if kind == DEBRIS[material]:
			changed += 1
			if not on_face: outside.append(p)
			var vx: float = after.velocities[3*id]
			check(is_finite(vx) and vx >= 0.0 and vx <= 32.41,
					"Wall fragment acquired an impossible normal speed at %s" % p)
			forward = maxf(forward, vx)
			outward_momentum += vx
			squared_speed += vx*vx
		else:
			check(kind == material and after.positions[id] == before.positions[id],
					"Unbroken wall cell moved or changed material at %s" % p)
	check(outside.is_empty(), "A stable wall ID broke outside the touching face: %s" % str(outside.slice(0,4)))
	check(changed == expected, "%s: expected %d changed face cells, got %d" % [WALL_NAMES[material],expected,changed])
	if open_back:
		check(forward > 0, "A detached face with free space behind it received no forward momentum")
	# Express momenta in units of one cell-volume. The anchored wall can absorb impulse.
	var density: float = {3: 2600.0, 4: 580.0, 5: 917.0}[material]
	var normal_momentum := density*outward_momentum
	var energy := density*squared_speed
	for id in 10:
		var units := 10 if after.kinds[id] == 22 else int(after.kinds[id] == 1)
		if units:
			var vx: float = after.velocities[3*id]
			check(is_finite(vx) and absf(vx) <= incoming+0.05, "Impact accelerated the projectile")
			normal_momentum += 1600.0 * units * vx
			energy += 1600.0 * units * vx * vx
	check(normal_momentum <= 1600.0*10*(incoming+0.05),
			"The face and projectile gained normal momentum on collision")
	check(energy <= pulses*1600.0*10*(incoming+0.05)*(incoming+0.05),
			"Normal kinetic energy exceeds the energy supplied by the incoming pulses")
	check(after.sand_mass == 10 and after[WALL_NAMES[material]] == WALL_COUNT and after.initialized == 10+WALL_COUNT,
			"Collision lost material inventory or introduced new particle IDs")
	return forward

func wall_case(material: int, delay: int, open_back := false) -> void:
	if not populate(material, 2, open_back):
		check(false, solver.last_error)
		return
	var packed := pack(2)
	var before := solver.export_state()
	var root_id := int(packed.packed_id)
	var flight := launch(packed, 2, Vector3.RIGHT)
	var speed := float(flight.packed_velocity.x)
	check(flight.flying and speed >= 12.0 and speed <= 14.0, "The control shot must approach horizontally at 12–14 m/s")
	var hit := wait_for_hit(flight, 0)
	var after := solver.export_state()
	check(hit.coarse_hit_kind == material and xyz(hit.coarse_hit_cell).x == WALL_X,
			"The projectile struck something other than the front of the test wall")
	check(not hit.flying and hit.coarse_split == 0, "The projectile did not survive the first contact")
	check_body(root_id, after)
	var fragment_speed := changed_wall(material, before, after, 0 if material == 3 else 4, speed, 1, open_back)
	if material == 3:
		if delay: hit = step(delay)
		var second := wait_for_hit(launch(hit, 3, Vector3.RIGHT), 1)
		var twice := solver.export_state()
		changed_wall(material, before, twice, 0 if delay else 4, speed, 2)
		if delay: check_body(root_id, twice)
		check(second.coarse_hit_kind == 3, "Second pulse missed the stone face")
	print("wall contact ",WALL_NAMES[material]," open_back=",open_back," delay_ticks=",delay,
			" first_speed=",speed," max_fragment_vx=",fragment_speed,
			" first_fractures=",hit.fractured," final_fractures=",solver.debug_snapshot().fractured)
	solver.shutdown()

func floor_case() -> void:
	if not populate(0, 10):
		check(false, solver.last_error)
		return
	var packed := pack(10)
	var probes := PackedInt32Array()
	for x in [12,13]:
		for z in [12,13]: probes.append(flat(Vector3i(x,1,z)))
	var floor_before := solver.debug_snapshot(probes)
	var flight := launch(packed, 2, Vector3.DOWN)
	var speed := -float(flight.packed_velocity.y)
	check(flight.flying and speed >= 12.0 and speed <= 14.0, "Fixed-floor shot did not reach test speed")
	var hit := wait_for_hit(flight, 0)
	var after := solver.debug_snapshot(probes)
	check(hit.coarse_hit_kind == 3 and xyz(hit.coarse_hit_cell).y == 1 and after.floor_detached == 0
			and after.fractured == 0 and after.probe_cells == floor_before.probe_cells
			and after.probe_cells.count(-3) == 4, "Fixed floor changed under normal impact")
	check(absf(float(hit.packed_velocity.y)) < 0.3 and hit.sand_mass == 10,
			"Floor impact failed to arrest downward momentum or preserve sand mass")
	check_body(int(packed.packed_id), solver.export_state())
	solver.shutdown()

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	root.add_child(solver)
	wall_case(4, 0)
	wall_case(5, 0)
	wall_case(4, 0, true)
	wall_case(5, 0, true)
	wall_case(3, 0)
	wall_case(3, 480)
	floor_case()
	print("resident wall contacts failures=",failures)
	quit(1 if failures else 0)
