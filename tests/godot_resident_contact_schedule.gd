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
	var cmd := {"spell": 1, "cast_active": true, "condense": true, "field_point": focus,
		"field_radius": 0.12, "field_strength": 0.1}
	sim.step(11, cmd, focus, false)
	var wet := sim.debug_snapshot()
	check(wet.allocated == last+1 and wet.water == 1 and wet.sand == 2,
		"Condensation must consume the one remaining ID")
	sim.step(1, {"spell": 2, "cast_active": true, "field_point": focus,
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

func run() -> void:
	var dense := fixture(3)
	var scheduled := fixture(4096 * 128 + 1)
	check(dense == scheduled, "Scheduled contacts diverged from the dense GPU pass")
	print("resident_contact_schedule passed=", not failed, " contacts=", scheduled)
	quit(int(failed))
