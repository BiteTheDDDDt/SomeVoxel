extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const GRID := Vector3i(1296, 648, 1008)
var failed := false

func expect(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var solver := Solver.new()
	root.add_child(solver)
	var high := GRID.x * (GRID.z * 420 + 31) + 647
	var other := high + GRID.x * 32
	var seed := {"positions": PackedInt32Array([high, other]), "kinds": PackedInt32Array([1,1]),
		"velocities": PackedFloat32Array([7,0,0,7,0,0]), "floor_layers": 18}
	if not solver.initialize(GRID, 0.01, 19, seed):
		push_error(solver.last_error)
		quit(1)
		return
	var before := solver.debug_snapshot(PackedInt32Array([high, other, 0]))
	expect(before.probe_cells == PackedInt32Array([1,2,-3]) and before.drawn == 2, "High global positions or implicit floor were truncated")
	# Deliberately restrict the physically preallocated growth region to one
	# slot. The two particles try to enter distinct, previously empty tiles.
	RenderingServer.call_on_render_thread(func() -> void:
		solver._work.rd.buffer_update(solver._work.shared[3], 6*4, 4, PackedInt32Array([1]).to_byte_array()))
	RenderingServer.force_sync()
	solver.step(1, {}, Vector3.ZERO, false)
	var state := solver.export_state()
	expect(state.occupancy_exhausted and state.initialized == 2 and state.kinds == seed.kinds and state.velocities.size() == 6 and state.travel.size() == 6, "Handoff exported spare IDs or omitted active state")
	var at: PackedInt32Array = state.positions
	var moved := int(at[0] != high) + int(at[1] != other)
	expect(moved == 1 and at[0] >= high and at[1] >= other, "Expected one allocation and one conservatively blocked move")
	var after := solver.debug_snapshot(at)
	expect(after.occupancy_exhausted and after.probe_cells == PackedInt32Array([1,2]) and after.sand == 2, "Exhaustion dropped or duplicated an occupant")
	solver.step(1, {}, Vector3.ZERO, false)
	var fallback_state := solver.export_state()
	expect(fallback_state.occupancy_exhausted and fallback_state.sand == 2, "CPU handoff did not receive the exhaustion feedback and intact mass")
	solver.shutdown()
	# A seed that fails on-device must release all state and allow reuse.
	expect(not solver.initialize(GRID, 0.01, 2, {"positions":PackedInt32Array([high,high]),"kinds":seed.kinds}), "Overlapping seeds were accepted")
	expect(not solver.operational and solver.initialize(GRID, 0.01, 2, seed), "Failed initialization blocked a clean retry")
	solver.shutdown()
	var small := Vector3i(32,32,32)
	var source := 10 + small.x*(10 + small.z*10)
	expect(solver.initialize(small, 0.04, 5, {"positions": PackedInt32Array([source,source+1]), "kinds": seed.kinds}), "Could not start the projectile handoff fixture")
	solver.step(1, {"action":"launch", "action_id":1, "point":Vector3(0.42,0.42,0.42),
		"direction":Vector3.RIGHT, "radius":0.1, "strength":1.0}, Vector3.ZERO, false)
	var flying := solver.export_state()
	expect(flying.flying and flying.packed_mass == 2 and flying.positions.count(-1) == 1 and flying.kinds.count(6) == 2, "Flying handoff lost its hidden donor")
	var root_id := int(flying.packed_id)
	if root_id >= 0:
		var v := Vector3(flying.velocities[3*root_id],flying.velocities[3*root_id+1],flying.velocities[3*root_id+2])
		expect(v == flying.packed_velocity and v.x > 14.0, "Handoff missed the flying root's impulse")
	else:
		expect(false, "Flying handoff is missing its root ID")
	solver.shutdown()
	print("resident_paging passed=", not failed, " high=", high, " blocked_particles=", 2-moved)
	quit(1 if failed else 0)
