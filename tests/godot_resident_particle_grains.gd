extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const H := 0.04
const ROOTS := [1, 513, 522]
const COUNT := 586
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func check_mixed_particles(grid: Vector3i, anchor: Vector3i, capacity: int) -> void:
	# Roots 1 and 513 share a stride, and 522 lies on a different one.
	# Each cube reserves its volume in stable IDs, just like seed_layout.
	var sim := Solver.new()
	root.add_child(sim)
	var base := anchor.x + grid.x * (anchor.z + grid.z * anchor.y)
	var pos := PackedInt32Array()
	var kinds := PackedInt32Array()
	var speed := PackedFloat32Array()
	pos.resize(COUNT)
	pos.fill(-1)
	kinds.resize(COUNT)
	speed.resize(3 * COUNT)
	pos[0] = base + 40
	pos[521] = base + 48
	kinds[0] = 1
	kinds[521] = 1
	for i in 3:
		pos[ROOTS[i]] = base + i*16
		kinds[ROOTS[i]] = [20,18,19][i]
	speed[3] = 6.0
	speed[3 * 513] = -6.0
	var seed := {"positions":pos, "kinds":kinds, "velocities":speed}
	if not sim.initialize(grid,H,capacity,seed):
		check(false,sim.last_error)
		sim.queue_free()
		return
	sim.step(1,{},Vector3.ZERO,false)
	var state := sim.export_state()
	check(state.sand_mass == COUNT and state.coarse_moved == 2,
		"Explicit cubes did not move once in both directions")
	check(state.positions[1] == base+1 and state.positions[513] == base+15
		and state.positions[522] == base+32, "Explicit particle roots diverged from their rigid motion")
	var probe := sim.debug_snapshot(PackedInt32Array([base,base+1,base+8,base+15,base+16,base+17]))
	if probe.has("initial_pages"):
		# The large cube starts across two Y and two Z tiles. The four
		# smaller occupants each start on a separate X tile.
		check(probe.initial_pages == 8, "The initial cube consumed dynamic growth pages")
	check(probe.probe_cells == PackedInt32Array([0,2,2,514,514,0]),
		"Cube face exchange left torn occupancy at a tile boundary")
	# Split the final 4-cube. Every 2-cube must inherit the parent's
	# downward speed and resume integration on the tick after the split.
	var point := Vector3(anchor+Vector3i(33,1,1))*H
	sim.step(1,{"action":"release","action_id":1,"point":point,"radius":0.1},Vector3.ZERO,false)
	sim.step(1,{},Vector3.ZERO,false)
	state = sim.export_state()
	check(state.sand_mass == COUNT and state.blocks_9 == 9 and state.blocks_18 == 0
		and state.blocks_36 == 1, "The final particle block lost mass or children when split")
	for id in range(522,COUNT,8):
		check(state.kinds[id] == 18 and is_equal_approx(state.velocities[3*id+1],-26.0/120.0),
			"Split child %d missed a gravity update or was integrated twice" % id)
	sim.shutdown()
	sim.queue_free()

func run() -> void:
	var sim := Solver.new()
	root.add_child(sim)
	var grid := Vector3i(64,48,48)
	var pos := PackedInt32Array([0,-1,-1,-1,-1,-1,-1,-1])
	var kinds := PackedInt32Array([18,0,0,0,0,0,0,0])
	check(not sim.initialize(grid,H,8,{"positions":pos.slice(0,7),"kinds":kinds.slice(0,7)}),
		"An uninitialized spare ID cannot be used as an authored donor")
	pos[7] = 32
	kinds[7] = 1
	check(not sim.initialize(grid,H,8,{"positions":pos,"kinds":kinds}),
		"A live particle was accepted as an authored donor")
	sim.shutdown()
	sim.queue_free()
	check_mixed_particles(grid, Vector3i(8,16,8), COUNT)
	check_mixed_particles(Vector3i(1296,648,1008),Vector3i(624,425,65),4096*128+1)
	print("resident_particle_grains passed=",not failed)
	quit(int(failed))
