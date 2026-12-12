extends SceneTree
const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SeedLayout = preload("res://addons/somevoxel/gpu/resident/seed_layout.gd")
const GRID := Vector3i(1296, 648, 1008)
const ORIGIN := Vector3i(618, 421, 661)
const PITCH := 0.01
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func index_of(p: Vector3i) -> int:
	return p.x + GRID.x * (p.z + GRID.z * p.y)

func verify() -> void:
	# Start at a nonzero ID. Include a clipped row, a clipped column,
	# both edges at once, and a box smaller than a tile in both axes.
	var boxes := PackedInt32Array()
	var cells := PackedInt32Array()
	var remap := PackedInt32Array()
	var at := ORIGIN
	for size in [Vector3i(3, 1, 5), Vector3i(35, 4, 19), Vector3i(16, 3, 8), Vector3i(33, 1, 8)]:
		var first := cells.size()
		var end: Vector3i = at + size
		boxes.append_array(PackedInt32Array([at.x,at.y,at.z,end.x,end.y,end.z,1,first]))
		for y in size.y:
			for z in size.z:
				for x in size.x:
					var local := Vector3i(x,y,z)
					check(first + SeedLayout.sand_offset(local,size,false) == cells.size(), "Linear ID order changed")
					remap.append(first + SeedLayout.sand_offset(local,size,true))
					cells.append(index_of(at+local))
		at.y += size.y
	var ordinary := Solver.new()
	var tiled := Solver.new()
	root.add_child(ordinary)
	root.add_child(tiled)
	var seed := {"boxes":boxes, "id_count":cells.size()}
	# Compare the original dense pass against scheduled contacts, with
	# identical high-index cell coordinates on either side of page seams.
	if not ordinary.initialize(GRID,PITCH,cells.size(),seed) or not tiled.initialize(
			GRID,PITCH,4096*128+1,seed.merged({"tiled_sand":true})):
		check(false, ordinary.last_error+tiled.last_error)
	else:
		var focus := (Vector3(ORIGIN) + Vector3(57.3,36.5,41.1)) * PITCH
		var moved := 0
		for tick in 9:
			if tick:
				for sim in [ordinary,tiled]:
					sim.step(1, {"field_radius":1.2, "field_strength":2.0}, focus, true)
			var a := ordinary.export_state()
			var b := tiled.export_state()
			check(a.sand_mass==cells.size() and b.sand_mass==cells.size(), "Tiling changed mass")
			for id in cells.size():
				var other := remap[id]
				var p: int = a.positions[id]
				if tick == 0 and p != cells[id]:
					check(false, "Default seed changed ID %d" % id)
					break
				if p != b.positions[other] or a.kinds[id] != b.kinds[other]:
					check(false, "Cell mismatch on tick %d for ID %d" % [tick,id])
					break
				if p != cells[id]: moved += 1
				for axis in 3:
					var src := id*3+axis
					var dst := other*3+axis
					if not is_equal_approx(a.velocities[src],b.velocities[dst]) or absf(a.travel[src]-b.travel[dst])>1e-6:
						check(false, "Motion mismatch for ID %d on axis %d" % [id,axis])
						break
				if failed: break
			if failed: break
		check(moved>0, "Fixture never crossed a cell")
	ordinary.shutdown()
	tiled.shutdown()
	ordinary.queue_free()
	tiled.queue_free()

func run() -> void:
	verify()
	print("resident_seed_layout passed=",not failed)
	quit(int(failed))
