extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const PITCH := 0.04
const SHAPE := Vector3i(36,32,36)
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func fixture(floating: bool) -> void:
	var y := 8 if floating else 2
	# A water prefix, 12^3 stone box, thin stone box and sand suffix. Only
	# the first stone box may omit its 10^3 interior from draw candidates.
	var boxes := PackedInt32Array([4,2,4,5,3,5,2,0, 10,y,10,22,y+12,22,3,1,
		27,2,27,28,3,28,3,1729, 30,2,30,31,3,31,1,1730])
	var positions := PackedInt32Array()
	var kinds := PackedInt32Array()
	for i in range(0, boxes.size(), 8):
		for yy in range(boxes[i+1],boxes[i+4]):
			for z in range(boxes[i+2],boxes[i+5]):
				for x in range(boxes[i],boxes[i+3]):
					positions.append(x + SHAPE.x * (z + SHAPE.z * yy))
					kinds.append(boxes[i+6])
	var seed := {"counts":{1:1,2:1,3:1729}, "floor_layers":2, "editable_floor":true}
	var packed := Solver.new()
	var reference := Solver.new()
	root.add_child(packed)
	root.add_child(reference)
	if not packed.initialize(SHAPE,PITCH,2048,seed.merged({"boxes":boxes,"id_count":positions.size()})) or not reference.initialize(
			SHAPE,PITCH,2048,seed.merged({"positions":positions,"kinds":kinds})):
		check(false,packed.last_error+reference.last_error)
	else:
		var initial := packed.debug_snapshot()
		var expected := 731 if floating else 631 # The intact floor hides the bottom 10x10 patch.
		check(initial.stone_interior_skipped == 1000 and initial.drawn == expected
				and initial.drawn == reference.debug_snapshot().drawn, "Initial stone exterior differs from full scan")
		for sim in [packed,reference]:
			sim.step(1,{},Vector3.ZERO,false)
		var active := packed.debug_snapshot()
		if floating:
			var detached := packed.debug_particles(PackedInt32Array([1]))
			check(active.fractured == 0 and active.stone_interior_skipped == 0
					and detached.size() == 1 and detached[0].kind == 8, "Initial support loss must invalidate without an impact")
		else:
			check(active.stone_interior_skipped == 1000 and active.drawn == expected,
				"Bedrock-supported boxes must retain their interior exclusion")
			var point := Vector3(15.5,13.5,15.5) * PITCH
			var impact := {"action":"impact", "action_id":1, "point":point,
				"direction":Vector3.UP, "radius":PITCH*1.35, "strength":1.0}
			for sim in [packed,reference]:
				sim.step(1,impact,point,false)
			var broken := packed.debug_snapshot()
			check(broken.fractured > 0 and broken.stone_interior_skipped == 0
					and broken.drawn == reference.debug_snapshot().drawn, "Impact frame used a stale shell")
		for sim in [packed,reference]:
			sim.step(11,{},Vector3.ZERO,false)
		var state := packed.debug_snapshot()
		var original := reference.debug_snapshot()
		check(state.stone_interior_skipped == 0 and original.stone_interior_skipped == 0
				and state.drawn == original.drawn and state.stone == 1729 and state.sand == 1 and state.water == 1,
				"Invalidated world changed the visible shell or inventory")
		var a := packed.export_state()
		var b := reference.export_state()
		check(a.positions == b.positions and a.kinds == b.kinds, "Draw indirection changed stable particles")
		print("stone shell floating=",floating," initial=",initial.drawn," after=",state.drawn)
	for sim in [packed,reference]:
		sim.shutdown()
		sim.queue_free()

func run() -> void:
	fixture(false)
	fixture(true)
	print("resident stone shell passed=",not failed)
	quit(int(failed))
