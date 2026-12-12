extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SHAPE := Vector3i(1024,512,512)
const CAPACITY := 524288
const PITCH := 0.04
const STONES := 24*24*24
const CORE := 22*22*22
var failed := false
var prefix := -1

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func advance(sim: Solver, reference: Solver, steps: int, command := {}) -> Dictionary:
	for world in [sim,reference]:
		world.step(steps,command,Vector3.ZERO,false)
	var state := sim.debug_snapshot()
	var full := reference.debug_snapshot()
	check(full.stone_interior_skipped == 0 and state.drawn == full.drawn and state.fractured == full.fractured
			and state.sand == 1 and state.water == 1 and state.stone == full.stone,
			"Full scan differs from rebuilt shell on tick %d" % sim.tick)
	return state

func fixture(side: int) -> void:
	# Keep the stone IDs contiguous and the falling cube clear of the supported one.
	var boxes := PackedInt32Array([2,2,2,3,3,3,2,0, 6,2,6,30,26,30,3,1])
	var stones := STONES+side*side*side
	var extra_core := 0
	if side > 0:
		boxes.append_array(PackedInt32Array([64,16,64,64+side,16+side,64+side,3,STONES+1]))
		extra_core = (side-2)*(side-2)*(side-2)
	boxes.append_array(PackedInt32Array([34,2,34,35,3,35,1,stones+1]))
	var positions := PackedInt32Array()
	var kinds := PackedInt32Array()
	for i in range(0,boxes.size(),8):
		for yy in range(boxes[i+1],boxes[i+4]):
			for z in range(boxes[i+2],boxes[i+5]):
				for x in range(boxes[i],boxes[i+3]):
					positions.append(x+SHAPE.x*(z+SHAPE.z*yy))
					kinds.append(boxes[i+6])
	var seed := {"counts":{1:1,2:1,3:stones},"floor_layers":2,"editable_floor":true}
	var sim := Solver.new()
	var reference := Solver.new()
	root.add_child(sim)
	root.add_child(reference)
	if not sim.initialize(SHAPE,PITCH,CAPACITY,seed.merged({"boxes":boxes,"id_count":positions.size()})) or not reference.initialize(
			SHAPE,PITCH,CAPACITY,seed.merged({"positions":positions,"kinds":kinds})):
		check(false,sim.last_error+reference.last_error)
	else:
		check(sim.debug_snapshot().stone_interior_skipped == CORE+extra_core, "The original cube interior is missing")
		check(draw_prefix(sim)==-1,"A sand suffix was mistaken for a sorted draw range")
		var first := advance(sim,reference,1)
		if side > 0:
			# Losing 16^3 interior IDs fills the 4096-slot reserve. Losing
			# 17^3 exceeds it even though the supported cube still has a core.
			var pair := sim.debug_particles(PackedInt32Array([1,STONES+1]))
			check(pair.size() == 2 and pair[0].kind == 3 and pair[1].kind == 8, "Only the floating cube should detach")
			check(first.fractured == 0 and first.stone_interior_skipped == 0, "Unsupported cube kept its original shell")
			var retained := CORE if extra_core == 4096 else 0
			for i in 3:
				check(advance(sim,reference,1).stone_interior_skipped == retained, "Wrong shell after %d IDs detached from the core" % extra_core)
		else:
			check(first.stone_interior_skipped == CORE, "Bedrock support discarded an intact shell")
			var points := [Vector3(38.5,1.5,5.5),Vector3(13.5,25.5,13.5),Vector3(22.5,25.5,22.5)]
			for i in points.size():
				var hit := {"action":"impact","action_id":i+1,"point":points[i]*PITCH,
						"direction":Vector3.UP,"radius":PITCH*1.35,"strength":1.0}
				var broken := advance(sim,reference,1,hit)
				check(broken.floor_detached > 0 and broken.stone_interior_skipped == 0, "Stale shell on impact")
				# An isolated floor hit retains the whole core. Each top hit
				# opens five IDs one layer down and one ID two layers down.
				var expected := CORE-6*i
				check(advance(sim,reference,1).stone_interior_skipped == expected, "Wrong rebuilt interior after hit %d" % i)
				check(advance(sim,reference,9).stone_interior_skipped == expected, "Moving debris invalidated the restored shell")
			var state := sim.export_state()
			var full := reference.export_state()
			check(state.positions == full.positions and state.kinds == full.kinds, "A shell rebuild changed stable IDs")
		print("Stone shell rebuilt, floating side=",side," skipped=",sim.debug_snapshot().stone_interior_skipped)
	for world in [sim,reference]:
		world.shutdown()
		world.queue_free()

func draw_prefix(sim: Solver) -> int:
	RenderingServer.call_on_render_thread(func() -> void:
		var work := sim._work
		prefix = work.rd.buffer_get_data(work.shared[4],36*4,4).decode_s32(0))
	RenderingServer.force_sync()
	return prefix

func sorted_boxes(floating: bool) -> void:
	var y := 7 if floating else 2
	var boxes := PackedInt32Array([2,2,2,3,3,3,1,0, 4,2,4,5,3,5,2,1, 6,y,6,30,y+24,30,3,2])
	var seed := {"boxes":boxes,"id_count":STONES+2,"floor_layers":2,"editable_floor":true}
	var sim := Solver.new()
	root.add_child(sim)
	if not sim.initialize(SHAPE,PITCH,CAPACITY,seed):
		check(false,sim.last_error)
	else:
		check(draw_prefix(sim)==1,"Sorted draw range was ignored")
		sim.step(1,{},Vector3.ZERO,false)
		if floating:
			check(draw_prefix(sim)==-1,"Detached stone kept a stale draw range")
		else:
			check(draw_prefix(sim)==1,"Supported stone lost the sorted draw range")
			var cold := {"spell":2,"cast_active":true,"field_point":Vector3(4.5,2.5,4.5)*PITCH,
					"field_radius":.07,"heat_delta":-90.0}
			sim.step(1,cold,Vector3.ZERO,false)
			check(sim.debug_snapshot().ice==1 and draw_prefix(sim)==-1,"Frozen water kept a stale draw range")
			cold.heat_delta=84.0
			sim.step(1,cold,Vector3.ZERO,false)
			check(sim.debug_snapshot().water==1 and draw_prefix(sim)==1,"Thawed water lost the sorted draw range")
			var hit := {"action":"impact","action_id":1,"point":Vector3(13.5,25.5,13.5)*PITCH,
					"direction":Vector3.UP,"radius":PITCH*1.35,"strength":1.0}
			sim.step(1,hit,Vector3.ZERO,false)
			check(sim.debug_snapshot().fractured>0 and draw_prefix(sim)==-1,"Fracture kept a stale draw range")
	sim.shutdown()
	sim.queue_free()

func run() -> void:
	sorted_boxes(false)
	sorted_boxes(true)
	for side in [0,18,19]:
		fixture(side)
	quit(int(failed))
