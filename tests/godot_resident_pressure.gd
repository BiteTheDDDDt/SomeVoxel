extends SceneTree
const Solver=preload("res://addons/somevoxel/gpu/resident/solver.gd")
var failed:=false

func check(ok: bool, message: String) -> void:
	if not ok:
		failed=true
		push_error(message)

func _initialize() -> void: run.call_deferred()

func run() -> void:
	var solver:=Solver.new()
	root.add_child(solver)
	var shape:=Vector3i(96,176,96)
	const H:=.01
	var boxes:=PackedInt32Array([32,126,32,59,153,59,1,0])
	var n:=27*27*27
	for pair: Vector2 in [Vector2(1.,0.),Vector2(10.,0.),Vector2(10.,1.)]:
		if not solver.initialize(shape,H,n,{"boxes":boxes,"id_count":n,"floor_layers":18}):
			push_error(solver.last_error);quit(1);return
		var focus:=Vector3(.455,1.395,.455)
		var form:=pair.y!=0.
		var cmd:={"field_radius":2.4,"field_strength":pair.x}
		if form: cmd.merge({"form_style":1,"form_kind":1,"form_strength":pair.x,"form_point":focus,"form_direction":Vector3.RIGHT,"form_radius":2.4})
		var peak:=0
		var held:=0
		for segment in 16:
			solver.step(10,cmd,focus,not form)
			var facts:=solver.debug_snapshot()
			check(int(facts.sand_mass)==n,"Automatic pressure changed the initial mass")
			peak=maxi(peak,facts.packed_sand_blocks)
			held=maxi(held,int(facts.get("form_held_blocks",0)))
		var state:=solver.export_state()
		var above:=0;var below:=0
		for id in state.initialized:
			if state.kinds[id] not in [22,23,24]: continue
			var at:=int(state.positions[id])
			var center:=(Vector3(at%shape.x,at/(shape.x*shape.z),at/shape.x%shape.z)+Vector3.ONE)*H
			if center.distance_squared_to(focus)>.35*.35: continue
			if center.y>=focus.y:above+=1
			else:below+=1
		if pair.x==1.:check(peak==0,"Sub-yield traction compressed the pile")
		else:
			check(above>=10 and below>=10 and maxi(above,below)<2*mini(above,below),"Strong traction did not compact both sides of the focus")
			if form:check(held>0,"The held sand shape lost every compressed block")
		print("resident auto pressure strength=",pair.x," form=",form," peak=",peak," split by focus=",below,"/",above," held=",held," mass=",n)
		solver.shutdown()
	var terrain:=Vector3i(64,128,64)
	if not solver.initialize(terrain,.04,512,{"boxes":PackedInt32Array([16,80,16,24,88,24,20,0]),"id_count":512,"floor_layers":1}):
		push_error(solver.last_error);quit(1);return
	solver.step(135,{},Vector3.ZERO,false)
	var collision:=solver.debug_snapshot()
	check(collision.blocks_36==0 and collision.blocks_18==8 and collision.sand_mass==512,"Unsupported 8-cell cube failed to fracture into eight 4-cell cubes on impact")
	var child: Dictionary=solver.debug_particles(PackedInt32Array([0]))[0]
	var focus: Vector3=child.position
	solver.step(1,{"action":"impact","action_id":1,"point":focus,"radius":.12},Vector3.ZERO,false)
	var cascade:=solver.debug_snapshot()
	check(cascade.blocks_18==7 and cascade.blocks_9==8 and cascade.sand_mass==512,"Second fracture tier lost a child or changed mass")
	print("resident spontaneous fracture 8-cell -> ",collision.blocks_18," x 4-cell; next tier ",cascade.blocks_9," x 2-cell, mass=",cascade.sand_mass)
	solver.shutdown()
	quit(1 if failed else 0)
