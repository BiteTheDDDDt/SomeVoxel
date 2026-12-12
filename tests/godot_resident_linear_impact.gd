extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SHAPE := Vector3i(320,80,160)
const H := 0.1
const MASS := 1450.
const N := 2*29*64
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, reason: String) -> void:
	if not ok:
		failed = true
		push_error(reason)

func fixture(speed: float, z: float, batch: int) -> Dictionary:
	var sim := Solver.new()
	root.add_child(sim)
	var body := {"front":Vector3(12.,H,z),"speed":speed,"mass":MASS,"length":4.3,"brake":8.,
		"max_crush":.38,"density":1050.,"fracture_work":85.,
		"bands":[Vector4(0.,.7,.93,0.),Vector4(.7,1.,.89,.26),Vector4(1.,1.5,.78,1.55)]}
	var seed := {"boxes":PackedInt32Array([159,1,48,161,30,112,3,0]),"id_count":N,
		"floor_layers":1,"linear_impactor":body}
	if not sim.initialize(SHAPE,H,N,seed):
		check(false,sim.last_error)
		sim.queue_free()
		return {}
	sim.step(12,{},Vector3.ZERO,false)
	var before := sim.debug_snapshot()
	check(before.impact_tick==0 and before.fractured==0 and is_equal_approx(before.impact_speed,speed),
		"Force or fracture before first contact")
	for i in range(12,108,batch):
		sim.step(mini(batch,108-i),{},Vector3.ZERO,false)
	var state := sim.export_state()
	var moved := 0
	var fixed := 0
	var seen := {}
	for id in N:
		var p: int = state.positions[id]
		if state.kinds[id]==8 and p%SHAPE.x>161: moved+=1
		if state.kinds[id]==3: fixed+=1
		seen[p]=true
	check(seen.size()==N and state.stone==N and state.allocated==N and not seen.has(-1),
		"Lost stone or duplicate occupancy")
	if z<2.:
		check(state.impact_tick==0 and fixed==N and state.impact_speed==speed,"A lateral miss damaged the wall")
	elif speed<4.5:
		check(state.impact_speed==0. and state.impact_front<=15.91 and fixed==N,
			"Sub-threshold impact crossed a solid wall")
	elif speed<5.:
		check(state.impact_front<16.1 and state.impact_speed<1. and state.fractured==160,
			"Marginal impact should only break the first layer")
	else:
		check(state.impact_front>18. and state.impact_tick>0 and state.impact_speed<speed and state.impact_work>0.,
			"Moving body did not exchange energy")
		check(fixed>0 and moved>150 and state.impact_broken==state.fractured and state.fractured<=N-fixed,
			"No through-hole, no moving debris, or inconsistent fracture count")
	print("impact speed=",speed," z=",z," tick=",state.impact_tick," x=",state.impact_front,
		" remaining=",state.impact_speed," broken=",state.fractured," moved=",moved," fixed=",fixed)
	sim.shutdown()
	sim.queue_free()
	return state

func run() -> void:
	fixture(20.,1.5,8)
	fixture(4.4,8.,12)
	fixture(4.8,8.,12)
	var a := fixture(20.,8.,12)
	var b := fixture(20.,8.,1)
	if not a.is_empty() and not b.is_empty():
		check(a.impact_tick==b.impact_tick and a.impact_front==b.impact_front and a.fractured==b.fractured,
			"Render batch size changed the impact")
	print("resident linear impact passed=",not failed)
	quit(int(failed))
