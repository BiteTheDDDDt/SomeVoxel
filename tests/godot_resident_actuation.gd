extends SceneTree
## A simple lab platform exercises support-level actuation without any game scripts.

const Structure=preload("res://addons/somevoxel/gpu/resident/structure.gd")
const Assembly=Structure.Assembly
const Compound=Assembly.Compound
var sim:=Structure.new()
var failed:=false

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool,reason:String) -> void:
	if not ok:
		failed=true
		push_error(reason)

func start(speed:=0.,height:=.4,obstacle:=false,contact_brake:=false) -> void:
	var solid:=Assembly.new()
	var rig:=Compound.new()
	check(rig.initialize(Vector3(0.,height,0.),Vector3.RIGHT*speed,Quaternion.IDENTITY,1000.,
		Vector3(0.,.4,0.),Vector3(.4,1.6,1.2)),"Platform inertia")
	check(rig.hull(PackedVector2Array([Vector2(-1.5,.19),Vector2(1.5,.19),
		Vector2(1.5,.8),Vector2(-1.5,.8)]),.72),"Platform shape")
	for x:float in [-1.,1.]:
		for z:float in [-.70,.70]:
			check(rig.roller(Vector3(x,.32,z),.32,.11,Vector4(210.,24.,1200.,.1),
				Vector4(.12,.14,34.,68.),Vector4(1.25,9.,.25,0.),contact_brake),"Support geometry")
	check(solid.set_compound(rig),"Invalid assembly")
	if obstacle: solid.add_voxel(Vector3(2.,.5,0.),.2,1.)
	check(sim.initialize(solid),sim.last_error)

func input_for(acceleration:float,front_angle:=0.,brake:=0.) -> PackedVector3Array:
	var rear:=Vector3(0.,acceleration,brake)
	var front:=Vector3(front_angle,acceleration,brake)
	return PackedVector3Array([rear,rear,front,front])

func advance(steps:int,controls:=PackedVector3Array(),force:=Vector3.ZERO,torque:=Vector3.ZERO,
		batch:=60) -> PackedFloat32Array:
	while steps>0:
		var n:=mini(batch,steps)
		sim.step(n,false,controls,force,torque)
		steps-=n
	return sim.debug_snapshot().rig

func free_motion() -> void:
	start(0.,20.)
	# Airborne supports cannot drive. A world-space force and torque
	# still change momentum without creating a contact event.
	var motion:=advance(360,input_for(12.,.4),Vector3(4000.,0.,0.),Vector3(0.,800.,0.))
	check(absf(motion[8]-2.)<.001 and absf(motion[10])<.001 and absf(motion[13]-.25)<.001,
		"Incorrect applied force, torque or airborne traction")
	var coast:=advance(180)
	check(coast[15]==0. and coast[8]==motion[8] and coast[13]==motion[13],
		"Applied load persisted or fired a contact")

func drive() -> void:
	start()
	var motion:=advance(360,input_for(6.))
	check(absf(motion[8]-3.)<.01 and absf(motion[2])<.001 and motion[15]==0.,"Forward drive")
	var coast:=advance(180)
	check(absf(coast[8]-motion[8])<.01,"Released drive kept applying force")
	# The brake arrests the contact patches first. The mass centre
	# still moves slightly while the pitch springs unload.
	var initial_stop:=advance(420,input_for(0.,0.,1.))
	check(absf(initial_stop[8])<.05,"Brake did not slow the platform")
	var stop:=advance(300,input_for(0.,0.,1.))
	check(absf(stop[8])<.01,"Service brake did not arrest the platform")
	var reverse:=advance(180,input_for(-6.))
	check(reverse[8]<-1.4,"Drive cannot reverse after braking")
	start()
	var limited:=advance(60,input_for(1000.))
	check(limited[8]>.9 and limited[8]<1.1,"Drive bypassed traction limit")
	print("Drive vx=",motion[8]," coast=",coast[8]," brake=",stop[8]," reverse=",reverse[8])

func turn() -> void:
	start(8.)
	var left:=advance(360,input_for(0.,.22))
	start(8.)
	var right:=advance(360,input_for(0.,-.22))
	check(left[2]<-.2 and left[13]>.1 and right[2]>.2 and right[13]<-.1 and
		absf(left[2]+right[2])<.01,"Independent support steering did not mirror")
	start(8.)
	check(left==advance(360,input_for(0.,.22),Vector3.ZERO,Vector3.ZERO,7),"Batch changed steering")
	print("Steering offsets=",left[2]," ",right[2])

func contact() -> void:
	start(8.,.4,true)
	var free:=advance(540)
	start(8.,.4,true,true)
	var braked:=advance(540)
	check(free[15]>0. and braked[15]==free[15] and free[8]>7. and braked[8]<3.,
		"Contact brake ignored per-support configuration")
	print("Post-contact vx=",free[8]," with brake=",braked[8])

func run() -> void:
	root.add_child(sim)
	free_motion()
	drive()
	turn()
	contact()
	sim.shutdown()
	print("resident actuation passed=",not failed)
	quit(int(failed))
