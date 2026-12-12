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

func start(speed:=0.,height:=.4,obstacle:=false,contact_brake:=false,lock_start:=1.) -> void:
	var solid:=Assembly.new()
	var rig:=Compound.new()
	check(rig.initialize(Vector3(0.,height,0.),Vector3.RIGHT*speed,Quaternion.IDENTITY,1000.,
		Vector3(0.,.4,0.),Vector3(.4,1.6,1.2)),"Platform inertia")
	check(rig.hull(PackedVector2Array([Vector2(-1.5,.19),Vector2(1.5,.19),
		Vector2(1.5,.8),Vector2(-1.5,.8)]),.72),"Platform shape")
	for x:float in [-1.,1.]:
		for z:float in [-.70,.70]:
			check(rig.roller(Vector3(x,.32,z),.32,.11,Vector4(210.,24.,1200.,.1),
				Vector4(.12,.14,34.,68.),Vector4(1.25,9.,.25,0.),contact_brake,lock_start),"Support geometry")
	check(solid.set_compound(rig),"Invalid assembly")
	if obstacle: solid.add_voxel(Vector3(2.,.5,0.),.2,1.)
	check(sim.initialize(solid),sim.last_error)

func input_for(acceleration:float,front_angle:=0.,brake:=0.) -> PackedVector3Array:
	var rear:=Vector3(0.,acceleration,brake)
	var front:=Vector3(front_angle,acceleration,brake)
	return PackedVector3Array([rear,rear,front,front])

func advance(steps:int,controls:Variant=PackedVector3Array(),force:=Vector3.ZERO,torque:=Vector3.ZERO,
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

func brake_response(lock_start:float,pressure:float,speed:=8.) -> Vector2:
	# Sample one step before weight transfer. All four rollers point
	# across the velocity, so rolling traction must have a side force.
	start(speed,.4,false,false,lock_start)
	var controls:=PackedVector3Array()
	for i in 4: controls.append(Vector3(.5,0.,pressure))
	var state:=advance(1,controls)
	return Vector2(state[8]-speed,state[10])*Structure.HZ

func lock_rollers() -> void:
	var rig:=Compound.new()
	for threshold:float in [-.01,1.01,NAN]:
		check(not rig.roller(Vector3.ZERO,.32,.11,Vector4.ONE,Vector4.ONE,Vector4.ONE,false,threshold),
			"Invalid lock pressure")
	var rolling:=brake_response(1.,.75)
	check(rolling.y< -8. and rolling==brake_response(0.,.75),"Default or legacy roller locked")
	var sliding:=brake_response(.5,1.)
	check(sliding.distance_to(Vector2(-.70*1.25*9.81,0.))<.003,"Locked sliding force or direction")
	var blended:=brake_response(.5,.75)
	check(blended.distance_to(rolling.lerp(sliding,.5))<.003,"Brake pressure blend")
	var slow:=brake_response(.5,1.,.003)
	check(slow.x<0. and .003+slow.x/Structure.HZ>=0.,"Lock reversed a slow roller")
	print("Roller acceleration rolling=",rolling," blended=",blended," sliding=",sliding)

func spin_response(drive:float,excess:float,brake:=0.,speed:=8.) -> PackedFloat32Array:
	start(speed,.4,false,false,.5)
	var u:=PackedVector4Array()
	for i in 4: u.append(Vector4(0.,drive,brake,excess))
	return advance(1,u)

func powered_slip() -> void:
	const R:=Compound.ROLL
	var rolling:=spin_response(20.,0.)
	start(8.)
	check(advance(1,input_for(20.))==rolling,"Zero overspeed changed legacy actuation")
	var spinning:=spin_response(20.,4.)
	var forward:=(spinning[8]-8.)*Structure.HZ
	check(absf(forward-.75*1.25*9.81)<.003,"Sliding exceeded kinetic traction")
	check(absf(spinning[R]-12.)<.001 and absf(spinning[R+1]*Structure.HZ-12.)<.001
		and spinning[R+2]==4.,"Tread speed or integrated distance")
	var blend:=spin_response(20.,.75)
	check(absf(blend[8]-.5*(rolling[8]+spinning[8]))<.00001,"Powered slip did not blend")
	var limited:=spin_response(2.,4.)
	check(absf((limited[8]-8.)*Structure.HZ-2.)<.003,"Overspeed bypassed available torque")
	var reversed:=spin_response(-20.,-4.,0.,-8.)
	check(absf(reversed[R]+12.)<.001 and absf(reversed[8]+spinning[8])<.00001,"Reverse overspeed")
	var neutral:=spin_response(0.,4.)
	check(neutral[8]==8. and neutral[R]==8.,"Unpowered overspeed added energy")
	var locked:=spin_response(20.,4.,1.)
	check(locked[R]==0. and locked[8]<8.,"Power overrode a brake lock")
	# One extended support shares a parameter block with three regular
	# rollers and a non-empty strike list. Their flags must be independent.
	start(8.)
	var u:=PackedVector4Array([Vector4.ZERO,Vector4.ZERO,Vector4.ZERO,Vector4(0.,20.,0.,4.)])
	sim.step(1,false,u,Vector3.ZERO,Vector3.ZERO,PackedVector4Array([Vector4(0.,0.,0.,1.)]))
	var mixed:PackedFloat32Array=sim.debug_snapshot().rig
	check(mixed[R]==8. and mixed[R+12]==12. and absf((mixed[8]-8.)*Structure.HZ-.25*forward)<.003,
		"Strike count corrupted mixed control slots")
	print("Powered slip acceleration=",forward," tread speed=",spinning[R])

func planar_contacts() -> void:
	const Contact=Structure.PlanarContact
	const HALF:=Vector3(.8,.4,.55)
	const RESPONSE:=Vector4(20.,4.,500.,.5)
	const DRAG:=Vector2(2.,.03)
	var boundary:=Plane(Vector3.LEFT,-2.)
	var v:=Vector3(4.,0.,1.)
	var still:=Vector3.ZERO
	var a:=Transform3D.IDENTITY
	check(Contact.plane(a,HALF,10.,v,still,boundary,still,RESPONSE,DRAG)==null,
		"Plane contact crossed empty space")
	a.origin.x=1.4
	var fixed:=Contact.plane(a,HALF,10.,v,still,boundary,still,RESPONSE,DRAG)
	var moving:=Contact.plane(a,HALF,10.,v,still,boundary,Vector3.RIGHT,RESPONSE,DRAG)
	check(fixed!=null and fixed.force.is_equal_approx(Vector3(-200.,0.,-6.)),
		"Stationary boundary force or drag")
	check(moving!=null and moving.force.is_equal_approx(Vector3(-160.,0.,-4.8)) and moving.closing==3.,
		"Boundary motion did not change the closing velocity")
	a.origin.x=-.65
	var b:=Transform3D(Basis.IDENTITY,Vector3(3.,0.,0.))
	v=Vector3.RIGHT*2.
	check(Contact.boxes(a,HALF,10.,v,still,b,HALF,-v,RESPONSE,.2)==null,
		"Separated footprints exchanged forces")
	b.origin.x=.65
	var ab:=Contact.boxes(a,HALF,10.,v,still,b,HALF,-v,RESPONSE,.2)
	var ba:=Contact.boxes(b,HALF,10.,-v,still,a,HALF,v,RESPONSE,.2)
	check(ab!=null and ba!=null and ab.force.is_equal_approx(Vector3.LEFT*220.)
		and ba.force.is_equal_approx(ab.reaction()) and ab.closing==4.,
		"Swapping two closing boxes did not reverse the contact force")
	check(Contact.boxes(a,HALF,10.,-v,still,b,HALF,v,RESPONSE,.2)==null,
		"Separating bodies attracted each other")
	b.origin=Vector3(-.65,0.,1.25)
	b.basis=Basis(Vector3.UP,PI*.5)
	var crosswise:=Contact.boxes(a,HALF,10.,still,still,b,HALF,still,RESPONSE,.2)
	check(crosswise!=null and crosswise.normal.z<-.99 and absf(crosswise.depth-.1)<.001,
		"Rotated box failed the footprint projection")

func run() -> void:
	root.add_child(sim)
	planar_contacts()
	free_motion()
	drive()
	turn()
	contact()
	lock_rollers()
	powered_slip()
	sim.shutdown()
	print("resident actuation passed=",not failed)
	quit(int(failed))
