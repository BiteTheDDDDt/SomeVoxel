extends SceneTree
## Structural fixtures exercise the actual compute shader, including the
## dynamic branches that cannot be observed by checking only the final car X.

const Structure = preload("res://addons/somevoxel/gpu/resident/structure.gd")
const Assembly = Structure.Assembly
const Compound = preload("res://addons/somevoxel/gpu/resident/compound.gd")
var sim:=Structure.new()
var failed:=false

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool,reason:String) -> void:
	if not ok:
		failed=true
		push_error(reason)

func advance(ticks:int,batch:=64) -> Dictionary:
	while ticks>0:
		var n:=mini(batch,ticks)
		sim.step(n,false)
		ticks-=n
	return sim.debug_snapshot(true)

func start(seed:Assembly) -> void:
	check(sim.initialize(seed),sim.last_error)

func xyz(a:PackedFloat32Array,i:int) -> Vector3:
	return Vector3(a[i],a[i+1],a[i+2])

func link_modes() -> void:
	# Separate the modes with a small failure limit on just one axis.
	for mode in 3:
		var seed:=Assembly.new()
		seed.add_voxel(Vector3(0,2,0),.2,11.)
		var v:=Vector3.RIGHT*2. if mode==0 else Vector3.BACK*2.
		var spin:=Vector3.BACK*13. if mode==2 else Vector3.ZERO
		seed.add_voxel(Vector3(.2,2,0),.2,11.,Vector3.ZERO if mode==2 else v,spin)
		var limits:=Vector4.ONE
		limits[mode]=.001
		check(seed.bond(0,1,limits) and not seed.bond(1,0),"Missing or duplicate joint")
		start(seed)
		var d:=advance(15)
		check(d.links[16+mode]>1. and d.links[15]>0. and d.bodies[11]==d.bodies[35],
			"Incorrect link failure mode %d"%mode)
		check(d.links[11]==1. and d.bodies[15]==0.,"Mortar failure split a brick")
		var later:=advance(20)
		check(later.links[15]==d.links[15],"Broken joint was reactivated")

func rigid_contacts() -> void:
	var pair:=Assembly.new()
	pair.add_voxel(Vector3(-.21,2.,0.),.2,11.,Vector3(5.,0.,0.))
	pair.add_voxel(Vector3(.1,2.,.065),.2,11.)
	start(pair)
	var state:=advance(34)
	var a:PackedFloat32Array=state.bodies
	var vx:=a[8]+a[32]
	check(a[8]<4. and a[32]>1. and absf(vx-5.)<.025,"Pair momentum or transfer failed")
	check(absf(a[13])+absf(a[37])>.4 and absf(a[5])>.001,"Offset contact produced no rotation")
	var slide:=Assembly.new()
	slide.add_voxel(Vector3(0.,.7,0.),.2,11.,Vector3(3.,0.,0.),Vector3(2.,3.,1.))
	start(slide)
	a=advance(1200).bodies
	check(a[1]>.093 and a[1]<.111 and absf(a[8])<.05 and absf(a[9])<.1,
		"Ground friction did not arrest a tumbling voxel")
	print("Pair total vx=",vx," resting height=",a[1]," remaining velocity=",xyz(a,8))

func wall(speed:float,z:float) -> Assembly:
	var seed:=Assembly.new()
	check(seed.masonry(32,15,.2,1375.,Vector3.ZERO,11),"Invalid wall")
	# The profile and material are fixture data. No vehicle model lives in the solver.
	var rig:=Compound.new()
	check(rig.initialize(Vector3(-11.7,.56,z),Vector3.RIGHT*speed,Quaternion.IDENTITY,1450.,
		Vector3(0.,.56,0.),Vector3(.38,1.87,1.65)),"Invalid carrier")
	check(rig.hull(PackedVector2Array([Vector2(-2.15,.17),Vector2(2.10,.17),Vector2(2.168,.38),
		Vector2(2.112,.72),Vector2(.99,.92),Vector2(.22,1.46),Vector2(-.82,1.46),Vector2(-1.67,.90),
		Vector2(-2.15,.84)]),.90,Vector3(.90,1.46,.205)),"Invalid outline")
	check(rig.panel(Vector2i(5,2),Vector2(-.76,.37),Vector2(.38,.33),1.55,.093,
		Vector4(620000.,590.,8500.,34000.),Vector4(54000.,350.,52.,.42)),"Invalid crush lattice")
	for x:float in [-1.31,1.31]:
		for offset:float in [-.77,.77]:
			check(rig.roller(Vector3(x,.348,offset),.348,.114,Vector4(182.,17.,1500.,.12),
				Vector4(.12,.14,32.,70.),Vector4(.96,8.,.25,0.),true),"Invalid rolling support")
	for side:float in [-1.,1.]:
		check(rig.part(Vector3(2.15,.58,.565*side),Vector3(.05,.09,.24),1.8,.09,
			Vector3(.03,.28,side),.06,Vector3(13.*side,-19.*side,11.)),"Invalid mount")
	for offset:float in [-.46,0.,.46]:
		check(rig.sensor(Vector3(.25,.99,offset-.23),Vector3(.94,1.46,offset+.23),8.),"Invalid sensor")
	check(seed.set_compound(rig),"Invalid profile")
	return seed

func inventory(d:Dictionary) -> void:
	var b:PackedFloat32Array=d.bodies
	var c:PackedFloat32Array=d.chips
	var mass:=0.
	var emitted:=0
	for j in range(0,b.size(),24):
		mass+=1./b[j+3]
		var q:=Quaternion(b[j+4],b[j+5],b[j+6],b[j+7])
		check(xyz(b,j).is_finite() and b[j+1]>.04 and q.is_normalized(),"Invalid voxel pose")
		check(xyz(b,j+8).length()<40. and xyz(b,j+12).length()<220.,"Unstable contact")
	for j in range(0,c.size(),16):
		if c[j+3]==0.: continue
		emitted+=1
		mass+=c[j+11]
		check(c[j+1]>=c[j+3] and c[j+11]>0. and xyz(c,j).is_finite(),"Invalid spall")
	check(absf(mass-5280.)<.005 and emitted>10,"Missing chips or non-conservative split")
	var v:PackedFloat32Array=d.rig
	check(absf(v[3]+v[Compound.PART+11]+v[Compound.PART+27]-1450.)<.005,"Lost housing mass")
	for k in [Compound.PART,Compound.PART+16]:
		check(v[k+3]>0. and v[k+1]>.03 and xyz(v,k+8).length()<40. and xyz(v,k+12).length()<350.,
			"Invalid independent housing")
	print("Mass=",mass," chips=",emitted," car mass=",v[3])

func crate() -> void:
	# The same kernel can drop an unpowered cuboid with neither springs nor
	# attachments, or load a single-row panel using a smaller impactor.
	for deformable in [false,true]:
		var seed:=Assembly.new()
		var rig:=Compound.new()
		check(rig.initialize(Vector3(0.,.62,0.),Vector3.ZERO,Quaternion.IDENTITY,40.,
			Vector3.ZERO,Vector3(.03,.05,.04)),"Crate setup")
		var outline:=PackedVector2Array([Vector2(-.3,-.2),Vector2(.3,-.2),Vector2(.3,.2),Vector2(-.3,.2)])
		check(not rig.hull(PackedVector2Array([Vector2.ZERO]),.25) and rig.hull(outline,.25),"Crate hull")
		if deformable:
			var plastic:=Vector4(80000.,75.,95.,350.)
			var shear:=Vector4(2000.,20.,4.,.12)
			check(not rig.panel(Vector2i(33,1),Vector2.ZERO,Vector2.ONE,.1,0.,plastic,shear),
				"Oversized panel accepted")
			check(rig.panel(Vector2i(3,1),Vector2(-.18,0.),Vector2(.18,1.),.1,0.,plastic,shear),"Crate panel")
		check(rig.sensor(Vector3(.1,-.2,-.26),Vector3(.45,.2,.26),1.),"Crate sensor")
		check(seed.set_compound(rig),"Crate spec")
		seed.add_voxel(Vector3(.55,.62,-.11),.2,11.,Vector3(-5.,0.,0.))
		start(seed)
		var d:=advance(65)
		var v:PackedFloat32Array=d.rig
		check(v[15]>0. and v[8]<-.1 and v[Compound.SENSOR+3]>1.,"No load on crate")
		if deformable:
			check(v[Compound.NODE+2]>0. and v[Compound.NODE+2]>v[Compound.NODE+10],
				"No differential deformation on single-row panel")
		else:
			check(v[Compound.NODE+2]==0.,"Rigid profile unexpectedly deformed")
		v=advance(1200).rig
		check(v[1]>.16 and v[1]<.4 and absf(v[9])<.1,"Unsupported carrier ground response")
		print("Crate deformable=",deformable," shortening=",v[Compound.NODE+2]," final y=",v[1])

func impact() -> void:
	start(wall(20.,5.))
	var miss:=advance(1800)
	check(miss.rig[15]==0. and miss.rig[8]==20.,"Miss changed vehicle")
	for j in range(0,miss.bodies.size(),24):
		check(miss.bodies[j+11]==0. and xyz(miss.bodies,j).distance_to(xyz(miss.bodies,j+20))<.002,
			"Gravity destabilized the unloaded wall")
	start(wall(20.,.065))
	var approach:=advance(300)
	check(approach.rig[15]==0. and approach.rig[8]==20.,"Premature impact")
	var d:=advance(170)
	var v:PackedFloat32Array=d.rig
	check(v[15]>300. and v[8]<19. and v[8]>0. and absf(v[6])>.001,"No braking or pitch response")
	var lo:=1.
	var hi:=0.
	for i in range(Compound.NODE,Compound.NODE+40,4):
		lo=minf(lo,v[i+2])
		hi=maxf(hi,v[i+2])
		check(v[i+3]>0.,"No plastic work")
	check(hi>.1 and hi-lo>.01 and v[Compound.PART+3]>0. and v[Compound.PART+19]>0.,"Missing local yielding or detachment")
	var early:=0
	var cluster:=0
	for k in range(0,d.links.size(),20):
		if d.links[k+15]>0.: early+=1
		elif d.links[k+1]>=0. and d.links[k+3]<=0.:
			var i:=int(d.links[k])*24
			var j:=int(d.links[k+1])*24
			if minf(d.bodies[i],d.bodies[j])>.3: cluster+=1
	check(cluster>0,"No bonded fragments in flight")
	var end:=advance(2518)
	inventory(end)
	var late:=0
	var split:=0
	var indirect:=0
	var collapse:=0
	for k in range(0,end.links.size(),20):
		if end.links[k+15]>470.: late+=1
		if end.links[k+3]>0. and end.links[k+15]>0.: split+=1
	for k in range(0,end.bodies.size(),24):
		if end.bodies[k+23]!=0.: continue
		if end.bodies[k+11]>0.: indirect+=1
		if end.bodies[k+21]>1.65 and end.bodies[k+1]<1.: collapse+=1
	check(end.rig[0]>2.2 and end.rig[Compound.NODE+2]>=v[Compound.NODE+2],"Penetration or permanent deformation missing")
	check(late>10 and indirect>20 and split>0 and collapse>0,"Missing load propagation or delayed collapse")
	print("72 km/h pitch=",v[6]," crush=",lo,"..",hi," cluster joints=",cluster,
		" early=",early," late=",late," splits=",split," indirect=",indirect," fallen upper=",collapse)
	start(wall(20.,.065))
	var rerun:=advance(470,7)
	check(rerun.rig==d.rig and rerun.links==d.links and rerun.bodies==d.bodies,"Batch size changed the trajectory")
	start(wall(20.,3.25))
	var edge:=advance(470)
	check(absf(edge.rig[5])>.004 and absf(edge.rig[Compound.NODE+2]-edge.rig[Compound.NODE+18])>.03,
		"One-sided clip produced no yaw or differential crush")
	print("Offset yaw=",edge.rig[5]," left/right=",edge.rig[Compound.NODE+2]," ",edge.rig[Compound.NODE+18])
	start(wall(15./3.6,.065))
	var low:=advance(2900)
	check(low.rig[15]>0. and low.rig[0]< -1.7 and absf(low.rig[8])<.28 and
		low.rig[Compound.PART+3]==0. and low.rig[Compound.PART+19]==0.,"Low speed should be arrested with both lamps attached")

func run() -> void:
	root.add_child(sim)
	var invalid:=Assembly.new()
	invalid.add_voxel(Vector3.ZERO,.2,11.)
	invalid.bodies.resize(12)
	check(not sim.initialize(invalid),"Truncated buffer accepted")
	link_modes()
	rigid_contacts()
	crate()
	impact()
	sim.shutdown()
	print("resident structures passed=",not failed)
	quit(int(failed))
