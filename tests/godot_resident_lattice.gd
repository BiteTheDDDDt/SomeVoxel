extends SceneTree
## Non-vehicle fixtures for heterogeneous face bonds and irreversible strain.

const Structure = preload("res://addons/somevoxel/gpu/resident/structure.gd")
const Assembly = Structure.Assembly
const Spec = Assembly.MaterialSpec
var sim:=Structure.new()
var failed:=false

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool,reason:String) -> void:
	if not ok:
		failed=true
		push_error(reason)

func advance(ticks:int) -> Dictionary:
	while ticks>0:
		var steps:=mini(64,ticks)
		sim.step(steps,false)
		ticks-=steps
	return sim.debug_snapshot(true)

func bracket() -> void:
	var seed:=Assembly.new()
	var core:=Spec.new(1375.,1.,Vector4(.18,.20,.22,.19),1.,0.,.7)
	var skin:=Spec.new(1125.,.8,Vector4(.15,.24,.19,.21),.3,.05,.4)
	var invalid:=Spec.new(-1.,1.,Vector4.ONE)
	seed.add_voxel(Vector3(-2.,1.,0.),.2,5.)
	check(seed.add_lattice(Vector3.ZERO,.2,{Vector3i.ZERO:core,Vector3i.UP:invalid})==-1 and
		seed.bodies.size()==Assembly.STRIDE and seed.links.is_empty(),"Partial invalid lattice")
	# Adjacent sites coincide at this scale after conversion to float32.
	check(seed.add_lattice(Vector3(1.e9,0.,0.),.2,{Vector3i.ZERO:core,Vector3i.RIGHT:skin})==-1 and
		seed.valid_layout() and seed.bodies.size()==Assembly.STRIDE,"Failed bond left a partial lattice")
	# Five cells in a corner bracket. The missing cells must not create
	# diagonal bonds or shift the stable ID of the preceding loose cube.
	var sites:={Vector3i.ZERO:core,Vector3i.RIGHT:skin,Vector3i.BACK:core,
		Vector3i.UP:core,Vector3i(1,1,0):skin}
	var first:=seed.add_lattice(Vector3.ZERO,.2,sites)
	check(first==1 and seed.links.size()==5*Assembly.LINK,"Unexpected lattice topology")
	if first!=1 or seed.links.size()!=5*Assembly.LINK: return
	var expected:=[Vector2i(1,2),Vector2i(1,3),Vector2i(1,4),Vector2i(2,5),Vector2i(4,5)]
	for k in range(0,seed.links.size(),Assembly.LINK):
		var pair:=Vector2i(int(seed.links[k]),int(seed.links[k+1]))
		expected.erase(pair)
		if pair==Vector2i(1,2):
			var limits:=Vector4(seed.links[k+4],seed.links[k+5],seed.links[k+6],seed.links[k+7])
			check(limits.is_equal_approx(Vector4(.03,.04,.19,.038)),"Incorrect interface limits")
			var rule:=k/Assembly.LINK*12
			check(is_equal_approx(seed.constitutive[rule],.3) and is_equal_approx(seed.constitutive[rule+1],.05),
				"Mixed interface discarded weaker material")
	check(expected.is_empty(),"Missing face or duplicate neighbour")
	for i in [1,2,3]: check(seed.bond(i,-1,Assembly.FOUNDATION),"Missing bracket support")
	if not sim.initialize(seed):
		check(false,sim.last_error)
		return
	var d:=advance(420)
	var mass:=0.
	for i in range(1,6):
		var k:=i*Assembly.STRIDE
		mass+=1./d.bodies[k+3]
		check(absf(d.bodies[k+1]-d.bodies[k+21])<.005 and d.bodies[k+11]==0.,"Anchored bracket failed")
	check(absf(mass-51.)<.001,"Wrong density or missing voxel")
	print("Bracket mass=",mass," kg, faces=5 anchors=3")

func tensile_test(speed:float,yield_ratio:float,limit:float) -> void:
	# A free-falling two-cell coupon with a single opening impulse. Both
	# endpoints experience the same gravity, so unloading is purely axial.
	var seed:=Assembly.new()
	var spec:=Spec.new(1375.,1.,Vector4(limit,.12,.12,.12),yield_ratio,.08 if yield_ratio<1. else 0.)
	var start:=seed.add_lattice(Vector3(0.,4.,0.),.2,{Vector3i.ZERO:spec,Vector3i.RIGHT:spec})
	if start!=0:
		check(false,"Could not build tensile fixture")
		return
	seed.bodies[8]=-.5*speed
	seed.bodies[Assembly.STRIDE+8]=.5*speed
	if not sim.initialize(seed):
		check(false,sim.last_error)
		return
	var peak:=advance(6)
	var end:=advance(294)
	var b:PackedFloat32Array=end.bodies
	var h:PackedFloat32Array=end.plasticity
	var offset:=b[Assembly.STRIDE]-b[0]-.2
	check(absf(1./b[3]+1./b[Assembly.STRIDE+3]-22.)<.001,"Rupture changed mass")
	if limit<.01:
		check(end.links[15]>0. and offset>.5 and b[11]==b[Assembly.STRIDE+11],"Overload failed to split coupon")
		return
	check(end.links[15]==0. and absf(b[8]-b[Assembly.STRIDE+8])<.002,"No equilibrium after unloading")
	check(absf(offset-h[4])<.0001 and absf(end.links[8])<.002,"Residual strain disagrees with relaxed shape")
	if yield_ratio<1. and speed>1.:
		check(offset>.003 and h[7]>.01 and h[7]<=.08001 and h[11]>0.,"No bounded plastic set or work")
		check(peak.plasticity[11]>0. and is_equal_approx(peak.plasticity[11],h[11]),"Unloading altered plastic work")
	else:
		check(absf(offset)<.0001 and h[7]==0. and h[11]==0.,"Elastic load created a permanent offset")
	print("Tensile speed=",speed," yield=",yield_ratio," set=",offset," work=",h[11])

func run() -> void:
	root.add_child(sim)
	bracket()
	tensile_test(3.,1.,.12)
	tensile_test(.4,.1,.12)
	tensile_test(3.,.1,.12)
	tensile_test(3.,1.,.005)
	sim.shutdown()
	print("resident lattice passed=",not failed)
	quit(int(failed))
