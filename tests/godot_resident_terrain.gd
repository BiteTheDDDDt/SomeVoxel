extends SceneTree
## Controlled rolling and breakaway fixtures, independent of a game scene.

const Structure = preload("res://addons/somevoxel/gpu/resident/structure.gd")
const Assembly = Structure.Assembly
const Compound = Assembly.Compound
const HEIGHT := 2.75
const SIZE := Vector2i(2,2)
const PATCHES := [Vector3(1.,.32,-.7),Vector3(1.,.32,.7),Vector3(-1.,.32,-.7),Vector3(-1.,.32,.7)]
var sim := Structure.new()
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool, reason:String) -> void:
	if not ok:
		failed = true
		push_error(reason)

func flat(loose:=0., depth:=0.) -> PackedFloat32Array:
	var cells := PackedFloat32Array()
	for i in 4: cells.append_array(PackedFloat32Array([HEIGHT,loose,depth,1.]))
	return cells

func validate_inputs() -> void:
	var solid := Assembly.new()
	var cells := flat()
	var origin := Vector2(-2.,-2.)
	check(solid.set_terrain(origin,4.,SIZE,cells),"Valid field rejected")
	var initial := solid.terrain.duplicate()
	check(not solid.set_terrain(Vector2(NAN,0.),4.,SIZE,cells),"Nonfinite origin")
	for pitch:float in [0.,-1.,INF]:
		check(not solid.set_terrain(origin,pitch,SIZE,cells),"Invalid cell spacing")
	check(not solid.set_terrain(origin,4.,Vector2i(1,4),cells),"No bilinear neighbourhood")
	check(not solid.set_terrain(origin,4.,SIZE,cells.slice(0,15)),"Truncated surface")
	for bad:Vector2 in [Vector2(0,NAN),Vector2(1,-.1),Vector2(1,1.2),Vector2(2,-.2),Vector2(3,-1.)]:
		var invalid := cells.duplicate()
		invalid[12+int(bad.x)] = bad.y
		check(not solid.set_terrain(origin,4.,SIZE,invalid),"Invalid field channel")
	cells[0] = 9.
	check(solid.terrain==initial,"Rejected field or later caller edit mutated the assembly")
	var rig := carrier(HEIGHT,Vector3.ZERO)
	for area:float in [-.02,NAN,INF]:
		check(not rig.roller(PATCHES[0],.32,.11,Vector4(210.,24.,1200.,.1),
			Vector4(.12,.14,34.,68.),Vector4(1.25,9.,.25,0.),false,1.,area),"Invalid support area")

func carrier(height:float, velocity:Vector3, rotation:=Quaternion.IDENTITY) -> Compound:
	var rig := Compound.new()
	check(rig.initialize(Vector3(0.,height+.4,0.),velocity,rotation,1000.,
		Vector3(0.,.4,0.),Vector3(.4,1.6,1.2)),"Carrier inertia")
	check(rig.hull(PackedVector2Array([Vector2(-1.5,.19),Vector2(1.5,.19),
		Vector2(1.5,.8),Vector2(-1.5,.8)]),.72),"Carrier profile")
	return rig

func roll(cells:PackedFloat32Array, velocity:Vector3, ticks:int, footprint_area:=0.) -> PackedFloat32Array:
	var rig := carrier(HEIGHT,velocity)
	for p:Vector3 in PATCHES:
		check(rig.roller(p,.32,.11,Vector4(210.,24.,1200.,.1),
			Vector4(.12,.14,34.,68.),Vector4(1.25,9.,.25,0.),false,1.,footprint_area),"Rolling support")
	var solid := Assembly.new()
	check(solid.set_compound(rig),"Rolling assembly")
	check(solid.set_terrain(Vector2(-2.,-2.),4.,SIZE,cells),"Rolling ground")
	if not sim.initialize(solid):
		check(false,sim.last_error)
		return rig.state
	while ticks>0:
		var n := mini(ticks,60)
		sim.step(n,false)
		ticks -= n
	return sim.debug_snapshot().rig

func patch_samples() -> void:
	# Vary depth on both axes. The four samples must be different even
	# though all four supports are inside the very same bilinear cell.
	var cells := flat()
	for i in 4: cells[4*i+2] = .05+.20*(i%2)+.08*floorf(i*.5)
	var r := roll(cells,Vector3(0.,0.,2.),1)
	for i in 4:
		var p:Vector3 = PATCHES[i]
		var depth := .05+.20*(p.x+2.)/4.+.08*(p.z+2.)/4.
		var k := Compound.PATCH+4*i
		check(absf(r[k]-2452.5)<.5,"Uneven static load on wheel %d"%i)
		check(absf(r[k+1]-2.)<.001,"Lateral slip was not reported")
		check(absf(r[k+2]-depth)<.0001,"Patch depth or support order incorrect")

func coast() -> void:
	# Same initial velocity, tyre grip and elevation. Zero brake and
	# rolling resistance isolate yielding soil and hydrodynamic drag.
	var v := Vector3.RIGHT*15.
	var dry := roll(flat(),v,720)
	var sand := roll(flat(1.),v,720)
	var wet := roll(flat(0.,.20),v,720)
	# At 40 kPa the load-dependent part of the mean sink is halved.
	# Sum the four patches to cancel fore/aft load transfer under drag.
	var wide := roll(flat(1.),v,720,2452.5/40000.)
	var mean_sink := 0.
	for i in 4: mean_sink += wide[Compound.PATCH+4*i+3]*.25
	check(absf(mean_sink-.029)<.001,"Rolling footprint pressure calibration")
	check(wide[8]>sand[8]+.2 and wide[8]<dry[8] and wide[1]>sand[1]+.01,
		"Wider footprint failed to reduce loose ground resistance and sink")
	check(absf(dry[1]-HEIGHT-.4)<.001 and absf(dry[8]-15.)<.001,"Elevated dry rolling surface")
	check(sand[8]>0. and sand[8]<dry[8]-.5 and sand[1]<dry[1]-.025,"Loose soil failed to slow and lower the carrier")
	check(wet[8]>0. and wet[8]<dry[8]-1. and absf(wet[1]-dry[1])<.008,"Water drag or bed elevation")
	for i in 4:
		var k := Compound.PATCH+4*i
		check(dry[k+3]==0. and wet[k+3]==0. and sand[k+3]>.026 and sand[k+3]<.070,
			"Unexpected sink at patch %d"%i)
		check(sand[k+2]==0. and absf(wet[k+2]-.2)<.0001,"Wrong water depth")
	for state:PackedFloat32Array in [dry,sand,wet,wide]:
		var load_sum := 0.
		for i in 4:
			var k := Compound.PATCH+4*i
			load_sum += state[k]
			check(state[k]>1200. and state[k]<3700.,"Support lost contact during coast")
		check(absf(load_sum-9810.)<60.,"Four support forces do not balance weight")
	print("Coast vx dry=",dry[8]," sand=",sand[8]," water=",wet[8]," wide=",wide[8],
		" sink=",sand[Compound.PATCH+3]," wide mean sink=",mean_sink)

func strike(index:int) -> void:
	# Turn the platform 90 degrees. Local +/-Z is now world +/-X.
	# The strike is expressed in the model datum and its wrench in world axes.
	var q := Quaternion(Vector3.UP,PI*.5)
	var side := -1. if index==0 else 1.
	var axis := q*Vector3(0.,0.,side)
	var rig := carrier(5.,axis*10.,q)
	check(rig.panel(Vector2i(1,1),Vector2(0.,.4),Vector2.ONE,1.,0.,
		Vector4(80000.,75.,95.,350.),Vector4(2000.,20.,4.,.12)),"Mount panel")
	for z:float in [-1.,1.]:
		check(rig.part(Vector3(0.,.4,z*.82),Vector3(.17,.10,.05),4.,.1,Vector3(0.,0.,z),
			.25,Vector3.ZERO,Vector4(64.,.15,3.,.5)),"Local mount rule")
	var solid := Assembly.new()
	check(solid.set_compound(rig),"Breakaway assembly")
	if not sim.initialize(solid):
		check(false,sim.last_error)
		return
	# Each 1/720 s step contributes 20 J, of which the nearest mount
	# absorbs half. The seventh step exceeds its 64 J release threshold.
	var hits := PackedVector4Array([Vector4(0.,.4,side*.82,14400.)])
	var load_force := -1440.*axis
	var controls := PackedVector3Array()
	var part := Compound.PART+16*index
	var health := Compound.DAMAGE+4*index
	sim.step(4,false,controls,load_force,Vector3.ZERO,hits)
	var partial:PackedFloat32Array = sim.debug_snapshot().rig
	check(absf(partial[health+1]-40.)<.001 and absf(partial[health]-.625)<.001 and
		partial[part+3]==0. and partial[3]==1000.,"Partial damage or premature detachment")
	sim.step(3,false,controls,load_force,Vector3.ZERO,hits)
	var r:PackedFloat32Array = sim.debug_snapshot().rig
	check(r[part+3]==7. and r[health]==1. and r[health+2]>0.,"Breakaway tick or missing contact impulse")
	check(r[Compound.PART+16*(1-index)+3]==0. and r[Compound.DAMAGE+4*(1-index)]==0.,
		"A local hit released the opposite mount")
	check(r[3]==996. and r[part+11]==4.,"Release lost or duplicated mass")
	var body := Vector3(r[8],r[9],r[10]).dot(axis)
	var released := Vector3(r[part+8],r[part+9],r[part+10]).dot(axis)
	check(released>body+2. and released<body+2.9,"Kick direction or release energy")
	check(absf(r[3]*body+r[part+11]*released-(10000.-14.))<.04,"Lost momentum or applied the strike twice")
	var reset:=sim.place_compound(Vector3(4,5,6),Quaternion.IDENTITY)
	check(reset.tick==7 and reset.rig[3]==996. and reset.rig[part+3]==7. and reset.rig[health]==1.,
		"Placement must preserve the compound history and free parts")
	check(reset.rig[0]==4. and reset.rig[7]==1. and reset.rig[8]==0.,"Carrier pose after placement")
	print("Breakaway side=",side," tick=",r[part+3]," relative speed=",released-body)

func run() -> void:
	root.add_child(sim)
	validate_inputs()
	patch_samples()
	coast()
	for index in 2: strike(index)
	sim.shutdown()
	print("resident terrain passed=",not failed)
	quit(int(failed))
