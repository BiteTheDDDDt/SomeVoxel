extends SceneTree
## Contact fixtures with no vehicle, wall, animation or frame callbacks in the solver.
const Solver=preload("res://addons/somevoxel/gpu/resident/solver.gd")
const Assembly=preload("res://addons/somevoxel/gpu/resident/solid_assembly.gd")
const Compound=preload("res://addons/somevoxel/gpu/resident/compound.gd")
const DENSE:=Vector3i(32,32,32)
const PAGED:=Vector3i(2048,128,1024)
const ORIGIN:=Vector3(-2.,0.,-3.)
var world:=Solver.new()
var failed:=false
var packets:Array[Dictionary]=[]

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool,reason:String) -> void:
	if ok: return
	push_error(reason)
	failed=true

func launch(shape:Vector3i,seed:Dictionary) -> bool:
	packets.clear()
	seed.grid_origin=ORIGIN
	var ok:=world.initialize(shape,.1,seed.positions.size(),seed)
	check(ok,world.last_error)
	return ok

func strike(k:int,speed:float,miss:=false) -> void:
	var a:=Assembly.new()
	var grain:=8+DENSE.x*(5+DENSE.z)
	a.add_voxel(ORIGIN+Vector3(.67,.15,1.1 if miss else .55),.2,11.,Vector3(speed,0.,0.))
	if not launch(DENSE,{"structure":a,"floor_layers":1,"positions":PackedInt32Array([grain]),
			"kinds":PackedInt32Array([k])}): return
	world.step(1,{},Vector3.ZERO,false)
	var d:=world.debug_snapshot()
	var e:PackedInt32Array=d.structure.exchange
	var grid:=world.export_state()
	var vx:float=d.structure.bodies[8]
	var out_v:float=grid.velocities[0]
	var j:=e[10]/4096.
	print("Material ",k," v0=",speed," vx=",vx," grid vx=",out_v," reaction=",j," kind=",grid.kinds[0])
	check(d.gpu_tick==1 and d.structure.tick==6 and d.allocated==1,"Mixed step stamp or ID count")
	if miss:
		check(e[5]==0 and j==0. and absf(speed-vx)<.005,"Spurious distant interaction")
		return
	var intact:=k==3 and speed<5.
	check(j<0. and vx<speed and e[k-1]==1 and e[5]==1 and e[6]==0,"Missing solid reaction")
	check(absf((vx-speed)*11.-j)<.05,"Rigid momentum disagrees with GPU impulse plus air drag")
	check(grid.kinds[0]==(8 if k==3 and not intact else k),"Wrong material after contact")
	if k==3:
		check(d.stone==1 and e[3]==int(not intact),"Rock fracture or inventory error")
	if intact:
		check(out_v==0. and grid.positions[0]==grain,"Support moved before failure")
	else:
		var kg:float=[0.,1.55,1.,2.45][k]
		check(out_v>0. and absf(kg*out_v+j)<.0005,"Unbalanced impulse")
		check(11.*vx*vx+kg*out_v*out_v<=11.*speed*speed,"Impact added kinetic energy")
	for i in 12:
		if not packets.is_empty(): break
		await process_frame
	check(packets.size()==1 and packets[0].gpu_tick==1 and packets[0].structure.tick==6 and
		packets[0].structure.exchange==e,"Asynchronous grid and structure data do not match")

func boundary(shape:Vector3i) -> void:
	var a:=Assembly.new()
	a.add_voxel(ORIGIN+Vector3(.65,.35,.55),.2,11.,Vector3(4.,0.,0.))
	var old:=7+shape.x*(5+shape.z*3)
	if not launch(shape,{"structure":a,"positions":PackedInt32Array([old]),"kinds":PackedInt32Array([1])}): return
	world.step(1,{},Vector3.ZERO,false)
	var d:=world.debug_snapshot(PackedInt32Array([old,old+1]))
	check(d.has("initial_pages")== (shape==PAGED),"Unexpected grid backing")
	check(d.probe_cells==PackedInt32Array([0,1]) and d.probe_kinds[1]==1 and d.structure.exchange[4]==1,
		"Failed reservation across X tile edge")
	check(world.export_state().positions==PackedInt32Array([old+1]) and d.sand_mass==1,"Lost grain at tile edge")
	print("Displaced grain across tile boundary ",shape," cells ",d.probe_cells)

func fine_grid() -> void:
	# A 1 cm water cell changing speed by 6 cm/s transfers less than
	# half an ordinary 1/4096 N s unit. It still has to slow the box.
	var a:=Assembly.new()
	a.add_voxel(Vector3(.14,.015,.155),.02,.01,Vector3(.07,0.,0.))
	var grain:=15+DENSE.x*(15+DENSE.z)
	var seed:={"structure":a,"floor_layers":1,"positions":PackedInt32Array([grain]),"kinds":PackedInt32Array([2])}
	if not world.initialize(DENSE,.01,1,seed):
		check(false,world.last_error)
		return
	world.step(1,{},Vector3.ZERO,false)
	var d:=world.debug_snapshot()
	var v:float=d.structure.bodies[8]
	var flow:float=world.export_state().velocities[0]
	print("Centimetre grid vx=",v," water=",flow)
	check(d.structure.exchange[1]==1 and v<.069 and flow>.03 and absf(.01*(v-.07)+.001*flow)<.00001,
		"Small contact lost to fixed-point rounding")

func reverse_strike() -> void:
	# A moving grain strikes one edge of an initially static box.
	var a:=Assembly.new()
	var box:=Compound.new()
	check(box.initialize(ORIGIN+Vector3(.55,.65,.55),Vector3.ZERO,Quaternion.IDENTITY,40.,Vector3.ZERO,
		Vector3(.03,.05,.04)),"Box inertia")
	check(box.hull(PackedVector2Array([Vector2(-.3,-.2),Vector2(.3,-.2),Vector2(.3,.2),Vector2(-.3,.2)]),.25),"Box hull")
	check(box.panel(Vector2i(3,1),Vector2(-.18,0.),Vector2(.18,1.),.1,0.,
		Vector4(80000.,75.,95.,350.),Vector4(2000.,20.,4.,.12)) and a.set_compound(box),"Box panel")
	var grain:=10+DENSE.x*(3+DENSE.z*6)
	if not launch(DENSE,{"structure":a,"positions":PackedInt32Array([grain]),"kinds":PackedInt32Array([1]),
			"velocities":PackedFloat32Array([-12.,0.,0.])}): return
	var initial:=world.debug_structure()
	world.step(4,{},Vector3.ZERO,false)
	var snap:=world.debug_structure()
	var r:PackedFloat32Array=snap.rig
	var middle:=Solver.GridExchange.Structure.sample(initial,snap,.5)
	check(middle.tick==12. and absf(middle.rig[0]-.5*(initial.rig[0]+r[0]))<.00001 and middle.rig[0]!=r[0],
		"Interpolated pose changed source data")
	print("Grid-driven box vx=",r[8]," wy=",r[13]," panel set=",r[Compound.NODE+2]," m")
	check(snap.tick==24 and snap.bodies.is_empty() and snap.chips.is_empty() and snap.spalls.is_empty(),
		"A standalone hull acquired phantom voxels")
	check(snap.exchange[6]>0 and snap.exchange[5]==0 and r[8]<-.1 and r[13]>.1,"No off-centre grid reaction")
	check(r[Compound.NODE+2]>0. and r[Compound.NODE+2]>r[Compound.NODE+10],"Missing localized panel load")

func external_drive() -> void:
	var a:=Assembly.new()
	var box:=Compound.new()
	check(box.initialize(Vector3(0.,.3,0.),Vector3.ZERO,Quaternion.IDENTITY,100.,Vector3.ZERO,Vector3.ONE),"Drive mass")
	check(box.hull(PackedVector2Array([Vector2(-.4,-.1),Vector2(.4,-.1),Vector2(.4,.1),Vector2(-.4,.1)]),.3),"Drive shape")
	check(box.roller(Vector3(0.,-.1,0.),.2,.08,Vector4(200.,20.,1200.,.1),Vector4(.1,.1,30.,60.),
		Vector4(1.,10.,1.,0.)) and a.set_compound(box),"Drive support")
	if not world.initialize(DENSE,.1,1,{"structure":a}):
		check(false,world.last_error)
		return
	var standalone:=Solver.GridExchange.Structure.new()
	root.add_child(standalone)
	check(standalone.initialize(a),"Standalone control fixture")
	var u:=PackedVector3Array([Vector3(.2,6.,0.)])
	var f:=Vector3(50.,0.,0.)
	var t:=Vector3(0.,10.,0.)
	world.step(4,{"controls":u,"force":f,"torque":t},Vector3.ZERO,false)
	standalone.step(24,false,u,f,t)
	var rig:PackedFloat32Array=world.debug_structure().rig
	check(rig==standalone.debug_snapshot().rig and rig[8]>.2 and rig[10]<0. and rig[13]>0.,
		"Driven support or applied load differs across entry points")
	standalone.shutdown()
	standalone.queue_free()

func run() -> void:
	root.add_child(world)
	world.state_updated.connect(func(data:Dictionary): packets.append(data))
	await strike(1,12.,true)
	for k in [1,2,3]: await strike(k,12.)
	await strike(3,4.)
	for shape in [DENSE,PAGED]: boundary(shape)
	fine_grid()
	reverse_strike()
	external_drive()
	world.shutdown()
	if not failed: print("Verified two-way material contacts and isolated compound")
	quit(int(failed))
