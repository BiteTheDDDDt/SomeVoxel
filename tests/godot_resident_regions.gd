extends SceneTree
## Runs from the standalone Regions installation without the general world.
const Regions=preload("res://addons/somevoxel/gpu/resident/regions.gd")
const Assembly=preload("res://addons/somevoxel/gpu/resident/solid_assembly.gd")
const GRID:=Vector3i(512,1024,512)
const AREA:=GRID.x*GRID.z
const COUNT:=131072
const SPLIT:=65539
var failed:=false

func _initialize() -> void:
	run.call_deferred()

func check(ok:bool,reason:String) -> void:
	if ok: return
	push_error(reason)
	failed=true

func run() -> void:
	var world:=Regions.new()
	root.add_child(world)
	check(not world.initialize(GRID,.1,1,{"positions":PackedInt32Array([0]),"kinds":PackedInt32Array([2])}),
		"Regions accepted an unbounded world")
	var columns:=PackedInt32Array()
	columns.resize(AREA)
	columns.fill(1)
	for x in GRID.x: columns[x+255*GRID.x]=GRID.y
	var positions:=PackedInt32Array()
	var kinds:=PackedInt32Array()
	positions.resize(COUNT)
	kinds.resize(COUNT)
	for id in COUNT:
		var i:=id if id<SPLIT else id-SPLIT
		var z:=32+i/384+(0 if id<SPLIT else 256)
		positions[id]=32+i%384+GRID.x*z+AREA*100
		kinds[id]=1 if id<SPLIT else 2
	# A three-grain tower, an unsupported grain overhead and one grain
	# that leaves the floor on the first active step.
	var tower:=8+8*GRID.x
	for y in range(1,4): positions[y-1]=tower+y*AREA
	positions[3]=tower+18*AREA
	positions[4]=tower+1+GRID.x+AREA
	var velocities:=PackedFloat32Array()
	velocities.resize(3*COUNT)
	velocities[4*3+1]=18.
	var a:=Assembly.new()
	# Outside the particle domain the terrain sampler clamps to the last
	# vertex. Only terrain support can arrest this falling voxel.
	a.add_voxel(Vector3(60.,1.32,60.),.2,10.)
	check(a.set_terrain(Vector2(-2.15,2.85),.1,Vector2i(2,2),PackedFloat32Array([
		1.45,.9,.02,.8, 1.105,.7,.04,.8, 1.105,.6,.06,.9, 1.2,1.,0.,.9]),true),
		"Invalid test terrain")
	var seed:={"positions":positions,"kinds":kinds,"structure":a,"floor_columns":columns,
		"regions":PackedVector3Array([Vector3(-3.,1.,2.),Vector3(100.,0.,0.)]),
		"grid_origin":Vector3(-1.,-2.,1.),"velocities":velocities,
		"region_ends":PackedInt32Array([SPLIT,COUNT]),
		"water_loops":[{"first":COUNT-1,"end":COUNT,"source":Vector3(100.95,12.05,20.05),
			"size":Vector3i.ONE,"drain_y":11.,"delay":0.,"velocity":Vector3(0.,-1.,4.)}]}
	for mask in [-1,2,4,65536]:
		seed.sand_surface_mask=mask
		check(not world.initialize(GRID,.1,COUNT,seed),"Invalid sand surface mask accepted")
	seed.sand_surface_mask=1
	if not world.initialize(GRID,.1,COUNT,seed):
		check(false,world.last_error)
		quit(1)
		return
	var before:=world.export_state()
	var cmd:={"active_regions":0,"body":Vector3(3.25,10.,3.25),"action":"impact","action_id":1,
		"point":Vector3(3.25,10.05,3.25),"form_style":1,"form_point":Vector3(3.25,10.05,3.25)}
	world.step(4,cmd,Vector3.ZERO,false)
	var asleep:=world.export_state()
	check(asleep.positions==before.positions and asleep.velocities==before.velocities and
		asleep.travel==before.travel and asleep.gpu_tick==4,"Global command or circulation touched a sleeping bed")
	cmd.active_regions=2
	world.step(1,cmd,Vector3.ZERO,false)
	var flowing:=world.export_state()
	var nozzle:=9+456*GRID.x+120*AREA
	check(flowing.positions.slice(0,SPLIT)==positions.slice(0,SPLIT) and flowing.positions[SPLIT]<positions[SPLIT],
		"An unaligned interval missed the water sweep or woke nearby sand")
	check(flowing.positions[-1]==nozzle and flowing.velocities[-1]==4. and flowing.kinds==kinds,
		"Standalone recirculation lost its stable ID or launch velocity")
	var state:=world.debug_snapshot(PackedInt32Array([nozzle,positions[0]]))
	check(state.probe_cells==PackedInt32Array([COUNT,1]) and not state.occupancy_exhausted,
		"Region occupancy diverged from its particle state")
	check(state.gpu_tick==5 and state.structure.tick==30 and state.drawn>0,
		"Region, structure and draw clocks diverged")
	check(world.debug_structure().terrain==a.terrain,"Sleeping sand changed the initial terrain")
	cmd.active_regions=1
	world.step(1,cmd,Vector3.ZERO,false)
	var surface:PackedFloat32Array=world.debug_structure().terrain
	check(is_equal_approx(surface[8],1.4) and is_equal_approx(surface[20],1.1),
		"Sand support did not stop at the first gap or expose the cleared floor")
	check(surface.slice(9,20)==a.terrain.slice(9,20) and surface.slice(21)==a.terrain.slice(21),
		"Sampling changed bare ground or non-height channels")
	world.step(20,cmd,Vector3.ZERO,false)
	var settled:=world.debug_structure()
	var eroded:PackedFloat32Array=settled.terrain
	check(eroded[8]<surface[8] and eroded[8]>=1.1,"Terrain retained a collapsed sand tower")
	check(absf(settled.bodies[1]-1.2)<.03,"Rigid contact did not follow the exposed floor")
	cmd.active_regions=0
	world.step(1,cmd,Vector3.ZERO,false)
	check(world.debug_structure().terrain==eroded,"Sleeping sand lost its live height")
	check(not settled.has("kinematic_impulses") and settled.exchange.size()==16,"Legacy packet changed")
	world.shutdown()
	await test_boxes(world,seed)
	world.shutdown()
	if not failed: print("Verified standalone Regions isolation, water, live sand support, box impulses and structure clocks")
	quit(int(failed))

func test_boxes(world:Regions,seed:Dictionary) -> void:
	# Two isolated parcels, initially beyond the first step's sweep. Using
	# the last of 64 slots also tests packet size and the dispatch boundary.
	seed.positions[5]=40+16*GRID.x+8*AREA
	seed.positions[SPLIT]=40+272*GRID.x+8*AREA
	for count in [-1,65,1.5]:
		seed.kinematic_count=count
		check(not world.initialize(GRID,.1,COUNT,seed),"Invalid external collider count accepted")
	seed.kinematic_count=64
	if not world.initialize(GRID,.1,COUNT,seed):
		check(false,world.last_error)
		return
	var boxes:=PackedVector4Array()
	boxes.resize(4*64)
	boxes[0]=Vector4(.55,1.85,3.65,.01)
	boxes[252]=Vector4(103.55,.45,1.65,.01)
	for k in [0,252]:
		boxes[k+1]=Vector4(0.,0.,0.,1.)
		boxes[k+2]=Vector4(12.,0.,0.,0.)
		boxes[k+3]=Vector4(.13,.15,.12,0.)
	# Water can fall a full cell on each gravity sweep.
	boxes[255]=Vector4(.13,.44,.12,0.)
	var cmd:={"active_regions":0,"kinematics":boxes}
	world.step(5,cmd,Vector3.ZERO,false)
	var empty:=PackedVector3Array()
	empty.resize(64)
	check(world.debug_structure(false).kinematic_impulses==empty,"Sleeping bed loaded a box")
	cmd.active_regions=1
	world.step(5,cmd,Vector3.ZERO,false)
	var first:PackedVector3Array=world.debug_structure(false).kinematic_impulses
	check(first[0].x< -1. and first[63]==Vector3.ZERO,"Sand sweep or region mask failed")
	cmd.active_regions=2
	world.step(5,cmd,Vector3.ZERO,false)
	var snap:=world.debug_structure(false)
	var total:PackedVector3Array=snap.kinematic_impulses
	check(total[0]==first[0] and total[63].x< -1. and total.count(Vector3.ZERO)==62,
		"Water did not load the last box or another impulse was overwritten")
	var media:=world.export_state()
	# Parcels weigh 1.55 kg and 1 kg. Allow a tick of water damping.
	check(absf(1.55*media.velocities[15]+total[0].x)<.1 and
		absf(media.velocities[3*SPLIT]+total[63].x)<.1,"Box and parcel impulses did not balance")
	check(snap.exchange.size()==16 and snap.exchange[6]==0 and snap.exchange[13]==0 and snap.exchange[14]==0,
		"Box contact corrupted the principal carrier counters")
	for i in 32:
		await process_frame
		if world.latest_state.get("gpu_tick",0)>=15: break
	check(world.latest_state.get("structure",{}).get("kinematic_impulses",empty)==total,
		"Asynchronous box feedback diverged from the synchronous packet")
	# Move onto fresh material and then disable both records.
	boxes[0]=Vector4(.28,11.05,5.25,0.)
	boxes[252]=Vector4(103.28,10.05,3.25,0.)
	cmd.kinematics=boxes
	cmd.active_regions=3
	world.step(2,cmd,Vector3.ZERO,false)
	world.step(2,{"active_regions":3},Vector3.ZERO,false)
	check(world.debug_structure(false).kinematic_impulses==total,"Disabled box generated a load")
