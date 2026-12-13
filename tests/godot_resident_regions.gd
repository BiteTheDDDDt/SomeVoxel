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
	var a:=Assembly.new()
	a.add_voxel(Vector3(60.,4.,0.),.2,10.,Vector3.UP)
	var seed:={"positions":positions,"kinds":kinds,"structure":a,"floor_columns":columns,
		"regions":PackedVector3Array([Vector3.ZERO,Vector3(100.,0.,0.)]),
		"region_ends":PackedInt32Array([SPLIT,COUNT]),
		"water_loops":[{"first":COUNT-1,"end":COUNT,"source":Vector3(100.95,12.05,20.05),
			"size":Vector3i.ONE,"drain_y":11.,"delay":0.,"velocity":Vector3(0.,-1.,4.)}]}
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
	world.shutdown()
	if not failed: print("Verified standalone Regions isolation, water, rendering and structure clocks")
	quit(int(failed))
