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

func floor_columns() -> void:
	# Odd footprint forces padding before the X-fastest column table.
	var shape:=Vector3i(2049,128,1025)
	var area:=shape.x*shape.z
	var base:=7+5*shape.x
	var old:=base+3*area
	var columns:=PackedInt32Array()
	columns.resize(DENSE.x*DENSE.z)
	check(not world.initialize(DENSE,.1,1,{"floor_columns":columns}),"Dense grid accepted a column floor")
	check(not world.initialize(shape,.1,1,{"floor_columns":columns}),"Accepted too few floor columns")
	check(not world.initialize(shape,.1,1,{"floor_columns":[0]}),"Accepted unpacked floor columns")
	columns.resize(area)
	for h in [-1,shape.y+1]:
		columns[area-1]=h
		check(not world.initialize(shape,.1,1,{"floor_columns":columns}),"Accepted column height %d"%h)
	columns[area-1]=1
	for dz in range(-1,2):
		columns[base+dz*shape.x]=3
		columns[base+dz*shape.x-1]=3
	columns[base+1]=shape.y
	check(not world.initialize(shape,.1,1,{"floor_columns":columns,"floor_layers":1}),"Mixed uniform and column floors")
	check(not world.initialize(shape,.1,1,{"floor_columns":columns,"editable_floor":false}),"Mixed editable and column layouts")
	check(not world.initialize(shape,.1,1,{"floor_columns":columns,"positions":PackedInt32Array([old-area]),
		"kinds":PackedInt32Array([1])}),"Seed occupied a column")
	check(not world.initialize(shape,.1,1,{"floor_columns":columns,"boxes":PackedInt32Array([7,2,5,8,3,6,1,0]),
		"id_count":1}),"Box seed occupied a column")

	# Same kick as boundary(), now blocked by a full-height neighbour.
	var a:=Assembly.new()
	a.add_voxel(ORIGIN+Vector3(.65,.35,.55),.2,11.,Vector3(4.,0.,0.))
	if not launch(shape,{"structure":a,"floor_columns":columns,"positions":PackedInt32Array([old]),
			"kinds":PackedInt32Array([1])}): return
	world.step(1,{},Vector3.ZERO,false)
	var d:=world.debug_snapshot(PackedInt32Array([old-area,old,old+area,old+1,base+1+(shape.y-1)*area,
		base+2,area-1,2*area-1]))
	check(d.probe_cells==PackedInt32Array([-3,1,0,-3,-3,0,-3,0]),"Column boundary mismatch %s"%str(d.probe_cells))
	check(d.structure.exchange[4]==0 and d.structure.exchange[5]==1 and d.sand_mass==1 and
		d.initial_pages==1 and not d.occupancy_exhausted,"Blocked displacement allocated a page or lost a grain")

	# Drop from a box seed across the Y tile edge, then recycle the pool.
	if not world.initialize(shape,.1,1,{"floor_columns":columns,"boxes":PackedInt32Array([7,8,5,8,9,6,1,0]),
			"id_count":1}):
		check(false,world.last_error)
		return
	world.step(65,{},Vector3.ZERO,false)
	d=world.debug_snapshot(PackedInt32Array([old-area,old,base+8*area,area-1]))
	check(d.probe_cells==PackedInt32Array([-3,1,0,-3]) and d.sand_mass==1 and not d.occupancy_exhausted,
		"Column support changed across page recycling %s"%str(d.probe_cells))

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
	var powered:=PackedVector4Array([Vector4(.2,6.,0.,4.)])
	world.step(2,{"controls":powered},Vector3.ZERO,false)
	standalone.step(12,false,powered)
	rig=world.debug_structure().rig
	check(rig==standalone.debug_snapshot().rig and rig[Compound.ROLL+2]==4. and rig[Compound.ROLL]>4.,
		"Coupled and standalone tread overspeed disagree")
	standalone.shutdown()
	standalone.queue_free()

# Use the second slab of a paged world. A displaced local grain must
# react on the roller in world space, never on the first (empty) slab.
func region_roller(kind:int) -> void:
	var shape:=Vector3i(1024,512,512)
	var floor_map:=PackedInt32Array()
	floor_map.resize(shape.x*shape.z)
	for i in shape.x: floor_map[i+255*shape.x]=shape.y
	var a:=Assembly.new()
	var mat:=PackedFloat32Array([0.,0.,0.,1.])
	var terrain:=PackedFloat32Array()
	for i in 4: terrain.append_array(mat)
	check(a.set_terrain(Vector2.ZERO,200.,Vector2i(2,2),terrain,true),"Coupled surface")
	var box:=Compound.new()
	var base:=Vector3(100.,0.,37.)
	check(box.initialize(base+Vector3(.50,.3,.55),Vector3(9.,0.,0.),Quaternion.IDENTITY,100.,Vector3.ZERO,Vector3.ONE),"Mapped roller")
	check(box.hull(PackedVector2Array([Vector2(-.13,-.04),Vector2(.13,-.04),Vector2(.13,.1),Vector2(-.13,.1)]),.17),"Mapped hull")
	check(box.roller(Vector3(0.,-.1,0.),.2,.08,Vector4(200.,20.,1200.,.1),Vector4(.1,.1,30.,60.),
		Vector4(1.,10.,1.,0.)) and a.set_compound(box),"Mapped support")
	var cell:=6+shape.x*(256+5)
	var seed:={"regions":PackedVector3Array([Vector3.ZERO,base]),"floor_columns":floor_map,
		"structure":a,"positions":PackedInt32Array([cell]),"kinds":PackedInt32Array([kind])}
	if not world.initialize(shape,.1,1,seed):
		check(false,world.last_error)
		return
	world.step(1,{},Vector3.ZERO,false)
	var packet:=world.debug_structure()
	var material:=world.export_state()
	check(packet.exchange[12+kind]==1 and packet.exchange[15]>0 and packet.rig[8]<9. and material.velocities[0]>0.,
		"Material and roller did not exchange momentum in the second region")
	check((packet.rig[Compound.PATCH+2]>.06)==(kind==2),"Wet contact did not follow the actual material")

func region_activation() -> void:
	# Every boundary cuts through a workgroup. Repeating each material
	# distinguishes a slab mask from a material mask or one broad ID span.
	const SHAPE:=Vector3i(512,1024,512)
	const COUNT:=131073
	var ends:=PackedInt32Array([32765,65539,98299,COUNT])
	var origins:=PackedVector3Array()
	var columns:=PackedInt32Array()
	var positions:=PackedInt32Array()
	var kinds:=PackedInt32Array()
	var velocities:=PackedFloat32Array()
	columns.resize(SHAPE.x*SHAPE.z)
	columns.fill(1)
	positions.resize(COUNT)
	kinds.resize(COUNT)
	velocities.resize(COUNT*3)
	var first:=0
	for r in ends.size():
		origins.append(Vector3(64.*r,0.,0.))
		var z:=r*(SHAPE.z/ends.size())
		if r>0:
			for x in SHAPE.x: columns[x+(z-1)*SHAPE.x]=SHAPE.y
		for id in range(first,ends[r]):
			var i:=id-first
			positions[id]=32+i%384+SHAPE.x*(z+16+i/384+SHAPE.z*104)
			kinds[id]=1+r%2
			velocities[3*id+1]=-3.
		first=ends[r]
	# This box rises through the first sleeping water sheet and clears it
	# before activation. A gather ignoring the mask would give it a kick.
	var a:=Assembly.new()
	a.add_voxel(origins[1]+Vector3(3.25,10.27,1.65),.2,11.,Vector3(0.,6.,0.))
	var small:={"regions":origins,"floor_columns":columns,"structure":a,"region_ends":PackedInt32Array([1,2,3,4]),
		"positions":PackedInt32Array([positions[0],positions[ends[0]],positions[ends[1]],positions[ends[2]]]),
		"kinds":PackedInt32Array([1,2,1,2])}
	check(not world.initialize(SHAPE,.1,4,small),"Accepted region scheduling below the worklist threshold")
	var seed:={"regions":origins,"floor_columns":columns,"structure":a,
		"positions":positions,"kinds":kinds,"velocities":velocities}
	for bad in [[32765,65539,COUNT],[0,65539,98299,COUNT],[32765,32765,98299,COUNT],
			[32765,65539,65538,COUNT],[32765,65539,98299,COUNT-1],[32765,65539,98299,COUNT+1]]:
		seed.region_ends=PackedInt32Array(bad)
		check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted invalid region ends %s"%str(bad))
	seed.region_ends=ends
	var wrong:=positions.duplicate()
	wrong[0]=positions[ends[1]]
	wrong[ends[1]]=positions[0]
	seed.positions=wrong
	check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted swapped IDs in same-material slabs")
	seed.positions=positions
	var mixed:=kinds.duplicate()
	mixed[ends[0]-1]=2
	seed.kinds=mixed
	check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted mixed materials in a region")
	for i in ends[0]: mixed[i]=3
	seed.kinds=mixed
	check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted a region containing only stone")
	seed.kinds=kinds
	# Two adjacent IDs in the fourth slab compete for one outlet. Adjacent
	# water outside that range must continue falling without being pumped.
	var pump:=ends[2]+66
	var nozzle:=50+SHAPE.x*(3*128+115+SHAPE.z*108)
	var flow:={"first":pump,"end":pump+2,"size":Vector3i.ONE,"source":origins[3]+Vector3(5.05,10.85,11.55),
		"velocity":Vector3(0.,-5.2,-9.3),"drain_y":10.5,"delay":.038}
	for patch in [{"first":0,"end":1},{"end":COUNT+1},{"first":ends[1]-1},{"drain_y":11.},
			{"source":Vector3.ZERO},{"spread":Vector3(-1.,0.,0.)},{"size":Vector3i.ZERO}]:
		seed.water_loops=[flow.merged(patch,true)]
		check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted invalid water loop %s"%str(patch))
	seed.water_loops=[flow,flow]
	check(not world.initialize(SHAPE,.1,COUNT,seed),"Accepted overlapping water loops")
	seed.water_loops=[flow]
	if not world.initialize(SHAPE,.1,COUNT,seed):
		check(false,world.last_error)
		return
	var before:=world.export_state()
	var height:float=a.bodies[1]
	for mask:int in [9,0,2,4,9,-1]:
		var commands:={"active_regions":mask}
		if mask<0: commands.clear()
		# A stale controller packet must never reach a sealed inventory,
		# even with zero or several active reservoirs in one tick.
		if mask in [0,-1]:
			commands.merge({"body":Vector3(3.25,9.8,1.65),"action":"impact","action_id":world.tick+1,
				"point":Vector3(3.25,10.45,1.65),"form_style":1,"form_point":Vector3(3.25,10.45,1.65)})
		world.step(6,commands,Vector3.ZERO,false)
		var after:=world.export_state()
		var label:="Region mask %d at tick %d: "%[mask,world.tick]
		check(not after.body_active and after.action_id==0 and after.form_count==0,
			label+"global commands leaked into isolated material")
		check(after.kinds==kinds and not after.occupancy_exhausted,label+"inventory or page failure")
		var probes:=PackedInt32Array()
		var expected:=PackedInt32Array()
		if world.tick==6:
			var winner:=pump if after.positions[pump]==nozzle else pump+1
			var waiting:=pump+int(winner==pump)
			check(after.positions[winner]==nozzle and after.positions[waiting]==after.positions[waiting-2]+2,
				label+"outlet missed its delay, overwrote the second ID or drained unrelated water")
			check(after.velocities.slice(winner*3,winner*3+3)==PackedFloat32Array([0.,-5.2,-9.3]) and
				after.travel.slice(winner*3,winner*3+3)==PackedFloat32Array([0.,0.,0.]),
				label+"outlet retained an old velocity or fractional movement")
			probes.append(after.positions[winner-2]+2)
			expected.append(0)
		for id in range(pump,pump+2):
			probes.append(after.positions[id])
			expected.append(id+1)
			if world.tick==30:
				check(after.positions[id]/(SHAPE.x*SHAPE.z)>104,label+"blocked water did not retry")
		first=0
		for r in ends.size():
			var end:=ends[r]
			var active:=(mask & (1<<r))!=0
			if not active:
				check(before.positions.slice(first,end)==after.positions.slice(first,end) and
					before.velocities.slice(first*3,end*3)==after.velocities.slice(first*3,end*3) and
					before.travel.slice(first*3,end*3)==after.travel.slice(first*3,end*3),
					label+"sleeping region %d changed"%r)
			for id:int in [first,end-1]:
				var old:int=before.positions[id]
				var cell:int=after.positions[id]
				if active:
					check(cell<old and (old-cell)%(SHAPE.x*SHAPE.z)==0,label+"ID %d did not fall in its column"%id)
					probes.append(old)
					expected.append(0)
				probes.append(cell)
				expected.append(id+1)
			first=end
		var state:=world.debug_snapshot(probes)
		check(state.gpu_tick==world.tick,label+"stale feedback clock during sleep")
		check(state.probe_cells==expected,label+"lost, duplicated or aliased occupancy")
		check(state.structure.tick==world.tick*6 and state.structure.bodies[1]>height and
			state.structure.exchange[5]==0,label+"structure stalled or touched a sleeping region")
		height=state.structure.bodies[1]
		before=after
	# A second descent and return must work even after the intervening sleep.
	world.step(6,{"active_regions":8},Vector3.ZERO,false)
	var cycled:=world.export_state()
	check(cycled.kinds==kinds and not cycled.occupancy_exhausted,"Water loop inventory or page failure")
	for id in range(pump,pump+2):
		var level:int=cycled.positions[id]/(SHAPE.x*SHAPE.z)
		check(before.positions[id]/(SHAPE.x*SHAPE.z)<=104 and level>104 and cycled.velocities[3*id+2]<-2.,
			"Water ID %d did not complete its second descent and return to the outlet, y=%d"%[id,level])

func run() -> void:
	root.add_child(world)
	world.state_updated.connect(func(data:Dictionary): packets.append(data))
	await strike(1,12.,true)
	for k in [1,2,3]: await strike(k,12.)
	await strike(3,4.)
	for shape in [DENSE,PAGED]: boundary(shape)
	floor_columns()
	fine_grid()
	reverse_strike()
	external_drive()
	for k in [1,2]: region_roller(k)
	region_activation()
	world.shutdown()
	if not failed: print("Verified two-way material contacts and isolated compound")
	quit(int(failed))
