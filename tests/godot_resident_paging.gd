extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const GRID := Vector3i(1296, 648, 1008)
var failed := false
var updates := PackedInt32Array()

func on_packet(state: Dictionary) -> void:
	var stamp := int(state.get("gpu_tick", -1))
	expect(stamp > 0 and state.get("request_tick") == stamp and state.get("inventory_tick") == stamp
		and state.get("draw_tick") == stamp and state.has("water_field_moves")
		and state.allocated == 2 and state.drawn == 2, "Incomplete or stale GPU display packet")
	updates.append(stamp)

func expect(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var solver := Solver.new()
	root.add_child(solver)
	var high := GRID.x * (GRID.z * 420 + 31) + 647
	var other := high + GRID.x * 32
	var seed := {"positions": PackedInt32Array([high, other]), "kinds": PackedInt32Array([1,1]),
		"velocities": PackedFloat32Array([7,0,0,7,0,0]), "floor_layers": 18}
	if not solver.initialize(GRID, 0.01, 19, seed):
		push_error(solver.last_error)
		quit(1)
		return
	var before := solver.debug_snapshot(PackedInt32Array([high, other, 0]))
	expect(before.probe_cells == PackedInt32Array([1,2,-3]) and before.drawn == 2, "High global positions or implicit floor were truncated")
	# Exercise both sides of the query buffer boundary, repeated entries,
	# implicit floor, a missing page, a negative cell and an invalid particle.
	var cells := PackedInt32Array()
	var ids := PackedInt32Array()
	cells.resize(1023)
	cells.fill(high)
	ids.resize(1023)
	ids.fill(-1)
	cells.append_array(PackedInt32Array([other,0,-1,high+320,high,GRID.x*GRID.y*GRID.z]))
	ids.append_array(PackedInt32Array([1,0,2,1]))
	var probes := solver.debug_snapshot(cells)
	expect(probes.probe_cells.count(1) == 1024 and probes.probe_cells.slice(1023) == PackedInt32Array([2,-3,0,0,1,0])
		and probes.probe_kinds.slice(1023) == PackedInt32Array([1,3,0,0,1,0]), "Cross-batch page or material read failed")
	var particles := solver.debug_particles(ids)
	expect(particles.size() == 3 and particles[0].cell == other and particles[1].cell == high
		and particles[2].id == 1 and particles[1].velocity == Vector3(7,0,0), "Particle query order, mask or velocity changed")
	solver.state_updated.connect(on_packet)
	# Deliberately restrict the physically preallocated growth region to one
	# slot. The two particles try to enter distinct, previously empty tiles.
	RenderingServer.call_on_render_thread(func() -> void:
		solver._work.rd.buffer_update(solver._work.shared[3], 6*4, 4, PackedInt32Array([1]).to_byte_array()))
	RenderingServer.force_sync()
	solver.step(1, {}, Vector3.ZERO, false)
	var state := solver.export_state()
	expect(state.occupancy_exhausted and state.initialized == 2 and state.kinds == seed.kinds and state.velocities.size() == 6 and state.travel.size() == 6, "Handoff exported spare IDs or omitted active state")
	var at: PackedInt32Array = state.positions
	var moved := int(at[0] != high) + int(at[1] != other)
	expect(moved == 1 and at[0] >= high and at[1] >= other, "Expected one allocation and one conservatively blocked move")
	var after := solver.debug_snapshot(at)
	expect(after.occupancy_exhausted and after.probe_cells == PackedInt32Array([1,2]) and after.sand == 2, "Exhaustion dropped or duplicated an occupant")
	solver.step(1, {}, Vector3.ZERO, false)
	var fallback_state := solver.export_state()
	expect(fallback_state.occupancy_exhausted and fallback_state.sand == 2, "CPU handoff did not receive the exhaustion feedback and intact mass")
	for frame in RenderingServer.get_rendering_device().get_frame_delay()+4:
		if updates.size() >= 2: break
		await process_frame
	expect(updates == PackedInt32Array([1,2]), "Expected one complete update per submission, received %s" % [updates])
	solver.state_updated.disconnect(on_packet)
	solver.shutdown()
	# A seed that fails on-device must release all state and allow reuse.
	expect(not solver.initialize(GRID, 0.01, 2, {"positions":PackedInt32Array([high,high]),"kinds":seed.kinds}), "Overlapping seeds were accepted")
	expect(not solver.operational and solver.initialize(GRID, 0.01, 2, seed), "Failed initialization blocked a clean retry")
	solver.shutdown()
	var small := Vector3i(64,32,32)
	var source := 10 + small.x*(10 + small.z*10)
	var original := PackedInt32Array([source,source+small.x])
	var pair := {"positions":original,"kinds":seed.kinds,"velocities":PackedFloat32Array([0,0,-2,0,0,2])}
	if not solver.initialize(small,0.04,5,pair):
		push_error(solver.last_error)
		quit(1)
		return
	var launch := {"action":"launch", "action_id":1, "point":Vector3(.42,.42,.44),
		"direction":Vector3.RIGHT, "radius":.12, "strength":1.0}
	solver.step(1,launch,Vector3.ZERO,false)
	var loose := solver.export_state()
	expect(loose.free_launched==2 and loose.packed_mass==0 and not loose.flying and loose.initialized==2
		and loose.kinds==seed.kinds and loose.positions.count(-1)==0 and loose.sand_mass==2,
		"A free release must preserve both independent fine IDs and their exact mass")
	expect(loose.velocities[0]>5.0 and loose.velocities[3]>5.0 and loose.velocities[2]<-1.0 and loose.velocities[5]>1.0,
		"Free release discarded the individual grains' pre-existing transverse speeds")
	solver.step(2,{},Vector3.ZERO,false)
	var flown := solver.export_state()
	var ends: PackedInt32Array=flown.positions
	var p0 := Vector3i(ends[0]%small.x,ends[0]/(small.x*small.z),(ends[0]/small.x)%small.z)
	var p1 := Vector3i(ends[1]%small.x,ends[1]/(small.x*small.z),(ends[1]/small.x)%small.z)
	expect(p0.x>10 and p1.x>10 and p1.z-p0.z>=3 and solver.debug_snapshot(ends).probe_cells==PackedInt32Array([1,2]),
		"The independent loose trajectories disagree with the authoritative grid")
	solver.shutdown()
	# A sparse pair has insufficient mass to make a real pressure-formed
	# 2x2x2 grain. Rejecting the command must leave both loose IDs intact.
	if not solver.initialize(small,.04,5,pair):
		push_error(solver.last_error)
		quit(1)
		return
	var compact := {"action":"compact","action_id":1,"point":launch.point,"radius":launch.radius,"compact_extent":2}
	solver.step(1,compact,Vector3.ZERO,false)
	var refused := solver.export_state()
	expect(refused.packed_mass==0 and refused.positions.count(-1)==0 and refused.kinds==seed.kinds,
		"An underfilled shape became a hidden-donor point projectile")
	solver.shutdown()
	var sources := PackedInt32Array()
	for y in 2:
		for z in 2:
			for x in 2: sources.append(source+x+small.x*(z+small.z*y))
	sources.append(source-1)
	sources.append(source-1+small.x)
	var materials := PackedInt32Array()
	materials.resize(10)
	materials.fill(1)
	if not solver.initialize(small,.04,13,{"positions":sources,"kinds":materials}):
		push_error(solver.last_error)
		quit(1)
		return
	solver.step(1,compact,Vector3.ZERO,false)
	var packed := solver.export_state()
	expect(packed.packed_mass==10 and not packed.flying and packed.sand_mass==10,"Explicit compaction lost mass before launch")
	launch.action_id=2
	solver.step(1,launch,Vector3.ZERO,false)
	var flying := solver.export_state()
	expect(flying.flying and flying.initialized==10 and flying.packed_mass==10 and flying.positions.count(-1)==9
		and flying.kinds.count(22)==1 and flying.sand_mass==10,"Flying handoff lost its packed root or reserved donors")
	var root_id := int(flying.packed_id)
	if root_id >= 0:
		var member := (root_id+1)%10
		var queried := solver.debug_particles(PackedInt32Array([root_id,member]))
		expect(queried.size()==2 and queried[0].extent==2 and queried[1].cell==-1 and queried[1].position==Vector3.INF,
			"Particle queries lost the coarse extent or a valid hidden donor")
		var v := Vector3(flying.velocities[3*root_id],flying.velocities[3*root_id+1],flying.velocities[3*root_id+2])
		expect(v == flying.packed_velocity and v.x > 14.0, "Handoff missed the flying root's impulse")
	else:
		expect(false, "Flying handoff is missing its root ID")
	solver.shutdown()
	print("resident_paging passed=", not failed, " high=", high, " blocked_particles=", 2-moved,
		" loose destinations=",p0,",",p1," packed mass=",flying.packed_mass)
	quit(1 if failed else 0)
