extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const H := 0.01
const SMALL_CAP := 4096 * 128 + 1
const MARK := 0x45678901
var failed := false
var span := Vector2i(-1,-1)
var marks := Vector2i.ZERO

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func span_of(sim) -> Vector2i:
	RenderingServer.call_on_render_thread(func() -> void:
		var rd: RenderingDevice = sim._work.rd
		var data := rd.buffer_get_data(sim._work.shared[4]).to_int32_array()
		span = Vector2i(data[33],data[34]) if data.size() >= 35 else Vector2i(-1,-1))
	RenderingServer.force_sync()
	return span

func touch_masks(sim, tail: int, write: bool) -> void:
	# On tick 2 neither water nor stone uses the shared workspace. A canary
	# in round zero distinguishes a skipped group from a fully scanned group
	# whose motion mask merely happened to be zero.
	RenderingServer.call_on_render_thread(func() -> void:
		var rd: RenderingDevice = sim._work.rd
		var scratch: RID = sim._work.workspace
		if write:
			var bytes := PackedInt32Array([MARK]).to_byte_array()
			for g in [0,tail]:
				rd.buffer_update(scratch,(13+g)*4,4,bytes)
		else:
			marks = Vector2i(rd.buffer_get_data(scratch,13*4,4).decode_s32(0),
				rd.buffer_get_data(scratch,(13+tail)*4,4).decode_s32(0)))
	RenderingServer.force_sync()

func melted_water() -> void:
	# The only potential water source is outside the (empty) liquid span.
	# Melting happens after flow, so gravity must pick it up next tick.
	var cell := 4+12*(4+12*4)
	var box := {"boxes":PackedInt32Array([4,4,4,5,5,5,5,0]), "id_count":1}
	# A second, unrelated stone is the only material listed by the hints.
	# Water from the unlisted ice must expand the empty water interval.
	var partial := {"boxes":PackedInt32Array([4,4,4,5,5,5,5,0, 9,1,9,10,2,10,3,1]),"id_count":2}
	for seed in [partial.merged({"counts":{3:1}}), partial.merged({"kind_ranges":{3:Vector2i(1,2)}}),
			box, box.merged({"counts":{5:1}}), box.merged({"kind_ranges":{5:Vector2i(0,1)}}),
			{"positions":PackedInt32Array([cell]),"kinds":PackedInt32Array([5])}]:
		var sim := Solver.new()
		root.add_child(sim)
		if not sim.initialize(Vector3i(12,12,12),0.04,128,seed.merged({"floor_layers":1})):
			check(false,sim.last_error)
			sim.queue_free()
			continue
		sim.step(1,{"spell":2,"cast_active":true,"field_point":Vector3(4.5,4.5,4.5)*0.04,
			"field_radius":0.12,"heat_delta":24.0},Vector3.ZERO,false)
		sim.step(5,{},Vector3.ZERO,false)
		var state := sim.export_state()
		check(state.melted==1 and state.water==1 and state.water_moves==3
			and state.positions[0]==cell-3*144, "Omitted seed metadata stranded meltwater")
		sim.shutdown()
		sim.queue_free()

func sand_prefix() -> void:
	# Exercise one complete group and one partial group. Packing the
	# first ten grains must revoke the complete group's material shortcut.
	var boxes := PackedInt32Array([14,2,8,16,4,10,1,0, 13,2,8,14,3,10,1,8,
			15,8,9,16,9,10,1,10, 32,10,8,40,12,16,1,11, 24,2,24,25,3,25,3,139])
	check(Solver.DeviceWork.fine_sand_prefix(boxes)==139, "Adjacent sand ranges must form one prefix")
	for k in [1,16,18,19,20]:
		var more := boxes.duplicate()
		more.append_array(PackedInt32Array([40,8,8,48,16,16,k,140]))
		check(Solver.DeviceWork.fine_sand_prefix(more)==0, "An external sand source was ignored")

	# The eleventh grain lands on a newly packed body inside the prefix.
	# Compare all four state arrays with material lookups forced on.
	var seed := {"boxes":boxes, "id_count":140, "floor_layers":2}
	var sim := Solver.new()
	var reference := Solver.new()
	for world in [sim,reference]:
		root.add_child(world)
		if not world.initialize(Vector3i(64,40,48),0.04,SMALL_CAP,seed):
			check(false,world.last_error)
			return
	RenderingServer.call_on_render_thread(func() -> void: reference._work.sand_prefix=0)
	var target := Vector3(15,3,9)*0.04
	var cmds := [{}, {"action":"compact","action_id":1,"point":target,"compact_extent":2,"radius":0.15},
			{}, {"action":"release","action_id":2,"point":target,"radius":0.2}, {}]
	for i in cmds.size():
		for world in [sim,reference]:
			world.step([1,1,22,1,8][i],cmds[i],Vector3.ZERO,false)
		var state := sim.export_state()
		var full := reference.export_state()
		check(state.sand==[139,129,129,139,139][i] and state.sand_mass==139, "Unexpected fine sand inventory")
		if i==2:
			check(state.positions[10]==15+64*(9+48*4) and state.velocities[31]==0.0,
				"The falling grain did not come to rest on the packed body")
		for key in ["positions","kinds","velocities","travel"]:
			check(state[key]==full[key], "Sand prefix changed %s at stage %d" % [key,i])
	for world in [sim,reference]:
		world.shutdown()
		world.queue_free()

func nonprefix() -> void:
	# The first block is a single stone resting on the 128-cube below.
	# The sand interval begins one ID into group 16384. After invalidation,
	# workers 0..2 must each process two groups in the same dispatch.
	var grid := Vector3i(128,156,128)
	var area := grid.x*grid.z
	var base := 128*128*128
	var first := base+1
	var grains := 127*3
	var capacity := base+1024
	var seed := {"boxes": PackedInt32Array([
		1,130,1, 2,131,2, 3,0,
		0,2,0, 128,130,128, 3,1,
		0,145,14, 127,146,17, 1,first]),
		"id_count": first+grains, "floor_layers": 2, "editable_floor": true}
	var sim := Solver.new()
	root.add_child(sim)
	if not sim.initialize(grid,H,capacity,seed):
		check(false,sim.last_error)
		sim.queue_free()
		return
	var narrow := Vector2i(16384,16387)
	check(span_of(sim)==narrow, "Wrong rounded non-prefix span %s" % span)
	check(sim._work.integration_workers==16384, "The fixture must test the strided worker path")
	sim.step(1,{},Vector3.ZERO,false)
	check(span_of(sim)==narrow, "An anchored stone should not invalidate the seed range")
	touch_masks(sim,narrow.x,true)
	sim.step(1,{},Vector3.ZERO,false)
	touch_masks(sim,narrow.x,false)
	check(marks==Vector2i(MARK,0), "Skipped and live group canaries were %s" % marks)
	sim.step(6,{},Vector3.ZERO,false)
	var ids := PackedInt32Array([first, first+126, first+127, first+254, first+grains-1])
	var before := sim.debug_particles(ids)
	check(before.size()==ids.size() and span_of(sim)==narrow, "Tail IDs or span changed during free fall")
	for p in before:
		check(p.kind==1 and p.cell/area==142 and is_equal_approx(p.velocity.y,-8.*13./120.),
			"Tail sand %d skipped integration before invalidation" % p.id)
	var target := Vector3(1.5,130.5,1.5)*H
	sim.step(1,{"action":"impact","action_id":1,"point":target,"radius":H,
		"direction":Vector3.UP,"strength":1.0},Vector3.ZERO,false)
	check(span_of(sim)==Vector2i(0,capacity>>7), "The impact did not expand integration in the same tick")
	var hit := sim.debug_particles(PackedInt32Array([0]))
	check(hit.size()==1 and hit[0].kind==8 and hit[0].cell/area>130,
		"An impact outside the seed span must immediately integrate its debris")
	var moved := sim.debug_particles(ids)
	var probes := PackedInt32Array()
	var expected := PackedInt32Array()
	for p in moved:
		check(p.cell/area==141 and is_equal_approx(p.velocity.y,-9.*13./120.),
			"Tail ID %d missed or repeated the strided integration" % p.id)
		probes.append(p.cell)
		expected.append(p.id+1)
	var state := sim.debug_snapshot(probes)
	check(moved.size()==ids.size() and state.sand_mass==grains and state.stone==first
		and state.fractured>0 and state.probe_cells==expected, "Non-prefix occupancy or inventory drift")
	print("nonprefix masks=",marks," narrow=",narrow," expanded=",span," mass=",state.sand_mass)
	sim.shutdown()
	sim.queue_free()

func floating_stone() -> void:
	var grid := Vector3i(32,32,32)
	var sim := Solver.new()
	root.add_child(sim)
	var seed := {"boxes":PackedInt32Array([4,2,4, 5,3,5, 3,0, 17,15,17, 18,16,18, 3,1]),
		"id_count":2,"floor_layers":2,"editable_floor":true}
	if not sim.initialize(grid,H,SMALL_CAP,seed):
		check(false,sim.last_error)
		sim.queue_free()
		return
	check(span_of(sim)==Vector2i.ZERO, "Sand-free seed had a nonempty initial span")
	sim.step(1,{},Vector3.ZERO,false)
	var pair := sim.debug_particles(PackedInt32Array([0,1]))
	check(span_of(sim)==Vector2i(0,4097) and pair.size()==2 and pair[0].kind==3 and pair[1].kind==8
		and is_equal_approx(pair[1].velocity.y,-13./120.), "Initial support loss was not integrated on tick 1")
	sim.step(7,{},Vector3.ZERO,false)
	var stable := 4+32*4+1024*2
	var old := 17+32*17+1024*15
	var state := sim.debug_snapshot(PackedInt32Array([stable,old,old-3*1024]))
	check(state.sand==0 and state.stone==2 and state.fractured==0 and state.probe_cells==PackedInt32Array([1,0,2]),
		"Support loss without a fracture action did not preserve both stone IDs")
	print("support span=",span," probes=",state.probe_cells)
	sim.shutdown()
	sim.queue_free()

func excavated_floor() -> void:
	var sim := Solver.new()
	root.add_child(sim)
	var seed := {"boxes":PackedInt32Array([0,4,0, 16,5,8, 3,0]),
		"id_count":128,"floor_layers":4,"editable_floor":true}
	if not sim.initialize(Vector3i(32,32,32),H,SMALL_CAP,seed):
		check(false,sim.last_error)
		sim.queue_free()
		return
	sim.step(2,{},Vector3.ZERO,false)
	var at := 24+32*24
	var cells := PackedInt32Array([at,at+3*1024])
	var before := sim.debug_snapshot(cells)
	check(span_of(sim)==Vector2i.ZERO and before.probe_cells==PackedInt32Array([-3,-3]),
		"The initial floor-only interval must remain empty")
	sim.step(1,{"action":"impact","action_id":2,"point":Vector3(24.5,3.5,24.5)*H,
		"direction":Vector3.UP,"radius":H,"strength":1.0},Vector3.ZERO,false)
	var after := sim.debug_snapshot(cells)
	check(span_of(sim)==Vector2i(0,4097) and after.floor_detached>0 and after.allocated==128+after.floor_detached
		and after.stone_with_base==before.stone_with_base and after.probe_cells[0]==-3 and after.probe_cells[1]!=-3,
		"Excavation lost bedrock, mass or a newly allocated ID")
	var ids := PackedInt32Array()
	for id in range(128,after.allocated): ids.append(id)
	var emitted := sim.debug_particles(ids)
	var rose := false
	for p in emitted:
		check(p.kind==8 and p.cell>=0, "Invalid excavated floor ID %d" % p.id)
		if p.cell/1024>=4 and p.velocity.y>0.: rose=true
	check(rose and emitted.size()==ids.size(), "The new group did not move during the impact tick")
	sim.step(3,{},Vector3.ZERO,false)
	check(span_of(sim)==Vector2i(0,4097), "Integration narrowed again after the impact ended")
	print("floor span=",span," detached=",after.floor_detached)
	sim.shutdown()
	sim.queue_free()

func run() -> void:
	melted_water()
	sand_prefix()
	nonprefix()
	floating_stone()
	excavated_floor()
	print("span-test passed=",not failed)
	quit(int(failed))
