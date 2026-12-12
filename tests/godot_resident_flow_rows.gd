extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const GRID := Vector3i(1024,257,1024)
const H := 0.01
const WATER := 131*32*64
const STONE := 130*64+1
const CAPACITY := 2+WATER+STONE+16
const MARK := 0x13579
var failed := false
var previous := PackedByteArray()
var flag_offset := 0

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func pool_seed() -> Dictionary:
	# The water starts at a nonzero ID and has a partial final X workgroup.
	# Its east edge lacks a floor tile. The sides open into empty sparse pages.
	return {"boxes":PackedInt32Array([
		28,35,26, 29,36,27, 1,0,
		32,37,45, 33,38,46, 1,1,
		16,3,16, 147,35,80, 2,2,
		16,2,16, 146,3,80, 3,2+WATER,
		15,15,48, 16,16,49, 3,2+WATER+STONE-1]),
		"id_count":2+WATER+STONE, "floor_layers":2}

func configure(sim, full: bool) -> void:
	var w = sim._work
	var rd: RenderingDevice = w.rd
	# Isolate the three flow sweeps from independent, contended pressure
	# transfers. The pressure solver has its own connectivity regression.
	w.hydraulics.period = 48
	if full:
		w.interaction.water_start = 0
		w.interaction.water_end = CAPACITY
	else:
		check(w.interaction.water_rows.x == 131, "Missing row fixture")
		flag_offset = rd.buffer_get_data(w.interaction.scratch).size()-128
	# Exchange only two water IDs across unrelated rows and tiles. Positions
	# and occupancy agree, but their interpolation origins still need reset.
	var ids := PackedInt32Array([2+11+131*(9+64*15), 2+97+131*(31+64*24)])
	var header := rd.buffer_get_data(w.shared[3],0,32).to_int32_array()
	for i in 2:
		var p := rd.buffer_get_data(w.shared[5],4*ids[i],4).decode_s32(0)
		var x := p%GRID.x
		var y := p/(GRID.x*GRID.z)
		var z := p/GRID.x%GRID.z
		var key := (x>>3)+header[0]*((z>>3)+header[1]*(y>>3))
		var tile := rd.buffer_get_data(w.shared[3],4*(8+key),4).decode_s32(0)
		var slot := header[4]+512*(tile-1)+(x&7)+8*(z&7)+64*(y&7)
		var other := ids[1-i]
		rd.buffer_update(w.shared[0],4*other,4,PackedInt32Array([p]).to_byte_array())
		rd.buffer_update(w.shared[3],4*slot,4,PackedInt32Array([other+1]).to_byte_array())

func command(tick: int) -> Dictionary:
	match tick:
		3:
			return {"action":"impact", "action_id":1, "point":Vector3(15.5,15.5,48.5)*H,
				"direction":Vector3.LEFT, "radius":0.012, "strength":0.2}
		6:
			return {"pull_mask":Solver.ELEMENTS.Pull.WATER, "field_active":true, "field_point":Vector3(87.5,34.5,45.5)*H,
				"field_radius":H}
		24:
			return {"pull_mask":Solver.ELEMENTS.Pull.WATER, "field_active":true, "condense":true, "field_strength":0.1,
				"field_point":Vector3(177.5,58.5,22.5)*H, "field_radius":H}
	return {}

func sample(sim, tick: int, full: bool) -> Dictionary:
	var w = sim._work
	if not full:
		RenderingServer.call_on_render_thread(func() -> void:
			w.rd.buffer_update(w.interaction.scratch,flag_offset,4,PackedInt32Array([MARK]).to_byte_array()))
	sim.step(1,command(tick),Vector3.ZERO,false)
	var state: Dictionary = sim.export_state()
	RenderingServer.call_on_render_thread(func() -> void:
		previous = w.rd.buffer_get_data(w.shared[5],0,state.allocated*4)
		if not full:
			var flag: int = w.rd.buffer_get_data(w.interaction.scratch,flag_offset,4).decode_s32(0)
			var enabled := tick != 6 and tick < 24
			check((flag in [0,1]) if enabled else (flag == MARK), "Unexpected row path at tick %d" % tick))
	RenderingServer.force_sync()
	state["previous"] = previous
	return state

func check_phase_change() -> void:
	# A nonzero water interval starts out full, then loses and regains
	# the airborne droplet. No other water can fill the hole in its ID span.
	var sim := Solver.new()
	root.add_child(sim)
	var boxes := PackedInt32Array([16,1,16,17,2,17,3,0, 3,29,3,4,30,4,2,1, 20,1,20,21,2,21,2,2])
	if not sim.initialize(Vector3i(48,48,48),.04,256,{"boxes":boxes,"id_count":3,"floor_layers":1}):
		check(false,sim.last_error)
		sim.queue_free()
		return
	var cold := {"field_active":true,"field_point":Vector3(3.5,28.5,3.5)*.04,
		"field_radius":.07,"heat_delta":-90.0}
	sim.step(1,cold,Vector3.ZERO,false)
	var frozen := sim.export_state()
	check(frozen.ice==1 and frozen.water==1 and frozen.kinds[1]==5,"Airborne droplet did not freeze")
	sim.step(1,{},Vector3.ZERO,false)
	var still := sim.export_state()
	check(still.water_moves==frozen.water_moves and still.positions[1]==frozen.positions[1],
		"Water sweeps moved ice after the interval stopped being pure")
	cold.heat_delta=84.0
	sim.step(1,cold,Vector3.ZERO,false)
	var thawed := sim.export_state()
	check(thawed.water==2 and thawed.ice==0 and thawed.kinds[1]==2,"Airborne droplet did not melt")
	sim.step(1,{},Vector3.ZERO,false)
	var dropped := sim.export_state()
	check(dropped.water_moves>thawed.water_moves and dropped.positions[1]<thawed.positions[1],
		"Thawed droplet failed to resume gravity")
	sim.shutdown()
	sim.queue_free()

func run() -> void:
	check_phase_change()
	var local := Solver.new()
	var full := Solver.new()
	for sim in [local,full]:
		root.add_child(sim)
		if not sim.initialize(GRID,H,CAPACITY,pool_seed()):
			check(false,sim.last_error)
			break
		RenderingServer.call_on_render_thread(configure.bind(sim,sim==full))
		RenderingServer.force_sync()
	for tick in range(1,27):
		if failed: break
		var a := sample(local,tick,false)
		var b := sample(full,tick,true)
		for key in ["positions","previous","kinds","velocities","travel","water_moves","sand_water_swaps",
				"water_volume","sand_mass","allocated","fractured"]:
			check(a[key]==b[key], "Row sweep changed %s at tick %d" % [key,tick])
		check(a.sand_mass==2 and a.water_volume==WATER+int(tick>=24) and not a.occupancy_exhausted,
			"Water/sand inventory or page allocation failed at tick %d" % tick)
		if tick==1:
			check(a.sand_water_swaps>0 and a.water_moves>0,"Missing sand swap or open-bottom drainage")
		if tick==3: check(a.fractured==1,"Local impact failed to break the side stone")
		if tick==26:
			check(a.positions[2+WATER+STONE]/(GRID.x*GRID.z)<58,"Condensed water was excluded from gravity")
	for sim in [local,full]:
		sim.shutdown()
		sim.queue_free()
	print("Resident paged water row equivalence: ",not failed)
	quit(int(failed))
