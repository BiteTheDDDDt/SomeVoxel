extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SHAPE := Vector3i(48,48,48)
const H := 0.045
const LIVE := 42823 # Base (6,18,28) plus 1
const OLD := 23335 # Base (6,10,6) plus 1
const SLOT := 2467 # Both even candidates have this initial slot.
const START := 66
var rows := PackedByteArray()
var reused := PackedByteArray()

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var sim := Solver.new()
	root.add_child(sim)
	var cells := PackedInt32Array()
	cells.resize(SHAPE.x*SHAPE.y*SHAPE.z)
	cells[LIVE] = -3 # Support the active candidate on its +X face.
	cells[OLD] = -3
	var seed := {"positions":PackedInt32Array([LIVE-1,OLD-1]),"kinds":PackedInt32Array([1,1]),"static_cells":cells}
	if not sim.initialize(SHAPE,H,2,seed):
		push_error(sim.last_error)
		quit(1)
		return
	var focus := Vector3(9.25,18.5,28.5)*H
	RenderingServer.call_on_render_thread(func() -> void:
		var rd: RenderingDevice = sim._work.rd
		var mixed = sim._work.mixed
		var prior := PackedInt32Array([OLD,0,1,0, LIVE,0,119,127]).to_byte_array()
		prior.encode_float(20,30000.)
		var offset := (START+4*SLOT)*4
		rd.buffer_update(mixed.pressure_history,offset,prior.size(),prior)
		mixed.clock = 120
		mixed.automatic_pressure(120,{"field_strength":10.0,"field_radius":2.4},focus,true,1./120.)
		rows = rd.buffer_get_data(mixed.pressure_history,offset,prior.size())
		mixed.clock = 128
		var other := Vector3(9.25,10.5,6.5)*H
		mixed.automatic_pressure(128,{"field_strength":10.0,"field_radius":2.4},other,true,1./120.)
		reused = rd.buffer_get_data(mixed.pressure_history,offset,prior.size()))
	RenderingServer.force_sync()
	var words := rows.to_int32_array()
	var valid := words.size()==8 and words[0]<=0 and words[4]==LIVE and words[6]==120 \
		and words[7]==127 and rows.decode_float(20)>30000.0
	if not valid:
		push_error("Expiring a collider duplicated a pressure site or lost its work and cooldown: %s" % [words])
	words = reused.to_int32_array()
	if words.size()!=8 or words[0]!=OLD or reused.decode_float(4)<=0.0 or words[2]!=128 \
			or words[3]!=0 or reused.slice(16)!=rows.slice(16):
		push_error("Reclaiming the expired slot damaged a live pressure site: %s" % [words])
		valid = false
	sim.shutdown()
	sim.queue_free()
	print("resident_pressure_sites passed=",valid)
	quit(int(not valid))
