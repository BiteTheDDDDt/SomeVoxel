extends RefCounted

const BODY_RADIUS := 0.21
const BODY_HEIGHT := 1.48
const PACK_LIMIT := 128
const Techniques = preload("techniques.gd")
const Elements = preload("elements.gd")
const INPUT_WORDS := Techniques.INPUT_WORDS
const STATE_WORDS := Techniques.STATE_WORDS + 6 # Linear impact state at words 200..205.
const ACTIONS := {"compact": 1, "release": 2, "launch": 3, "impact": 4, "launch_form": 5, "earth_wave": 6}
var form_until_tick := -1
var free_until_tick := -1
var free_limit := 0
var last_aim_seq := -1
var last_free_seq := -1

var device: RenderingDevice
var dimensions := Vector3i.ZERO
var cell_size := 0.0
var capacity := 0
var water_start := 0
var water_end := 0
var water_rows := Vector4i.ZERO
var first_water_id := -1
var column_side := 0
var column_height := 0
const PROGRAMS := [preload("interactions.glsl"),preload("interaction_actions.glsl"),
		preload("interaction_forms.glsl"),preload("interaction_free_throw.glsl")]
var shaders: Array[RID]=[]
var pipelines: Array[RID]=[]
var uniform_sets: Array[RID]=[]
var control := RID()
var feedback := RID()
var scratch := RID()
var private_pages := RID()
var error := ""

# Store an X row descriptor only for a single large, contiguous water box.
# Other seeds and expanded ID ranges use the ordinary per-particle sweeps.
func configure_water(boxes: PackedInt32Array) -> void:
	water_start = 0
	water_end = capacity if boxes.is_empty() else 0
	water_rows = Vector4i.ZERO
	first_water_id = -1
	for i in range(0, boxes.size(), 8):
		if boxes[i+6] != 2: continue
		var width := boxes[i+3]-boxes[i]
		var height := boxes[i+4]-boxes[i+1]
		var depth := boxes[i+5]-boxes[i+2]
		var volume := width*height*depth
		var first := boxes[i+7]
		if water_end == 0:
			water_start = first
			if width >= 64 and width <= 1024 and height > 4 and volume >= 262144:
				first_water_id = first
				var origin := boxes[i]+dimensions.x*(boxes[i+2]+dimensions.z*boxes[i+1])
				water_rows = Vector4i(width,depth,depth*height,origin)
		else:
			water_start = mini(water_start,first)
			water_rows = Vector4i.ZERO
		water_end = maxi(water_end,first+volume)

# Exclude occupied IDs already controlled by another constraint.
func owner_lookup() -> Vector2i:
	var start:=2*PACK_LIMIT+column_side*column_side*column_height
	return Vector2i(start+4*Techniques.FORM_LIMIT,Techniques.HASH_SIZE-1)

func prepare(rd: RenderingDevice, shared: Array[RID], size: Vector3i, pitch: float, maximum: int,
		motion_pages := RID(), boxes := PackedInt32Array()) -> bool:
	device = rd
	dimensions = size
	cell_size = pitch
	capacity = maximum
	configure_water(boxes)
	if shared.size() != 7 or pitch <= 0.0 or maximum <= 0:
		error = "Interactions require the seven shared world buffers, a positive pitch and capacity."
		return false
	last_aim_seq=-1
	last_free_seq=-1
	form_until_tick=-1
	free_until_tick=-1
	column_side = 2 * (ceili(BODY_RADIUS / pitch) + 1) + 1
	column_height = ceili(BODY_HEIGHT / pitch) + 3
	var zero := PackedByteArray()
	zero.resize(STATE_WORDS * 4)
	zero.fill(0)
	feedback = device.storage_buffer_create(zero.size(), zero)
	control = device.storage_buffer_create(INPUT_WORDS * 4)
	free_limit = mini(maximum, maxi(1, floori(131.22/(1600.0*pitch*pitch*pitch) + 0.000001)))
	var free_words := free_limit + 32 + 8 * ceili((free_limit + 32)/128.0)
	scratch = device.storage_buffer_create((2 * PACK_LIMIT + column_side * column_side * column_height + Techniques.SCRATCH_WORDS + free_words + water_rows.z) * 4)
	if not feedback.is_valid() or not control.is_valid() or not scratch.is_valid():
		error = "Could not allocate GPU interaction state."
		return false
	if not motion_pages.is_valid():
		# Standalone interaction fixtures do not have an element directory.
		var bytes := ceili(maximum / 1024.0) * 8
		private_pages = device.storage_buffer_create(bytes)
		if not private_pages.is_valid():
			error = "Could not allocate form motion pages."
			return false
		device.buffer_clear(private_pages, 0, bytes)
		motion_pages = private_pages
	var resources: Array[RID] = shared.duplicate()
	resources.append_array([control, feedback, scratch])
	var uniforms: Array[RDUniform] = []
	for i in resources.size():
		var uniform := RDUniform.new()
		uniform.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		uniform.binding = i
		uniform.add_id(resources[i])
		uniforms.append(uniform)
	for imported: RDShaderFile in PROGRAMS:
		var spv:=imported.get_spirv()
		error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not error.is_empty(): return false
		var shader:=device.shader_create_from_spirv(spv)
		shaders.append(shader)
		if not shader.is_valid():
			error="Could not create " + imported.resource_path
			return false
		pipelines.append(device.compute_pipeline_create(shader))
		var bindings := uniforms
		if imported == PROGRAMS[2]:
			bindings = uniforms.duplicate()
			var pages := RDUniform.new()
			pages.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
			pages.binding = 10
			pages.add_id(motion_pages)
			bindings.append(pages)
		uniform_sets.append(device.uniform_set_create(bindings,shader,0))
		if not pipelines.back().is_valid() or not uniform_sets.back().is_valid():
			error="Could not bind " + imported.resource_path
			return false
	return true

func bind_program(list: int,id: int) -> void:
	device.compute_list_bind_compute_pipeline(list,pipelines[id])
	device.compute_list_bind_uniform_set(list,uniform_sets[id],0)

static func put_vector(bytes: PackedByteArray, word: int, value: Vector3) -> void:
	bytes.encode_float(4 * word, value.x)
	bytes.encode_float(4 * (word + 1), value.y)
	bytes.encode_float(4 * (word + 2), value.z)

static func get_vector(bytes: PackedByteArray, word: int) -> Vector3:
	return Vector3(bytes.decode_float(4 * word), bytes.decode_float(4 * (word + 1)), bytes.decode_float(4 * (word + 2)))

func encode(commands: Dictionary) -> PackedByteArray:
	var input := PackedByteArray()
	input.resize(INPUT_WORDS * 4)
	input.fill(0)
	var body = commands.get("body")
	if commands.get("remove_body", false):
		input.encode_s32(0, -1)
	if body is Vector3 and body.is_finite():
		input.encode_s32(0, 1)
		put_vector(input, 1, body)
	input.encode_float(16, clampf(float(commands.get("step_height", 0.24)), 0.0, 0.45))
	var origin = commands.get("ray_origin")
	var direction = commands.get("ray_direction")
	if origin is Vector3 and direction is Vector3 and origin.is_finite() and direction.is_finite():
		input.encode_s32(20, 1)
		put_vector(input, 6, origin)
		put_vector(input, 9, direction)
		input.encode_float(48, clampf(float(commands.get("ray_length", 10.0)), 0.01, 40.0))
		input.encode_s32(52, int(not commands.get("include_water", true)))
	var probes: Array = commands.get("probes", [])
	var probe_count := mini(6, probes.size())
	# Word 24 carries the count in bits 0..2. Each probe can also pass
	# a 3-bit response tag and independently opt into liquid contacts.
	var probe_info := probe_count
	for i in probe_count:
		var probe: Array = probes[i]
		put_vector(input, 25+i*7, probe[0])
		put_vector(input, 28+i*7, probe[1])
		input.encode_float((31+i*7)*4, probe[2])
		if probe.size() >= 4:
			var flags := int(bool(probe[3])) << 3
			if probe.size() >= 5: flags |= clampi(int(probe[4]),0,7)
			probe_info |= flags << (3 + 4*i)
	input.encode_s32(96, probe_info)
	var act := str(commands.get("action", ""))
	input.encode_s32(56, ACTIONS.get(act, 0))
	input.encode_s32(60, int(commands.get("action_id", 0)))
	put_vector(input, 16, commands.get("point", Vector3.ZERO))
	put_vector(input, 19, commands.get("direction", Vector3.ZERO))
	input.encode_float(88, float(commands.get("radius", 0.35)))
	input.encode_float(92, float(commands.get("strength", 0.8)))
	Techniques.encode(input, commands)
	input.encode_s32(89*4, free_limit)
	return input

func push_constants(tick: int, dt: float, rows := false) -> PackedByteArray:
	var constants := PackedInt32Array([dimensions.x, dimensions.y, dimensions.z, 0, tick, water_end, column_side, column_height]).to_byte_array()
	constants.append_array(PackedFloat32Array([cell_size, dt, 0, 0]).to_byte_array())
	constants.encode_s32(40, water_start)
	var box := water_rows if rows else Vector4i.ZERO
	constants.append_array(PackedInt32Array([box.x,box.y,box.z,box.w]).to_byte_array())
	return constants

# A render submission can contain several physics ticks. Only the tick and
# phase constants change between them. Aim and contact read the same input.
func begin_batch(commands: Dictionary, tick: int, dt: float) -> PackedByteArray:
	var input := encode(commands)
	device.buffer_update(control, 0, input.size(), input)
	prepare_aim(commands, tick, dt)
	return input

func prepare_aim(commands: Dictionary,tick: int,dt: float) -> void:
	if not commands.get("launch_use_ray",false) or commands.get("action","") not in ["launch","launch_form","earth_wave"]: return
	var seq := int(commands.get("action_id",0))
	if seq<=0 or seq==last_aim_seq: return
	last_aim_seq=seq
	var push:=push_constants(tick,dt)
	push.encode_s32(12,19)
	var list:=device.compute_list_begin()
	bind_program(list,0)
	device.compute_list_set_push_constant(list,push,push.size())
	device.compute_list_dispatch(list,1,1,1)
	device.compute_list_end()

func dispatch(commands: Dictionary, tick: int, dt: float) -> void:
	dispatch_tick(commands, begin_batch(commands, tick, dt), tick, dt)

func dispatch_tick(commands: Dictionary, input: PackedByteArray, tick: int, dt: float) -> void:
	var act := str(commands.get("action",""))
	var seq := int(commands.get("action_id",0))
	var free_launch := act=="launch" and seq>0 and seq!=last_free_seq
	if free_launch:
		last_free_seq=seq
		free_until_tick = maxi(free_until_tick, tick + ceili(1.2/dt))
	if input.decode_s32(67 * 4) > 0 or act == "launch_form":
		form_until_tick = maxi(form_until_tick, tick + (ceili(1.6 / dt) if act == "launch_form" else 2))
	# Larger spans (new water or several seed boxes) use unrestricted flow.
	var rows := water_rows.x > 0 and water_start == first_water_id and water_end == water_start + water_rows.x*water_rows.z
	if Elements.moves_water(commands): rows = false
	var constants := push_constants(tick,dt,rows)
	var list := device.compute_list_begin()
	var phases := PackedInt32Array([0])
	if input.decode_s32(0) < 0:
		phases.append_array(PackedInt32Array([5, 3]))
	elif input.decode_s32(0) > 0:
		phases.append_array(PackedInt32Array([2, 1, 4, 16, 5, 6, 3]))
	phases.append(11)
	var free_side := 2 * ceili(clampf(float(commands.get("radius",0.55)),cell_size,0.85)/cell_size) + 1
	if free_launch:
		for shell in 8: phases.append(20+shell)
		phases.append_array(PackedInt32Array([28,29,30]))
	if tick <= free_until_tick: phases.append(31)
	if rows: phases.append(7)
	phases.append_array(PackedInt32Array([8,9,10]))
	if tick <= form_until_tick:
		phases.append_array(PackedInt32Array([13, 14, 15]))
	phases.append(12)
	var current := -1
	for phase in phases:
		var program := 3 if phase>=20 else (1 if phase==11 else (2 if phase>=13 and phase<=15 else 0))
		if current!=program:
			bind_program(list,program)
			current=program
		constants.encode_s32(12, phase)
		device.compute_list_set_push_constant(list, constants, constants.size())
		var work := 1
		if phase == 14:
			work = Techniques.FORM_LIMIT
		elif phase >= 20 and phase < 28:
			work = free_side * free_side * free_side
		elif phase == 28:
			work = ceili((free_limit+32)/128.0)
		elif phase in [30,31]:
			work = free_limit+32
		elif phase in [2, 4, 5, 6]:
			work = column_side * column_side
		elif rows and phase >= 7 and phase <= 10:
			work = water_rows.z * 64
		elif phase >= 8 and phase <= 10:
			work = water_end - water_start
			if work == 0:
				continue
		var groups := ceili(work / 64.0)
		var y := ceili(groups / 65535.0)
		device.compute_list_dispatch(list, ceili(groups / float(y)), y, 1)
		if phase != 12:
			device.compute_list_add_barrier(list)
	device.compute_list_end()

func readback(callback: Callable) -> Error:
	return device.buffer_get_data_async(feedback, callback)

static func decode(data: PackedByteArray) -> Dictionary:
	if data.size() < STATE_WORDS * 4:
		return {}
	var ranges := PackedFloat32Array()
	var tags := PackedByteArray()
	var probe_info := data.decode_u32(56 * 4)
	for i in mini(probe_info & 7, 6):
		ranges.append(data.decode_float((57+i)*4))
		tags.append((probe_info >> (3 + 4*i)) & 7)
	var result := {
		"probe_ranges": ranges, "probe_tags": tags,
		"tick": data.decode_s32(0), "body_active": bool(data.decode_s32(4)), "body_position": get_vector(data, 2),
		"body_accepted": bool(data.decode_s32(20)), "grounded": bool(data.decode_s32(24)),
		"ray_hit": bool(data.decode_s32(28)), "ray_position": get_vector(data, 8),
		"ray_kind": data.decode_s32(44), "ray_normal": get_vector(data, 32),
		"displaced_water": data.decode_s32(48), "water_moves": data.decode_s32(52),
		"sand_water_swaps": data.decode_s32(56), "fractured": data.decode_s32(60),
		"action_id": data.decode_s32(64), "packed_mass": data.decode_s32(72),
		"packed_id": data.decode_s32(68)-1, "packed_velocity": get_vector(data,20), "occupancy_exhausted": bool(data.decode_s32(216)),
		"flying": bool(data.decode_s32(76)), "packed_position": get_vector(data, 48),
		"body_reject_flags": data.decode_s32(108), "body_reject_cell": data.decode_s32(204),
		"body_obstacle_y": data.decode_s32(104), "action_result": data.decode_s32(140), "projectile_hits": data.decode_s32(144),
		"sand": data.decode_s32(164), "water": data.decode_s32(168), "stone": data.decode_s32(172),
		"wood": data.decode_s32(176), "ice": data.decode_s32(180)
	}
	result.merge(Techniques.decode(data))
	return result

func snapshot() -> Dictionary:
	return decode(device.buffer_get_data(feedback))

func release() -> void:
	if device == null:
		return
	for group: Array in [uniform_sets,pipelines,shaders,[scratch,feedback,control,private_pages]]:
		for rid: RID in group:
			if rid.is_valid(): device.free_rid(rid)
	uniform_sets.clear()
	private_pages = RID()
	pipelines.clear()
	shaders.clear()
	device = null
