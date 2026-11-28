extends RefCounted

const BODY_RADIUS := 0.21
const BODY_HEIGHT := 1.48
const PACK_LIMIT := 128
const INPUT_WORDS := 67
const STATE_WORDS := 64
const ACTIONS := {"compact": 1, "release": 2, "launch": 3, "impact": 4}

var device: RenderingDevice
var dimensions := Vector3i.ZERO
var cell_size := 0.0
var capacity := 0
var water_start := 0
var water_end := 0
var column_side := 0
var column_height := 0
var shader := RID()
var pipeline := RID()
var uniform_set := RID()
var control := RID()
var feedback := RID()
var scratch := RID()
var error := ""

func prepare(rd: RenderingDevice, shared: Array[RID], size: Vector3i, pitch: float, maximum: int) -> bool:
	device = rd
	dimensions = size
	cell_size = pitch
	capacity = maximum
	water_end = maximum
	if shared.size() != 7 or pitch <= 0.0 or maximum <= 0:
		error = "Interactions require the seven shared world buffers, a positive pitch and capacity."
		return false
	var imported: RDShaderFile = preload("interactions.glsl")
	if imported == null:
		error = "Could not load the GPU interaction shader."
		return false
	var spv := imported.get_spirv()
	error = spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty():
		return false
	shader = device.shader_create_from_spirv(spv)
	if not shader.is_valid():
		error = "Could not create the GPU interaction shader."
		return false
	pipeline = device.compute_pipeline_create(shader)
	column_side = 2 * (ceili(BODY_RADIUS / pitch) + 1) + 1
	column_height = ceili(BODY_HEIGHT / pitch) + 3
	var zero := PackedByteArray()
	zero.resize(STATE_WORDS * 4)
	zero.fill(0)
	feedback = device.storage_buffer_create(zero.size(), zero)
	control = device.storage_buffer_create(INPUT_WORDS * 4)
	scratch = device.storage_buffer_create((2 * PACK_LIMIT + column_side * column_side * column_height) * 4)
	if not feedback.is_valid() or not control.is_valid() or not scratch.is_valid() or not pipeline.is_valid():
		error = "Could not allocate GPU interaction state."
		return false
	var resources: Array[RID] = shared.duplicate()
	resources.append_array([control, feedback, scratch])
	var uniforms: Array[RDUniform] = []
	for i in resources.size():
		var uniform := RDUniform.new()
		uniform.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		uniform.binding = i
		uniform.add_id(resources[i])
		uniforms.append(uniform)
	uniform_set = device.uniform_set_create(uniforms, shader, 0)
	if not uniform_set.is_valid():
		error = "Could not bind the GPU interaction buffers."
	return uniform_set.is_valid()

static func put_vector(bytes: PackedByteArray, word: int, value: Vector3) -> void:
	bytes.encode_float(4 * word, value.x)
	bytes.encode_float(4 * (word + 1), value.y)
	bytes.encode_float(4 * (word + 2), value.z)

static func get_vector(bytes: PackedByteArray, word: int) -> Vector3:
	return Vector3(bytes.decode_float(4 * word), bytes.decode_float(4 * (word + 1)), bytes.decode_float(4 * (word + 2)))

func dispatch(commands: Dictionary, tick: int, dt: float) -> void:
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
	input.encode_s32(96, probe_count)
	for i in probe_count:
		var probe: Array = probes[i]
		put_vector(input, 25+i*7, probe[0])
		put_vector(input, 28+i*7, probe[1])
		input.encode_float((31+i*7)*4, probe[2])
	var act := str(commands.get("action", ""))
	input.encode_s32(56, ACTIONS.get(act, 0))
	input.encode_s32(60, int(commands.get("action_id", 0)))
	put_vector(input, 16, commands.get("point", Vector3.ZERO))
	put_vector(input, 19, commands.get("direction", Vector3.ZERO))
	input.encode_float(88, float(commands.get("radius", 0.35)))
	input.encode_float(92, float(commands.get("strength", 0.8)))
	device.buffer_update(control, 0, input.size(), input)
	var constants := PackedInt32Array([dimensions.x, dimensions.y, dimensions.z, 0, tick, water_end, column_side, column_height]).to_byte_array()
	constants.append_array(PackedFloat32Array([cell_size, dt, 0, 0]).to_byte_array())
	constants.encode_s32(40, water_start)
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list, pipeline)
	device.compute_list_bind_uniform_set(list, uniform_set, 0)
	var phases := PackedInt32Array([0])
	if input.decode_s32(0) < 0:
		phases.append_array(PackedInt32Array([5, 3]))
	elif input.decode_s32(0) > 0:
		phases.append_array(PackedInt32Array([2, 1, 4, 5, 6, 3]))
	phases.append_array(PackedInt32Array([11, 8, 9, 10, 12]))
	for phase in phases:
		constants.encode_s32(12, phase)
		device.compute_list_set_push_constant(list, constants, constants.size())
		var work := 1
		if phase in [2, 4, 5, 6]:
			work = column_side * column_side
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
	for i in clampi(data.decode_s32(56 * 4), 0, 6):
		ranges.append(data.decode_float((57+i)*4))
	return {
		"probe_ranges": ranges,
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

func snapshot() -> Dictionary:
	return decode(device.buffer_get_data(feedback))

func release() -> void:
	if device == null:
		return
	for rid: RID in [uniform_set, pipeline, shader, scratch, feedback, control]:
		if rid.is_valid():
			device.free_rid(rid)
	device = null
