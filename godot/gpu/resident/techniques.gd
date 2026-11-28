extends RefCounted

const FORM_LIMIT := 620
const HASH_SIZE := 2048
const SCRATCH_WORDS := FORM_LIMIT * 7 + HASH_SIZE + 4096 + 8192 + 60
const INPUT_WORDS := 91
const STATE_WORDS := 200

static func write_vec(bytes: PackedByteArray, word: int, value: Vector3) -> void:
	bytes.encode_float(word * 4, value.x)
	bytes.encode_float((word + 1) * 4, value.y)
	bytes.encode_float((word + 2) * 4, value.z)

static func read_vec(bytes: PackedByteArray, word: int) -> Vector3:
	return Vector3(bytes.decode_float(word * 4), bytes.decode_float((word + 1) * 4), bytes.decode_float((word + 2) * 4))

static func encode(data: PackedByteArray, cmd: Dictionary) -> void:
	var style := clampi(int(cmd.get("form_style", 0)), 0, 3)
	var kind := int(cmd.get("form_kind", 1))
	var point: Vector3 = cmd.get("form_point", Vector3.ZERO)
	var origin: Vector3 = cmd.get("form_origin", point)
	var dir: Vector3 = cmd.get("form_direction", Vector3.FORWARD)
	if not point.is_finite() or not origin.is_finite() or not dir.is_finite() or kind not in [1, 2] or (style == 3 and kind != 2):
		style = 0
	data.encode_s32(67 * 4, style)
	data.encode_s32(68 * 4, kind)
	write_vec(data, 69, point if style else Vector3.ZERO)
	write_vec(data, 72, dir.normalized() if dir.is_finite() and dir.length_squared() > 0.000001 else Vector3.FORWARD)
	write_vec(data, 75, origin if style else Vector3.ZERO)
	data.encode_float(78 * 4, clampf(float(cmd.get("form_radius", 1.5)), 0.10, 3.2))
	data.encode_float(79 * 4, clampf(float(cmd.get("form_strength", 1.0)), 0.1, 10.0))
	data.encode_s32(80 * 4, int(cmd.get("ignore_formed", false)))
	var target: Vector3 = cmd.get("launch_target", Vector3.INF)
	data.encode_s32(81 * 4, int(target.is_finite()))
	write_vec(data, 82, target if target.is_finite() else Vector3.ZERO)
	data.encode_float(85 * 4, clampf(float(cmd.get("impulse_scale", 1.0)), 0.25, 6.0))
	data.encode_float(86 * 4, clampf(float(cmd.get("charge", cmd.get("strength", 0.0))), 0.0, 1.0))
	data.encode_float(87 * 4, float(cmd.get("body_vertical_speed", -1.0)))
	data.encode_float(88 * 4, clampf(float(cmd.get("body_mass", 70.0)), 1.0, 2000.0))
	data.encode_s32(90*4,int(cmd.get("launch_use_ray",false)))

static func decode(state: PackedByteArray) -> Dictionary:
	var flying := state.decode_s32(67 * 4) > 0
	var trail := PackedVector3Array()
	var marks := state.decode_s32(98 * 4)
	for i in range(maxi(0, marks - 16), marks):
		trail.append(read_vec(state, 108 + (i % 16) * 3))
	return {"form_count": 0 if flying else state.decode_s32(64 * 4), "form_style": state.decode_s32(65 * 4),
		"form_kind": state.decode_s32(66 * 4), "form_launched": state.decode_s32(68 * 4),
		"whip_strikes": state.decode_s32(69 * 4), "form_center": read_vec(state, 101),
		"form_tip": read_vec(state, 73), "form_hits": state.decode_s32(82 * 4), "foot_kind": state.decode_s32(99 * 4),
		"form_held_blocks":0 if flying else state.decode_s32(198*4),"form_mass":state.decode_float(199*4),
		"free_launched": state.decode_s32(186*4), "free_mass": state.decode_float(185*4),
		"body_wet_sides": state.decode_s32(100 * 4), "body_head_speed": state.decode_float(104 * 4),
		"action_ray_id":state.decode_s32(189*4),"action_ray_kind":state.decode_s32(190*4),"action_ray_position":read_vec(state,191),
		"form_probe_ids": PackedInt32Array([state.decode_s32(106 * 4)-1,state.decode_s32(107 * 4)-1]),
		"earth_wave": {"active": bool(state.decode_s32(83 * 4)), "serial": state.decode_s32(84 * 4),
			"ended": state.decode_s32(85 * 4), "ejected": state.decode_s32(86 * 4), "disturbed": state.decode_s32(87 * 4),
			"position": read_vec(state, 88), "direction": read_vec(state, 91), "travelled": state.decode_float(94 * 4),
			"range": state.decode_float(95 * 4), "strength": state.decode_float(96 * 4), "radius": state.decode_float(97 * 4),
			"trail": trail}}
