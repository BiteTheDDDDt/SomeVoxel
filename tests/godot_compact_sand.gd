extends SceneTree

func cell_from_flat(index: int, dims: Vector3i) -> Vector3i:
	var row := index / dims.x
	return Vector3i(index % dims.x, row / dims.z, row % dims.z)

func verify_snapshot(world: Object, cull: bool, dims: Vector3i) -> bool:
	var wide: Array = world.sand_snapshot(cull, 0)
	var short: Array = world.compact_sand_snapshot(cull, 0)
	if short.size() != 6 or not short[5] or wide[0] != short[0]:
		return false
	var coordinates: Vector3i = wide[4]
	var data: PackedByteArray = short[3]
	var reference: PackedByteArray = wide[3]
	if data.size() != short[1] * short[2] * 8:
		return false
	for i in int(wide[0]):
		var flags := data.decode_u32(i * 8 + 4)
		var current := cell_from_flat(data.decode_u32(i * 8), dims)
		var previous := current
		for axis in 3:
			var delta := (flags >> (11 + 7 * axis)) & 127
			previous[axis] += delta if delta < 64 else delta - 128
		if flags & 2047 != int(reference.decode_float(i * 16 + 12)):
			return false
		if coordinates.x < 0:
			var to := int(reference.decode_float(i * 16))
			var from := int(reference.decode_float(i * 16 + 4))
			var low := int(reference.decode_float(i * 16 + 8))
			if current != cell_from_flat((to << 8) | (low & 255), dims):
				return false
			if previous != cell_from_flat((from << 8) | (low >> 8), dims):
				return false
		else:
			for axis in 3:
				var value := int(reference.decode_float(i * 16 + axis * 4))
				if current[axis] != (value & ((1 << coordinates[axis]) - 1)) or previous[axis] != (value >> coordinates[axis]):
					return false
	return true

func check(type_name: String) -> bool:
	var world: Object = ClassDB.instantiate(type_name)
	var dims: Vector3i = world.status().dimensions
	var scale: float = world.status().cell_size
	var high := dims - Vector3i(6, 6, 6)
	var boxes := PackedInt32Array([
		0, 0, 0, 32, 1, 32, 1, 4, 11, 6, 15, 19, 17, 2,
		20, 4, 20, 22, 6, 22, 4, high.x, high.y, high.z, dims.x, dims.y, dims.z, 2
	])
	if not world.load_boxes(boxes):
		return false
	for tick in 20:
		if not verify_snapshot(world, false, dims) or not verify_snapshot(world, true, dims):
			return false
		world.step()
	if not world.load_boxes(PackedInt32Array([20, 1, 20, 21, 2, 21, 2])):
		return false
	world.step()
	for y in range(1, 69):
		var feet := Vector3(20.5, y + 0.2, 20.5) * scale
		if world.push_body_up(feet, 0.15 * scale, 0.35 * scale, 1.0, 100.0) < 0.0:
			return false
	var fallback: Array = world.compact_sand_snapshot(true, 0)
	var wide: Array = world.sand_snapshot(true, 0)
	return fallback.size() == 6 and not fallback[5] and fallback[0] == 1 and fallback[3] == wide[3]

func _initialize() -> void:
	var tested := 0
	for type_name in ["VoxelWorld", "AvatarVoxelLab", "FineVoxelWorld", "TwoCentimeterVoxelWorld", "CentimeterVoxelWorld"]:
		if ClassDB.class_exists(type_name):
			if not check(type_name):
				push_error("Compact sand mismatch: " + type_name)
				quit(1)
				return
			tested += 1
	print("Compact endpoints, styles, and wide-motion fallback matched in ", tested, " world types.")
	quit(0 if tested else 1)
