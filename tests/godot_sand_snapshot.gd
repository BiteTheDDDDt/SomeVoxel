extends SceneTree

# Run with the installed addon. A width above 4,096 exercises wide coordinates.
func decode_flat(index: int, dimensions: Vector3i) -> Vector3i:
	var line := index / dimensions.x
	return Vector3i(index % dimensions.x, line / dimensions.z, line % dimensions.z)

func decode_positions(data: PackedByteArray, layout: Vector3i, dimensions: Vector3i) -> Array[Vector3i]:
	var x := int(data.decode_float(0))
	var y := int(data.decode_float(4))
	var z := int(data.decode_float(8))
	if layout.x < 0:
		return [decode_flat((x << 8) | (z & 255), dimensions),
				decode_flat((y << 8) | (z >> 8), dimensions)]
	var cell := Vector3i.ZERO
	var previous := Vector3i.ZERO
	var packed := Vector3i(x, y, z)
	for axis in 3:
		cell[axis] = packed[axis] & ((1 << layout[axis]) - 1)
		previous[axis] = packed[axis] >> layout[axis]
	return [cell, previous]

func check() -> bool:
	var world: Object = ClassDB.instantiate("VoxelWorld")
	var dims: Vector3i = world.status().dimensions
	var scale: float = world.status().cell_size
	var start := dims - Vector3i.ONE
	if not world.load_boxes(PackedInt32Array([start.x, start.y, start.z, dims.x, dims.y, dims.z, 2])):
		return false
	var wide := dims[dims.max_axis_index()] > 4096
	var moved := false
	var tile_seen := false
	for tick in 50:
		var snapshot: Array = world.sand_snapshot(false, 0)
		if snapshot.size() != 5 or snapshot[0] != 1:
			return false
		var layout: Vector3i = snapshot[4]
		if (layout.x < 0) != wide:
			return false
		if layout.x < 0 and layout != Vector3i(-dims.x, dims.y, dims.z):
			return false
		var cells := decode_positions(snapshot[3], layout, dims)
		if tick == 0 and (cells[0] != start or cells[1] != start):
			return false
		moved = moved or cells[0] != cells[1]
		for i in 2:
			var batch: Array = world.particle_batch(2, 1.0 - i, 0, false)
			var transform: PackedFloat32Array = batch[2]
			var pos := Vector3(transform[3], transform[7], transform[11])
			if pos.distance_to((Vector3(cells[i]) + Vector3.ONE * 0.5) * scale) > scale * 0.1:
				return false
		var tiles: Array = world.take_sand_tiles(false)
		if tiles.size() != 4 or tiles[1] != layout:
			return false
		for update: Array in tiles[3]:
			if update[1] > 0:
				if decode_positions(update[2], layout, dims) != cells:
					return false
				tile_seen = true
		world.step()
	return moved and tile_seen

func _initialize() -> void:
	var ok := check()
	print("Sand snapshot and tiles match both CPU interpolation endpoints: ", ok)
	quit(0 if ok else 1)
