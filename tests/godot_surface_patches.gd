extends SceneTree

func index_count(mesh: Array) -> int:
	return 0 if mesh.is_empty() else mesh[Mesh.ARRAY_INDEX].size()

func check() -> bool:
	var world: Object = ClassDB.instantiate("VoxelWorld")
	var dims: Vector3i = world.status().dimensions
	var cache := [{}, {}]
	for corner in [Vector2i.ZERO, Vector2i(dims.x - 5, dims.z - 5)]:
		var x: int = corner.x
		var z: int = corner.y
		# Keep one solid and one wet patch at a time. The second load must
		# explicitly clear the previously published meshes at the other corner.
		if not world.load_boxes(PackedInt32Array([
				x, 0, z, x + 4, 1, z + 4, 1, x + 1, 1, z + 1, x + 3, 4, z + 3, 3])):
			return false
		var patches := [world.take_stone_patches(), world.take_water_patches()]
		for i in 2:
			var update: Array = patches[i]
			for j in range(0, update.size(), 2):
				cache[i][update[j]] = index_count(update[j + 1])
			var total := 0
			for faces: int in cache[i].values():
				total += faces
			if total == 0 or total != index_count(world.surface(1 if i == 0 else 3)):
				return false
	if not world.load_boxes(PackedInt32Array()):
		return false
	var empty := [world.take_stone_patches(), world.take_water_patches()]
	for i in 2:
		for j in range(0, empty[i].size(), 2):
			if not empty[i][j + 1].is_empty():
				return false
			cache[i][empty[i][j]] = 0
		for faces: int in cache[i].values():
			if faces != 0:
				return false
	return world.take_stone_patches().is_empty() and world.take_water_patches().is_empty()

func _initialize() -> void:
	var ok := check()
	print("Stone and water patches track surfaces across map reloads: ", ok)
	quit(0 if ok else 1)
