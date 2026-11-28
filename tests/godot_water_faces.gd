extends SceneTree

const NORMALS := [Vector3i.RIGHT, Vector3i.LEFT, Vector3i.UP, Vector3i.DOWN, Vector3i.BACK, Vector3i.FORWARD]
const ORIGINS := [Vector3i.RIGHT, Vector3i.ZERO, Vector3i.UP, Vector3i.ZERO, Vector3i.BACK, Vector3i.ZERO]
const U := [Vector3i.BACK, Vector3i.UP, Vector3i.RIGHT, Vector3i.BACK, Vector3i.UP, Vector3i.RIGHT]
const V := [Vector3i.UP, Vector3i.BACK, Vector3i.BACK, Vector3i.RIGHT, Vector3i.RIGHT, Vector3i.UP]
const QUAD_INDICES := [0, 1, 2, 1, 3, 2]

func matches(packet: Array, mesh: Array, dimensions: Vector3i, cell_size: float) -> bool:
	if mesh.is_empty() or packet.is_empty():
		return mesh.is_empty() and packet.is_empty()
	var vertices: PackedVector3Array = mesh[Mesh.ARRAY_VERTEX]
	var colors: PackedColorArray = mesh[Mesh.ARRAY_COLOR]
	var normals: PackedVector3Array = mesh[Mesh.ARRAY_NORMAL]
	var indices: PackedInt32Array = mesh[Mesh.ARRAY_INDEX]
	var texels: PackedFloat32Array = packet[3].to_float32_array()
	var count := int(packet[0])
	if vertices.size() != count * 4 or indices.size() != count * 6 or texels.size() != packet[1] * packet[2] * 2:
		return false
	var bounds := AABB(vertices[0], Vector3.ZERO)
	for quad in count:
		var flags := int(texels[quad * 2 + 1])
		var flat := (int(texels[quad * 2]) << 8) | (flags & 255)
		var row := flat / dimensions.x
		var face := (flags >> 8) & 7
		if face >= NORMALS.size():
			return false
		var cell := Vector3i(flat % dimensions.x, row / dimensions.z, row % dimensions.z)
		var origin: Vector3i = cell + ORIGINS[face]
		var width := ((flags >> 11) & 7) + 1
		var depth := 0.46 if (flags & 16384) else 0.15
		for corner in 4:
			var point: Vector3i = origin + U[face] * width * (corner & 1) + V[face] * (corner >> 1)
			var index := quad * 4 + corner
			if vertices[index] != Vector3(point) * cell_size or normals[index] != Vector3(NORMALS[face]):
				return false
			if not is_equal_approx(colors[index].r, depth):
				return false
			bounds = bounds.expand(vertices[index])
		for corner in 6:
			if indices[quad * 6 + corner] != quad * 4 + QUAD_INDICES[corner]:
				return false
	return bounds.is_equal_approx(packet[4])

func check(typename: String) -> bool:
	var original: Object = ClassDB.instantiate(typename)
	var stream: Object = ClassDB.instantiate(typename)
	var state: Dictionary = original.status()
	var dimensions: Vector3i = state.dimensions
	var cell_size: float = state.cell_size
	var water := PackedInt32Array([
		0, 0, 0, 52, 1, 52, 1,
		3, 2, 2, 28, 12, 23, 3,
		23, 1, 23, 36, 16, 30, 3,
		23, 4, 24, 25, 8, 42, 1,
		dimensions.x - 4, dimensions.y - 4, dimensions.z - 4,
		dimensions.x - 1, dimensions.y - 1, dimensions.z - 1, 3
	])
	var checked := 0
	for boxes in [water, PackedInt32Array(), water]:
		for world: Object in [original, stream]:
			world.set_water_patch_tracking(true)
			if not world.load_boxes(boxes):
				return false
		for steps in [0, 5, 15]:
			for tick in steps:
				original.step()
				stream.step()
			var meshes: Array = original.take_water_patches()
			var packets: Array = stream.take_water_face_patches()
			if meshes.size() != packets.size():
				return false
			for i in range(0, meshes.size(), 2):
				if meshes[i] != packets[i] or not matches(packets[i + 1], meshes[i + 1], dimensions, cell_size):
					return false
			var full: Array = stream.water_face_snapshot()
			if not matches(full, original.surface(3), dimensions, cell_size):
				return false
			if not full.is_empty():
				checked += int(full[0])
	print(typename, " water quads with matching vertices, winding, normals, depth and bounds: ", checked)
	return checked > 1000

func _initialize() -> void:
	for typename in ["VoxelWorld", "AvatarVoxelLab", "FineVoxelWorld", "TwoCentimeterVoxelWorld", "CentimeterVoxelWorld"]:
		if ClassDB.class_exists(typename) and not check(typename):
			quit(1)
			return
	quit(0 if ClassDB.class_exists("VoxelWorld") or ClassDB.class_exists("AvatarVoxelLab") else 1)
