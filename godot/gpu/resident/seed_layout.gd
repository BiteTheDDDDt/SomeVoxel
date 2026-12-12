extends RefCounted
## ID order within a fine sand box. A complete horizontal tile fits
## one 128-lane group. Clipped tiles contain no padding or spare IDs.

const TILE := Vector2i(16, 8)

static func sand_offset(local: Vector3i, size: Vector3i, tiled: bool) -> int:
	var layer := local.y * size.x * size.z
	if not tiled:
		return layer + local.z * size.x + local.x
	var x := local.x / TILE.x * TILE.x
	var z := local.z / TILE.y * TILE.y
	var width := mini(TILE.x, size.x - x)
	var depth := mini(TILE.y, size.z - z)
	return layer + z * size.x + x * depth + (local.z - z) * width + local.x - x
