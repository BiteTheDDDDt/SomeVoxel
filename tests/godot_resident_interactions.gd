extends SceneTree

const InteractionRules = preload("res://addons/somevoxel/gpu/resident/interactions.gd")
var device: RenderingDevice
var rules: RefCounted
var shared: Array[RID] = []
var shape: Vector3i
var pitch: float
var cells := PackedInt32Array()
var positions := PackedInt32Array()
var kinds := PackedInt32Array()
var counts := PackedInt32Array()
var tick := 0
var failed := false

func expect(condition: bool, message: String) -> void:
	if not condition:
		failed = true
		push_error(message)

func flat(p: Vector3i) -> int:
	return p.x + shape.x * (p.z + shape.z * p.y)

func reset_fixture(dimensions: Vector3i, scale: float) -> void:
	shape = dimensions
	pitch = scale
	tick = 0
	cells = PackedInt32Array()
	cells.resize(shape.x * shape.y * shape.z)
	positions = PackedInt32Array()
	kinds = PackedInt32Array()
	counts = PackedInt32Array([0, 0, 0, 0, 0, 0, 0, 0])
	rules = InteractionRules.new()

func fill_box(start: Vector3i, size: Vector3i, material: int) -> void:
	for y in range(start.y, start.y + size.y):
		for z in range(start.z, start.z + size.z):
			for x in range(start.x, start.x + size.x):
				var index := flat(Vector3i(x, y, z))
				if material < 0:
					cells[index] = material
				elif cells[index] == 0:
					positions.append(index)
					kinds.append(material)
					cells[index] = positions.size()
					counts[0] += 1
					counts[material] += 1

func upload() -> bool:
	var capacity := counts[0] + 17
	positions.resize(capacity)
	kinds.resize(capacity)
	# Unused capacity contains invalid, apparently live water entries. An
	# invocation beyond the high-water mark must never look at these records.
	for id in range(counts[0], capacity):
		positions[id] = 0
		kinds[id] = 2
	var motion := PackedFloat32Array()
	motion.resize(capacity * 3)
	for bytes: PackedByteArray in [positions.to_byte_array(), motion.to_byte_array(), motion.to_byte_array(),
			cells.to_byte_array(), counts.to_byte_array(), positions.to_byte_array(), kinds.to_byte_array()]:
		shared.append(device.storage_buffer_create(bytes.size(), bytes))
	var ok: bool = rules.prepare(device, shared, shape, pitch, capacity)
	expect(ok, "Interaction shader setup failed: " + rules.error)
	return ok

func step(command: Dictionary) -> Dictionary:
	tick += 1
	rules.dispatch(command, tick, 1.0 / 120.0)
	device.submit()
	device.sync()
	return rules.snapshot()

func check_inventory() -> void:
	var occupancy := device.buffer_get_data(shared[3]).to_int32_array()
	var location := device.buffer_get_data(shared[0]).to_int32_array()
	var all_kinds := device.buffer_get_data(shared[6]).to_int32_array()
	var material := all_kinds.slice(0, counts[0])
	var present := PackedByteArray()
	present.resize(counts[0])
	for i in occupancy.size():
		var id := occupancy[i] - 1
		if id < 0:
			continue
		if id >= counts[0]:
			expect(false, "Cell contains a particle ID outside the initialized range")
			return
		expect(location[id] == i and present[id] == 0, "Duplicate or misplaced occupant at %d" % i)
		present[id] = 1
	for id in counts[0]:
		expect((location[id] >= 0) == bool(present[id]), "Invalid particle position for %d" % id)
		expect(location[id] >= 0 or material[id] == 6, "Lost a particle outside a compacted payload")
	expect(material.count(2) == counts[2], "Water mass changed")
	expect(material.count(1) + material.count(6) == counts[1], "Sand mass changed")
	expect(material.count(4) + material.count(7) == counts[4], "Wood mass changed")
	expect(material.count(3) + material.count(8) == counts[3] and material.count(5)+material.count(9)==counts[5],
		"Rock or ice material inventory changed")
	var spare := location.size()-counts[0]
	expect(location.slice(counts[0]).count(0)==spare and all_kinds.slice(counts[0]).count(2)==spare,
		"Spare particle records were modified above the initialized high-water mark")

func release_fixture() -> void:
	rules.release()
	for rid in shared:
		device.free_rid(rid)
	shared.clear()

func verify_interactions() -> void:
	reset_fixture(Vector3i(64, 48, 64), 0.04)
	fill_box(Vector3i.ZERO, Vector3i(64, 2, 64), -3)
	fill_box(Vector3i(12, 2, 20), Vector3i(9, 8, 8), 1)
	fill_box(Vector3i(26, 2, 33), Vector3i(19, 4, 18), 2)
	fill_box(Vector3i(28, 6, 34), Vector3i(4, 2, 4), 1)
	fill_box(Vector3i(48, 2, 14), Vector3i(2, 17, 24), 4)
	if not upload():
		return
	var feet := Vector3(1.42, 0.08, 1.68)
	var state := step({"body": feet, "ray_origin": Vector3(2.25, 0.31, 0.98), "ray_direction": Vector3.LEFT, "ray_length": 1.0})
	expect(state.body_accepted and state.grounded, "Grounded, flooded stance was rejected")
	expect(state.displaced_water > 0 and state.sand_water_swaps > 0, "Missing water displacement or sand/water exchange")
	expect(state.ray_hit and state.ray_kind == 4, "Ray missed the timber")
	for i in 25:
		state = step({"body": Vector3(2.4, 0.08, 0.99)})
	expect(state.body_position.x >= 1.60 and state.body_position.x < 1.73, "Wall approach passed through timber or stopped before it")
	var point := Vector3(0.65, 0.23, 0.96)
	state = step({"action": "compact", "action_id": 1, "point": point, "radius": 0.32})
	var packed := int(state.packed_mass)
	expect(packed >= 8 and state.sand + packed == counts[1], "Compaction changed mass")
	var payload_locations := device.buffer_get_data(shared[0]).to_int32_array().slice(0,counts[0])
	expect(payload_locations.count(-1)==packed-1 and payload_locations[state.packed_id]>=0,
		"The compatibility payload must retain one placed root and all hidden constituent IDs")
	check_inventory()
	state = step({"action": "release", "action_id": 1})
	expect(state.packed_mass == packed, "A replayed action ID changed the payload")
	state = step({"action": "release", "action_id": 2})
	expect(state.packed_mass == 0 and state.sand == counts[1], "Decompaction lost sand")
	state = step({"action": "compact", "action_id": 3, "point": point, "radius": 0.32})
	var origin: Vector3 = state.packed_position
	state = step({"action": "launch", "action_id": 4, "direction": origin.direction_to(Vector3(1.94, 0.37, 0.67)), "strength": 1.0})
	expect(state.flying, "Packed payload did not launch")
	for i in 30:
		state = step({})
		if state.projectile_hits > 0:
			break
	expect(state.projectile_hits > 0 and state.fractured > 0 and state.packed_mass == 0, "Failed to break timber and release the payload")
	var final_kinds := device.buffer_get_data(shared[6]).to_int32_array().slice(0, counts[0])
	expect(final_kinds.count(7) == state.fractured, "Wood fragment inventory differs from the impact counter")
	check_inventory()
	print("4 cm GPU interaction probe: ", counts[1], " sand, ", counts[2], " water, ", counts[4], " timber; ",
		packed, " packed, ", state.displaced_water, " water transfers, ", state.sand_water_swaps, " sand/water exchanges, ", state.fractured, " fragments")
	release_fixture()

func verify_centimeter_support() -> void:
	reset_fixture(Vector3i(72, 224, 74), 0.01)
	fill_box(Vector3i.ZERO, Vector3i(72, 8, 74), -3)
	fill_box(Vector3i(10, 8, 10), Vector3i(52, 30, 55), 2)
	if not upload():
		return
	var feet := Vector3(0.36, 0.083542, 0.37)
	var state := step({"body": feet})
	expect(state.body_accepted and state.grounded and state.displaced_water > 0, "Centimeter sole lost support during placement in water")
	var start: Vector3 = state.body_position
	for i in 5:
		state = step({"body": start + Vector3(0, 0, 0.01 * (i + 1))})
	expect(state.body_accepted and state.grounded and state.body_position.z > start.z + 0.045, "Centimeter actor did not wade across the flooded floor")
	check_inventory()
	print("1 cm GPU foot clearance: ", state.body_position, ", water ", state.water, ", displaced ", state.displaced_water)
	release_fixture()

func verify_flow_origins() -> void:
	reset_fixture(Vector3i(12, 6, 8), 0.04)
	fill_box(Vector3i.ZERO, Vector3i(12, 1, 8), -3)
	for x in [2, 5, 8]:
		fill_box(Vector3i(x, 2, 4), Vector3i.ONE, 2)
	if not upload():
		return
	# The first droplet can fall. The other two are still under field
	# motion, one with a matching interpolation origin and one without.
	var layer := shape.x * shape.z
	var old := positions.slice(0, 3)
	old[2] += layer
	device.buffer_update(shared[5], 0, 12, old.to_byte_array())
	device.buffer_update(shared[1], 12, 24, PackedFloat32Array([1,0,0, 0,0.2,0]).to_byte_array())
	var state := step({})
	var landed := positions.slice(0, 3)
	landed[0] -= layer
	expect(state.water_moves == 1 and device.buffer_get_data(shared[0], 0, 12).to_int32_array() == landed,
		"Gravity must only transfer the mobile droplet")
	expect(device.buffer_get_data(shared[5], 0, 12).to_int32_array() == old,
		"Flow overwrote the origin of a droplet under field motion")
	old[0] = landed[0]
	step({})
	expect(device.buffer_get_data(shared[5], 0, 12).to_int32_array() == old,
		"A resting droplet must stop interpolating after landing")
	check_inventory()
	release_fixture()

func verify_sealed_water() -> void:
	reset_fixture(Vector3i(15, 42, 15), 0.04)
	fill_box(Vector3i.ZERO, Vector3i(15, 2, 15), -3)
	fill_box(Vector3i(0, 41, 0), Vector3i(15, 1, 15), -3)
	fill_box(Vector3i(0, 2, 0), Vector3i(15, 39, 15), 2)
	if not upload():
		return
	var state := step({"body": Vector3(0.30, 0.08, 0.30)})
	expect(not state.body_active and not state.body_accepted and (int(state.body_reject_flags) & 8) != 0,
		"An actor entered a sealed, completely full basin")
	expect(state.displaced_water == 0 and device.buffer_get_data(shared[3]).to_int32_array() == cells,
		"Failed water reservation partially changed the grid")
	check_inventory()
	release_fixture()

func _initialize() -> void:
	execute.call_deferred()

func execute() -> void:
	device = RenderingServer.create_local_rendering_device()
	if device == null:
		push_error("A Vulkan RenderingDevice is required for the resident interaction regression")
		quit(1)
		return
	verify_interactions()
	verify_centimeter_support()
	verify_flow_origins()
	verify_sealed_water()
	device.free()
	quit(int(failed))
