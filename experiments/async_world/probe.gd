extends SceneTree

# Run against SomeAvatar with the release extension. All Node and GPU access
# stays in this SceneTree. The simulation only receives an owning RefCounted.
const PROBE_PERIOD_US := 16667
const INPUT_END := 32
const WARMUP := 8

class Presenter extends RefCounted:
	var sand: Array
	var sequence := 0

	func particle_motion(_kind: int) -> int:
		return sequence

	func compact_sand_snapshot(_cull: bool, _rows: int) -> Array:
		return sand

class Simulation extends RefCounted:
	var world: Object
	var rows := 0
	var last_water := -1
	var last_stone := -1

	func run(command: Dictionary, probe: int) -> Dictionary:
		var frame: int = command.frame
		var start := Time.get_ticks_usec()
		var probe_result := false
		if probe >= 0:
			probe_result = world.body_clear(command.feet, 0.28, 1.72)
		var placement: int = -1
		if frame == 5 or frame == 15 or frame == 23:
			var feet: Vector3 = command.feet
			if frame == 15:
				feet.x += 0.12
			if frame == 23:
				feet.y = -2.0
			placement = int(world.place_body(feet, 0.28, 1.72))
		world.set_field(command.point, command.pull)
		var physics_start := Time.get_ticks_usec()
		world.step()
		world.step()
		var simulated := Time.get_ticks_usec()
		var sand: Array = world.compact_sand_snapshot(true, rows)
		if sand.is_empty():
			return {"error": "empty sand packet"}
		rows = sand[2]
		var water: Array = []
		var stone: Array = []
		var state: Dictionary = world.status()
		if frame % 4 == 0:
			if int(state.water_version) != last_water:
				water = world.take_water_face_patches()
				last_water = state.water_version
			if int(state.stone_version) != last_stone:
				stone = world.take_stone_patches()
				last_stone = state.stone_version
		var payload: int = sand[3].size()
		for i in range(1, water.size(), 2):
			if not water[i].is_empty():
				payload += int(water[i][3].size())
		# The route moves sand and water, with fixed initial stone geometry.
		return {"frame": frame, "sand": sand, "water": water, "stone": stone,
			"applied": start, "issued": command.issued, "physics_us": simulated - physics_start,
			"simulated": simulated, "packed": Time.get_ticks_usec(), "bytes": payload,
			"placement": placement, "probe": probe, "clear": probe_result,
			"state": [state.sand, state.gravel, state.water, state.moved, state.active_water, sand[0]]}

class Exchange extends RefCounted:
	var lock := Mutex.new()
	var command_ready := Semaphore.new()
	var output_room := Semaphore.new()
	var command: Dictionary
	var output: Dictionary
	var probe := -1
	var closed := false

	func _init() -> void:
		output_room.post()

	func offer(value: Dictionary) -> bool:
		lock.lock()
		var accepted := command.is_empty()
		if accepted:
			command = value
		lock.unlock()
		if accepted:
			command_ready.post()
		return accepted

	func probe_collision(timestamp: int) -> void:
		lock.lock()
		if probe < 0:
			probe = timestamp
		lock.unlock()

	func take() -> Dictionary:
		lock.lock()
		var value := output
		output = {}
		lock.unlock()
		if not value.is_empty():
			output_room.post()
		return value

	func stop() -> void:
		lock.lock()
		closed = true
		lock.unlock()
		command_ready.post()
		output_room.post()

	func serve(sim: Simulation) -> void:
		while true:
			command_ready.wait()
			lock.lock()
			if closed:
				lock.unlock()
				return
			var next := command
			command = {}
			var request := probe
			probe = -1
			lock.unlock()
			var value := sim.run(next, request)
			output_room.wait()
			lock.lock()
			if closed:
				lock.unlock()
				return
			output = value
			lock.unlock()

var sim := Simulation.new()
var presenter := Presenter.new()
var queue := Exchange.new()
var thread := Thread.new()
var stage: Node3D
var threaded := false
var map_index := 0
var submitted := 0
var completed := -1
var next_probe := 0
var previous_frame := 0
var measure_start := 0
var latest_simulated := 0
var next_display_sample := 0
var waiting_probe := -1
var onscreen_bytes := 0
var peak_payload := 0
var peak_overlap_bound := 0
var total_payload := 0
var frame_ms: Array[float] = []
var input_ms: Array[float] = []
var age_ms: Array[float] = []
var apply_ms: Array[float] = []
var ack_ms: Array[float] = []
var physics_ms: Array[float] = []
var packing_ms: Array[float] = []
var handoff_ms: Array[float] = []
var upload_ms: Array[float] = []
var collision_replies: Array = []
var checkpoints: Array = []
var closing := false
var finish_pending := false
var last_receipt := 0

func _initialize() -> void:
	start.call_deferred()

func start() -> void:
	var args := OS.get_cmdline_user_args()
	threaded = "--async" in args
	map_index = int("--second-map" in args)
	if "--cpu-water-heads" not in args or "--overview" not in args:
		fail("Pass --cpu-water-heads and --overview to isolate World from RenderingDevice and walker callbacks.")
		return
	Engine.max_fps = 60
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
	stage = load("res://lab.tscn").instantiate()
	root.add_child(stage)
	if not stage.use_compact_sand or stage.water_quad == null or not stage.patch_water:
		fail("Run with Vulkan, compact sand, and 1 cm or 2 cm water patches.")
		return
	stage.process_mode = Node.PROCESS_MODE_DISABLED
	root.focus_exited.disconnect(stage.cancel_cast)
	sim.world = stage.world
	sim.rows = stage.sand_texture.get_height() if stage.sand_texture != null else 0
	sim.last_water = stage.water_version
	sim.last_stone = stage.stone_version
	var initial: Dictionary = sim.world.status()
	print("INITIAL ", JSON.stringify({"map": map_index, "refinement": initial.refinement,
		"sand": initial.sand, "water": initial.water, "gravel": initial.gravel,
		"grid_bytes": initial.dense_grid_bytes, "particle_bytes": initial.particle_record_bytes}))
	stage.world = presenter
	# SceneTree can quit while the worker is waiting for either mailbox.
	auto_accept_quit = false
	root.close_requested.connect(close)
	if threaded and thread.start(queue.serve.bind(sim)) != OK:
		fail("Could not start the simulation owner thread.")
		return
	process_frame.connect(frontend)

func command(frame: int, now: int) -> Dictionary:
	var route := frame * 239.0 / 31.0
	var start_pos := Vector3(3.95, 1.35, 3.87) if map_index == 0 else Vector3(3.30, 1.45, 6.57)
	var target := Vector3(6.42, 0.47, 3.87) if map_index == 0 else Vector3(3.30, 0.47, 4.40)
	var feet := Vector3(6.49, 0.18, 4.11) if map_index == 0 else Vector3(4.45, 0.18, 9.24)
	return {"frame": frame, "issued": now, "point": start_pos.lerp(target, smoothstep(72, 165, route)),
		"pull": route >= 34 and route < 180, "feet": feet}

func frontend() -> void:
	if closing:
		return
	var now := Time.get_ticks_usec()
	if measure_start > 0:
		frame_ms.append((now - previous_frame) / 1000.0)
		# A timestamped 60 Hz input stream exists independently of render pacing.
		# Account for every event between callbacks, including all delayed events.
		while next_probe <= now:
			input_ms.append((now - next_probe) / 1000.0)
			if waiting_probe < 0:
				waiting_probe = next_probe
				if threaded:
					queue.probe_collision(waiting_probe)
			next_probe += PROBE_PERIOD_US
		stage.marker.visible = true
		stage.marker.position = Vector3(4.0 + sin((now - measure_start) / 350000.0), 1.2, 4.0)
	previous_frame = now
	if finish_pending:
		finish()
		return
	var packet: Dictionary
	if threaded:
		if submitted < INPUT_END and queue.offer(command(submitted, now)):
			submitted += 1
		packet = queue.take()
	else:
		packet = sim.run(command(submitted, now), waiting_probe)
		submitted += 1
	if packet.is_empty():
		return
	if packet.has("error") or int(packet.frame) != completed + 1:
		fail("Invalid or out-of-order snapshot: " + str(packet.get("error", packet.get("frame"))))
		return
	completed = packet.frame
	var upload_start := Time.get_ticks_usec()
	presenter.sequence += 2
	presenter.sand = packet.sand
	stage.refresh_sand_texture(1.0)
	presenter.sand = []
	for i in range(0, packet.water.size(), 2):
		stage.update_water_faces(packet.water[i], packet.water[i + 1])
	if not packet.stone.is_empty():
		stage.update_patches(stage.solids, stage.stone_patches, packet.stone)
	var visible := Time.get_ticks_usec()
	if measure_start > 0:
		# Time-weight age even while the main thread is blocked inside World.step.
		while next_display_sample <= visible:
			age_ms.append((next_display_sample - latest_simulated) / 1000.0)
			next_display_sample += PROBE_PERIOD_US
	latest_simulated = packet.simulated
	if completed >= WARMUP:
		physics_ms.append(int(packet.physics_us) / 1000.0)
		packing_ms.append((int(packet.packed) - int(packet.simulated)) / 1000.0)
		handoff_ms.append((upload_start - int(packet.packed)) / 1000.0)
		upload_ms.append((visible - upload_start) / 1000.0)
		peak_payload = maxi(peak_payload, packet.bytes)
		total_payload += int(packet.bytes)
		peak_overlap_bound = maxi(peak_overlap_bound, int(packet.bytes) + onscreen_bytes)
	onscreen_bytes = packet.bytes
	if int(packet.probe) >= 0:
		apply_ms.append((int(packet.applied) - int(packet.probe)) / 1000.0)
		ack_ms.append((visible - int(packet.probe)) / 1000.0)
		waiting_probe = -1
	if int(packet.placement) >= 0:
		collision_replies.append([completed, packet.placement])
	if completed in [0, 5, 15, 23, INPUT_END - 1]:
		checkpoints.append([completed, packet.state])
	if completed == WARMUP - 1:
		measure_start = Time.get_ticks_usec()
		previous_frame = measure_start
		next_probe = measure_start
		next_display_sample = measure_start
	if completed == INPUT_END - 1:
		last_receipt = visible
		finish_pending = true

func summary(samples: Array[float]) -> Array:
	if samples.is_empty():
		return []
	samples.sort()
	return [snappedf(samples[ceili(samples.size() * 0.5) - 1], 0.001),
		snappedf(samples[ceili(samples.size() * 0.95) - 1], 0.001)]

func finish() -> void:
	print("ASYNC_WORLD ", JSON.stringify({"mode": "async" if threaded else "sync", "map": map_index,
		"main_frames": frame_ms.size(), "input_events": input_ms.size(), "collision_acks": ack_ms.size(),
		"physics_batches": physics_ms.size(), "ticks_per_second": (INPUT_END - WARMUP) * 2000000.0 / (last_receipt - measure_start),
		"main_frame_ms": summary(frame_ms), "input_service_ms": summary(input_ms),
		"displayed_snapshot_age_ms": summary(age_ms), "collision_apply_ms": summary(apply_ms),
		"collision_visible_ack_ms": summary(ack_ms), "physics_batch_ms": summary(physics_ms),
		"pack_ms": summary(packing_ms), "mailbox_to_main_ms": summary(handoff_ms), "upload_ms": summary(upload_ms),
		"total_payload_bytes": total_payload, "peak_packet_bytes": peak_payload,
		"max_adjacent_packets_bytes": peak_overlap_bound, "placement_replies": collision_replies,
		"checkpoints": checkpoints}))
	close()

func close() -> void:
	closing = true
	if thread.is_started():
		queue.stop()
		thread.wait_to_finish()
	quit(0 if finish_pending else 1)

func fail(reason: String) -> void:
	push_error(reason)
	close()
