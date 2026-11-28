extends SceneTree

const WIDTH := 2048
const FIRST_TICK := 24
const LAST_TICK := 64
const WARMUP := 8

# Only render-thread methods use the main RenderingDevice and its RIDs.
class DeviceWork extends RefCounted:
	var rd: RenderingDevice
	var fixture: Dictionary
	var directory: String
	var bounce := false
	var n: int
	var rows: int
	var textures: Array[RID] = []
	var buffers: Array[RID] = []
	var shaders: Array[RID] = []
	var pipelines: Array[RID] = []
	var sets: Array[RID] = []
	var groups: int
	var samples: Dictionary
	var gpu_marks: Dictionary
	var error := ""
	var verification: Dictionary
	var pack_constants: PackedByteArray
	var contact_sha256 := ""

	func make_texture() -> RID:
		var format := RDTextureFormat.new()
		format.format = RenderingDevice.DATA_FORMAT_R16G16B16A16_UINT
		format.width = WIDTH
		format.height = rows
		format.texture_type = RenderingDevice.TEXTURE_TYPE_2D
		format.usage_bits = RenderingDevice.TEXTURE_USAGE_STORAGE_BIT | RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT | RenderingDevice.TEXTURE_USAGE_CAN_COPY_FROM_BIT | RenderingDevice.TEXTURE_USAGE_CAN_UPDATE_BIT
		return rd.texture_create(format, RDTextureView.new())

	func pipeline(path: String) -> void:
		var source := RDShaderSource.new()
		source.source_compute = FileAccess.get_file_as_string(path)
		var spv := rd.shader_compile_spirv_from_source(source)
		var diagnostic := spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not diagnostic.is_empty():
			error = diagnostic
			return
		var shader := rd.shader_create_from_spirv(spv)
		shaders.append(shader)
		pipelines.append(rd.compute_pipeline_create(shader))

	func binding(index: int, rid: RID, kind: int) -> RDUniform:
		var u := RDUniform.new()
		u.binding = index
		u.uniform_type = kind
		u.add_id(rid)
		return u

	func prepare() -> void:
		rd = RenderingServer.get_rendering_device()
		var here := ProjectSettings.globalize_path("res://")
		var contact_path := here.path_join("../gpu_contact_schedule/contact.glsl.txt").simplify_path()
		contact_sha256 = FileAccess.get_sha256(contact_path)
		pipeline(contact_path)
		pipeline("res://pack.glsl.txt")
		if not error.is_empty():
			return
		n = fixture.sand
		rows = ceili((n + 1) / float(WIDTH))
		groups = ceili(n / 128.0)
		var contacts: Array[RDUniform] = []
		for filename: String in ["position.i32", "velocity.f32", "travel.f32", "cells.i32", "", ""]:
			var data := FileAccess.get_file_as_bytes(directory.path_join(filename)) if filename else PackedByteArray()
			var index := buffers.size()
			if index == 4:
				data.resize(32)
				data.fill(0)
			var bytes := n * 4 if index == 5 else data.size()
			if bytes == 0:
				error = "Missing fixture buffer " + filename
				return
			var rid := rd.storage_buffer_create(bytes, data)
			if not rid.is_valid():
				error = "Could not allocate fixture buffer " + filename
				return
			buffers.append(rid)
			contacts.append(binding(index, rid, RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER))
		sets.append(rd.uniform_set_create(contacts, shaders[0], 0))
		textures.append(make_texture())
		if bounce:
			textures.append(make_texture())
		if not textures[0].is_valid() or not textures.back().is_valid():
			error = "R16G16B16A16_UINT storage/sampling texture unavailable"
			return
		var packing: Array[RDUniform] = [
			binding(0, buffers[0], RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER),
			binding(1, buffers[5], RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER),
			binding(2, textures[0], RenderingDevice.UNIFORM_TYPE_IMAGE)]
		sets.append(rd.uniform_set_create(packing, shaders[1], 0))
		pack_constants = PackedInt32Array([n, WIDTH, rows * WIDTH, 0]).to_byte_array()

	func collect_timestamps() -> void:
		for i in rd.get_captured_timestamps_count():
			var tag := rd.get_captured_timestamp_name(i)
			if tag.begins_with("draw-probe/"):
				gpu_marks[tag] = rd.get_captured_timestamp_gpu_time(i)

	func dispatch(tick: int) -> void:
		collect_timestamps()
		var start := Time.get_ticks_usec()
		rd.capture_timestamp("draw-probe/%d/start" % tick)
		var list := rd.compute_list_begin()
		rd.compute_list_bind_compute_pipeline(list, pipelines[0])
		rd.compute_list_bind_uniform_set(list, sets[0], 0)
		var size: Array = fixture.size
		var origin: Array = fixture.origin
		for phase in 7:
			var push := PackedInt32Array([size[0],size[1],size[2],n,origin[0],origin[1],origin[2],phase]).to_byte_array()
			push.append_array(PackedFloat32Array(fixture.fields[tick - FIRST_TICK]).to_byte_array())
			push.append_array(PackedInt32Array([0, fixture.world[0], fixture.world[2], 0]).to_byte_array())
			rd.compute_list_set_push_constant(list, push, push.size())
			rd.compute_list_dispatch(list, groups, 1, 1)
			rd.compute_list_add_barrier(list)
		rd.compute_list_bind_compute_pipeline(list, pipelines[1])
		rd.compute_list_bind_uniform_set(list, sets[1], 0)
		pack_constants.encode_u32(12, tick + 1)
		rd.compute_list_set_push_constant(list, pack_constants, pack_constants.size())
		rd.compute_list_dispatch(list, ceili(WIDTH * rows / 128.0), 1, 1)
		rd.compute_list_end()
		rd.capture_timestamp("draw-probe/%d/end" % tick)
		var encoded := Time.get_ticks_usec()
		var fetched := encoded
		if bounce:
			var bytes := rd.texture_get_data(textures[0], 0)
			fetched = Time.get_ticks_usec()
			collect_timestamps()
			if bytes.size() != WIDTH * rows * 8 or rd.texture_update(textures[1], 0, bytes) != OK:
				error = "Texture readback/upload failed"
		var done := Time.get_ticks_usec()
		samples[tick] = [(encoded - start) / 1000.0, (fetched - encoded) / 1000.0, (done - fetched) / 1000.0]

	func validate() -> void:
		collect_timestamps()
		var pixels := rd.texture_get_data(textures.back(), 0)
		var hash := HashingContext.new()
		hash.start(HashingContext.HASH_SHA256)
		hash.update(pixels)
		verification = {"packed_sha256": hash.finish().hex_encode(), "output_bytes": pixels.size(),
			"counts": Array(rd.buffer_get_data(buffers[4]).to_int32_array())}

	func release() -> void:
		for group in [sets, pipelines, shaders, textures, buffers]:
			for rid: RID in group:
				if rid.is_valid(): rd.free_rid(rid)

var worker := DeviceWork.new()
var wrapper := Texture2DRD.new()
var material := ShaderMaterial.new()
var output_dir := ""
var frame_ms: Array = []
var gpu_draw_ms: Array = []
var instances: MultiMeshInstance3D
var captures: Array = []
var final_image: Image

func _initialize() -> void:
	start.call_deferred()

func start() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() != 3 or args[2] not in ["resident", "bounce"]:
		fail("Expected fixture_directory output_directory resident|bounce")
		return
	worker.directory = args[0]
	output_dir = args[1]
	DirAccess.make_dir_recursive_absolute(output_dir)
	worker.bounce = args[2] == "bounce"
	worker.fixture = JSON.parse_string(FileAccess.get_file_as_string(worker.directory.path_join("fixture.json")))
	if not RenderingServer.get_rendering_device() or worker.fixture.is_empty():
		fail("A Vulkan renderer and exported contact fixture are required.")
		return
	RenderingServer.call_on_render_thread(worker.prepare)
	RenderingServer.force_sync()
	if not worker.error.is_empty():
		fail(worker.error)
		return
	wrapper.texture_rd_rid = worker.textures.back()
	prepare_scene()
	RenderingServer.viewport_set_measure_render_time(root.get_viewport_rid(), true)
	for tick in range(FIRST_TICK, LAST_TICK):
		await process_frame
		var start_us := Time.get_ticks_usec()
		RenderingServer.call_on_render_thread(worker.dispatch.bind(tick))
		await RenderingServer.frame_post_draw
		if tick >= FIRST_TICK + WARMUP:
			frame_ms.append([tick, start_us, Time.get_ticks_usec()])
			gpu_draw_ms.append(RenderingServer.viewport_get_measured_render_time_gpu(root.get_viewport_rid()))
		if tick in [FIRST_TICK, FIRST_TICK + 1, LAST_TICK - 1]:
			var capture := root.get_texture().get_image()
			var stamp := 0
			for bit in 8:
				if capture.get_pixel(5 + 10 * bit, 5).r > 0.5:
					stamp |= 1 << bit
			captures.append([tick + 1, stamp])
			if stamp != tick + 1:
				fail("The rendered material sampled tick %d, expected %d." % [stamp, tick + 1])
				return
			if tick == LAST_TICK - 1:
				final_image = capture
	for i in 8:
		await process_frame
		RenderingServer.call_on_render_thread(worker.collect_timestamps)
		await RenderingServer.frame_post_draw
	RenderingServer.call_on_render_thread(worker.validate)
	RenderingServer.force_sync()
	if not worker.error.is_empty():
		fail(worker.error)
		return
	var image := final_image
	if image == null or image.save_png(output_dir.path_join("frame64.png")) != OK:
		fail("Final viewport capture failed")
		return
	var screenshot := HashingContext.new()
	screenshot.start(HashingContext.HASH_SHA256)
	screenshot.update(image.get_data())
	var foreground_samples := 0
	var background := image.get_pixel(0, image.get_height() - 1)
	for y in range(16, image.get_height(), 4):
		for x in range(0, image.get_width(), 4):
			var pixel := image.get_pixel(x, y)
			if pixel.r > background.r + 0.08 and pixel.r > pixel.b:
				foreground_samples += 1
	var result := {"mode": args[2], "foreground_samples_every_four_pixels": foreground_samples, "map": worker.fixture.map, "sand": worker.n,
		"contact_shader_sha256": worker.contact_sha256, "rendered_frame_stamps": captures, "verification": worker.verification, "screen_sha256": screenshot.finish().hex_encode(),
		"viewport_size": [image.get_width(), image.get_height()], "frames": [],
		"host_read_bytes_per_tick": WIDTH * worker.rows * 8 if worker.bounce else 0,
		"host_upload_bytes_per_tick": WIDTH * worker.rows * 8 if worker.bounce else 0}
	for i in frame_ms.size():
		var sample: Array = frame_ms[i]
		var tick: int = sample[0]
		var a := "draw-probe/%d/start" % tick
		var b := "draw-probe/%d/end" % tick
		var gpu_ms := (int(worker.gpu_marks[b]) - int(worker.gpu_marks[a])) / 1000000.0 if worker.gpu_marks.has(a) and worker.gpu_marks.has(b) else -1.0
		var times: Array = worker.samples[tick]
		result.frames.append({"tick": tick + 1,
			"frame_interval_ms": (sample[1] - frame_ms[i-1][1]) / 1000.0 if i else null,
			"process_to_post_draw_ms": (sample[2] - sample[1]) / 1000.0,
			"gpu_contact_and_pack_ms": gpu_ms, "viewport_gpu_ms": gpu_draw_ms[i],
			"cpu_encode_ms": times[0], "cpu_read_wait_ms": times[1], "cpu_reupload_ms": times[2]})
	var file := FileAccess.open(output_dir.path_join("timing.json"), FileAccess.WRITE)
	file.store_string(JSON.stringify(result, "\t"))
	file.close()
	print("Completed ", args[2], " ", result.sand, " particles, ", result.frames.size(), " frames, image ", result.screen_sha256)
	material.set_shader_parameter("cells", null)
	wrapper.texture_rd_rid = RID()
	RenderingServer.force_sync()
	RenderingServer.call_on_render_thread(worker.release)
	RenderingServer.force_sync()
	quit()

func prepare_scene() -> void:
	var camera := Camera3D.new()
	root.add_child(camera)
	camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	camera.size = 6.8
	camera.position = Vector3(6.3,5.0,9)
	camera.look_at(Vector3(3.55,0.65,4.15))
	camera.current = true
	material.shader = load("res://sand.gdshader")
	material.set_shader_parameter("cells", wrapper)
	material.set_shader_parameter("draw_count", worker.n)
	material.set_shader_parameter("crop_shape", Vector3i(worker.fixture.size[0],worker.fixture.size[1],worker.fixture.size[2]))
	material.set_shader_parameter("crop_origin", Vector3i(worker.fixture.origin[0],worker.fixture.origin[1],worker.fixture.origin[2]))
	var geometry := ArrayMesh.new()
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	var vertices := PackedVector3Array()
	vertices.resize(WIDTH)
	arrays[Mesh.ARRAY_VERTEX] = vertices
	geometry.add_surface_from_arrays(Mesh.PRIMITIVE_POINTS, arrays)
	var mesh := MultiMesh.new()
	mesh.transform_format = MultiMesh.TRANSFORM_3D
	mesh.mesh = geometry
	mesh.instance_count = worker.rows
	var transforms := PackedFloat32Array()
	transforms.resize(worker.rows * 12)
	for offset in range(0, transforms.size(), 12):
		transforms[offset] = 1.0
		transforms[offset + 5] = 1.0
		transforms[offset + 10] = 1.0
	mesh.buffer = transforms
	mesh.custom_aabb = AABB(Vector3.ZERO, Vector3(13,7,11))
	instances = MultiMeshInstance3D.new()
	instances.multimesh = mesh
	instances.material_override = material
	instances.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	root.add_child(instances)
	var marker := ColorRect.new()
	marker.size = Vector2(80, 10)
	var barcode := ShaderMaterial.new()
	barcode.shader = load("res://tick.gdshader")
	barcode.set_shader_parameter("cells", wrapper)
	barcode.set_shader_parameter("last_texel", Vector2i(WIDTH - 1, worker.rows - 1))
	marker.material = barcode
	root.add_child(marker)

func fail(message: String) -> void:
	push_error(message)
	quit(1)
