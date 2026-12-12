extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const PITCH := .01
var failed := false
var batches := -1

func read_batches(command: RID) -> void:
	var device := RenderingServer.get_rendering_device()
	batches = device.buffer_get_data(command,4,4).decode_u32(0)

func expect_batches(solver: Solver, expected: int) -> void:
	batches = -1
	RenderingServer.call_on_render_thread(read_batches.bind(solver._work.draw_command))
	RenderingServer.force_sync()
	expect(batches == expected, "Expected %d indirect batches, received %d" % [expected,batches])

func expect(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	# Full paged world and a dense world wider than the packed X coordinate.
	for grid in [Vector3i(1296,648,1008), Vector3i(2064,32,32)]:
		await fixture(grid)
		await check_covered_shell(grid,0)
		await check_covered_shell(grid,21)
		for extra in [0,13,14,45]:
			await check_covered_shell(grid,extra,16)
	await check_near_and_offsets()
	quit(1 if failed else 0)

func check_near_and_offsets() -> void:
	var solver := Solver.new()
	root.add_child(solver)
	var cell := Vector3i(32,22,24)
	var index := cell.x + 64*cell.z + 4096*cell.y
	var seed := {"positions":PackedInt32Array([index,index+64]), "kinds":PackedInt32Array([2,3])}
	if not solver.initialize(Vector3i(64,64,64),PITCH,2,seed):
		expect(false,solver.last_error)
		solver.free()
		return
	var camera := Camera3D.new()
	root.add_child(camera)
	camera.environment = Environment.new()
	camera.environment.background_mode = Environment.BG_COLOR
	camera.environment.background_color = Color.MAGENTA
	camera.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	camera.environment.ambient_light_color = Color.WHITE
	camera.current = true
	camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	camera.size = 2*PITCH
	var center := (Vector3(cell)+Vector3.ONE*.5)*PITCH
	camera.position = center + Vector3.BACK*4*PITCH
	# Clip the stone in front. The water face touching it must survive.
	camera.near = PITCH*3
	for view in [null,camera]:
		solver.set_draw_camera(view)
		await RenderingServer.frame_post_draw
		var image := root.get_texture().get_image()
		var pixel := image.get_pixelv(image.get_size()/2)
		expect(pixel.g > pixel.r, "Near plane hid a water face exposed by clipping the stone")
	# Compare shared-view masked offsets with ordinary 7-bit offsets from
	# an interpolated camera on either side of the small-offset limit.
	camera.near = PITCH
	solver._material.set_shader_parameter("interpolation",.5)
	for distance in [15,16]:
		var delta := Vector3i(-distance,distance,-distance)
		var previous := PackedInt32Array([index+delta.x+64*delta.z+4096*delta.y])
		RenderingServer.call_on_render_thread(func() -> void:
			var device := RenderingServer.get_rendering_device()
			device.buffer_update(solver._work.shared[5],0,4,previous.to_byte_array()))
		var target := center+Vector3(delta)*(.5*PITCH)
		camera.position = target + Vector3(.07,.05,.06)
		camera.look_at(target)
		solver.set_draw_camera(null)
		await RenderingServer.frame_post_draw
		var shared := root.get_texture().get_image()
		solver.set_draw_camera(camera)
		await RenderingServer.frame_post_draw
		var reference := root.get_texture().get_image()
		var pixel := reference.get_pixelv(reference.get_size()/2)
		expect(pixel.g > pixel.r and reference.get_data()==shared.get_data(),
			"Shared view changed interpolation at displacement %s" % delta)
	camera.free()
	solver.free()

func check_covered_shell(grid: Vector3i, extra: int, side := 8) -> void:
	var solver := Solver.new()
	root.add_child(solver)
	solver.position = Vector3(2,1,-3)
	solver.rotation.y = .37
	# Two touching opaque materials cross page boundaries on all axes.
	var end := 4+side
	var count := side*side*side
	var stone := side*side*4
	var boxes := PackedInt32Array([4,4,4,end,8,end,3,0, 4,8,4,end,end,end,2,stone])
	if not solver.initialize(grid,PITCH,count+extra,{"boxes":boxes,"id_count":count,"counts":{2:count-stone,3:stone}}):
		expect(false,solver.last_error)
		solver.free()
		return
	var camera := Camera3D.new()
	root.add_child(camera)
	camera.environment = Environment.new()
	camera.environment.background_mode = Environment.BG_COLOR
	camera.environment.background_color = Color.MAGENTA
	camera.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	camera.environment.ambient_light_color = Color.WHITE
	camera.current = true
	camera.near = PITCH
	camera.far = PITCH * 7.5 * side
	camera.size = PITCH * 2.25 * side
	var target := solver.to_global(Vector3.ONE*(4+side/2)*PITCH)
	var exterior := count-(side-2)*(side-2)*(side-2)
	var complete_batches := ceili(exterior/32.0)
	# Check all octants and projections with or without spare slots.
	# The larger block also straddles a batch boundary at 14 extra slots.
	for angle in 16:
		var orthographic := angle>=8
		camera.projection = Camera3D.PROJECTION_ORTHOGONAL if orthographic else Camera3D.PROJECTION_PERSPECTIVE
		var offset := Vector3(16 if angle&1 else -16,14 if angle&2 else -14,18 if angle&4 else -18)
		camera.position = target + solver.basis * offset * PITCH * (side/8.0)
		camera.look_at(target)
		solver.set_draw_camera(null)
		await RenderingServer.frame_post_draw
		var reference := root.get_texture().get_image()
		expect(solver.debug_snapshot().drawn == exterior, "Expected the full exterior")
		expect_batches(solver,complete_batches)
		expect(reference.get_pixelv(reference.get_size()/2).b < .9, "Missing opaque reference shell")
		solver.set_draw_camera(camera)
		await RenderingServer.frame_post_draw
		var image := root.get_texture().get_image()
		expect(solver.debug_snapshot().drawn == 3*side*(side-1)+1, "Only the three visible sides should be submitted")
		# The large block has 675 single faces, 45 two-face edges and
		# one three-face corner. After splitting 14 edges only 32 cubes
		# remain. The face batches still fit in eight groups of 96.
		expect_batches(solver,3 if side==8 else (9 if extra>=14 else 10))
		expect(reference.get_data() == image.get_data(), "Covered-face removal changed the shell on %s, offset=%s, ortho=%s" % [grid,offset,orthographic])
	solver._material.set_shader_parameter("interpolation",.5)
	await RenderingServer.frame_post_draw
	expect(solver.debug_snapshot().drawn == exterior and solver.tick == 0,
		"An interpolated view must retain the complete moving shell")
	expect_batches(solver,complete_batches)
	camera.free()
	solver.free()

func fixture(grid: Vector3i) -> void:
	var solver := Solver.new()
	root.add_child(solver)
	solver.position = Vector3(2,1,-3)
	solver.rotation.y = .37
	var single := grid - Vector3i(8,8,8)
	var center := Vector3i(8,8,8)
	var layer := grid.x * grid.z
	var index := center.x + grid.x * center.z + layer * center.y
	var positions := PackedInt32Array([single.x + grid.x * single.z + layer * single.y])
	# The center crosses three page boundaries and is completely enclosed.
	for offset in [0,-1,1,-grid.x,grid.x,-layer,layer]:
		positions.append(index + offset)
	var seed := {"positions":positions, "kinds":PackedInt32Array([1,2,2,2,2,2,2,2])}
	if not solver.initialize(grid,PITCH,32,seed):
		expect(false, solver.last_error)
		solver.free()
		return
	expect(solver.debug_snapshot().drawn == 7, "Wrong exterior count without a camera")
	var camera := Camera3D.new()
	camera.environment = Environment.new()
	camera.environment.background_mode = Environment.BG_COLOR
	camera.environment.background_color = Color.MAGENTA
	root.add_child(camera)
	camera.near = PITCH
	camera.current = true
	solver.set_draw_camera(camera)
	# Change projection and move around the isolated grain without taking any
	# simulation steps. All six faces must cover the center pixel on arrival.
	var target := solver.to_global((Vector3(single)+Vector3.ONE*.5)*PITCH)
	for axis: Vector3 in [Vector3.LEFT,Vector3.RIGHT,Vector3.UP,Vector3.DOWN,Vector3.FORWARD,Vector3.BACK]:
		camera.projection = Camera3D.PROJECTION_ORTHOGONAL if axis.y else Camera3D.PROJECTION_PERSPECTIVE
		camera.size = PITCH * 6
		camera.position = target + solver.basis * axis * PITCH * 5
		camera.look_at(target, Vector3.FORWARD if axis.y else Vector3.UP)
		camera.far = PITCH * 10
		await RenderingServer.frame_post_draw
		var img := root.get_texture().get_image()
		var pixel := img.get_pixelv(img.get_size()/2)
		expect(pixel.r < .7 or pixel.b < .7 or pixel.g > .35, "Open grain face at %s on %s" % [axis,grid])
		expect(solver.debug_snapshot().drawn == 1, "Off-screen particles entered the draw list")
	camera.position = solver.to_global((Vector3(center)+Vector3(.5,.5,5.5))*PITCH)
	camera.projection = Camera3D.PROJECTION_ORTHOGONAL
	await RenderingServer.frame_post_draw
	expect(solver.debug_snapshot().drawn == 6, "Paused view switch did not repack the visible shell")
	var other := Camera3D.new()
	root.add_child(other)
	other.current = true
	await RenderingServer.frame_post_draw
	expect(solver.debug_snapshot().drawn == 7 and solver.tick == 0, "Inactive camera left stale culling or advanced the simulation")
	solver.free()
	camera.free()
	other.free()
	print("resident draw grid=", grid, " checked six views, shell and camera switch")
