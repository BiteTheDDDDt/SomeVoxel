extends SceneTree
const Solver=preload("res://addons/somevoxel/gpu/resident/solver.gd")
var failures:=0

func check(ok: bool, message: String) -> void:
	if not ok:
		failures+=1
		push_error(message)

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	for size in [Vector3i(64,48,64),Vector3i(1296,648,1008)]:
		await fixture(size)
	quit(1 if failures else 0)

func fixture(size: Vector3i) -> void:
	var h:=.04 if size.x==64 else .01
	var layers:=4 if size.x==64 else 18
	var solver:=Solver.new()
	root.add_child(solver)
	var area:=size.x*size.z
	var seed:={"floor_layers":layers,"editable_floor":true,"positions":PackedInt32Array([1+area*layers]),"kinds":PackedInt32Array([1])}
	if not solver.initialize(size,h,4096,seed):
		check(false,solver.last_error);return
	var at:=32+size.x*32
	var target:=(Vector3(32.5,layers-.5,32.5))*h
	var ore:=at+area*(layers-1)
	var before:=solver.debug_snapshot(PackedInt32Array([at,ore]))
	check(before.probe_cells==PackedInt32Array([-3,-3]),"Authored floor did not cover bedrock and the top cell")
	var mesh:=MeshInstance3D.new()
	var box:=BoxMesh.new()
	box.size=Vector3(size.x,layers,size.z)*h
	mesh.mesh=box;mesh.position=box.size*.5
	mesh.material_override=solver.floor_material()
	root.add_child(mesh)
	# This emissive marker sits inside the initial slab, below its intact top.
	# It is visible from above only after the drawn floor has an actual opening.
	var marker:=MeshInstance3D.new()
	var plate:=BoxMesh.new()
	plate.size=Vector3(.75,.1,.75)*h
	marker.mesh=plate
	marker.position=Vector3(target.x,target.y-.55*h,target.z)
	var tint:=StandardMaterial3D.new()
	tint.shading_mode=BaseMaterial3D.SHADING_MODE_UNSHADED
	tint.albedo_color=Color(1,0,1)
	marker.material_override=tint
	root.add_child(marker)
	var camera:=Camera3D.new()
	root.add_child(camera)
	camera.projection=Camera3D.PROJECTION_ORTHOGONAL;camera.size=h*9
	camera.position=target+Vector3.UP*.9
	camera.look_at(target,Vector3.FORWARD)
	camera.current=true
	await RenderingServer.frame_post_draw
	var img:=root.get_texture().get_image()
	var pixel:=Vector2i(img.get_width()/2,img.get_height()/2)
	var a:=img.get_pixelv(pixel)
	check(a.r<.7 or a.b<.7 or a.g>.35,"The intact floor incorrectly exposed an internal marker")
	solver.step(1,{"action":"impact","action_id":1,"point":target,"direction":Vector3.RIGHT,"radius":2.2*h,"strength":1},Vector3.ZERO,false)
	solver.step(12,{},Vector3.ZERO,false)
	var after:=solver.debug_snapshot(PackedInt32Array([at,ore]))
	check(after.floor_detached>0 and after.fractured>=after.floor_detached and after.probe_cells[0]==-3 and after.probe_cells[1]!=-3,"Editable stone/bedrock occupancy was inconsistent")
	check(after.stone_with_base==before.stone_with_base,"Fracture changed total stone mass")
	# A detached fragment can still occupy the line of sight. Isolate the
	# submitted floor mesh after checking the live debris inventory above.
	solver.hide()
	await RenderingServer.frame_post_draw
	await RenderingServer.frame_post_draw
	var b:=root.get_texture().get_image().get_pixelv(pixel)
	check(b.r>.7 and b.b>.7 and b.g<.35,"The camera could not see the marker through the excavated floor")
	print("resident floor grid=",size," new rock IDs=",after.floor_detached," mass=",after.stone_with_base," intact=",a," opened=",b)
	mesh.material_override=null
	solver.shutdown()
	camera.free();marker.free();mesh.free();solver.free()
