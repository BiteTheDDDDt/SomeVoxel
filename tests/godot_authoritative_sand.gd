extends SceneTree

# Run with the installed GDExtension and a Vulkan renderer. The headless variant
# verifies the native stream before it is sent to the render thread.
func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	var world: Object = ClassDB.instantiate("VoxelWorld")
	if not world or not world.has_method("sand_draw_state"):
		quit(1)
		return
	# Fine sand plus one 2-, 4- and 8-cell coarse grain at aligned origins.
	var boxes := PackedInt32Array([0,0,0,60,1,60,1, 2,1,2,20,16,20,2,
		24,8,24,32,16,32,8, 32,8,32,36,12,36,7, 40,6,40,42,8,42,4])
	if not world.load_boxes(boxes):
		quit(1)
		return
	var native: Array = world.sand_draw_state()
	var layout: Vector3i = native[0]
	var legacy: Array = world.sand_snapshot(false,0)
	for i in legacy[0]:
		var entry := decoded_legacy(legacy,i,layout)
		if entry.x!=native[3].decode_u32(i*4) or entry.y!=native[4].decode_u32(i*4):
			push_error("Native endpoint mismatch at ID %d." % i)
			quit(1)
			return
	if DisplayServer.get_name()=="headless":
		print("Authoritative native endpoints verified: ",legacy[0])
		quit()
		return
	var renderer = load("res://addons/somevoxel/presentation/authoritative_sand.gd").new()
	root.add_child(renderer)
	if not renderer.initialize(world,world.status().cell_size):
		push_error(renderer.last_error)
		quit(1)
		return
	var verified := 0
	for step in 8:
		if step:
			world.set_field(Vector3(1.15,1.4,1.05),true)
			world.step()
			world.step()
		for cull: bool in [false,true]:
			renderer.present(world,0.37,cull)
			var result: Dictionary = renderer.debug_snapshot(true)
			legacy=world.sand_snapshot(cull,0)
			if result.drawn!=legacy[0]:
				push_error("GPU and native visibility counts differ.")
				quit(1)
				return
			var records: PackedByteArray = result.records
			for i in result.drawn:
				var low:=int(records.decode_float(i*16+8))
				var actual:=Vector3i((int(records.decode_float(i*16))<<8)|(low&255),
					(int(records.decode_float(i*16+4))<<8)|(low>>8),int(records.decode_float(i*16+12))-1)
				if actual!=decoded_legacy(legacy,i,layout):
					push_error("GPU endpoints or material differ at visible slot %d, step %d." % [i,step])
					quit(1)
					return
				verified+=1
		await process_frame
	renderer.shutdown()
	print("Authoritative GPU endpoint and palette records verified: ",verified)
	quit()

func decoded_legacy(packet: Array, i: int, shape: Vector3i) -> Vector3i:
	var data: PackedByteArray = packet[3]
	var shift: Vector3i = packet[4]
	var a:=int(data.decode_float(i*16))
	var b:=int(data.decode_float(i*16+4))
	var c:=int(data.decode_float(i*16+8))
	var palette:=int(data.decode_float(i*16+12))
	if shift.x<0: return Vector3i((a<<8)|(c&255),(b<<8)|(c>>8),palette)
	var packed:=Vector3i(a,b,c)
	var p:=Vector3i.ZERO
	var q:=Vector3i.ZERO
	for axis in 3:
		p[axis]=packed[axis]&((1<<shift[axis])-1)
		q[axis]=packed[axis]>>shift[axis]
	return Vector3i(p.x+shape.x*(p.z+shape.z*p.y),q.x+shape.x*(q.z+shape.z*q.y),palette)
