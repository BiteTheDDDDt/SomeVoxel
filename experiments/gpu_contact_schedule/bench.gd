extends SceneTree

const PHASES := ["integrate", "x0", "x1", "y0", "y1", "z0", "z1"]
const CHECKS := [25, 32, 48, 64]
var rd: RenderingDevice
var pipeline: RID
var uniforms: RID
var buffers: Array[RID] = []
var fixture: Dictionary
var groups: int
var output: String
var rounds := 1
var support := false

func _initialize() -> void:
	go.call_deferred()

func go() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() != 5 or args[2] not in ["resident", "timing", "profile"] or args[3] not in ["1","4","8"] or args[4] not in ["basic","support"]:
		push_error("Expected fixture-directory output-directory resident|timing|profile 1|4|8 basic|support")
		quit(1)
		return
	var root: String = args[0]
	rounds = args[3].to_int()
	support = args[4] == "support"
	output = args[1]
	DirAccess.make_dir_recursive_absolute(output)
	fixture = JSON.parse_string(FileAccess.get_file_as_string(root.path_join("fixture.json")))
	var n: int = fixture.sand
	groups = ceili(n / 128.0)
	rd = RenderingServer.create_local_rendering_device()
	if not rd or groups > rd.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X):
		push_error("A Vulkan device supporting this dispatch size is required")
		quit(1)
		return
	var source := RDShaderSource.new()
	source.source_compute = FileAccess.get_file_as_string("res://contact.glsl.txt")
	var code := rd.shader_compile_spirv_from_source(source)
	var error := code.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty():
		push_error(error)
		quit(1)
		return
	var shader := rd.shader_create_from_spirv(code)
	pipeline = rd.compute_pipeline_create(shader)
	var bindings: Array[RDUniform] = []
	var sizes: Array = []
	var load_ms := 0.0
	var upload_ms := 0.0
	for filename: String in ["position.i32","velocity.f32","travel.f32","cells.i32","",""]:
		var begin := Time.get_ticks_usec()
		var bytes := FileAccess.get_file_as_bytes(root.path_join(filename)) if filename else PackedByteArray()
		var index := buffers.size()
		if index == 4:
			bytes.resize(32)
			bytes.fill(0)
		load_ms += (Time.get_ticks_usec()-begin)/1000.0
		var size_bytes := n*4 if index == 5 else bytes.size()
		if size_bytes <= 0:
			push_error("Missing input for " + filename)
			quit(1)
			return
		sizes.append(size_bytes)
		begin = Time.get_ticks_usec()
		var rid := rd.storage_buffer_create(size_bytes,bytes)
		if not rid.is_valid():
			push_error("Buffer allocation failed")
			quit(1)
			return
		buffers.append(rid)
		upload_ms += (Time.get_ticks_usec()-begin)/1000.0
		var uniform := RDUniform.new()
		uniform.binding = index
		uniform.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		uniform.add_id(rid)
		bindings.append(uniform)
	uniforms = rd.uniform_set_create(bindings,shader,0)
	var begin := Time.get_ticks_usec()
	rd.submit()
	rd.sync()
	var upload_fence_ms := (Time.get_ticks_usec()-begin)/1000.0
	var results := {"mode":args[2],"rounds":rounds,"support":support,"device":rd.get_device_name(),"map":fixture.map,"sand":n,"bytes":sizes,
		"disk_load_ms":load_ms,"allocation_upload_ms":upload_ms,"upload_submit_wait_ms":upload_fence_ms,
		"batches":[],"checkpoints":{}}
	var tick := 24
	while tick < 64:
		var steps := 1 if tick in [24,25] else 2
		var profiled: bool = args[2] == "profile"
		begin = Time.get_ticks_usec()
		var list := -1
		if not profiled:
			list = begin_list()
		for substep in steps:
			for stage in (1+6*rounds):
				var phase := 0 if stage==0 else 1+(stage-1)%6
				if profiled:
					rd.capture_timestamp("contact/%d/%d" % [tick+substep,stage])
					list = begin_list()
				var push := constants(tick+substep,phase)
				rd.compute_list_set_push_constant(list,push,push.size())
				rd.compute_list_dispatch(list,groups,1,1)
				if profiled:
					rd.compute_list_end()
				elif substep+1 < steps or stage < rounds*6:
					rd.compute_list_add_barrier(list)
		if profiled:
			rd.capture_timestamp("contact/%d/0" % (tick+steps))
		else:
			rd.compute_list_end()
		var recorded := Time.get_ticks_usec()
		rd.submit()
		var submitted := Time.get_ticks_usec()
		rd.sync()
		var done := Time.get_ticks_usec()
		var batch := {"first_tick":tick,"steps":steps,"record_ms":(recorded-begin)/1000.0,
			"submit_ms":(submitted-recorded)/1000.0,"wait_ms":(done-submitted)/1000.0,"wall_ms":(done-begin)/1000.0}
		if profiled:
			var marks := {}
			for j in rd.get_captured_timestamps_count():
				marks[rd.get_captured_timestamp_name(j)] = rd.get_captured_timestamp_gpu_time(j)
			var timings: Array = []
			for t in range(tick,tick+steps):
				var row: Array = []
				for i in (1+6*rounds):
					var a := "contact/%d/%d" % [t,i]
					var b := "contact/%d/%d" % [t+(1 if i==rounds*6 else 0),(i+1)%(1+6*rounds)]
					if marks.has(a) and marks.has(b):
						row.append((marks[b]-marks[a])/1000000.0)
				timings.append(row)
			batch["gpu_phase_ms"] = timings
		results.batches.append(batch)
		tick += steps
		if tick in CHECKS:
			var check := {}
			begin = Time.get_ticks_usec()
			var stats := rd.buffer_get_data(buffers[4]).to_int32_array()
			check["counter_read_ms"] = (Time.get_ticks_usec()-begin)/1000.0
			check["cumulative_counts"] = Array(stats)
			if args[2] == "resident":
				var current := read_result(check,"position",0,tick)
				var prev := read_result(check,"previous",5,tick)
				check["two_draw_buffers_read_ms"] = current+prev
				read_result(check,"velocity",1,tick)
				if tick==64:
					read_result(check,"cells",3,tick)
			results.checkpoints[str(tick)] = check
			print("tick=",tick," counts=",stats)
	var f := FileAccess.open(output.path_join("timing.json"),FileAccess.WRITE)
	f.store_string(JSON.stringify(results,"\t"))
	f.close()
	for rid: RID in [uniforms,pipeline,shader]:
		rd.free_rid(rid)
	for rid in buffers:
		rd.free_rid(rid)
	rd.free()
	quit(0)

func read_result(check: Dictionary, label: String, idx: int, tick: int) -> float:
	var begin := Time.get_ticks_usec()
	var result := rd.buffer_get_data(buffers[idx])
	var ms := (Time.get_ticks_usec()-begin)/1000.0
	check[label+"_read_ms"] = ms
	var f := FileAccess.open(output.path_join("%s%d.bin" % [label,tick]),FileAccess.WRITE)
	f.store_buffer(result)
	f.close()
	return ms

func begin_list() -> int:
	var list := rd.compute_list_begin()
	rd.compute_list_bind_compute_pipeline(list,pipeline)
	rd.compute_list_bind_uniform_set(list,uniforms,0)
	return list

func constants(tick: int, phase: int) -> PackedByteArray:
	var size: Array = fixture.size
	var origin: Array = fixture.origin
	var field: Array = fixture.fields[tick-24]
	var b := PackedInt32Array([size[0],size[1],size[2],fixture.sand,origin[0],origin[1],origin[2],phase]).to_byte_array()
	b.append_array(PackedFloat32Array(field).to_byte_array())
	b.append_array(PackedInt32Array([int(support),fixture.world[0],fixture.world[2],0]).to_byte_array())
	return b
