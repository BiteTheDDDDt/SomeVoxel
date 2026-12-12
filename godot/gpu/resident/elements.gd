extends RefCounted

## Bits select mobile materials by their resident IDs. Sand uses the separate
## contact integrator, so applications can combine its force with this mask.
enum Pull { WATER = 1 << 2, LAVA = 1 << 14, VINE = 1 << 15, MUD = 1 << 16 }
const PULLABLE := Pull.WATER | Pull.LAVA | Pull.VINE | Pull.MUD

# All persistent material, water and thermal decisions are made by the compute
# shader. The CPU only schedules phases and decodes bounded display feedback.
const FEEDBACK_WORDS := 32 + 64 * 3 + 128 * 3
const STAT_NAMES := [
	"burning", "jet_count", "air_water", "air_collected", "steam_collected",
	"air_recharged", "mud_formed", "mud_dried", "frozen", "melted", "boiled",
	"lava_solidified", "charred", "ashed", "element_field_moves", "support_falls",
	"humidity", "nearby_steam", "jet_contacts", "element_allocation_failures",
	"wind_moves", "water_field_moves", "vine_moves", "element_tick"
]
var error := ""
var device: RenderingDevice
var dimensions := Vector3i.ZERO
var climate_dimensions := Vector3i.ZERO
var cell_size := 0.0
var capacity := 0
var water_loops: Array[PackedByteArray] = []
var climate_width := 1
var shader := RID()
var pipeline := RID()
var uniform_set := RID()
var buffers: Array[RID] = []
var weather_ready := false
var element_world := false
var seeded_elements := false
var seeded_water := false
var extra_water := false
var inspect_external_motion := false
var sand_possible := false
var page_count := 0
var use_schedule := false
var storage_bytes := 0
var jet_deadline := -1
var next_pulse := 0

func structural_history() -> RID:
	return buffers[0]

func feedback_buffer() -> RID:
	return buffers[2]

func motion_pages() -> RID:
	return buffers[5]

static func has_source(seed: Dictionary, sources: Array, unknown: bool) -> bool:
	var counts: Dictionary = seed.get("counts", {})
	var ranges: Dictionary = seed.get("kind_ranges", {})
	# A hint can confirm a source but missing entries cannot rule one out.
	for k in sources:
		if int(counts.get(k, 0)) > 0 or ranges.has(k): return true
	var kinds: PackedInt32Array = seed.get("kinds", PackedInt32Array())
	for k in sources:
		if kinds.has(k): return true
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	for i in range(6, boxes.size(), 8):
		if boxes[i] in sources: return true
	# Standalone callers may upload the real seed directly to GPU buffers.
	# Even positive counts or ranges for one source say nothing about others.
	return unknown and kinds.is_empty() and boxes.is_empty()

# When a seed opts into page filtering, derive its actual material bounds.
# Partial hints could otherwise skip wetting or omit support storage even
# after the CPU has correctly detected water, sand or ice.
static func material_ranges(seed: Dictionary) -> Dictionary:
	var supplied: Dictionary = seed.get("kind_ranges", {})
	if supplied.is_empty(): return supplied
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	var kinds: PackedInt32Array = seed.get("kinds", PackedInt32Array())
	var ranges := {}
	if not boxes.is_empty():
		# Validated boxes cover all initialized IDs in increasing order.
		for i in range(0, boxes.size(), 8):
			var k := boxes[i+6]
			var first := boxes[i+7]
			var volume := (boxes[i+3]-boxes[i])*(boxes[i+4]-boxes[i+1])*(boxes[i+5]-boxes[i+2])
			var span: Vector2i = ranges.get(k,Vector2i(first,first))
			ranges[k] = Vector2i(span.x,first+volume)
	elif not kinds.is_empty():
		for k in range(1,21):
			var first := kinds.find(k)
			if first >= 0: ranges[k] = Vector2i(first,kinds.rfind(k)+1)
	else:
		# Standalone callers may provide only opaque GPU buffers.
		return supplied
	return ranges

static func has_sand_source(seed: Dictionary) -> bool:
	# Mud can dry and authored grains can split into fine sand. A caller
	# supplying only GPU buffers cannot rule out sand.
	return has_source(seed, [1, 16, 18, 19, 20], true)

func prepare(rd: RenderingDevice, shared: Array[RID], dims: Vector3i, pitch: float, maximum: int, seed: Dictionary = {}) -> bool:
	device = rd
	dimensions = dims
	cell_size = pitch
	capacity = maximum
	if pitch <= 0.0 or maximum <= 0 or shared.size() != 7:
		error = "Invalid resident element dimensions or shared buffers."
		return false
	# Boxes and particle arrays can omit counts. Authored ice or steam can
	# become water outside the initial liquid ID range even without a field.
	element_world = bool(seed.get("has_elements", false)) or has_source(seed, [5, 11, 12, 13, 14, 15, 16, 17], not seed.has("has_elements"))
	seeded_elements = element_world
	seeded_water = has_source(seed, [2], true)
	inspect_external_motion = not seed.get("velocities",PackedFloat32Array()).is_empty()
	sand_possible = has_sand_source(seed)
	climate_width = maxi(1, roundi(0.72 / pitch))
	for a in 3:
		climate_dimensions[a] = ceili(dims[a] / float(climate_width))
	var spv: RDShaderSPIRV = preload("elements.glsl").get_spirv()
	error = spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
	if not error.is_empty():
		return false
	shader = device.shader_create_from_spirv(spv)
	if not shader.is_valid():
		error = "Failed to create resident material shader."
		return false
	pipeline = device.compute_pipeline_create(shader)
	if not pipeline.is_valid():
		error = "Failed to create resident material pipeline."
		return false
	var tiles := climate_dimensions.x * climate_dimensions.y * climate_dimensions.z
	page_count = ceili(maximum / 1024.0)
	var limits := device.limit_get(RenderingDevice.LIMIT_MAX_COMPUTE_WORKGROUP_COUNT_X)
	use_schedule = page_count >= 384 and page_count <= limits
	var pages := PackedInt32Array()
	pages.resize(page_count * 2)
	var ranges := material_ranges(seed)
	if ranges.is_empty():
		for i in page_count: pages[2*i]=(1<<21)-1
	else:
		for k: int in ranges:
			var span: Vector2i = ranges[k]
			var mask := 1<<k
			# Other resident operators may split coarse sand and fracture these
			# materials without calling the thermal conversion kernel.
			if k in [18,19,20]: mask |= 1<<1
			if k in [3,4,5]: mask |= 1<<(8 if k==3 else (7 if k==4 else 9))
			for i in range(span.x>>10, ((span.y-1)>>10)+1): pages[2*i] |= mask
	var structure_mask := (1<<2)|(1<<4)|(1<<5)|(1<<7)|(1<<13)|(1<<15)|(1<<17)
	var support_size := 0
	# Raw particle seeds can supply kind ranges without an ID count. Reserve
	# support for future droplets that freeze in the unused tail. With only
	# opaque GPU buffers, no page can be excluded on the basis of allocation.
	var positions: PackedInt32Array = seed.get("positions", PackedInt32Array())
	var boxes: PackedInt32Array = seed.get("boxes", PackedInt32Array())
	var opaque := positions.is_empty() and boxes.is_empty()
	var initialized := int(seed.get("id_count", positions.size()))
	for i in page_count:
		if (i+1)*1024 > initialized:
			# The floor fracture pass also allocates new moving rock here.
			pages[2*i] |= (1<<8)
		if opaque or (pages[2*i] & structure_mask) != 0 or (i+1)*1024 > initialized:
			pages[2*i+1] = support_size
			support_size += 1024
	for bytes: int in [maximum * 8, tiles * 16, FEEDBACK_WORDS * 4, 64 * 32, maxi(4,support_size*4)]:
		var buffer := device.storage_buffer_create(bytes)
		if not buffer.is_valid():
			error = "Failed to allocate %d bytes for resident element state." % bytes
			return false
		buffers.append(buffer)
		device.buffer_clear(buffer, 0, bytes)
		storage_bytes += bytes
	var directory := device.storage_buffer_create(pages.size()*4, pages.to_byte_array())
	if not directory.is_valid():
		error = "Failed to allocate resident material page metadata."
		return false
	buffers.append(directory)
	# The table follows the page list. Keep the same size rule in wet_slot.
	var wet_words := mini(page_count,16384)
	var schedule := device.storage_buffer_create((page_count+3+wet_words)*4)
	if not schedule.is_valid():
		error = "Failed to allocate the resident material dispatch schedule."
		return false
	rd.buffer_clear(schedule,(page_count+3)*4,wet_words*4)
	buffers.append(schedule)
	storage_bytes += (page_count*3+3+wet_words)*4
	var resources: Array[RID] = shared.duplicate()
	resources.append_array(buffers)
	var uniforms: Array[RDUniform] = []
	for binding in resources.size():
		var uniform := RDUniform.new()
		uniform.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		uniform.binding = binding
		uniform.add_id(resources[binding])
		uniforms.append(uniform)
	uniform_set = device.uniform_set_create(uniforms, shader, 0)
	if not uniform_set.is_valid():
		error = "Failed to bind resident element state."
	return uniform_set.is_valid()

func run_phase(list: int, constants: PackedByteArray, phase: int, items: int) -> void:
	# Motion consumes a one-tick page list even in small ordinary worlds.
	# An empty list skips all particle reads without a CPU readback.
	if phase == 10 or (use_schedule and phase in [5,6,7,9,13,14,15,16,17,18,19,22,23]):
		dispatch_items(list, constants, 40, 1)
		dispatch_items(list, constants, 100+phase, page_count)
		dispatch_pages(list, constants, phase)
		# Vertical density swaps commit from the same steam/ash page list.
		if phase == 9: dispatch_pages(list, constants, 20)
		return
	dispatch_items(list,constants,phase,items)
	if phase == 9: dispatch_items(list,constants,20,items)

func dispatch_pages(list: int, constants: PackedByteArray, phase: int) -> void:
	constants.encode_s32(12, -phase)
	device.compute_list_set_push_constant(list, constants, constants.size())
	device.compute_list_dispatch(list,mini(2048 if phase == 10 else 192,page_count),8,1)
	device.compute_list_add_barrier(list)

func dispatch_items(list: int, constants: PackedByteArray, phase: int, items: int) -> void:
	constants.encode_s32(12, phase)
	device.compute_list_set_push_constant(list, constants, constants.size())
	var groups := ceili(items / 128.0)
	var rows := maxi(1, ceili(groups / 65535.0))
	device.compute_list_dispatch(list, ceili(groups / float(rows)), rows, 1)
	device.compute_list_add_barrier(list)

static func vector(commands: Dictionary, key: String, fallback: Vector3) -> Vector3:
	var value: Variant = commands.get(key, fallback)
	return value if value is Vector3 and value.is_finite() else fallback

static func moves_water(commands: Dictionary) -> bool:
	return commands.get("field_active", false) and ((int(commands.get("pull_mask", 0)) & Pull.WATER) != 0 or
			not vector(commands, "wind_direction", Vector3.ZERO).is_zero_approx())

# Resolve world metres to storage cells once. The solver has already
# verified each region's material, slab, origin and exclusive ID bound.
static func pack_water_loops(seed: Dictionary, grid: Vector3i, pitch: float, dt: float,
		out: Array[PackedByteArray]) -> bool:
	if not seed.water_loops is Array or not seed.has("region_ends"): return false
	var ends: PackedInt32Array = seed.region_ends
	var depth := grid.z / ends.size()
	for entry in seed.water_loops:
		if not entry is Dictionary or not entry.has_all(["first","end","source","size","drain_y","velocity"]):
			return false
		if not entry.first is int or not entry.end is int or not entry.size is Vector3i: return false
		var first: int = entry.first
		var end: int = entry.end
		if first < 0 or first >= end or end > ends[-1] or seed.kinds[first] != 2: return false
		var region := ends.bsearch(first+1)
		if end > ends[region]: return false
		for other in out:
			if first < other.decode_s32(28) and end > other.decode_s32(20): return false
		var source := vector(entry,"source",Vector3.INF)
		var velocity := vector(entry,"velocity",Vector3.INF)
		var spread := vector(entry,"spread",Vector3.INF) if entry.has("spread") else Vector3.ZERO
		var delay: Variant = entry.get("delay",.1)
		if not source.is_finite() or not velocity.is_finite() or not spread.is_finite() or spread != spread.abs():
			return false
		if typeof(entry.drain_y) not in [TYPE_FLOAT,TYPE_INT] or typeof(delay) not in [TYPE_FLOAT,TYPE_INT]:
			return false
		if not is_finite(entry.drain_y) or not is_finite(delay) or delay < 0. or delay/dt > 2147483647.:
			return false
		var origin: Vector3 = seed.regions[region]
		var size: Vector3i = entry.size
		var extent := Vector3i(grid.x,grid.y,depth)
		if size.min(Vector3i.ONE) != Vector3i.ONE or size.max(extent) != extent: return false
		var corner := ((source-origin)/pitch - Vector3(size)*.5).round()
		var drain := floorf((entry.drain_y-origin.y)/pitch - .5)
		if not corner.is_finite() or corner.min(Vector3.ZERO) != Vector3.ZERO or (corner+Vector3(size)).max(Vector3(extent)) != Vector3(extent):
			return false
		if drain < 0. or drain >= corner.y: return false
		var base := Vector3i(corner) + Vector3i(0,0,region*depth)
		# Phase 26 uses the normal material descriptors and the same push layout.
		var push := PackedInt32Array([grid.x,grid.y,grid.z,26, 0,first,ceili(delay/dt),end]).to_byte_array()
		push.append_array(PackedFloat32Array([velocity.x,velocity.y,velocity.z,0.,
			spread.x,spread.y,spread.z,0., size.x,size.y,size.z,0.]).to_byte_array())
		push.resize(96)
		push.append_array(PackedInt32Array([base.x,base.y,base.z,int(drain)]).to_byte_array())
		push.resize(128)
		out.append(push)
	return true

# A sealed, pure-water region can address the original ID interval
# directly. No conversion or global page scan is needed for its motion.
func move_water(first:int,end:int,tick:int,dt:float) -> void:
	if end<=first: return
	var push:=PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,25,tick,first,0,end]).to_byte_array()
	push.resize(128)
	push.encode_float(76,cell_size)
	push.encode_float(92,dt)
	var list:=device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,uniform_set,0)
	dispatch_items(list,push,25,end-first)
	for loop in water_loops:
		var begin := loop.decode_s32(20)
		if begin < first or begin >= end: continue
		loop.encode_s32(16,tick)
		dispatch_items(list,loop,26,loop.decode_s32(28)-begin)
	device.compute_list_end()

func dispatch(commands: Dictionary, tick: int, dt: float) -> void:
	var focus := vector(commands, "field_point", Vector3.INF)
	var active := bool(commands.get("field_active", false)) and focus.is_finite()
	var pull_mask := int(commands.get("pull_mask", 0)) & PULLABLE if active else 0
	var condense := active and bool(commands.get("condense", false))
	var jet := active and bool(commands.get("fire_jet", false))
	var wind := vector(commands, "wind_direction", Vector3.ZERO) if active else Vector3.ZERO
	var blowing := not wind.is_zero_approx()
	if blowing: wind = wind.normalized()
	var heat := float(commands.get("heat_delta", 0.0))
	if not is_finite(heat) or not focus.is_finite():
		heat = 0.0
	var strength := clampf(float(commands.get("field_strength", 1.0)), 0.05, 24.0)
	var radius := clampf(float(commands.get("field_radius", 0.58)), cell_size, 12.0)
	# A batch may span several ticks. Amplitude and cadence both come from
	# the caller, while the fixed-step clock determines the exact fire tick.
	var period := float(commands.get("heat_period", 0.0))
	if heat != 0.0 and is_finite(period) and period > 0.0:
		if tick >= next_pulse:
			next_pulse = tick + maxi(1, roundi(period / dt))
		else:
			heat = 0.0
	else:
		next_pulse = tick
	if heat != 0.0:
		active = true
	if jet:
		jet_deadline = tick + ceili(0.6 / dt)
	var jets_in_flight := tick <= jet_deadline
	element_world = element_world or heat != 0.0 or jet
	extra_water = extra_water or condense
	var chemistry := tick % 12 == 0
	var motion := seeded_water or extra_water or element_world or blowing or pull_mask != 0
	if weather_ready and not motion:
		return
	if not focus.is_finite():
		focus = Vector3(-100000.0, -100000.0, -100000.0)
	var nozzle := vector(commands, "jet_origin", focus)
	var stream := vector(commands, "jet_direction", Vector3.ZERO).normalized()
	var normal := vector(commands, "heat_incident", Vector3.ZERO).normalized()
	var flags := int(active) | (int(condense) << 1) | (int(jet) << 2) | (int(int(commands.get("form_style",0)) != 0) << 3) | (int(blowing) << 4)
	if inspect_external_motion or not str(commands.get("action","")).is_empty():
		flags |= 32
		inspect_external_motion = false
	if element_world:
		flags |= 64
	var c := PackedInt32Array([dimensions.x, dimensions.y, dimensions.z, 0, tick, pull_mask, flags, capacity]).to_byte_array()
	c.append_array(PackedFloat32Array([
		focus.x, focus.y, focus.z, radius, wind.x, wind.y, wind.z, strength,
		nozzle.x, nozzle.y, nozzle.z, cell_size, stream.x, stream.y, stream.z, dt
	]).to_byte_array())
	c.append_array(PackedInt32Array([climate_dimensions.x, climate_dimensions.y, climate_dimensions.z, climate_width]).to_byte_array())
	c.append_array(PackedFloat32Array([clampf(heat, -1200.0, 1200.0), normal.x, normal.y, normal.z]).to_byte_array())
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list, pipeline)
	device.compute_list_bind_uniform_set(list, uniform_set, 0)
	var climate_count := climate_dimensions.x * climate_dimensions.y * climate_dimensions.z
	run_phase(list, c, 0, 1)
	if not weather_ready:
		run_phase(list, c, 1, capacity)
		run_phase(list, c, 2, climate_count)
		weather_ready = true
	if tick % 120 == 0:
		run_phase(list, c, 11, climate_count)
	if jets_in_flight:
		run_phase(list, c, 3, 64)
	if heat != 0.0 or (condense and chemistry):
		var low := Vector3i(((focus-Vector3.ONE*radius)/cell_size).floor().clamp(Vector3.ZERO,Vector3(dimensions)))
		var high := Vector3i((((focus+Vector3.ONE*radius)/cell_size).floor()+Vector3.ONE).clamp(Vector3.ZERO,Vector3(dimensions)))
		var size := high-low
		var cells := size.x*size.y*size.z
		if cells > 0 and cells < capacity:
			# The CPU supplies a conservative bound. The shader fetches each
			# real occupant, tests radius and line of sight, then applies heat.
			run_phase(list, c, 24, (size.x+2)*(size.y+2)*(size.z+2))
		elif cells > 0:
			run_phase(list, c, 4, capacity)
	if element_world:
		if use_schedule:
			run_phase(list, c, 22, capacity)
		run_phase(list, c, 5, capacity)
		if chemistry or heat != 0.0 or jets_in_flight:
			run_phase(list, c, 6, capacity)
	if chemistry and sand_possible and (seeded_water or extra_water or element_world):
		if use_schedule: run_phase(list, c, 23, capacity)
		run_phase(list, c, 7, capacity)
	if condense:
		run_phase(list, c, 8, 1)
	if element_world:
		run_phase(list, c, 9, capacity)
		run_phase(list, c, 18, capacity)
		run_phase(list, c, 19, capacity)
		if tick == 1 or chemistry or heat != 0.0 or not str(commands.get("action", "")).is_empty():
			for phase in [14, 15, 16, 17]:
				run_phase(list, c, phase, capacity)
	if motion:
		run_phase(list, c, 10, capacity)
	if element_world:
		if chemistry or heat != 0.0 or jets_in_flight:
			run_phase(list, c, 12, 1)
			run_phase(list, c, 13, capacity)
	device.compute_list_end()

static func points(data: PackedByteArray, first: int, count: int) -> PackedVector3Array:
	var result := PackedVector3Array()
	result.resize(count)
	for i in count:
		var offset := 4 * (first + i * 3)
		result[i] = Vector3(data.decode_float(offset), data.decode_float(offset + 4), data.decode_float(offset + 8))
	return result

static func decode(data: PackedByteArray) -> Dictionary:
	if data.size() < FEEDBACK_WORDS * 4:
		return {}
	var result := {}
	for i in STAT_NAMES.size():
		result[STAT_NAMES[i]] = data.decode_s32(i * 4)
	result["condensed"] = result.air_collected + result.steam_collected
	result["jet_positions"] = points(data, 32, clampi(result.jet_count, 0, 64))
	result["burn_positions"] = points(data, 32 + 64 * 3, clampi(result.burning, 0, 128))
	return result

func readback(callback: Callable) -> Error:
	return device.buffer_get_data_async(buffers[2], callback)

func snapshot() -> Dictionary:
	var state := decode(device.buffer_get_data(buffers[2]))
	state["element_storage_bytes"] = storage_bytes
	state["element_page_schedule"] = use_schedule
	return state

func release() -> void:
	if device == null:
		return
	for resource in [uniform_set, pipeline, shader]:
		if resource.is_valid():
			device.free_rid(resource)
	for buffer in buffers:
		if buffer.is_valid():
			device.free_rid(buffer)
	buffers.clear()
	device = null
