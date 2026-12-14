extends RefCounted
## Bounded display packets and ordered, synchronous diagnostic queries.

# Fixed on-device packet layout shared by the two world entry points.
const STATE_WORDS := 206
const ELEMENT_WORDS := 32 + 64 * 3 + 128 * 3
const INVENTORY_WORDS := 32
const INVENTORY_AT := STATE_WORDS * 4
const ELEMENTS_AT := INVENTORY_AT + INVENTORY_WORDS * 4
const DRAW_AT := ELEMENTS_AT + ELEMENT_WORDS * 4
const HEADER_BYTES := DRAW_AT + 8
const BATCH := 1024
const PARTICLE_BYTES := 6 * 4

var device: RenderingDevice
var shader: RID
var pipeline: RID
var bindings: RID
var requests: RID
var results: RID
var shape: Vector3i
var appendix:=RID()
var appendix_size:=0
var state_constants: PackedByteArray

func prepare(rd: RenderingDevice, grid: Vector3i, shared: Array[RID], actor: RID, stats: RID, visible: RID, coupling=null) -> bool:
	device = rd
	shape = grid
	state_constants = constants(0, false)
	var spirv := preload("readback.glsl").get_spirv()
	if not spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty(): return false
	shader = rd.shader_create_from_spirv(spirv)
	if not shader.is_valid(): return false
	pipeline = rd.compute_pipeline_create(shader)
	if not pipeline.is_valid(): return false
	requests = rd.storage_buffer_create(BATCH * 4)
	if coupling:
		appendix=coupling.work.buffers[5]
		appendix_size=coupling.work.packet_bytes
	results = rd.storage_buffer_create(maxi(HEADER_BYTES + maxi(BATCH * 8,appendix_size), BATCH * PARTICLE_BYTES))
	if not requests.is_valid() or not results.is_valid(): return false
	var inputs: Array[RDUniform] = []
	for rid: RID in [shared[0], shared[1], shared[3], shared[4], shared[6], actor, stats, visible, requests, results]:
		var u := RDUniform.new()
		u.binding = inputs.size()
		u.uniform_type = RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
		u.add_id(rid)
		inputs.append(u)
	bindings = rd.uniform_set_create(inputs, shader, 0)
	return bindings.is_valid()

func constants(count: int, particles: bool) -> PackedByteArray:
	return PackedInt32Array([shape.x, shape.y, shape.z, int(particles),
		STATE_WORDS, INVENTORY_WORDS, ELEMENT_WORDS, count]).to_byte_array()

func gather(batch := PackedInt32Array(), particles := false) -> void:
	var push := state_constants
	var words := HEADER_BYTES / 4
	if not batch.is_empty():
		device.buffer_update(requests, 0, batch.size()*4, batch.to_byte_array())
		push = constants(batch.size(), particles)
		words = batch.size() if particles else maxi(words, batch.size())
	var list := device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list, pipeline)
	device.compute_list_bind_uniform_set(list, bindings, 0)
	device.compute_list_set_push_constant(list, push, push.size())
	device.compute_list_dispatch(list, ceili(words / 64.0), 1, 1)
	device.compute_list_end()

func request_state(callback: Callable) -> Error:
	gather()
	if appendix_size>0:
		var copied:=device.buffer_copy(appendix,results,0,HEADER_BYTES,appendix_size)
		if copied!=OK: return copied
	return device.buffer_get_data_async(results, callback, 0, HEADER_BYTES+appendix_size)

func snapshot(probes := PackedInt32Array()) -> PackedByteArray:
	var bytes := PackedByteArray()
	for start in range(0, maxi(1, probes.size()), BATCH):
		var batch := probes.slice(start, start+BATCH)
		gather(batch)
		var offset := 0 if start == 0 else HEADER_BYTES
		bytes.append_array(device.buffer_get_data(results, offset, HEADER_BYTES-offset + batch.size()*8))
	return bytes

func particles(ids: PackedInt32Array) -> PackedByteArray:
	var bytes := PackedByteArray()
	for start in range(0, ids.size(), BATCH):
		var batch := ids.slice(start, start+BATCH)
		gather(batch, true)
		bytes.append_array(device.buffer_get_data(results, 0, batch.size()*PARTICLE_BYTES))
	return bytes

func release() -> void:
	if not device: return
	for rid: RID in [bindings, pipeline, shader, requests, results]:
		if rid.is_valid(): device.free_rid(rid)
	device = null
