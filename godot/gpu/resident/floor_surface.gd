extends RefCounted
const SOURCE:=preload("floor_surface.glsl")
const SOLID:=preload("floor_solid.gdshader")
const MATERIAL:=preload("floor_surface.gdshader")
var device: RenderingDevice
var dimensions: Vector3i
var texture: RID
var shader: RID
var pipeline: RID
var bindings: RID
var may_change:=false

func prepare(rd: RenderingDevice, occupancy: RID, size: Vector3i) -> bool:
	device=rd
	dimensions=size
	var spirv:=SOURCE.get_spirv()
	if not spirv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE).is_empty(): return false
	shader=rd.shader_create_from_spirv(spirv)
	if not shader.is_valid(): return false
	pipeline=rd.compute_pipeline_create(shader)
	var fmt:=RDTextureFormat.new()
	fmt.format=RenderingDevice.DATA_FORMAT_R8G8B8A8_UNORM
	fmt.width=size.x;fmt.height=size.z
	fmt.usage_bits=RenderingDevice.TEXTURE_USAGE_STORAGE_BIT|RenderingDevice.TEXTURE_USAGE_SAMPLING_BIT|RenderingDevice.TEXTURE_USAGE_CAN_COPY_TO_BIT|RenderingDevice.TEXTURE_USAGE_CAN_COPY_FROM_BIT
	texture=rd.texture_create(fmt,RDTextureView.new())
	if not pipeline.is_valid() or not texture.is_valid(): return false
	rd.texture_clear(texture,Color(0,0,0,0),0,1,0,1)
	var cells:=RDUniform.new()
	cells.binding=0;cells.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER;cells.add_id(occupancy)
	var cuts:=RDUniform.new()
	cuts.binding=1;cuts.uniform_type=RenderingDevice.UNIFORM_TYPE_IMAGE;cuts.add_id(texture)
	bindings=rd.uniform_set_create([cells,cuts],shader,0)
	return bindings.is_valid()

func update() -> void:
	if not may_change:return
	var list:=device.compute_list_begin()
	device.compute_list_bind_compute_pipeline(list,pipeline)
	device.compute_list_bind_uniform_set(list,bindings,0)
	var push:=PackedInt32Array([dimensions.x,dimensions.y,dimensions.z,0]).to_byte_array()
	device.compute_list_set_push_constant(list,push,16)
	var groups:=ceili(mini(4096,dimensions.x*dimensions.z)/128.0)
	var y:=ceili(groups/65535.0)
	device.compute_list_dispatch(list,ceili(groups/float(y)),y,1)
	device.compute_list_add_barrier(list)
	push.encode_s32(12,1)
	device.compute_list_set_push_constant(list,push,16)
	device.compute_list_dispatch(list,1,1,1)
	device.compute_list_end()

func release() -> void:
	if device:
		for rid: RID in [bindings,pipeline,shader,texture]:
			if rid.is_valid():device.free_rid(rid)
		device=null
