extends Node
## GPU rigid-voxel solver. Batched steps keep contacts, fracture, chips and
## compound state on the render device. Each published packet belongs to a
## single substep, including both sides of all compound contacts.

signal state_updated(data: Dictionary)
const Assembly = preload("solid_assembly.gd")
const PlanarContact = preload("planar_contact.gd")
const SOURCE = preload("structure.glsl")
const HZ := 720
const MAX_BODIES := 4096
const HEADER := Assembly.Compound.WORDS
const LOAD_COUNT := 1+8+32+8
const DIAGNOSTICS := 16
var operational := false
var last_error := ""
var tick := 0
var _epoch := 0
var _work: DeviceWork

class DeviceWork extends RefCounted:
	var rd: RenderingDevice
	var shader := RID()
	var pipeline := RID()
	var sets: Array[RID]=[]
	var buffers: Array[RID]=[]
	var error := ""
	var bodies := 0
	var parts := 0
	var links := 0
	var tiles := 0
	var impulse_scale:=4096
	var kinematic_count:=0
	var packet_bytes:=0
	var time := 0
	var feedback: Callable
	var pending := 0
	var closed := false
	var snapshot: Dictionary

	func storage(size:int,bytes:=PackedByteArray()) -> void:
		var rid:=rd.storage_buffer_create(size,bytes)
		if not rid.is_valid():
			error="Structure buffer allocation failed."
		elif bytes.is_empty():
			rd.buffer_clear(rid,0,size)
		buffers.append(rid)

	func prepare(seed:Assembly) -> void:
		rd=RenderingServer.get_rendering_device()
		if not rd:
			error="A RenderingDevice is required for rigid voxels."
			return
		var spv:=SOURCE.get_spirv()
		error=spv.get_stage_compile_error(RenderingDevice.SHADER_STAGE_COMPUTE)
		if not error.is_empty(): return
		shader=rd.shader_create_from_spirv(spv)
		if shader.is_valid(): pipeline=rd.compute_pipeline_create(shader)
		if not pipeline.is_valid():
			error="Rigid voxel shader initialization failed."
			return
		bodies=seed.bodies.size()/Assembly.STRIDE
		links=seed.links.size()/Assembly.LINK
		tiles=ceili(bodies/32.)
		var ranges:=seed.adjacency().to_byte_array()
		# A carrier alone still binds both pose sets. Reserve a single
		# element for each empty descriptor without changing the logical
		# count, collider IDs, exchange offset or published packet size.
		var slots:=maxi(1,bodies)
		storage(slots*96,seed.bodies.to_byte_array())
		storage(slots*96)
		storage(maxi(1,links)*80,seed.links.to_byte_array())
		storage(ranges.size(),ranges)
		parts=seed.compound.part_count
		storage(maxi(1,bodies*(1+parts))*32)
		packet_bytes=(HEADER+48*bodies+DIAGNOSTICS+4*kinematic_count)*4
		storage(packet_bytes)
		storage(maxi(1,(bodies+1+parts)*tiles)*4)
		storage(slots*3*64)
		storage(HEADER*4,seed.compound.config.to_byte_array())
		# GridExchange appends one load and two input records per external
		# box, keeping every native load at its original position.
		storage((bodies+LOAD_COUNT+3*kinematic_count)*32)
		storage(maxi(1,links)*48,seed.constitutive.to_byte_array())
		storage(slots*16,seed.surfaces.to_byte_array())
		storage(seed.terrain.size()*4,seed.terrain.to_byte_array())
		storage(8*16)
		if not error.is_empty(): return
		rd.buffer_update(buffers[5],0,HEADER*4,seed.compound.state.to_byte_array())
		for parity in 2:
			var inputs:Array[RDUniform]=[]
			for i in buffers.size():
				var u:=RDUniform.new()
				u.binding=i
				u.uniform_type=RenderingDevice.UNIFORM_TYPE_STORAGE_BUFFER
				u.add_id(buffers[i^parity if i<2 else i])
				inputs.append(u)
			var group:=rd.uniform_set_create(inputs,shader,0)
			if not group.is_valid():
				error="Structure descriptor creation failed."
				return
			sets.append(group)

	# The eight control slots fit alongside applied loads in Vulkan's
	# guaranteed 128 bytes. Only supports with nonzero overdrive need
	# to split the drive word into a pair of half-precision values.
	# Neutralise invalid inputs here, before any substep can propagate NaNs.
	func parameters(controls:Variant,force:Vector3,torque:Vector3) -> PackedByteArray:
		var params:=PackedByteArray()
		params.resize(128)
		params.fill(0)
		params.encode_s32(0,bodies)
		params.encode_s32(4,links)
		params.encode_s32(20,tiles)
		params.encode_s32(24,impulse_scale)
		var extended:=controls is PackedVector4Array
		var valid:=extended or controls is PackedVector3Array
		var mask:=0
		for i in (mini(controls.size(),Assembly.Compound.MAX_SUPPORTS) if valid else 0):
			var u:Variant=controls[i]
			if not u.is_finite(): continue
			var offset:=32+8*i
			if extended and u.w!=0.:
				params.encode_half(offset,clampf(u.y,-65504.,65504.))
				params.encode_half(offset+2,clampf(u.w,-65504.,65504.))
				mask|=1<<i
			else: params.encode_float(offset,u.y)
			params.encode_half(offset+4,wrapf(u.x,-PI,PI))
			params.encode_half(offset+6,clampf(u.z,0.,1.))
		params.encode_u8(29,mask)
		for axis in 3:
			if force.is_finite(): params.encode_float(96+4*axis,force[axis])
			if torque.is_finite(): params.encode_float(112+4*axis,torque[axis])
		return params

	func advance(steps:int,publish:bool,emit:=true,controls:Variant=PackedVector3Array(),
			force:=Vector3.ZERO,torque:=Vector3.ZERO,strikes:=PackedVector4Array()) -> void:
		var params:=parameters(controls,force,torque)
		if not strikes.is_empty():
			var contacts:=PackedVector4Array()
			for hit in strikes:
				if hit.is_finite() and hit.w>0.: contacts.append(hit)
				if contacts.size()==8: break
			strikes=contacts
		if not strikes.is_empty():
			var buffer:=strikes.to_byte_array()
			rd.buffer_update(buffers[13],0,buffer.size(),buffer)
			params.encode_u8(28,strikes.size())
		var list:=rd.compute_list_begin()
		rd.compute_list_bind_compute_pipeline(list,pipeline)
		var groups:=PackedInt32Array([ceili(maxi(links,bodies*tiles)/64.),ceili(bodies/64.),1])
		for i in steps:
			rd.compute_list_bind_uniform_set(list,sets[time&1],0)
			time+=1
			params.encode_s32(8,time)
			params.encode_s32(12,int(emit and i==steps-1))
			for phase in 3:
				if groups[phase]==0: continue
				params.encode_s32(16,phase)
				rd.compute_list_set_push_constant(list,params,params.size())
				rd.compute_list_dispatch(list,groups[phase],1,1)
				if i+1<steps or phase<2: rd.compute_list_add_barrier(list)
		rd.compute_list_end()
		if publish and pending<=rd.get_frame_delay():
			if rd.buffer_get_data_async(buffers[5],_receive.bind(time))==OK: pending+=1

	func decode(bytes:PackedByteArray,stamp:int) -> Dictionary:
		var f:=bytes.to_float32_array()
		var end:=HEADER+bodies*Assembly.STRIDE
		var tail:=HEADER+48*bodies
		var extra:=tail+DIAGNOSTICS
		var packet:={"tick":stamp,"rig":f.slice(0,HEADER),"bodies":f.slice(HEADER,end),
			"spalls":f.slice(end,tail),"exchange":bytes.slice(tail*4,extra*4).to_int32_array()}
		if kinematic_count>0:
			var impulses:=PackedVector3Array()
			impulses.resize(kinematic_count)
			for i in kinematic_count:
				var k:=extra+4*i
				impulses[i]=Vector3(f[k],f[k+1],f[k+2])
			packet.kinematic_impulses=impulses
		return packet

	func _receive(bytes:PackedByteArray,stamp:int) -> void:
		pending-=1
		if not closed: feedback.call_deferred(decode(bytes,stamp))

	func inspect(full:bool) -> void:
		snapshot=decode(rd.buffer_get_data(buffers[5]),time)
		if time==0 and bodies>0: snapshot.bodies=rd.buffer_get_data(buffers[0]).to_float32_array()
		if full:
			snapshot.links=rd.buffer_get_data(buffers[2]).to_float32_array().slice(0,links*Assembly.LINK)
			snapshot.plasticity=rd.buffer_get_data(buffers[10]).to_float32_array().slice(0,links*12)
			snapshot.chips=rd.buffer_get_data(buffers[7]).to_float32_array() if bodies>0 else PackedFloat32Array()

	# Change the principal pose at a submission boundary. Do not reseed
	# materials, weld detached parts, or discard any accumulated strains.
	func _place(pos:Vector3,q:Quaternion) -> void:
		var f:=rd.buffer_get_data(buffers[5],0,HEADER*4).to_float32_array()
		snapshot={}
		if f.size()!=HEADER or f[3]<=0.: return
		for i in 3: f[i]=pos[i]
		f[4]=q.x
		f[5]=q.y
		f[6]=q.z
		f[7]=q.w
		for i in range(8,Assembly.Compound.NODE):
			if i!=15: f[i]=0.
		var start:=Assembly.Compound.PATCH
		var end:=Assembly.Compound.ROLL+4*Assembly.Compound.MAX_SUPPORTS
		for i in range(start,end): f[i]=0.
		rd.buffer_update(buffers[5],0,Assembly.Compound.NODE*4,f.slice(0,Assembly.Compound.NODE).to_byte_array())
		rd.buffer_update(buffers[5],start*4,(end-start)*4,f.slice(start,end).to_byte_array())
		snapshot={"rig":f,"tick":time}

	func place(pos:Vector3,q:Quaternion) -> Dictionary:
		if not pos.is_finite() or not q.is_normalized(): return {}
		RenderingServer.call_on_render_thread(_place.bind(pos,q))
		RenderingServer.force_sync()
		return snapshot

	func close() -> void:
		closed=true

	func release() -> void:
		for rid in sets+buffers+[pipeline,shader]:
			if rid.is_valid(): rd.free_rid(rid)

## Sample two consecutive packets for display. Never blend IDs, event
## stamps, inverse masses or topology. A newly born chip has no prior pose.
static func _blend_pose(a:PackedFloat32Array,b:PackedFloat32Array,i:int,t:float) -> void:
	if a[i+3]<=0. or b[i+3]<=0.: return
	for k in range(i,i+3): b[k]=lerpf(a[k],b[k],t)
	var from:=Quaternion(a[i+4],a[i+5],a[i+6],a[i+7]).normalized()
	var to:=Quaternion(b[i+4],b[i+5],b[i+6],b[i+7]).normalized()
	var rot:=from.slerp(to,t)
	b[i+4]=rot.x
	b[i+5]=rot.y
	b[i+6]=rot.z
	b[i+7]=rot.w

static func sample(previous:Dictionary,current:Dictionary,fraction:float) -> Dictionary:
	if previous.is_empty() or fraction>=1. or previous.bodies.size()!=current.bodies.size(): return current
	var t:=clampf(fraction,0.,1.)
	var rig:PackedFloat32Array=current.rig.duplicate()
	var old:PackedFloat32Array=previous.rig
	_blend_pose(old,rig,0,t)
	for k in range(Assembly.Compound.SUPPORT,Assembly.Compound.NODE): rig[k]=lerpf(old[k],rig[k],t)
	for k in range(Assembly.Compound.NODE,Assembly.Compound.PART,4): rig[k]=lerpf(old[k],rig[k],t)
	for k in range(Assembly.Compound.PART,Assembly.Compound.SENSOR,16): _blend_pose(old,rig,k,t)
	var dist:=Assembly.Compound.DISTANCE
	rig[dist]=lerpf(old[dist],rig[dist],t)
	for i in Assembly.Compound.MAX_SUPPORTS:
		var k:=Assembly.Compound.ROLL+4*i+1
		rig[k]=lerpf(old[k],rig[k],t)
	var bodies:PackedFloat32Array=current.bodies.duplicate()
	for i in range(0,bodies.size(),Assembly.STRIDE): _blend_pose(previous.bodies,bodies,i,t)
	var spalls:PackedFloat32Array=current.spalls.duplicate()
	for i in range(0,mini(previous.spalls.size(),spalls.size()),8):
		if spalls[i+3]>0.: _blend_pose(previous.spalls,spalls,i,t)
	return {"rig":rig,"bodies":bodies,"spalls":spalls,"tick":lerpf(previous.tick,current.tick,t)}

func initialize(seed:Assembly) -> bool:
	shutdown()
	last_error=""
	tick=0
	if seed==null or not seed.valid_layout() or seed.bodies.size()>MAX_BODIES*Assembly.STRIDE:
		last_error="Expected a valid compound or rigid voxels (maximum %d)."%MAX_BODIES
		return false
	_work=DeviceWork.new()
	_work.feedback=_accept.bind(_epoch)
	RenderingServer.call_on_render_thread(_work.prepare.bind(seed))
	RenderingServer.force_sync()
	if not _work.error.is_empty():
		last_error=_work.error
		shutdown()
		return false
	operational=true
	return true

## Inputs last for these substeps only. Per roller in insertion order,
## controls[i] = (steer in radians around +Y, signed drive acceleration
## in m/s², brake fraction 0..1) in a PackedVector3Array. A
## PackedVector4Array optionally adds signed tread overspeed in m/s.
## Missing controls are neutral. Traction is limited by normal load
## and the configured Coulomb coefficient.
## Force (N) and torque about the centre of mass (N m) are world vectors.
## Optional contacts already included in the wrench are (local xyz, dissipated
## watts). These excite the panel and fasteners without applying force twice.
func step(steps:int,publish:=true,controls:Variant=PackedVector3Array(),
		force:=Vector3.ZERO,torque:=Vector3.ZERO,strikes:=PackedVector4Array()) -> void:
	if not operational or steps<=0: return
	tick+=steps
	var input:Variant=PackedVector3Array()
	if controls is PackedVector3Array or controls is PackedVector4Array:
		input=controls.slice(0,Assembly.Compound.MAX_SUPPORTS)
	RenderingServer.call_on_render_thread(_work.advance.bind(steps,publish,true,input,force,torque,strikes.duplicate()))

func _accept(data:Dictionary,epoch:int) -> void:
	if operational and epoch==_epoch: state_updated.emit(data)

## The returned stamp supersedes all earlier asynchronous pose packets.
func place_compound(center_world:Vector3,q:Quaternion) -> Dictionary:
	return _work.place(center_world,q) if operational else {}

func debug_snapshot(full:=false) -> Dictionary:
	if not operational: return {"error":last_error}
	RenderingServer.call_on_render_thread(_work.inspect.bind(full))
	RenderingServer.force_sync()
	return _work.snapshot

func shutdown() -> void:
	operational=false
	_epoch+=1
	if not _work: return
	RenderingServer.call_on_render_thread(_work.close)
	RenderingServer.force_sync()
	if _work.pending>0:
		# Retire asynchronous transfers while both callback and source exist.
		for i in _work.rd.get_frame_delay()+2:
			RenderingServer.force_draw(false)
			RenderingServer.force_sync()
			if _work.pending==0: break
	RenderingServer.call_on_render_thread(_work.release)
	RenderingServer.force_sync()
	_work=null

func _exit_tree() -> void:
	shutdown()
