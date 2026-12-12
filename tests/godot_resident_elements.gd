extends SceneTree

const ElementRules = preload("res://addons/somevoxel/gpu/resident/elements.gd")
const Heads = preload("res://addons/somevoxel/gpu/resident/hydraulic_heads.gd")
const Interactions = preload("res://addons/somevoxel/gpu/resident/interactions.gd")
const SHAPE := Vector3i(48, 28, 28)
const PITCH := 0.10
var rd: RenderingDevice
var rules: RefCounted
var shared: Array[RID] = []
var meta := PackedInt32Array()
var initial := PackedInt32Array()
var ids := PackedInt32Array()
var kinds := PackedInt32Array()
var cells := PackedInt32Array()
var tick := 0
var failed := false
var use_pages := false

func check(value: bool, description: String) -> void:
	if not value:
		failed = true
		push_error(description)

func flat(p: Vector3i) -> int:
	return p.x + SHAPE.x * (p.z + SHAPE.z * p.y)

func point(p: Vector3i) -> Vector3:
	return (Vector3(p) + Vector3.ONE * 0.5) * PITCH

func box(start: Vector3i, size: Vector3i, k: int) -> void:
	for x in range(start.x, start.x + size.x):
		for z in range(start.z, start.z + size.z):
			for y in range(start.y, start.y + size.y):
				var idx := flat(Vector3i(x, y, z))
				if k < 0:
					cells[idx] = k
					continue
				assert(cells[idx] == 0)
				ids.append(idx)
				kinds.append(k)
				cells[idx] = ids.size()
				meta[0] += 1
				meta[k] += 1

func fresh() -> void:
	for resource in shared:
		rd.free_rid(resource)
	shared.clear()
	rules = ElementRules.new()
	meta = PackedInt32Array()
	meta.resize(32)
	ids = PackedInt32Array()
	kinds = PackedInt32Array()
	cells = PackedInt32Array()
	cells.resize(SHAPE.x * SHAPE.y * SHAPE.z)
	tick = 0
	box(Vector3i.ZERO, Vector3i(SHAPE.x, 1, SHAPE.z), -3)

func upload(element_world := true, velocity := PackedFloat32Array(), seed_override := {}, spare := 96) -> bool:
	var cap := meta[0] + spare
	# Standalone 32-word inventories still use interleaved velocity/travel.
	meta[28] = cap
	initial = meta.duplicate()
	var c := {}
	var spans := {}
	for k in range(1, meta.size()):
		c[k] = meta[k]
	for id in kinds.size():
		var k := kinds[id]
		var span: Vector2i = spans.get(k,Vector2i(id,id))
		spans[k]=Vector2i(span.x,id+1)
	kinds.resize(cap)
	ids.resize(cap)
	var travel := PackedFloat32Array()
	travel.resize(cap * 3)
	var seed := {"counts":c, "has_elements":element_world, "kind_ranges":spans,"id_count":meta[0]}
	if not seed_override.is_empty():
		seed = seed_override
	if not velocity.is_empty():
		seed.velocities = velocity
	velocity.resize(cap * 3)
	for a: PackedByteArray in [ids.to_byte_array(), velocity.to_byte_array(), travel.to_byte_array(), cells.to_byte_array(), meta.to_byte_array(), ids.to_byte_array(), kinds.to_byte_array()]:
		shared.append(rd.storage_buffer_create(a.size(), a))
	var ok: bool = rules.prepare(rd, shared, SHAPE, PITCH, cap, seed)
	rules.use_schedule = use_pages
	check(ok, rules.error)
	return ok

func advance(count: int, command: Dictionary = {}) -> Dictionary:
	for i in count:
		tick += 1
		rules.dispatch(command, tick, 1.0 / 120.0)
	rd.submit()
	rd.sync()
	meta = rd.buffer_get_data(shared[4]).to_int32_array()
	return rules.snapshot()

func audit() -> void:
	var occupancy := rd.buffer_get_data(shared[3]).to_int32_array()
	var positions := rd.buffer_get_data(shared[0]).to_int32_array()
	var materials := rd.buffer_get_data(shared[6]).to_int32_array()
	var counted := PackedInt32Array()
	counted.resize(32)
	var actual := PackedByteArray()
	actual.resize(meta[0])
	for i in occupancy.size():
		var raw := occupancy[i]
		if raw <= 0:
			check(raw in [0, -3], "Temporary ownership left in GPU occupancy")
			continue
		var id := raw - 1
		check(id < meta[0] and positions[id] == i and actual[id] == 0, "Occupancy and particle ID must agree")
		actual[id] = 1
	for id in meta[0]:
		if materials[id] == 0:
			check(actual[id] == 0 and positions[id] == -1, "Retained mud donor must be dormant")
			continue
		check(actual[id] == 1, "A live material disappeared")
		var k := materials[id]
		counted[3 if k == 8 else k] += 1
	for k in range(1, 21):
		check(counted[k] == meta[k], "Material %d inventory differs from actual occupancy" % k)
	rules.release()

func field(pull_mask: int, location: Vector3i, radius: float = 0.6) -> Dictionary:
	return {"pull_mask":pull_mask, "field_active":true, "field_point":point(location), "field_radius":radius, "field_strength":1.0}

func field_parameters() -> void:
	# Arbitrary brush cadence and amplitude must work inside a batch.
	fresh()
	var p := Vector3i(6, 1, 6)
	box(p, Vector3i.ONE, 2)
	if not upload(): return
	var cmd := field(0, p)
	cmd.heat_delta = -30.0
	cmd.heat_period = 3.0 / 120.0
	advance(3, cmd)
	check(meta[2]==1, "Repeated thermal pulse before its period elapsed")
	advance(1, cmd)
	check(meta[5]==1, "Second thermal pulse failed to freeze the cell")
	audit()

	# Count a combined field by the material actually displaced. Both
	# particles have sufficient initial speed to move one cell on tick 1.
	fresh()
	box(p, Vector3i.ONE, 2)
	box(p+Vector3i.RIGHT, Vector3i.ONE, 15)
	if not upload(true, PackedFloat32Array([0.,14.,0.,0.,14.,0.])): return
	var moved := advance(1,field(ElementRules.Pull.WATER | ElementRules.Pull.VINE, p+Vector3i.UP))
	check(moved.element_field_moves==2 and moved.water_field_moves==1 and moved.vine_moves==1 and
		moved.wind_moves==0, "A combined field misattributed material movement")
	audit()

func phases() -> void:
	fresh()
	box(Vector3i(10, 1, 10), Vector3i(3, 2, 3), 2)
	if not upload(): return
	var cmd := field(0, Vector3i(11, 2, 11))
	cmd.heat_delta = -100.0
	var cold := advance(1, cmd)
	check(meta[5] == 18 and cold.frozen == 18, "Cooling must freeze actual resident water")
	cmd.heat_delta = 85.0
	advance(1, cmd)
	check(meta[2] == 18 and meta[5] == 0, "Frozen matter must remelt in place")
	cmd.heat_delta = 290.0
	advance(1, cmd)
	check(meta[13] == 18, "Boiling must populate the steam material")
	cmd = field(ElementRules.Pull.WATER, Vector3i(11, 2, 11))
	cmd.condense = true
	var recovered := advance(9, cmd)
	check(recovered.steam_collected > 0 and recovered.air_collected == 0 and meta[2]+meta[13]==18, "Visible steam takes precedence over the climate reserve")
	audit()

func wetting() -> void:
	fresh()
	box(Vector3i(12, 1, 12), Vector3i(2, 1, 1), 1)
	box(Vector3i(12, 1, 13), Vector3i.ONE, 2)
	box(Vector3i(25, 1, 12), Vector3i.ONE, 14)
	box(Vector3i(26, 1, 12), Vector3i.ONE, 2)
	if not upload(): return
	var wet := advance(72)
	check(meta[16]==1 and meta[1]==1 and wet.mud_formed==1, "One supported grain must absorb exactly one adjacent donor")
	check(wet.boiled > 0, "Molten rock exchanges heat with adjacent water")
	var cmd := field(0, Vector3i(12, 1, 12), .20)
	cmd.heat_delta = 200
	var dry := advance(1, cmd)
	check(dry.mud_dried==1 and meta[1]==2 and meta[2]+meta[5]+meta[13]+meta[16]==2, "Drying returns retained sand and water mass")
	cmd = field(0, Vector3i(25, 1, 12), .6)
	cmd.heat_delta = -1000
	advance(1, cmd)
	check(meta[14]==0 and meta[3]>0, "Cooling molten rock yields a real solid")
	audit()

func jet_and_wind() -> void:
	fresh()
	box(Vector3i(17,1,6),Vector3i(2,12,6),4)
	box(Vector3i(17,1,15),Vector3i(2,12,6),4)
	box(Vector3i(13,1,15),Vector3i(1,12,6),-3)
	box(Vector3i(4,1,7),Vector3i(1,1,2),12)
	if not upload(): return
	var cmd := field(0,Vector3i(17,4,8),.4)
	cmd.fire_jet=true
	cmd.jet_direction=Vector3.RIGHT
	cmd.jet_origin=point(Vector3i(5,3,8))
	var jet := advance(12,cmd)
	check(jet.jet_count>0 and jet.jet_positions.size()==jet.jet_count, "In-flight real packet positions must be available")
	var burned := advance(130,cmd)
	check(burned.jet_contacts>0 and (burned.charred>0 or burned.burning>0), "The transported jet must reach and ignite timber")
	cmd.jet_origin=point(Vector3i(5,3,17))
	advance(90,cmd)
	var wood_at := rd.buffer_get_data(shared[3]).to_int32_array()
	var kind_at := rd.buffer_get_data(shared[6]).to_int32_array()
	for x in range(17,19):
		for y in range(1,13):
			for z in range(15,21):
				var raw := wood_at[flat(Vector3i(x,y,z))]
				check(raw>0 and kind_at[raw-1]==4, "The stone wall must stop a jet before it reaches covered wood")
	var wind := field(0,Vector3i(5,1,7),1.5)
	wind.wind_direction=Vector3.RIGHT
	var off := advance(75,wind)
	check(off.jet_count==0 and off.wind_moves>0 and meta[12]>=2, "Released jets expire, and wind moves live ash")
	audit()

func climate_and_support() -> void:
	fresh()
	box(Vector3i(12,9,9),Vector3i(2,1,1),4)
	box(Vector3i(25,9,9),Vector3i(1,1,3),15)
	box(Vector3i(24,1,9),Vector3i(1,9,3),-3)
	box(Vector3i(34,1,11),Vector3i(2,1,2),2)
	box(Vector3i(2,1,23),Vector3i(1,14,1),-3)
	box(Vector3i(3,14,23),Vector3i(38,1,1),4)
	if not upload(): return
	var before := advance(1)
	var cmd := field(ElementRules.Pull.WATER,Vector3i(5,6,6),.21)
	cmd.condense=true
	var gathered := advance(60,cmd)
	check(gathered.air_collected>0 and gathered.air_water+gathered.air_collected==before.air_water, "Condensed droplets debit the coarse atmosphere")
	check(gathered.support_falls>0, "Unsupported timber falls")
	var vine := field(ElementRules.Pull.VINE,Vector3i(31,12,9),1.3)
	var pulled := advance(60,vine)
	check(pulled.vine_moves>0 and meta[15]==3, "Vine manipulation moves actual segments")
	var water := field(ElementRules.Pull.WATER,Vector3i(35,8,11),1.2)
	var liquid := advance(40,water)
	check(liquid.water_field_moves>0 and meta[2]==4+liquid.air_collected, "Water manipulation lifts real liquid")
	var occ := rd.buffer_get_data(shared[3]).to_int32_array()
	for x in range(3,41):
		check(occ[flat(Vector3i(x,14,23))]>0, "The whole connected timber span must remain anchored")
	audit()

func fire_and_shield() -> void:
	fresh()
	box(Vector3i(9,1,6),Vector3i(7,1,2),11)
	box(Vector3i(9,1,15),Vector3i(7,1,2),11)
	box(Vector3i(9,1,11),Vector3i(7,2,4),2)
	box(Vector3i(28,1,6),Vector3i(1,6,4),-3)
	box(Vector3i(29,1,6),Vector3i(1,3,4),4)
	if not upload(): return
	var heat := field(0,Vector3i(10,1,6),.40)
	heat.heat_delta=118.0
	advance(1,heat)
	heat.field_point=point(Vector3i(10,1,15))
	advance(1,heat)
	heat.field_point=point(Vector3i(28,2,8))
	heat.heat_incident=Vector3.RIGHT
	heat.heat_delta=320
	var ignition := advance(1,heat)
	check(ignition.burning>0 and ignition.burn_positions.size()>0, "GPU burning fuel must expose current flame positions")
	var cooled := advance(168)
	var locations := rd.buffer_get_data(shared[0]).to_int32_array()
	var mats := rd.buffer_get_data(shared[6]).to_int32_array()
	var dry_survivors:=0
	var wet_survivors:=0
	for id in meta[0]:
		if mats[id]==11:
			var z:=int(locations[id]/SHAPE.x)%SHAPE.z
			if z<10: dry_survivors+=1
			if z>=15: wet_survivors+=1
	check(dry_survivors<wet_survivors and cooled.ashed>0, "Adjacent water protects grass while dry fuel burns to ash")
	check(meta[4]==12 and cooled.charred==0, "A directional brush cannot ignite wood behind an opaque wall")
	audit()

func across_id_pages() -> void:
	fresh()
	box(Vector3i(11,1,11),Vector3i.ONE,2)
	# Separate touching water and lava by more than one page of stable IDs.
	box(Vector3i(25,1,1),Vector3i(12,8,13),3)
	box(Vector3i(12,1,11),Vector3i.ONE,14)
	if not upload():return
	var heated := advance(24)
	check(heated.boiled>0, "A cold ID page must receive heat through its neighboring hot page")
	check(meta[2]+meta[13]+meta[5]==1, "Inter-page heat transfer must conserve water")
	audit()

func wet_tile_edges() -> void:
	# A donor in the next 32-cell tile must be found from either side.
	# The distant supported grain loses its old wetting progress.
	for x in [31,32]:
		fresh()
		box(Vector3i(x,1,12),Vector3i.ONE,1)
		box(Vector3i(x,1,20),Vector3i.ONE,1)
		box(Vector3i(63-x,1,12),Vector3i.ONE,2)
		if not upload(false,PackedFloat32Array(),{},2048): return
		rd.buffer_update(rules.structural_history(),12,4,PackedInt32Array([5]).to_byte_array())
		advance(12)
		var history := rd.buffer_get_data(rules.structural_history()).to_int32_array()
		check(history[1]==1 and history[3]==0, "Wrong wetting age across a tile boundary")
		advance(60)
		check(meta[16]==1 and meta[1]==1 and meta[2]==0, "A cross-tile droplet did not form mud")
		audit()

func vertical_swaps() -> void:
	fresh()
	# Isolated pairs at both height parities. The last two also have a
	# second light parcel below the first, on another page of IDs.
	for i in 4:
		var p := Vector3i(4+4*i,2+(i&1),6)
		box(p,Vector3i.ONE,12 if i%2==0 else 13)
		box(p+Vector3i.UP,Vector3i.ONE,2)
	box(Vector3i(24,1,1),Vector3i(8,16,8),3)
	var lower := ids.size()
	box(Vector3i(12,1,6),Vector3i.ONE,13)
	box(Vector3i(16,2,6),Vector3i.ONE,12)
	if not upload(): return
	advance(1)
	var pos := rd.buffer_get_data(shared[0]).to_int32_array()
	for i in 4:
		check(pos[2*i]==ids[2*i+1] and pos[2*i+1]==ids[2*i], "Vertical density swap skipped or repeated on pair %d" % i)
	for i in 2:
		check(pos[lower+i]==ids[lower+i], "A light parcel swapped with newly arrived water")
	advance(1)
	pos=rd.buffer_get_data(shared[0]).to_int32_array()
	for i in 2:
		check(pos[lower+i]==ids[4+2*i] and pos[5+2*i]==ids[lower+i], "Water did not sink on the following tick")
	audit()

func frozen_tail() -> void:
	fresh()
	# An anchored wood ID and the first condensed droplet share lane zero
	# on different pages. A raw particle seed can omit id_count.
	box(Vector3i(3,1,3),Vector3i.ONE,4)
	box(Vector3i(12,1,1),Vector3i(31,3,11),3)
	var seed := {"positions":ids.duplicate(),"kinds":kinds.duplicate(),
			"kind_ranges":{4:Vector2i(0,1),3:Vector2i(1,1024)}}
	# Leave a full unused page. Partial final pages already reserve storage.
	if not upload(true,PackedFloat32Array(),seed,1024): return
	var p := Vector3i(5,9,16)
	var gather := field(ElementRules.Pull.WATER,p,.11)
	gather.condense=true
	gather.field_strength=.1
	advance(12,gather)
	var pages := rd.buffer_get_data(rules.motion_pages()).to_int32_array()
	check(pages[1]!=pages[3], "Tail ice must have its own support storage")
	var cold := field(0,p,.15)
	cold.heat_delta=-140.0
	advance(1,cold)
	var history := rd.buffer_get_data(rules.structural_history()).to_int32_array()
	check(meta[0]==1025 and meta[5]==1 and (history[1]&256)==0 and (history[2049]&256)!=0,
			"Floating ice and anchored wood shared support after condensation")
	audit()

func ordinary_motion() -> void:
	# The canal has no authored thermal materials and starts without a cast.
	fresh()
	box(Vector3i(8,1,4),Vector3i.ONE,2)
	if not upload(false,PackedFloat32Array([2.0,0.0,0.0])): return
	advance(9)
	check(rd.buffer_get_data(shared[0]).decode_s32(0) > ids[0], "Initial water velocity must coast without a field")
	audit()

	fresh()
	box(Vector3i(12,1,12),Vector3i.ONE,1)
	box(Vector3i(12,1,13),Vector3i.ONE,2)
	if not upload(false): return
	advance(72)
	check(meta[16]==1, "Supported sand must retain its water donor in an ordinary world")
	var mud := advance(18,field(ElementRules.Pull.MUD | ElementRules.Pull.LAVA,Vector3i(17,1,12),1.0))
	check(rd.buffer_get_data(shared[0]).decode_s32(0) > ids[0], "New mud must respond to sand pull without a prior water cast")
	check(mud.element_field_moves>0 and mud.water_field_moves==0, "Mud movement was counted as water")
	audit()

	fresh()
	# Put the water on the second ID page to catch writes to page zero.
	box(Vector3i(25,1,1),Vector3i(12,8,13),3)
	var first := ids.size()
	box(Vector3i(2,1,4),Vector3i(2,1,1),2)
	if not upload(false): return
	var heads := Heads.new()
	if not heads.prepare(rd,shared,SHAPE,ids.size(),rules.motion_pages()):
		check(false,"Hydraulic element bindings failed")
		heads.release()
		rules.release()
		return
	advance(3)
	heads.step(4,first,meta[0])
	advance(1)
	var front := first+1
	check(rd.buffer_get_data(shared[0]).decode_s32(4*front) == ids[front]+1, "The front must spill one cell off the sill")
	advance(55)
	check(rd.buffer_get_data(shared[0]).decode_s32(4*front) > ids[front]+1, "Hydraulic spill velocity must coast without a field")
	heads.release()
	audit()

	fresh()
	box(Vector3i(8,1,4),Vector3i.ONE,2)
	box(Vector3i(9,1,4),Vector3i.ONE,-3)
	if not upload(false): return
	advance(3,field(ElementRules.Pull.WATER,Vector3i(11,1,4)))
	check(rd.buffer_get_data(rules.buffers[6]).decode_u32(0)==1, "Water pull must schedule the live page")
	advance(40)
	check(rd.buffer_get_data(rules.buffers[6]).decode_u32(0)==0, "Stopped water must retire from the motion page list")
	audit()

func wetting_sources() -> void:
	check(not ElementRules.has_sand_source({"kinds":PackedInt32Array([2,2])}), "Pure water should skip wetting")
	check(ElementRules.has_sand_source({"counts":{18:1,2:1}}), "Split gravel must remain eligible for wetting")
	# Test both ordinary and scheduled wetting. A partial hint can hide a
	# source from the CPU, the page scheduler or the wet-tile prepass.
	for hints in [{}, {"counts":{2:1}}, {"kind_ranges":{1:Vector2i(0,1)}}, {"kind_ranges":{2:Vector2i(1,2)}}]:
		fresh()
		box(Vector3i(12,1,12),Vector3i.ONE,1)
		box(Vector3i(12,1,13),Vector3i.ONE,2)
		var seed := {"kinds":kinds.duplicate()}.merged(hints)
		if not upload(false,PackedFloat32Array(),seed): return
		advance(60)
		check(meta[16]==0, "Wetting needs six chemistry samples")
		advance(12)
		check(meta[16]==1 and meta[1]==0 and meta[2]==0, "Raw sand and water must form mud with incomplete metadata %s" % [hints])
		audit()

	fresh()
	box(Vector3i(12,1,12),Vector3i.ONE,1)
	if not upload(false): return
	var cmd := field(ElementRules.Pull.WATER,Vector3i(12,1,13),.12)
	cmd.condense=true
	cmd.field_strength=.1
	advance(12,cmd)
	check(meta[2]==1, "The dry bed needs a single condensed droplet")
	advance(72)
	check(meta[16]==1 and meta[1]==0 and meta[2]==0, "Condensed water must wet sand after the cast ends")
	audit()

func opaque_support() -> void:
	fresh()
	# Each 1024-ID page starts with a different load-bearing material.
	# Their CPU range hints contain only the inert stone that follows.
	box(Vector3i(3,1,3),Vector3i.ONE,4)
	box(Vector3i(12,1,1),Vector3i(31,3,11),3)
	box(Vector3i(3,15,3),Vector3i.ONE,5)
	box(Vector3i(12,1,15),Vector3i(31,3,11),3)
	var seed := {"id_count":2048,"kind_ranges":{3:Vector2i(1,2048)}}
	if not upload(true,PackedFloat32Array(),seed,0): return
	var pages := rd.buffer_get_data(rules.motion_pages()).to_int32_array()
	check(pages[1]!=pages[3], "Opaque structure pages share support memory")
	if pages[1]!=pages[3]:
		advance(1)
		var history := rd.buffer_get_data(rules.structural_history()).to_int32_array()
		check((history[1]&256)==0 and (history[2049]&256)!=0,
				"Opaque support omitted a floating ice block or detached anchored wood")
	audit()

func opaque_hints() -> void:
	# Only resident GPU buffers hold the complete seed. Missing CPU
	# entries must neither stop wetting nor suppress a scheduled page.
	for visible in [1,2]:
		for named in [false,true]:
			fresh()
			box(Vector3i(12,1,12),Vector3i.ONE,1)
			box(Vector3i(12,1,13),Vector3i.ONE,2)
			var counts := {1:1,2:1}
			if not named: counts.erase(3-visible)
			var spans := {}
			spans[visible]=Vector2i(visible-1,visible)
			var seed := {"counts":counts,"kind_ranges":spans,"has_elements":false,"id_count":2}
			if not upload(false,PackedFloat32Array(),seed): return
			advance(72)
			check(meta[16]==1 and meta[1]==0 and meta[2]==0,
					"Incomplete GPU-only seed skipped wetting, material %d, complete counts %s, scheduled %s" %
					[visible,named,use_pages])
			audit()

func released_water() -> void:
	fresh()
	box(Vector3i(25,1,1),Vector3i(12,8,13),3)
	var drop := ids.size()
	box(Vector3i(8,1,4),Vector3i.ONE,2)
	if not upload(false): return
	var forms := Interactions.new()
	if not forms.prepare(rd,shared,SHAPE,PITCH,ids.size(),rules.motion_pages()):
		check(false,forms.error)
		forms.release()
		rules.release()
		return
	var cmd := field(ElementRules.Pull.WATER,Vector3i(8,7,4),.9)
	cmd.merge({"form_style":1,"form_kind":2,"form_point":cmd.field_point,"form_radius":.9})
	forms.dispatch(cmd,1,1.0/120.0)
	advance(1,cmd)
	check(forms.snapshot().form_count==1, "A water shape must recruit the isolated droplet")
	check(rd.buffer_get_data(rules.buffers[6]).decode_u32(0)==0, "Holding a water shape must not scan ordinary water")
	var held := rd.buffer_get_data(shared[0]).decode_s32(4*drop)
	forms.dispatch({},2,1.0/120.0)
	advance(1)
	check(forms.snapshot().form_count==0, "No-action release must drop the water shape")
	check(rd.buffer_get_data(rules.buffers[6]).decode_u32(0)==1, "Release must wake just the droplet's ID page")
	advance(6)
	var raised := rd.buffer_get_data(shared[0]).decode_s32(4*drop)
	check(raised/(SHAPE.x*SHAPE.z)>held/(SHAPE.x*SHAPE.z), "Released water must keep its upward momentum")
	forms.release()
	audit()

func water_page_conversion() -> void:
	fresh()
	var anchor := Vector3i(2,1,2)
	box(anchor,Vector3i.ONE,2)
	box(Vector3i(4,1,1),Vector3i(40,1,26),2)
	if not upload(false): return
	# The first complete page contains only water. The partial second
	# page also admits future debris. Their order in the list is arbitrary.
	advance(1,field(ElementRules.Pull.WATER,Vector3i(46,1,26),.1))
	var list := rd.buffer_get_data(rules.buffers[6],0,20).to_int32_array()
	check(list[0]==2 and mini(list[3],list[4])<0 and maxi(list[3],list[4])==1,
			"Only a complete water page can omit material reads")
	var cold := field(0,anchor,.1)
	cold.heat_delta=-140.0
	advance(1,cold)
	var draw := field(ElementRules.Pull.WATER,Vector3i(2,10,2),1.2)
	draw.field_strength=2.0
	advance(15,draw)
	list=rd.buffer_get_data(rules.buffers[6],0,20).to_int32_array()
	check(list[0]==2 and mini(list[3],list[4])==0 and maxi(list[3],list[4])==1,
			"Frozen water retained a stale motion shortcut")
	check(meta[5]==1 and rd.buffer_get_data(shared[0],0,4).decode_s32(0)==ids[0],
			"Water pull moved an anchored ice grain")
	audit()

func partial_material_ranges() -> void:
	fresh()
	box(Vector3i(8,1,8),Vector3i(31,3,11),2)
	box(Vector3i(2,1,2),Vector3i.ONE,3)
	# Only the water span was supplied. The last ID is stone.
	var seed := {"counts":{2:1023,3:1},"id_count":1024,"kind_ranges":{2:Vector2i(0,1023)}}
	if not upload(false,PackedFloat32Array(),seed): return
	var draw := field(ElementRules.Pull.WATER,Vector3i(2,10,2),1.2)
	draw.field_strength=2.0
	advance(15,draw)
	var list := rd.buffer_get_data(rules.buffers[6],0,16).to_int32_array()
	check(list[0]==1 and list[3]==0,"Incomplete material ranges flagged a mixed page as pure water")
	check(rd.buffer_get_data(shared[0],1023*4,4).decode_s32(0)==ids[1023],
			"Water pull moved stone with an omitted material range")
	audit()

func field_move_totals() -> void:
	fresh()
	# Every ID moves into its own open cell, including the last partial page.
	box(Vector3i(4,2,1),Vector3i(40,1,26),2)
	var speed := PackedFloat32Array()
	speed.resize(3*ids.size())
	for i in ids.size(): speed[3*i+1]=14.0
	if not upload(false,speed): return
	var moved := advance(1,field(ElementRules.Pull.WATER,Vector3i(24,12,14),6.0))
	check(moved.element_field_moves==1040 and moved.water_field_moves==1040
		and moved.wind_moves==0 and moved.vine_moves==0, "Water counters must sum full and partial workgroups exactly")
	var after := rd.buffer_get_data(shared[0]).to_int32_array()
	for id in meta[0]:
		check(after[id]==ids[id]+SHAPE.x*SHAPE.z, "Field move count must match the actual one-cell rise")
	audit()

func _initialize() -> void:
	rd=RenderingServer.create_local_rendering_device()
	if rd==null:
		push_error("Resident element checks require Vulkan")
		quit(1)
		return
	for paged in [false,true]:
		use_pages=paged
		field_parameters()
		phases()
		wetting()
		jet_and_wind()
		climate_and_support()
		fire_and_shield()
		across_id_pages()
		vertical_swaps()
		frozen_tail()
		ordinary_motion()
		wetting_sources()
		opaque_hints()
		opaque_support()
		wet_tile_edges()
		released_water()
		water_page_conversion()
		partial_material_ranges()
		field_move_totals()
	for resource in shared: rd.free_rid(resource)
	rd.free()
	print("Resident GPU element regressions ", "FAILED" if failed else "passed", " (phases, sand/water mass, jet shielding, wet/dry fuel, climate, support, wind/vine/water fields).")
	quit(int(failed))
