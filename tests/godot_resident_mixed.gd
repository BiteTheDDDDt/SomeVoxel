extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const SIZE := Vector3i(64,40,48)
const H := .04
var solver
var failures := 0
var boxes := PackedInt32Array()
var count := 0

func check(ok: bool, message: String) -> void:
	if not ok:
		failures+=1
		push_error(message)

func cell(p: Vector3i) -> int:
	return p.x+SIZE.x*(p.z+SIZE.z*p.y)

func box(a: Vector3i, b: Vector3i, kind: int) -> int:
	var start:=count
	boxes.append_array(PackedInt32Array([a.x,a.y,a.z,b.x,b.y,b.z,kind,start]))
	var d:=b-a
	count+=d.x*d.y*d.z
	return start

func step(n: int, cmd: Dictionary = {}) -> Dictionary:
	solver.step(n,cmd,Vector3.ZERO,false)
	return solver.debug_snapshot()

func verify_cube(id: int, edge: int) -> Vector3i:
	var particle: Dictionary=solver.debug_particles(PackedInt32Array([id]))[0]
	var at:=int(particle.cell)
	var o:=Vector3i(at%SIZE.x,at/(SIZE.x*SIZE.z),at/SIZE.x%SIZE.z)
	var probes:=PackedInt32Array()
	for y in edge:
		for z in edge:
			for x in edge:
				probes.append(cell(o+Vector3i(x,y,z)))
	var snap: Dictionary=solver.debug_snapshot(probes)
	check(snap.probe_cells.count(id+1)==edge*edge*edge,"A moving rigid grain left torn or multiply owned voxel faces")
	return o

func _initialize() -> void:
	run.call_deferred()

func run() -> void:
	solver=Solver.new()
	root.add_child(solver)
	# Eight inner sand units plus two donors are exactly one native 125% body.
	box(Vector3i(14,2,8),Vector3i(16,4,10),1)
	box(Vector3i(13,2,8),Vector3i(14,3,10),1)
	var lower:=box(Vector3i(20,8,24),Vector3i(24,12,28),19)
	var upper:=box(Vector3i(20,16,24),Vector3i(24,20,28),19)
	var big:=box(Vector3i(40,8,32),Vector3i(48,16,40),20)
	box(Vector3i(47,2,6),Vector3i(49,10,14),3)
	var seed:={"boxes":boxes,"id_count":count,"floor_layers":2}
	if not solver.initialize(SIZE,H,count+100,seed):
		push_error(solver.last_error);quit(1);return
	var start: Dictionary=solver.debug_snapshot()
	check(start.sand_mass==650 and start.blocks_18==2 and start.blocks_36==1,"Authored mixed mass or extent inventory differs")
	var point:=Vector3(15,3,9)*H
	var packed:=step(1,{"action":"compact","action_id":1,"point":point,"compact_extent":2,"radius":.15})
	check(packed.packed_mass==10 and packed.blocks_9==1 and packed.packed_sand_blocks==1 and packed.sand_mass==650,"Pressure did not retain ten units in a 2x2x2 body")
	verify_cube(int(packed.packed_id),2)
	var settled:=step(115)
	var low:=verify_cube(lower,4)
	var top:=verify_cube(upper,4)
	check(low.y==2 and top.y==6 and verify_cube(big,8).y==2 and settled.coarse_moved>0,"Suspended grains did not form a 4+4 cell stack on the floor")
	var opened:=step(1,{"action":"release","action_id":2,"point":point,"radius":.2})
	check(opened.sand==10 and opened.packed_sand_blocks==0 and opened.sand_mass==650 and opened.coarse_split==1,"Opening the body failed to restore its two donor IDs")
	# The full shell was free. Volume queries must see ten independent particles.
	step(1,{"action":"compact","action_id":3,"point":point,"compact_extent":2,"radius":.15})
	var launched:=step(1,{"action":"launch","action_id":4,"point":point,"radius":.20,"compact_extent":2,"direction":Vector3.RIGHT,"charge":1.})
	check(launched.flying and launched.coarse_launched==1 and launched.packed_mass==10,"Direct throw failed to launch the repacked grain")
	var hit:=step(16)
	check(hit.projectile_hits>0 and hit.fractured>0 and hit.coarse_split==2 and hit.sand_mass==650,"Thrown body did not fracture the original wall and restore its sand")
	print("resident mixed mass=",start.sand_mass," stack=",low.y,"+",top.y," packed=",packed.packed_mass,
		" fractured=",hit.fractured," split=",hit.coarse_split," moves=",hit.coarse_moved," failures=",failures)
	solver.shutdown()
	quit(1 if failures else 0)
