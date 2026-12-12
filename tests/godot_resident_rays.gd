extends SceneTree

const Solver = preload("res://addons/somevoxel/gpu/resident/solver.gd")
const H := 0.01
var failed := false

func _initialize() -> void:
	run.call_deferred()

func check(ok: bool, message: String) -> void:
	if not ok:
		failed = true
		push_error(message)

func fixture(shape: Vector3i) -> void:
	var sim := Solver.new()
	root.add_child(sim)
	var boxes := PackedInt32Array([12,2,12,13,3,13,2,0, 16,2,12,17,3,13,3,1])
	if not sim.initialize(shape,H,128,{"floor_layers":2,"boxes":boxes,"id_count":2,"counts":{2:1,3:1}}):
		check(false,sim.last_error)
		sim.free()
		return
	var origin := Vector3(4.5,2.5,12.5)*H
	# The aim ray includes water. Camera probes must see through the same
	# droplet and preserve independent distances, signs, ordering and misses.
	var probes := [[origin,Vector3.RIGHT,1.0],
			[Vector3(27.5,2.5,12.5)*H,Vector3.LEFT,1.0],
			[Vector3(3.5,11.5,11.5)*H,Vector3.DOWN,1.0],
			[Vector3(16.5,2.5,5.5)*H,Vector3.BACK,1.0],
			[Vector3(16.5,2.5,15.5)*H,Vector3.FORWARD,1.0],
			[origin,Vector3.RIGHT,0.10]]
	var command := {"ray_origin":origin,"ray_direction":Vector3.RIGHT,"ray_length":1.0,
			"include_water":true,"probes":probes}
	sim.step(1,command,Vector3.ZERO,false)
	var first := sim.debug_snapshot()
	check(first.ray_hit and first.ray_kind == 2 and first.ray_normal == Vector3.LEFT
			and absf(first.ray_position.x-12*H-0.0001)<0.00001, "Primary aim lost the water surface")
	var ranges: PackedFloat32Array = first.probe_ranges
	var distances := [11.5,10.5,9.5,6.5,2.5]
	check(ranges.size() == 6 and ranges[5] == -1.0, "Truncated probe was not a miss")
	for i in distances.size():
		check(i<ranges.size() and absf(ranges[i]-distances[i]*H-0.0001)<0.00001,
				"Probe %d returned the wrong distance: %s" % [i,ranges])
	sim.step(1,{"probes":[probes[5],probes[2]]},Vector3.ZERO,false)
	var second := sim.debug_snapshot()
	check(not second.ray_hit and second.ray_kind == 0 and ranges.size() == 6
			and second.probe_ranges == PackedFloat32Array([-1,ranges[2]]), "Probe-only step reused stale aim or ranges")
	# A hand clearance query can see water without making the other five
	# probes or the main aim ray hit the same droplet.
	command.include_water = false
	var tagged := [[origin,Vector3.RIGHT,1.0,false,4], probes[1], probes[2], probes[3], probes[4],
			[origin,Vector3.RIGHT,1.0,true,7]]
	command.probes = tagged
	sim.step(1,command,Vector3.ZERO,false)
	var tagged_result := sim.debug_snapshot()
	var hits: PackedFloat32Array = tagged_result.probe_ranges
	check(tagged_result.ray_kind==3 and hits.size()==6 and hits[0]==ranges[0] and absf(hits[5]-7.5*H-0.0001)<0.00001,
			"Probe water filter leaked to the aim ray or a different slot")
	check(tagged_result.get("probe_tags")==PackedByteArray([4,0,0,0,0,7]),
			"Probe tags changed in transit")
	command.probes = []
	sim.step(1,command,Vector3.ZERO,false)
	var last := sim.debug_snapshot()
	check(last.ray_kind == 3 and last.probe_ranges.is_empty() and last.get("probe_tags")==PackedByteArray() and absf(last.ray_position.x-16*H-0.0001)<0.00001,
			"Solid aim or zero-probe feedback was stale")
	print("Resident ray probes ",shape," ranges=",ranges)
	sim.free()

func run() -> void:
	fixture(Vector3i(48,32,48))
	fixture(Vector3i(1024,512,512))
	quit(int(failed))
