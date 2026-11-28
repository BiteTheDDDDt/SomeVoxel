extends "res://tests/voxel_lab_bench.gd"

# Wall-clock boundaries allow the observer process to omit loading and warmup.
func sample() -> void:
	if frame % frames_per_map == first_sample:
		print("RESOURCE_BEGIN ", frame / frames_per_map, " ", Time.get_unix_time_from_system())
	super.sample()
	if frame % frames_per_map == 0:
		print("RESOURCE_END ", (frame - 1) / frames_per_map, " ", Time.get_unix_time_from_system())
