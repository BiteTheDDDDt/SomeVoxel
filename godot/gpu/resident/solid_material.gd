extends RefCounted
## SI density and dimensionless failure strains. Bending is in radians.
## Yield is a fraction of the failure envelope. A value of one is brittle.
var density:float
var stiffness:float
var failure:Vector4
var yield_fraction:float
var permanent_limit:float
var friction:float
var chips:bool

func _init(kg_per_m3:float,modulus_scale:float,limits:Vector4,
		yield_ratio:=1.,plastic_strain:=0.,sliding:=.65,spalls:=false) -> void:
	density=kg_per_m3
	stiffness=modulus_scale
	failure=limits
	yield_fraction=yield_ratio
	permanent_limit=plastic_strain
	friction=sliding
	chips=spalls

func valid() -> bool:
	return is_finite(density) and density>0. and stiffness>0. and stiffness<=1. and \
		failure.is_finite() and failure[failure.min_axis_index()]>0. and \
		yield_fraction>0. and yield_fraction<=1. and permanent_limit>=0. and \
		permanent_limit<=.5 and friction>=0. and friction<=1.

func limits(pitch:float) -> Vector4:
	return failure*Vector4(pitch,pitch,1.,pitch)
