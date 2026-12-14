extends RefCounted
## A rigid carrier with an extruded XY section. Its optional +X face has
## a plastic panel in local Z,Y coordinates. All positions use the same
## model datum. Public offsets index floats in snapshot.rig.

const SUPPORT := 16
const NODE := 24
const PART := 152
const SENSOR := 280
const DISTANCE := 312
const DAMAGE := 320 # per mount: fraction, absorbed J, peak N s, last tick
const PATCH := 400 # per support: load N, slip m/s, water depth m, sink m
const ROLL := 432 # per support: tread speed m/s, distance m, overspeed m/s, valid
const WORDS := 128*4
const MAX_NODES := 32
const MAX_PARTS := 8
const MAX_SUPPORTS := 8
const MAX_SENSORS := 8
const MAX_VERTICES := 16

var config:=PackedFloat32Array()
var state:=PackedFloat32Array()
var part_count:=0
var _attached_mass:=0.
var _support_weight:=0.
var _supports:=0
var _sensors:=0
var _vertices:=0
var _nodes:=0

func _init() -> void:
	config.resize(WORDS)
	state.resize(WORDS)
	state[7]=1.

func _store(slot:int,value:Vector4) -> void:
	for i in 4: config[slot*4+i]=value[i]

func _bounds(lo:Vector3,hi:Vector3) -> void:
	for i in 3:
		config[8+i]=minf(config[8+i],lo[i])
		config[12+i]=maxf(config[12+i],hi[i])

## Mass includes the attached parts. Principal inertias are per kg (m²).
func initialize(center_world:Vector3,velocity:Vector3,orientation:Quaternion,kg:float,
		com_local:Vector3,inertia_per_kg:Vector3,friction:=.37) -> bool:
	if state[3]!=0. or not center_world.is_finite() or not velocity.is_finite(): return false
	if not orientation.is_normalized() or not com_local.is_finite() or not inertia_per_kg.is_finite(): return false
	if inertia_per_kg[inertia_per_kg.min_axis_index()]<=0. or not is_finite(kg) or kg<=0.: return false
	if not is_finite(friction) or friction<0.: return false
	_store(0,Vector4(com_local.x,com_local.y,com_local.z,friction))
	_store(4,Vector4(inertia_per_kg.x,inertia_per_kg.y,inertia_per_kg.z,0.))
	for i in 3:
		state[i]=center_world[i]
		state[8+i]=velocity[i]
	state[3]=kg
	state[4]=orientation.x
	state[5]=orientation.y
	state[6]=orientation.z
	state[7]=orientation.w
	return true

## Counterclockwise profile. Optional shoulder narrows the extrusion by
## shoulder.z between heights shoulder.x and shoulder.y.
func hull(points:PackedVector2Array,half_width:float,shoulder:=Vector3.ZERO) -> bool:
	if _vertices!=0 or points.size()<3 or points.size()>MAX_VERTICES: return false
	if not is_finite(half_width) or half_width<=0. or not shoulder.is_finite(): return false
	if shoulder.z<0. or shoulder.z>=half_width or (shoulder.z>0. and shoulder.x>=shoulder.y): return false
	var area:=0.
	for i in points.size():
		var p:=points[i]
		var q:=points[(i+1)%points.size()]
		if not p.is_finite() or p.distance_squared_to(q)<1.e-10: return false
		area+=p.cross(q)
	if area<=0.: return false
	_vertices=points.size()
	config[4]=_vertices
	_store(5,Vector4(half_width,shoulder.x,shoulder.y,shoulder.z))
	for i in _vertices:
		var p:=points[i]
		_store(16+i,Vector4(p.x,p.y,0.,0.))
		_bounds(Vector3(p.x,p.y,-half_width),Vector3(p.x,p.y,half_width))
	return true

## Nodes lie on a regular lattice with shape.x columns and shape.y rows.
## plastic = axial stiffness, damping, yield force and hardening.
## shear = transverse stiffness, damping, nodal mass and travel limit.
func panel(shape:Vector2i,origin:Vector2,spacing:Vector2,min_x:float,taper:float,
		plastic:Vector4,shear:Vector4) -> bool:
	if _nodes!=0 or shape.x<1 or shape.y<1 or shape.x*shape.y>MAX_NODES: return false
	if not origin.is_finite() or not spacing.is_finite() or minf(spacing.x,spacing.y)<=0.: return false
	if not is_finite(min_x) or not is_finite(taper) or taper<0.: return false
	if not plastic.is_finite() or plastic[plastic.min_axis_index()]<0. or plastic.x<=0.: return false
	if not shear.is_finite() or shear[shear.min_axis_index()]<0. or minf(shear.z,shear.w)<=0.: return false
	# Conservative CFL limit for the highest antisymmetric mode of the
	# spring stencil, including the explicit velocity damping term.
	if (plastic.x+8.*shear.x)/720. + 2.*(plastic.y+8.*shear.y)>=4.*720.*shear.z: return false
	_nodes=shape.x*shape.y
	_store(6,Vector4(shape.x,shape.y,min_x,taper))
	_store(7,Vector4(origin.x,origin.y,spacing.x,spacing.y))
	_store(8,plastic)
	_store(9,shear)
	return true

## Optional rolling supports with per-support travel and preload.
## spring = stiffness/mass, damping/mass, stop stiffness/mass, stop start.
## limits = droop, compression, lateral and longitudinal speed gains.
## grip = Coulomb coefficient, maximum brake deceleration, weight fraction,
## rolling resistance deceleration. Fractions sum to one. contact_brake
## optionally latches full braking on the first external contact.
## Set 0 < lock_start < 1 to blend from rolling to locked sliding as
## brake pressure rises from lock_start to 1. Both endpoints disable it.
## footprint_area is the effective patch area in m² on loose ground.
## Positive areas use the measured normal load and an 80 kPa reference.
## Zero preserves the original model relative to the static support load.
func roller(center:Vector3,radius:float,half_width:float,spring:Vector4,
		limits:Vector4,grip:Vector4,contact_brake:=false,lock_start:=1.,footprint_area:=0.) -> bool:
	if _supports>=MAX_SUPPORTS or not center.is_finite(): return false
	if not is_finite(radius) or not is_finite(half_width) or minf(radius,half_width)<=0.: return false
	if not is_finite(lock_start) or lock_start<0. or lock_start>1.: return false
	if not is_finite(footprint_area) or footprint_area<0.: return false
	for v in [spring,limits,grip]:
		if not v.is_finite() or v[v.min_axis_index()]<0.: return false
	if grip.z<=0. or _support_weight+grip.z>1.00001: return false
	var k:=80+5*_supports
	_store(k,Vector4(center.x,center.y,center.z,radius))
	_store(k+1,Vector4(half_width,float(contact_brake),lock_start,footprint_area))
	_store(k+2,spring)
	_store(k+3,limits)
	_store(k+4,grip)
	_support_weight+=grip.z
	_supports+=1
	config[5]=_supports
	var e:=Vector3(radius,radius,half_width)
	_bounds(center-e-Vector3.UP*limits.x,center+e+Vector3.UP*limits.y)
	return true

## A breakaway box releases at the specified local permanent shortening.
## Its launch energy is a fraction of plastic work at the mounting point.
## Optional failure = absorbed J at rupture, load spreading distance,
## minimum closing speed and absorbed fraction of local impact work.
func part(p:Vector3,half:Vector3,kg:float,limit:float,direction:Vector3,
		energy:float,spin:Vector3,failure:=Vector4.ZERO) -> bool:
	if failure!=Vector4.ZERO:
		if not failure.is_finite() or minf(failure.x,failure.y)<=0. or failure.z<0.: return false
		if failure.w<=0. or failure.w>1.: return false
	if part_count>=MAX_PARTS or not p.is_finite() or not half.is_finite() or half[half.min_axis_index()]<=0.: return false
	if not is_finite(kg) or kg<=0. or kg+_attached_mass>=state[3]: return false
	if not is_finite(limit) or limit<=0. or not spin.is_finite() or not direction.is_finite(): return false
	if not is_finite(energy) or energy<0. or energy>1. or (energy>0. and direction.is_zero_approx()): return false
	_store(120+part_count,failure)
	var k:=48+4*part_count
	var d:=direction.normalized()
	_store(k,Vector4(p.x,p.y,p.z,limit))
	_store(k+1,Vector4(half.x,half.y,half.z,kg))
	_store(k+2,Vector4(d.x,d.y,d.z,energy))
	_store(k+3,Vector4(spin.x,spin.y,spin.z,0.))
	_attached_mass+=kg
	part_count+=1
	config[6]=part_count
	return true

## Each region stores the strongest impulse in its first reporting tick.
func sensor(low:Vector3,high:Vector3,min_impulse:float) -> bool:
	if _sensors>=MAX_SENSORS or not low.is_finite() or not high.is_finite(): return false
	if not is_finite(min_impulse) or min_impulse<0.: return false
	for i in 3:
		if high[i]<=low[i]: return false
	_store(32+2*_sensors,Vector4(low.x,low.y,low.z,min_impulse))
	_store(33+2*_sensors,Vector4(high.x,high.y,high.z,0.))
	_sensors+=1
	config[7]=_sensors
	return true

func valid_layout() -> bool:
	if config.size()!=WORDS or state.size()!=WORDS or state[3]<=_attached_mass: return false
	if _vertices<3 or part_count<0 or part_count>MAX_PARTS or (part_count>0 and _nodes==0): return false
	if _supports>0 and not is_equal_approx(_support_weight,1.): return false
	if config[4]!=_vertices or config[5]!=_supports or config[6]!=part_count or config[7]!=_sensors: return false
	if config[24]!=floorf(config[24]) or config[25]!=floorf(config[25]): return false
	if minf(config[24],config[25])<0. or maxf(config[24],config[25])>MAX_NODES: return false
	if config[24]*config[25]!=_nodes: return false
	for i in WORDS:
		if not is_finite(config[i]) or not is_finite(state[i]): return false
	return true
