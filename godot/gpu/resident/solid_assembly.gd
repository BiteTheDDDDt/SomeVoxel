extends RefCounted
## A lattice of cubical rigid elements with permanent IDs. Neighbour faces
## may be bonded or left loose. All positions and limits are in SI units.

const MORTAR := Vector4(.00216,.028,.13936,.046)
const BRICK := Vector4(.0121,.0385,.2695,.0594)
const FOUNDATION := Vector4(.018,.066,.42,.108)
const STRIDE := 24
const LINK := 20
var bodies := PackedFloat32Array()
var links := PackedFloat32Array()
var vehicle := PackedFloat32Array()
var _edges := {}
var _neighbours := []

func _init() -> void:
	vehicle.resize(48*4)
	vehicle[7]=1.

func add_voxel(center: Vector3, side: float, kg: float,
		velocity:=Vector3.ZERO, spin:=Vector3.ZERO) -> int:
	if not (center.is_finite() and velocity.is_finite() and spin.is_finite() and
			is_finite(side) and side>0. and is_finite(kg) and kg>0.): return -1
	var i := _neighbours.size()
	_neighbours.append([])
	var h := side*.5
	bodies.append_array(PackedFloat32Array([
		center.x,center.y,center.z,1./kg, 0.,0.,0.,1.,
		velocity.x,velocity.y,velocity.z,0., spin.x,spin.y,spin.z,0.,
		h,h,h,0.,center.x,center.y,center.z,0.]))
	return i

func _position(i:int) -> Vector3:
	var k:=STRIDE*i
	return Vector3(bodies[k],bodies[k+1],bodies[k+2])

## Pair limits are positive thresholds for opening, sliding, bending and
## compression. Anchors -1, -2, -3 denote the floor and the -Z/+Z faces.
func bond(a:int,b:int,limits:=MORTAR,internal:=false,overburden:=0.) -> bool:
	if a<0 or a>=_neighbours.size() or b< -3 or b>=_neighbours.size() or b==a: return false
	if not is_finite(overburden) or overburden<0. or (internal and overburden>0.): return false
	if not limits.is_finite() or limits[limits.min_axis_index()]<=0.: return false
	var key:=Vector2i(mini(a,b),maxi(a,b))
	if _edges.has(key) or _neighbours[a].size()>=6 or (b>=0 and _neighbours[b].size()>=6): return false
	var s:=bodies[a*STRIDE+16]
	var inv:=bodies[a*STRIDE+3]
	if b>=0:
		if not is_equal_approx(s,bodies[b*STRIDE+16]): return false
		var d:=(_position(b)-_position(a)).abs()
		if not is_equal_approx(d.length(),2.*s) or not is_equal_approx(d[d.max_axis_index()],2.*s): return false
		inv=maxf(inv,bodies[b*STRIDE+3])
	elif internal or b== -1 and not is_equal_approx(_position(a).y,s): return false
	_edges[key]=_edges.size()+1
	# Bound explicit translation and bending stiffness by the lighter
	# element's mass and angular inertia at this integration cadence.
	var stiffness:=minf(1.,minf(1.,s*s*100.)/(inv*11.))
	_neighbours[a].append(_edges.size()-1)
	if b>=0: _neighbours[b].append(_edges.size()-1)
	# Prestrain bed joints so their initial reaction balances the
	# column's weight, avoiding gravity-induced waves on startup.
	var preload_m:float=-overburden*9.81/(620000.*stiffness)
	links.append_array(PackedFloat32Array([a,b,stiffness,1. if internal else preload_m,
		limits.x,limits.y,limits.z,limits.w,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.]))
	return true

func valid_layout() -> bool:
	if bodies.size()!=_neighbours.size()*STRIDE or links.size()!=_edges.size()*LINK or vehicle.size()!=192:
		return false
	for k in range(0,links.size(),LINK):
		var a:=int(links[k])
		var b:=int(links[k+1])
		if a<0 or a>=_neighbours.size() or b< -3 or b>=_neighbours.size() or a==b: return false
		if _edges.get(Vector2i(mini(a,b),maxi(a,b)),0)!=k/LINK+1: return false
	return true

func adjacency() -> PackedInt32Array:
	var table:=PackedInt32Array()
	table.resize(_neighbours.size()+1)
	for i in _neighbours.size():
		table[i]=table.size()
		for k: int in _neighbours[i]: table.append(k)
	table[_neighbours.size()]=table.size()
	return table

func set_vehicle(center:Vector3,velocity:Vector3,kg:=1450.,braking:=8.,yaw:=0.) -> bool:
	if not (center.is_finite() and velocity.is_finite() and is_finite(kg) and kg>10. and
			is_finite(braking) and braking>=0. and is_finite(yaw)): return false
	var q:=Quaternion(Vector3.UP,yaw)
	var state:=PackedFloat32Array([center.x,center.y,center.z,kg,q.x,q.y,q.z,q.w,
		velocity.x,velocity.y,velocity.z,braking])
	for i in state.size(): vehicle[i]=state[i]
	return true

## Half-brick running bond. Joint variability is fixed at construction,
## independent of the impactor, direction and release speed.
func masonry(columns:=32,rows:=15,side:=.2,density:=1375.,origin:=Vector3.ZERO,pier_rows:=0) -> bool:
	if not bodies.is_empty() or columns<1 or rows<1 or columns*rows>4096 or pier_rows<0 or pier_rows>rows: return false
	var rng:=RandomNumberGenerator.new()
	rng.seed=12458
	for y in rows:
		for z in columns:
			var p:=origin+Vector3(0.,y+.5,z+.5-.5*columns)*side
			var i:=add_voxel(p,side,density*side*side*side)
			if i<0: return false
			if z>0:
				var internal:bool=(z+y)%2==1
				var material:=BRICK if internal else MORTAR
				if not bond(i-1,i,material*rng.randf_range(.65,1.38),internal): return false
			if y<pier_rows and (z==0 or z==columns-1):
				if not bond(i,-2 if z==0 else -3,FOUNDATION*2.): return false
			var load_kg:=density*side*side*side*(rows-y) if is_zero_approx(origin.y) else 0.
			if y>0:
				if not bond(i-columns,i,MORTAR*rng.randf_range(.62,1.33),false,load_kg): return false
			elif is_zero_approx(origin.y) and not bond(i,-1,FOUNDATION,false,load_kg): return false
	return true
