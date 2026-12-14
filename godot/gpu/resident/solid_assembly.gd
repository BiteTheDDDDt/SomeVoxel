extends RefCounted
## A lattice of cubical rigid elements with permanent IDs. Neighbour faces
## may be bonded or left loose. All positions and limits are in SI units.

const Compound=preload("compound.gd")
const MaterialSpec=preload("solid_material.gd")
const MORTAR := Vector4(.00216,.028,.13936,.046)
const BRICK := Vector4(.0121,.0385,.2695,.0594)
const FOUNDATION := Vector4(.018,.066,.42,.108)
const STRIDE := 24
const LINK := 20
var bodies := PackedFloat32Array()
var links := PackedFloat32Array()
var compound:=Compound.new()
var constitutive:=PackedFloat32Array()
var terrain:=PackedFloat32Array([0.,0.,0.,0.,1.,0.,0.,0.])
var surfaces:=PackedFloat32Array()
var _edges := {}
var _neighbours := []

## Row-major (height, loose fraction, water depth, friction scale) per vertex.
## Heights stay fixed unless Regions opts into sand_surface_mask. In that
## case supply initial sand heights here, including for dormant regions.
func set_terrain(origin:Vector2,pitch:float,size:Vector2i,cells:PackedFloat32Array,particle_bed:=false) -> bool:
	if not origin.is_finite() or not is_finite(pitch) or pitch<=0. or mini(size.x,size.y)<2: return false
	if cells.size()!=size.x*size.y*4: return false
	for i in range(0,cells.size(),4):
		var v:=Vector4(cells[i],cells[i+1],cells[i+2],cells[i+3])
		if not v.is_finite() or v.y<0. or v.y>1. or minf(v.z,v.w)<0.: return false
	terrain=PackedFloat32Array([size.x,size.y,origin.x,origin.y,pitch,float(particle_bed),0.,0.])
	terrain.append_array(cells)
	return true

func add_voxel(center: Vector3, side: float, kg: float,
		velocity:=Vector3.ZERO, spin:=Vector3.ZERO) -> int:
	if not (center.is_finite() and velocity.is_finite() and spin.is_finite() and
			is_finite(side) and side>0. and is_finite(kg) and kg>0.): return -1
	var i := _neighbours.size()
	_neighbours.append([])
	var h := side*.5
	surfaces.append_array(PackedFloat32Array([.69,1.,0.,0.]))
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
		# World-space subtraction can lose a few ulps far from the origin.
		var tolerance:=s*.001
		if absf(d.length()-2.*s)>tolerance or absf(d[d.max_axis_index()]-2.*s)>tolerance: return false
		inv=maxf(inv,bodies[b*STRIDE+3])
	elif internal or b== -1 and terrain[0]==0. and not is_equal_approx(_position(a).y,s): return false
	_edges[key]=_edges.size()+1
	# Bound explicit translation and bending stiffness by the lighter
	# element's mass and angular inertia at this integration cadence.
	var stiffness:=minf(1.,minf(1.,s*s*100.)/(inv*11.))
	_neighbours[a].append(_edges.size()-1)
	if b>=0: _neighbours[b].append(_edges.size()-1)
	# Prestrain bed joints so their initial reaction balances the
	# column's weight, avoiding gravity-induced waves on startup.
	var preload_m:float=-overburden*9.81/(620000.*stiffness)
	constitutive.append_array(PackedFloat32Array([1.,0.,0.,0., 0.,0.,0.,0., 0.,0.,0.,0.]))
	links.append_array(PackedFloat32Array([a,b,stiffness,1. if internal else preload_m,
		limits.x,limits.y,limits.z,limits.w,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.]))
	return true

func valid_layout() -> bool:
	if terrain.size()<8 or terrain[4]<=0. or terrain.size()!=8+4*int(terrain[0])*int(terrain[1]): return false
	if bodies.size()!=_neighbours.size()*STRIDE or links.size()!=_edges.size()*LINK or surfaces.size()!=_neighbours.size()*4:
		return false
	if constitutive.size()!=_edges.size()*12 or compound==null:
		return false
	if compound.state.size()!=Compound.WORDS or compound.config.size()!=Compound.WORDS:
		return false
	# A disabled carrier is valid only for a nonempty voxel assembly.
	# Reject malformed part counts before allocating the contact ranges.
	if compound.state[3]==0.:
		if bodies.is_empty() or compound.part_count!=0 or compound.config[4]!=0.: return false
	elif not compound.valid_layout():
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

func set_compound(spec:Compound) -> bool:
	if not spec or not spec.valid_layout(): return false
	compound=spec
	return true

# All links in a newly appended lattice are internal to its new ID range.
func _discard_lattice(first:int,first_link:int) -> int:
	for k in range(first_link*LINK,links.size(),LINK):
		var a:=int(links[k])
		var b:=int(links[k+1])
		_edges.erase(Vector2i(mini(a,b),maxi(a,b)))
	links.resize(first_link*LINK)
	constitutive.resize(first_link*12)
	_neighbours.resize(first)
	surfaces.resize(first*4)
	bodies.resize(first*STRIDE)
	return -1

## Append an arbitrary sparse material map. Keys are integer lattice sites,
## values are MaterialSpec instances. Adjacent faces form one joint, with
## the weaker limit on each deformation mode at a material boundary.
## Returns the first stable body ID, or -1 with the original assembly intact.
func add_lattice(origin:Vector3,side:float,sites:Dictionary,velocity:=Vector3.ZERO,
		spin:=Vector3.ZERO) -> int:
	if sites.is_empty() or sites.size()+_neighbours.size()>4096: return -1
	if side<=0. or not is_finite(side) or not origin.is_finite() or not velocity.is_finite() or not spin.is_finite():
		return -1
	var centroid:=Vector3.ZERO
	var total:=0.
	for at in sites:
		if not at is Vector3i or not sites[at] is MaterialSpec or not sites[at].valid(): return -1
		var mat:MaterialSpec=sites[at]
		centroid+=Vector3(at)*mat.density
		total+=mat.density
	centroid/=total
	var first:=_neighbours.size()
	var first_link:=_edges.size()
	var ids:={}
	for at:Vector3i in sites:
		var mat:MaterialSpec=sites[at]
		var center:=origin+(Vector3(at)+Vector3.ONE*.5)*side
		var v:=velocity+spin.cross((Vector3(at)-centroid)*side)
		var i:=add_voxel(center,side,mat.density*side*side*side,v,spin)
		if i<0: return _discard_lattice(first,first_link)
		ids[at]=i
		surfaces[i*4]=mat.friction
		surfaces[i*4+1]=float(mat.chips)
	for at:Vector3i in sites:
		var a:MaterialSpec=sites[at]
		for d:Vector3i in [Vector3i.RIGHT,Vector3i.UP,Vector3i.BACK]:
			if not sites.has(at+d): continue
			var b:MaterialSpec=sites[at+d]
			var limits:=a.limits(side).min(b.limits(side))
			if not bond(ids[at],ids[at+d],limits): return _discard_lattice(first,first_link)
			links[links.size()-LINK+2]*=minf(a.stiffness,b.stiffness)
			var k:=constitutive.size()-12
			constitutive[k]=minf(a.yield_fraction,b.yield_fraction)
			constitutive[k+1]=maxf(a.permanent_limit,b.permanent_limit)
	return first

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
