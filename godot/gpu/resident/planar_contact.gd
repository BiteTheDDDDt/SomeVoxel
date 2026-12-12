extends RefCounted
## Compliant contacts for planar motion (XZ, Y up). The caller owns
## integration. Forces are in N and moments in N m about the first origin.

class Result extends RefCounted:
	var normal:Vector3
	var depth:float
	var closing:float
	var force:Vector3
	var torque:Vector3
	var correction:=Vector3.ZERO

	func reaction() -> Vector3:
		return -force

static func _radius(axis:Vector3,basis:Basis,half:Vector3) -> float:
	return absf(axis.dot(basis.x))*half.x+absf(axis.dot(basis.z))*half.z

## A support offset in world coordinates and an optional rounded margin
## allow several contacts per object. Zero half-size gives a round probe.
## The boundary normal points into free space. The surface velocity is
## evaluated at contact. Response = stiffness/mass, damping/mass, maximum
## acceleration, torque gain. Drag = maximum rate, rate per normal
## acceleration. Prediction = skin distance (m), lookahead (s).
static func plane(pose:Transform3D,half:Vector3,mass:float,velocity:Vector3,angular:Vector3,
		boundary:Plane,surface_velocity:Vector3,response:Vector4,drag:Vector2,
		prediction:=Vector2.ZERO,offset:=Vector3.ZERO,radius:=0.) -> Result:
	var n:=boundary.normal
	if mass<=0. or not n.is_normalized(): return null
	var depth:=radius+_radius(n,pose.basis,half)-boundary.distance_to(pose.origin+offset)
	var arm:=offset-pose.basis.x*signf(n.dot(pose.basis.x))*half.x
	arm-=pose.basis.z*signf(n.dot(pose.basis.z))*half.z
	var relative:=velocity-surface_velocity
	var closing:=-(relative+angular.cross(arm)).dot(n)
	if depth < -prediction.x-maxf(0.,closing)*prediction.y: return null
	var push:=minf(response.z,maxf(depth,0.)*response.x+maxf(0.,closing)*response.y)
	if push<=0.: return null
	var load:=Result.new()
	load.normal=n
	load.depth=depth
	load.closing=closing
	var normal_force:=n*push*mass
	load.force=normal_force-relative.slide(n)*minf(drag.x,push*drag.y)*mass
	load.torque=arm.cross(normal_force)*response.w
	return load

## Footprint SAT for two boxes. The second velocity is the obstacle's
## velocity at contact. The resulting force acts on A, with reaction()
## available to integrate B. Response has the same units as for plane().
## An optional inset limits the contact lever arm. Separation controls
## positional recovery (fraction, maximum metres) for constrained bodies.
## Optional search limits cap axis gap and squared centre distance.
static func boxes(a:Transform3D,half_a:Vector3,mass:float,velocity:Vector3,angular:Vector3,
		b:Transform3D,half_b:Vector3,other_velocity:Vector3,response:Vector4,friction:float,
		lookahead:=0.,inset:=Vector2.ZERO,separation:=Vector2.ZERO,search:=Vector2.INF) -> Result:
	var delta:=a.origin-b.origin
	if mass<=0. or absf(delta.y)>half_a.y+half_b.y or delta.length_squared()>search.y: return null
	delta.y=0.
	var n:=Vector3.ZERO
	var overlap:=INF
	for axis:Vector3 in [b.basis.x,b.basis.z,a.basis.x,a.basis.z]:
		axis=axis.slide(Vector3.UP).normalized()
		if axis.is_zero_approx(): continue
		var projected:=delta.dot(axis)
		var depth:=_radius(axis,b.basis,half_b)+_radius(axis,a.basis,half_a)-absf(projected)
		if depth < -search.x: return null
		if depth<overlap:
			overlap=depth
			n=axis*(1. if projected>=0. else -1.)
	if n.is_zero_approx(): return null
	var x:=maxf(0.,half_a.x-inset.x)
	var z:=maxf(0.,half_a.z-inset.y)
	var arm:=-a.basis.x*clampf(delta.dot(a.basis.x),-x,x)
	arm-=a.basis.z*clampf(delta.dot(a.basis.z),-z,z)
	var relative:=velocity+angular.cross(arm)-other_velocity
	var closing:=-relative.dot(n)
	if overlap+maxf(closing,0.)*lookahead<=0.: return null
	var push:=clampf(maxf(0.,overlap)*response.x+closing*response.y,0.,response.z)
	if push<=0.: return null
	var load:=Result.new()
	load.normal=n
	load.depth=overlap
	load.closing=closing
	load.force=mass*(n*push-relative.slide(Vector3.UP).slide(n).limit_length(push*friction))
	load.torque=arm.cross(load.force)*response.w
	load.correction=n*minf(separation.y,maxf(0.,overlap)*separation.x)
	return load
