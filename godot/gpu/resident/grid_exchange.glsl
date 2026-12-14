#[compute]
#version 450

// One local gather per solid, then one owner per grid ID. All geometry,
// reactions and material state remain on the same RenderingDevice.
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocity { float velocity[]; };
layout(set=0,binding=2,std430) buffer Travel { float travel[]; };
layout(set=0,binding=3,std430) buffer Grid { int cell[]; };
layout(set=0,binding=4,std430) readonly buffer Inventory { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) buffer Materials { uint kind[]; };
layout(set=0,binding=7,std430) buffer Events { uint events[]; };
layout(set=0,binding=8,std430) buffer Pages { uvec2 page[]; };
struct Body { vec4 p,q,v,w,extent,rest; };
struct Load { ivec4 linear; ivec4 angular; };
layout(set=0,binding=9,std430) readonly buffer Solids { Body src[]; };
layout(set=0,binding=10,std430) buffer CompoundState { vec4 rig[128]; vec4 display[]; };
layout(set=0,binding=11,std430) readonly buffer Config { vec4 cfg[]; };
layout(set=0,binding=12,std430) buffer External { Load loads[]; };
layout(set=0,binding=13,std430) buffer Workspace { uint best[]; };
layout(set=0,binding=14,std430) readonly buffer Held { int scratch[]; };
layout(set=0,binding=15,std430) readonly buffer Regions { vec4 regions[]; };
layout(push_constant,std430) uniform Params {
    ivec4 grid;         // shape and phase
    vec4 origin;        // lower corner in structure coordinates, pitch
    uvec4 shape;        // voxel bodies, all colliders, load slots, logical groups
    vec4 density;       // sand, water, rock (kg/m3), stone failure speed
    ivec4 forms;
    ivec4 span;         // [first ID, end ID), [first Z slab, end Z slab)
    uvec4 boxes;        // count, first load, tick in batch, groups per box
} pc;
#define GRID_SIZE pc.grid.xyz
#define RESIDENT_MOTION
#define STORAGE_WRITE
#define COMPOUND_EXTERNAL_BUFFERS
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
#include "compound_shape.glslinc"

const float DT=1./120.;
#define QUANT float(pc.forms.z)
const uint OWNER_MASK=8191u;
const uint MOTION=1u<<26;

vec3 rotate3(vec4 q,vec3 v) { return v+2.*cross(q.xyz,cross(q.xyz,v)+q.w*v); }
vec4 conj(vec4 q) { return q*vec4(-1,-1,-1,1); }
vec3 position(int index) {
    int row=index/pc.grid.x;
    ivec3 ijk=ivec3(index%pc.grid.x,row/pc.grid.z,row%pc.grid.z);
    vec3 shift=regions[ijk.z/int(regions[0].w)].xyz;
    return pc.origin.xyz+(vec3(ijk)+shift+.5)*pc.origin.w;
}
int address(ivec3 c) { return c.x+pc.grid.x*(c.z+pc.grid.z*c.y); }
bool inside(ivec3 c) { return all(greaterThanEqual(c,ivec3(0))) && all(lessThan(c,GRID_SIZE)); }
// Match the techniques hash. A held or launched form already has a
// motion owner and must not be torn apart by displacing individual IDs.
bool held(int id) {
    if(pc.forms.y==0 || events[64]==0u) return false;
    uint k=uint(id);
    k^=k>>16; k*=0x7feb352du; k^=k>>15; k*=0x846ca68bu; k^=k>>16;
    for(uint t=0u;t<64u;t++) {
        int v=scratch[pc.forms.x+int((k+t)&uint(pc.forms.y))];
        if(v==0) break;
        if(v==id+1) return true;
    }
    return false;
}
uint category(uint k) {
    if(k==1u) return 0u;
    if(k==2u) return 1u;
    if(k==3u || k==8u) return 2u;
    return 3u;
}
float mass(uint k) {
    float h=pc.origin.w;
    return pc.density[category(k)]*h*h*h;
}
struct Collider {
    vec3 p,v,w,extent;
    vec4 q;
    float inv;
    bool profile;
};
Collider body(uint index) {
    Collider b;
    uint n=pc.shape.x;
    b.profile=index==n;
    if(index>=pc.boxes.y) {
        // Keep the 16 storage bindings shared by both solver entry points.
        // Input records start just past the range cleared in phase zero.
        uint k=pc.shape.z+2u*(index-pc.boxes.y);
        vec4 p=intBitsToFloat(loads[k].linear);
        b.inv=p.w;
        b.q=intBitsToFloat(loads[k].angular);
        b.v=intBitsToFloat(loads[k+1u].linear.xyz);
        b.extent=intBitsToFloat(loads[k+1u].angular.xyz);
        b.p=p.xyz+(DT*float(pc.boxes.z))*b.v;
        b.w=vec3(0.);
    } else if(index<n) {
        b.p=src[index].p.xyz;
        b.inv=src[index].p.w;
        b.q=src[index].q;
        b.v=src[index].v.xyz;
        b.w=src[index].w.xyz;
        b.extent=src[index].extent.xyz;
    } else {
        int part=int(index)-int(n)-1;
        int base=b.profile?0:PART_SLOT+4*part;
        b.p=rig[base].xyz;
        b.q=rig[base+1];
        b.v=rig[base+2].xyz;
        b.w=rig[base+3].xyz;
        float m=rig[base].w;
        if(!b.profile && m>0.) m=rig[base+2].w;
        b.inv=m>0.?1./m:0.;
        if(b.profile) b.extent=max(abs(cfg[2].xyz-cfg[0].xyz),abs(cfg[3].xyz-cfg[0].xyz));
        else b.extent=cfg[49+4*part].xyz;
    }
    return b;
}
float distance_to(Collider b,vec3 arm,out vec3 n,out float retreat,out int support) {
    vec3 p=rotate3(conj(b.q),arm);
    float distance;
    retreat=0.;
    support=-1;
    if(b.profile) {
        vec3 local=p+cfg[0].xyz;
        distance=profile_distance(local,n,support);
        if(support<0 && panel_face(local,n)) retreat=panel_state(local).y;
    } else {
        vec3 d=abs(p)-b.extent;
        vec3 outside=max(d,vec3(0.));
        float r=length(outside);
        vec3 signs=mix(vec3(-1.),vec3(1.),greaterThanEqual(p,vec3(0.)));
        int axis=d.x>d.y?0:1;
        if(d.z>d[axis]) axis=2;
        n=vec3(0.);
        n[axis]=signs[axis];
        if(r>1e-6) n=outside*signs/r;
        distance=r+min(0.,d[axis]);
    }
    n=rotate3(b.q,n);
    return distance;
}

// Select the largest predicted overlap. The distance field is evaluated
// before crossing the surface so fast impacts keep their incoming normal.
float contact(Collider b,vec3 arm,vec3 v,out vec3 n,out vec3 slip,out float depth,out int support) {
    float retract;
    float d=distance_to(b,arm,n,retract,support);
    slip=v-b.v-cross(b.w,arm)+rotate3(b.q,vec3(retract,0.,0.));
    if(support>=0) {
        vec4 roller=cfg[80+support*5];
        vec4 tread=rig[ROLL_SLOT+support];
        float spin=(tread.w>0.?tread.x:rotate3(conj(b.q),b.v).x)/roller.w;
        vec3 r=rotate3(conj(b.q),arm)+cfg[0].xyz-roller.xyz;
        r.y-=support_offset(support);
        slip-=rotate3(b.q,cross(vec3(0.,0.,-spin),r));
    }
    depth=.5*pc.origin.w-d;
    return depth+DT*max(0.,-dot(slip,n));
}
vec3 read_velocity(int id) {
    return vec3(velocity[motion_index(id,0)],velocity[motion_index(id,1)],velocity[motion_index(id,2)]);
}
void gather(uint group) {
    uint index=group<pc.shape.y?group:pc.shape.x;
    uint box_start=pc.shape.y+uint(pc.forms.w);
    if(group>=box_start) index=pc.boxes.y+(group-box_start)/pc.boxes.w;
    Collider b=body(index);
    if(b.inv<=0.) return;
    vec3 h=b.extent;
    vec3 radius=abs(rotate3(b.q,vec3(h.x,0,0)))+abs(rotate3(b.q,vec3(0,h.y,0)))+
        abs(rotate3(b.q,vec3(0,0,h.z)));
    // The material solver permits speeds up to 32.4 m/s per axis.
    radius+=vec3(1.5*pc.origin.w+DT*(32.4+length(b.w)*length(h)));
    int span=int(regions[0].w);
    vec3 start=(b.p-pc.origin.xyz)/pc.origin.w;
    vec3 end=start+DT*b.v/pc.origin.w;
    vec3 low=min(start,end)-radius/pc.origin.w;
    vec3 high=max(start,end)+radius/pc.origin.w;
    for(int r=pc.span.z;r<pc.span.w;r++) {
        vec3 shift=regions[r].xyz;
        ivec3 lo=max(ivec3(0,0,r*span),ivec3(floor(low-shift)));
        ivec3 hi=min(ivec3(GRID_SIZE.xy,(r+1)*span),ivec3(ceil(high-shift)));
        ivec3 size=hi-lo;
        if(any(lessThanEqual(size,ivec3(0)))) continue;
        int plane=size.x*size.z;
        int lane=group<pc.shape.y?0:int(group-pc.shape.y)+1;
        int stride=b.profile?64*(pc.forms.w+1):64;
        if(group>=box_start) {
            lane=int((group-box_start)%pc.boxes.w);
            stride=64*int(pc.boxes.w);
        }
        for(int i=64*lane+int(gl_LocalInvocationIndex);i<plane*size.y;i+=stride) {
            ivec3 coord=lo+ivec3(i%size.x,i/plane,(i/size.x)%size.z);
            int at=address(coord);
            int id=read_cell(coord,at)-1;
            if(id<pc.span.x || id>=pc.span.y || uint(id)>=meta[0] || category(kind[id])>=3u || pos[id]!=at || held(id)) continue;
            vec3 n,slip;
            float depth;
            vec3 center=pc.origin.xyz+(vec3(coord)+shift+.5)*pc.origin.w;
            vec3 arm=center+clamp(get_travel(id),-pc.origin.w,pc.origin.w)-b.p;
            int support;
            float overlap=contact(b,arm,read_velocity(id),n,slip,depth,support);
            if(overlap<=1.e-6) continue;
            uint rank=uint(clamp(overlap*100000.,1.,524287.));
            atomicMax(best[16+id],(rank<<13u)|(index+1u));
        }
    }
}

// Try the nearest free outward cell. Failed reservations leave the old
// ID intact. Occupied neighbours can take up the impulse on the next tick.
void displace(int id,vec3 n,float depth) {
    int from=pos[id];
    ivec3 c=ivec3(from%pc.grid.x,from/(pc.grid.x*pc.grid.z),(from/pc.grid.x)%pc.grid.z);
    int source=existing_slot(c,from);
    if(source<0) return;
    int axis=abs(n.x)>abs(n.y)?0:1;
    if(abs(n.z)>abs(n[axis])) axis=2;
    int steps=min(4,max(1,int(ceil(depth/pc.origin.w))));
    for(int j=1;j<=steps;j++) {
        ivec3 next=c+ivec3(round(n*float(j)/abs(n[axis])));
        if(!inside(next)) return;
        // Adjacent atlas slices can be hundreds of metres apart in the world.
        if(regions.length()>1 && next.z/int(regions[0].w)!=c.z/int(regions[0].w)) return;
        int at=address(next);
        int dest=reserve_cell(at);
        if(dest<0) return;
        int occupant=atomicCompSwap(cell[dest],0,id+1);
        if(occupant!=0) {
            if(occupant<0 || uint(occupant)>meta[0] || held(occupant-1)) return;
            uint other=atomicAdd(kind[occupant-1],0u);
            if(other!=1u && other!=2u && other!=8u) return;
            continue;
        }
        atomicExchange(cell[source],0);
        previous[id]=from;
        pos[id]=at;
        for(int k=0;k<3;k++) travel[motion_index(id,k)]=0.;
        atomicAdd(best[4],1u);
        return;
    }
}

void exchange_momentum(int id,uint owner) {
    Collider b=body(owner);
    int at=pos[id];
    uint k=atomicAdd(kind[id],0u);
    vec3 p=position(at)+clamp(get_travel(id),-pc.origin.w,pc.origin.w);
    vec3 v=read_velocity(id), arm=p-b.p, n, slip;
    float depth;
    int support;
    contact(b,arm,v,n,slip,depth,support);
    if(support>=0 && k==2u) {
        vec4 roller=cfg[80+support*5];
        float h=rotate3(conj(b.q),arm).y+cfg[0].y-roller.y-support_offset(support);
        // Exclude airborne spray. A submerged patch needs a wet column
        // reaching the bed, not just a single drop hitting the tyre.
        float immersion=clamp(h+roller.w+.5*pc.origin.w,0.,roller.w*2.);
        int plane=pc.grid.x*pc.grid.z;
        int down=at-plane;
        for(int layer=0;layer<16 && down>=0;layer++,down-=plane) {
            int raw=read_cell(down);
            if(raw<0) break;
            if(raw==0) { immersion=0.; break; }
            if(kind[raw-1]!=2u) break;
        }
        atomicMax(loads[pc.shape.x+41u+uint(support)].linear.x,int(immersion*1000.));
    }
    float approach=-dot(n,slip);
    float m=mass(k);
    float total=float(loads[owner].linear.w)/QUANT;
    // Resolve the normal at the point of application. A grazing strike
    // can spin a body, so less impulse is needed than at its centre.
    vec3 e=b.extent;
    vec3 inertia=b.profile?cfg[4].xyz:(e.yzx*e.yzx+e.zxy*e.zxy)/3.;
    vec3 lever=rotate3(conj(b.q),cross(arm,n));
    float inv_at=b.inv*(1.+dot(lever,lever/inertia));
    float share=1./(1.+total*inv_at);
    float speed=max(0.,approach+clamp(depth*.30/DT,0.,2.8));
    vec3 tangent=slip+n*approach;
    float grip=k==2u?.06:.48;
    vec3 dv=(speed*n-tangent*min(.4,grip*speed/max(1e-5,length(tangent))))*share;
    if(k==2u) {
        // Drag and the downward reaction to submerged volume. A body
        // crossing a free surface sends water out along the surface.
        float wet=clamp(depth/pc.origin.w,0.,1.);
        dv-=wet*share*(.085*tangent+vec3(0.,9.81*DT,0.));
    }
    // A rolling contact compresses loose media against the bed. Resolve
    // the displaced material toward the free surface and tread shoulders
    // instead of repeatedly pushing the same ID into a blocked down face.
    // Redirect only energy already in the collision. The recoil below uses
    // the final particle velocity, including its lateral and vertical terms.
    bool drainage=false;
    if(support>=0 && (k==1u || k==2u) && approach>1. && n.y<.05) {
        vec4 roller=cfg[80+support*5];
        vec3 local=rotate3(conj(b.q),arm)+cfg[0].xyz-roller.xyz;
        float side=local.z>=0.?1.:-1.;
        float edge=clamp(abs(local.z)/cfg[81+support*5].x,0.,1.);
        float lift=k==2u?.84:.53;
        vec3 out_dir=rotate3(b.q,vec3(0.,0.,side));
        vec3 stream=normalize(out_dir*(.59+.58*edge)+vec3(0.,lift,0.)+vec3(n.x,0.,n.z)*.56);
        vec3 redirected=.87*length(dv)*stream;
        vec3 flow=b.v+cross(b.w,arm)-v;
        float available=max(0.,2.*dot(flow,stream));
        dv=stream*min(length(redirected),available);
        drainage=dv.y*DT>.15*pc.origin.w;
    } else if(owner>=pc.boxes.y && (k==1u || k==2u) && approach>1. && n.y<.05) {
        // Material compressed by a translating box escapes around its
        // leading corners. Limit the deflection to the incident energy.
        vec3 side=cross(vec3(0.,1.,0.),b.v);
        float lateral=length(side);
        if(lateral>.01) {
            side*=((dot(side,arm)<0.)?-1.:1.)/lateral;
            vec3 stream=normalize(vec3(n.x,0.,n.z)+side*.68+vec3(0.,k==2u?.89:.48,0.));
            float available=max(0.,-2.*dot(slip,stream));
            dv=stream*min(length(dv),available);
            drainage=dv.y*DT>.15*pc.origin.w;
        }
    }
    bool intact=k==3u;
    if(intact && speed>pc.density.w) {
        atomicExchange(kind[id],8u);
        atomicAdd(events[15],1u);
        atomicAdd(best[3],1u);
        intact=false;
    }
    float limit=k==2u?15.:32.4;
    vec3 out_v=clamp(v+dv,-limit,limit);
    vec3 impulse=m*(v-out_v);
    if(!intact) {
        for(int axis=0;axis<3;axis++) velocity[motion_index(id,axis)]=out_v[axis];
        if(k==2u) atomicOr(page[id>>10u].x,MOTION);
        if(drainage) displace(id,normalize(dv+vec3(0.,dv.y*.68,0.)),max(4.*pc.origin.w,depth));
        else if(depth>pc.origin.w*.28) displace(id,n,depth);
    }
    // Fixed-point additions are independent of lane order. A non-yielding
    // stone's support carries the opposite impulse into the terrain.
    ivec3 j=ivec3(round(impulse*QUANT));
    ivec3 t=ivec3(round(cross(arm,impulse)*QUANT));
    for(int i=0;i<3;i++) {
        atomicAdd(loads[owner].linear[i],j[i]);
        atomicAdd(loads[owner].angular[i],t[i]);
    }
    if(b.profile) {
        vec3 local=rotate3(conj(b.q),arm)+cfg[0].xyz;
        if(panel_face(local,rotate3(conj(b.q),n))) {
            ivec4 nodes;
            vec4 w=panel_weights(local,nodes);
            uint base=pc.shape.y;
            float f=-rotate3(conj(b.q),impulse).x;
            for(int k=0;k<4;k++) atomicAdd(loads[base+nodes[k]].linear.x,int(round(QUANT*f*w[k])));
        }
    }
    if(any(notEqual(j,ivec3(0)))) {
        uint type=category(k);
        atomicAdd(best[type],1u);
        if(b.profile && type<2u) {
            atomicAdd(best[13u+type],1u);
            atomicAdd(best[15],uint(round(length(impulse)*256.)));
        }
        if(owner<pc.boxes.y) atomicAdd(best[owner<pc.shape.x?5:6],1u);
        atomicAdd(best[7u+type],uint(round(length(impulse)*256.)));
        for(int axis=0;axis<3;axis++) atomicAdd(best[10+axis],uint(int(round(impulse[axis]*4096.))));
    }
}

void main() {
    uint group=gl_WorkGroupID.x+gl_WorkGroupID.y*gl_NumWorkGroups.x;
    if(group>=pc.shape.w) return;
    uint i=group*64u+gl_LocalInvocationIndex;
    if(pc.grid.w==0) {
        if(i<pc.shape.z) loads[i]=Load(ivec4(0),ivec4(0));
    } else if(pc.grid.w==1) {
        gather(group);
    } else if(pc.grid.w==4) {
        if(i<4u) {
            uint k=4u*i;
            display[12u*pc.shape.x+i]=uintBitsToFloat(uvec4(best[k],best[k+1],best[k+2],best[k+3]));
        }
        // The controller may skip a packet. Accumulate every tick on the
        // device and publish the running totals alongside the rigid poses.
        if(i<pc.boxes.x) {
            uint dst=12u*pc.shape.x+4u+i;
            display[dst].xyz+=vec3(loads[pc.boxes.y+i].linear.xyz)/QUANT;
        }
    } else {
        i+=uint(pc.span.x);
        if(i>=uint(pc.span.y) || i>=meta[0]) return;
        uint winner=best[16u+i]&OWNER_MASK;
        if(winner==0u) return;
        if(pc.grid.w==2) {
            atomicAdd(loads[winner-1u].linear.w,max(1,int(round(QUANT*mass(kind[i])))));
        } else {
            // Workspace starts zeroed. Only winners wrote these words in
            // gather, and each has exactly one consumer after the mass sum.
            best[16u+i]=0u;
            exchange_momentum(int(i),winner-1u);
        }
    }
}
