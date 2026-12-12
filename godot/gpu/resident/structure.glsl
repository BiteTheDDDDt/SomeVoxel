#[compute]
#version 450

// Discrete rigid voxels. A substep first evaluates each joint once and
// builds broad-phase masks. Then each voxel gathers its forces from the
// same immutable pose snapshot. The final dispatch applies reactions.
layout(local_size_x=64) in;
const float DT = 1./720.;
struct Body {
    vec4 p;       // world centre and inverse mass
    vec4 q;       // orientation xyzw
    vec4 v;       // linear velocity and first failed joint tick
    vec4 w;       // angular velocity and internal fracture tick
    vec4 extent;  // half extents and peak collision speed
    vec4 rest;    // original centre and first compound contact tick
};
struct Joint {
    vec4 ends;    // indices (negative B = foundation), material scale, internal flag or negative bed prestrain
    vec4 limits;  // opening, shear slip, bend, compression limits
    vec4 force;   // impulse on A, damage
    vec4 couple;  // angular impulse on A about interface, break tick
    vec4 peaks;   // peak normalized tensile, shear, bending and compression loads
};
struct Reaction { vec4 impulse; vec4 point; };
struct Chip { vec4 p; vec4 q; vec4 v; vec4 w; };

layout(set=0,binding=0,std430) readonly buffer Poses { Body src[]; };
layout(set=0,binding=1,std430) writeonly buffer Next { Body dst[]; };
layout(set=0,binding=2,std430) buffer Links { Joint joints[]; };
layout(set=0,binding=3,std430) readonly buffer Ranges { int adj[]; };
layout(set=0,binding=4,std430) buffer Loads { Reaction hits[]; };
layout(set=0,binding=6,std430) buffer Broad { uint masks[]; };
layout(set=0,binding=7,std430) buffer Chips { Chip chips[]; };
layout(push_constant,std430) uniform Parameters {
    uvec4 sizes; // bodies, joints, tick, emit poses
    uvec4 pass;  // stage, masks per body, units per N s, strikes | overspeed_mask << 8
    uvec2 rollers[8]; // drive (or fp16 drive and overspeed), fp16 heading and brake
    vec4 force;  // applied world force in N at the centre of mass
    vec4 torque; // world moment about the centre of mass in N m
} pc;
uint tick() { return pc.sizes.z; }
uint count() { return pc.sizes.x; }
vec4 conj(vec4 q) { return q*vec4(-1,-1,-1,1); }
vec4 qmul(vec4 a,vec4 b) {
    return vec4(a.w*b.xyz+b.w*a.xyz+cross(a.xyz,b.xyz),a.w*b.w-dot(a.xyz,b.xyz));
}
vec3 rotate3(vec4 q,vec3 v) { return v+2.*cross(q.xyz,cross(q.xyz,v)+q.w*v); }
vec4 integrate(vec4 q,vec3 w) { return normalize(q+.5*DT*qmul(vec4(w,0.),q)); }
// Coupling accumulates signed N s and N m s in fixed point once per
// grid tick. The six rigid substeps each consume one sixth of this load.
struct Load { ivec4 linear; ivec4 angular; };
layout(set=0,binding=9,std430) readonly buffer External { Load loads[]; };
vec3 external_impulse(uint i) { return vec3(loads[i].linear.xyz)*(1./(float(pc.pass.z)*6.)); }
vec3 external_torque(uint i) { return vec3(loads[i].angular.xyz)*(1./(float(pc.pass.z)*6.)); }
struct History { vec4 rule; vec4 slip; vec4 bend; };
layout(set=0,binding=10,std430) buffer Plasticity { History memory[]; };
layout(set=0,binding=11,std430) readonly buffer Surfaces { vec4 surface[]; };
layout(set=0,binding=12,std430) readonly buffer Terrain {
    vec4 dims; // width, rows, origin X and Z
    vec4 spacing;
    vec4 samples[];
} soil;
layout(set=0,binding=13,std430) readonly buffer Contacts { vec4 strikes[]; };
// Sparse, stable-order reduction of reactions. One bit per touching
// voxel saves scanning every reaction separately for each released box.
uint hit_tile(uint index,uint tile) { return (count()+index)*pc.pass.y+tile; }
void mark_hit(uint index,uint id) {
    atomicOr(masks[hit_tile(index,id>>5u)],1u<<(id&31u));
}
#include "terrain.glslinc"
#include "compound_shape.glslinc"
#include "compound.glslinc"
#include "solid_contact.glslinc"

// A corotating interface spring resists axial and tangential translation,
// relative twist and bending. Store the resultant about the common midpoint
// so opposite impulses also conserve angular momentum. No contact test
// itself can sever a joint. Elastic strain drives irreversible softening.
vec3 anchor(Body a,int face) {
    vec3 shift=face==-1?vec3(0,-1,0):vec3(0,0,face==-2?-1:1);
    return a.rest.xyz+shift*a.extent.xyz;
}
void joint_step(uint id) {
    Joint j=joints[id];
    if(j.couple.w>0.) return;
    Body a=src[int(j.ends.x)];
    Body b;
    if(j.ends.y<0.) {
        b.p=vec4(anchor(a,int(j.ends.y)),0.);
        b.q=vec4(0,0,0,1);
        b.rest=b.p;
        b.v=vec4(0.);
        b.w=vec4(0.);
    } else b=src[int(j.ends.y)];
    vec3 span=b.rest.xyz-a.rest.xyz;
    vec3 d=b.p.xyz-a.p.xyz;
    float u=j.ends.y<0.?1.:.5;
    vec3 arm=d*u;
    vec3 target=rotate3(a.q,span)*u+rotate3(b.q,span)*(1.-u);
    vec3 n=target*inversesqrt(max(1e-10,dot(target,target)));
    vec3 gap=d-target;
    float extension=dot(n,gap);
    vec3 slip=gap-extension*n;
    vec4 dq=qmul(b.q,conj(a.q));
    vec3 rot=dq.xyz*(dq.w>=0.?2.:-2.);
    extension+=min(j.ends.w,0.);
    vec4 load=vec4(max(extension,0.),length(slip),length(rot),max(-extension,0.))/j.limits;
    History h=memory[id];
    if(h.rule.y>0.) {
        // Store plastic offsets in the co-rotating material frame. Only
        // elastic extension and curvature generate restoring forces.
        vec3 set=rotate3(a.q,h.slip.xyz);
        vec3 shape=rotate3(a.q,h.bend.xyz);
        vec3 trans=slip+extension*n-set;
        vec3 angle=rot-shape;
        float normal=dot(trans,n);
        vec4 elastic=vec4(max(normal,0.),length(trans-normal*n),length(angle),max(-normal,0.))/j.limits;
        float yield=max(0.,1.-h.rule.x/max(1e-7,length(elastic)));
        float step_distance=yield*(length(trans)/length(span)+length(angle));
        float flow=yield*min(1.,max(0.,h.rule.y-h.slip.w)/max(step_distance,1e-7));
        h.slip.xyz+=rotate3(conj(a.q),flow*trans);
        h.bend.xyz+=rotate3(conj(a.q),flow*angle);
        h.slip.w+=flow*(length(trans)/length(span)+length(angle));
        h.bend.w+=flow*j.ends.z*(335000.*dot(trans,trans)+285000.*normal*normal+6900.*dot(angle,angle));
        memory[id]=h;
        extension=normal*(1.-flow);
        slip=(trans-normal*n)*(1.-flow);
        rot=angle*(1.-flow);
        load=elastic*(1.-flow);
    }
    j.peaks=max(j.peaks,load);
    // Microcracks left by a sharp contact reduce the adjacent mortar's
    // remaining strength. Failure still requires a loaded interface.
    float shock=max(a.extent.w,j.ends.y<0.?0.:b.extent.w);
    float intact=j.ends.w>0.?1.:1.-.63*smoothstep(5.,18.,shock);
    float strain=length(load)/intact;
    float damage=j.force.w;
    if(strain>.72) damage=min(1.,damage+DT*820.*(strain-.72));
    if(damage>=1.) {
        j.force=vec4(0,0,0,1);
        j.couple=vec4(0,0,0,float(tick()));
    } else {
        vec3 dv=b.v.xyz+cross(b.w.xyz,arm-d)-a.v.xyz-cross(a.w.xyz,arm);
        vec3 elastic=335000.*slip+620000.*extension*n;
        vec3 viscous=305.*dv+235.*dot(dv,n)*n;
        float scale=DT*j.ends.z*(1.-.8*damage);
        j.force=vec4(scale*(elastic+viscous),damage);
        j.couple.xyz=scale*(6900.*rot+3.4*(b.w.xyz-a.w.xyz));
    }
    joints[id]=j;
}

// One bit per candidate, no per-cell overflow and no unordered reductions.
// Each lane walks a short column of 32 neighbours in the input snapshot.
void candidates(uint index) {
    uint i=index%count(), base=index/count()*32u;
    vec3 p=src[i].p.xyz;
    float r=length(src[i].extent.xyz);
    uint mask=0u;
    for(uint j=base;j<min(base+32u,count());j++) {
        vec3 d=p-src[j].p.xyz;
        float reach=r+length(src[j].extent.xyz);
        if(i!=j && dot(d,d)<reach*reach) mask|=1u<<(j-base);
    }
    masks[index]=mask;
}

float noise01(uint a) {
    a^=a>>16u; a*=0x7feb352du; a^=a>>15u; a*=0x846ca68bu; a^=a>>16u;
    return float(a>>8u)*(1./16777216.);
}

// A primary split or a severe secondary impact sheds a bounded fraction of
// the remaining volume. Chips are ballistic below the voxel resolution.
// The parent retains the remaining mass and recoils against their release.
void spall(uint i,inout Body b,float closing,vec3 normal) {
    bool split=b.w.w==float(tick());
    bool shed=surface[i].y>0. && (split || closing>10.+12.*noise01(i+712u)) && chips[3u*i].p.w==0.;
    vec3 recoil=vec3(0.);
    float share=0.;
    for(uint s=0u;s<3u;s++) {
        uint k=3u*i+s;
        Chip c=chips[k];
        if(shed) {
            vec3 seed=vec3(noise01(19u*k+5u),noise01(19u*k+7u),noise01(19u*k+8u));
            vec3 dir=normalize(seed-vec3(.5,.32,.5)-.28*normal);
            float radius=b.extent.x*(.19+.23*noise01(k+1111u));
            float ratio=radius/b.extent.x;
            float fraction=.42*ratio*ratio*ratio;
            vec3 dv=dir*(.9+.31*max(closing,4.))*(.45+seed.x);
            c.p=vec4(b.p.xyz+b.extent.xyz*dir,radius);
            c.q=b.q;
            c.v=vec4(b.v.xyz+dv,fraction/b.p.w);
            c.w=vec4(dir.zxy*(32.+64.*seed.y),0.);
            share+=fraction;
            recoil+=fraction*dv;
        }
        if(c.p.w>0. && c.w.w==0.) {
            c.v.y-=9.81*DT;
            c.v.xyz*=1.-.55*DT;
            c.p.xyz+=DT*c.v.xyz;
            c.q=integrate(c.q,c.w.xyz);
            vec3 n;
            float h=surface_at(c.p.xz,n).x+c.p.w;
            if(c.p.y<h) {
                c.p.y=h;
                c.v.xyz=.69*c.v.xyz-1.03*min(0.,dot(c.v.xyz,n))*n;
                c.w.xyz*=.59;
                if(dot(c.v.xyz,c.v.xyz)<.009) c.w.w=1.;
            }
            chips[k]=c;
        }
        if(pc.sizes.w!=0u) {
            display[6u*count()+2u*k]=c.p;
            display[6u*count()+2u*k+1u]=c.q;
        }
    }
    if(share>0.) {
        b.v.xyz-=recoil/(1.-share);
        b.p.w/=1.-share;
        b.extent.xyz*=pow(1.-share,1./3.);
    }
}

void body_step(uint i) {
    Body a=src[i];
    vec3 impulse=external_impulse(i), torque=external_torque(i);
    bool anchored=false;
    uint live[6];
    int kept=0;
    for(int k=adj[i];k<adj[i+1u];k++) {
        Joint j=joints[adj[k]];
        bool first=int(j.ends.x)==int(i);
        int other=int(first?j.ends.y:j.ends.x);
        if(j.couple.w>0.) {
            if(a.v.w==0.) a.v.w=j.couple.w;
            if(j.ends.w>0.) a.w.w=j.couple.w;
            continue;
        }
        vec3 arm;
        if(other<0) {
            anchored=anchored || other==-1;
            arm=anchor(a,other)-a.p.xyz;
        } else {
            live[kept++]=uint(other);
            arm=.5*(src[other].p.xyz-a.p.xyz);
        }
        float sign_a=first?1.:-1.;
        impulse+=sign_a*j.force.xyz;
        torque+=sign_a*(j.couple.xyz+cross(arm,j.force.xyz));
    }
    float closing=0.;
    vec3 normal=vec3(0.);
    if(rig[0].w>0.) compound_contact(i,a,impulse,torque,closing,normal);
    if(!anchored) ground_contact(a,surface[i].x,impulse,torque,closing,normal);
    for(uint tile=0u;tile<pc.pass.y;tile++) {
        uint mask=masks[tile*count()+i];
        while(mask!=0u) {
            uint j=32u*tile+uint(findLSB(mask));
            mask&=mask-1u;
            bool linked=false;
            for(int t=0;t<kept;t++) if(live[t]==j) linked=true;
            if(!linked) mutual_contact(src[min(i,j)],src[max(i,j)],j<i,min(surface[i].x,surface[j].x),impulse,torque,closing,normal);
        }
    }
    a.extent.w=max(a.extent.w,closing);
    a.v.xyz+=impulse*a.p.w-vec3(0.,DT*9.81,0.);
    a.w.xyz+=inv_inertia(a,torque);
    spall(i,a,closing,normal);
    a.w.xyz*=1.-DT*.38;
    a.v.xyz*=1.-DT*.035;
    a.q=integrate(a.q,a.w.xyz);
    a.p.xyz+=a.v.xyz*DT;
    dst[i]=a;
    if(pc.sizes.w!=0u) {
        display[6u*i]=a.p;
        display[6u*i+1u]=a.q;
        display[6u*i+2u]=a.v;
        display[6u*i+3u]=a.w;
        display[6u*i+4u]=a.extent;
        display[6u*i+5u]=a.rest;
    }
}
void main() {
    uint i=gl_GlobalInvocationID.x;
    if(pc.pass.x==0u) {
        if(i<pc.sizes.y) joint_step(i);
        if(i<count()*pc.pass.y) candidates(i);
        for(uint k=i;k<(1u+uint(cfg[1].z))*pc.pass.y;k+=64u*gl_NumWorkGroups.x)
            masks[count()*pc.pass.y+k]=0u;
    } else if(pc.pass.x==1u) {
        if(i<count()) body_step(i);
    } else if(i==0u && rig[0].w>0.) compound_step();
}
