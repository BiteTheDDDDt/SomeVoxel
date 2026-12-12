#[compute]
#version 450

// One translating body, constrained to the positive X axis. The profile
// consists of up to three horizontal boxes swept continuously over a tick.
// A single workgroup owns the longitudinal degree of freedom. Each lane
// owns a disjoint set of stable stone IDs across the two contact passes.
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) readonly buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocity { float speed[]; };
layout(set=0,binding=2,std430) buffer Travel { float travel[]; };
layout(set=0,binding=3,std430) readonly buffer Inventory { uint meta[]; };
layout(set=0,binding=4,std430) buffer Material { uint kind[]; };
layout(set=0,binding=5,std430) buffer Feedback { int s[]; };
layout(push_constant,std430) uniform Params {
    ivec4 grid; // xyz and tick
    vec4 origin; // front plane xyz, initial speed
    vec4 body; // mass, length, post-contact braking, crush travel
    vec4 units; // cell size, dt, cell mass, fracture work per kg
    vec4 band[3]; // bottom, top, half width, setback from front
} pc;
#define RESIDENT_MOTION
#include "motion_layout.glslinc"
const int FRACTURES=15, FRONT=200, SPEED=201, CRUSH=202, HIT_TICK=203, BROKEN=204, WORK=205;
shared float start_x, end_x, incident, outgoing, crush;
shared uint contacts;
shared bool blocked;

vec3 center(int at){
    int row=at/pc.grid.x;
    return (vec3(at%pc.grid.x,row/pc.grid.z,row%pc.grid.z)+.5)*pc.units.x;
}
float variation(uint n){
    n ^= n>>16u; n *= 0x7feb352du; n ^= n>>15u; n *= 0x846ca68bu;
    return float(n>>8u)*(1./16777216.);
}
bool touched(vec3 p,float spread){
    float r=.5*pc.units.x;
    if(p.x+r<start_x-pc.body.y || p.x-r>end_x)return false;
    for(int i=0;i<3;i++){
        vec4 b=pc.band[i];
        if(b.z<=0.)continue;
        if(abs(p.z-pc.origin.z)<=b.z+r+spread &&
           p.y+r>=pc.origin.y+b.x && p.y-r<=pc.origin.y+b.y+spread &&
           p.x-r<=end_x-max(crush,b.w))return true;
    }
    return false;
}
bool fails(uint id,vec3 p){
    // The fracture zone around the loaded face widens with impact speed.
    float edge=clamp((incident-5.)*.028,0.,.57);
    float spread=edge*(.24+.76*variation(uint(pos[id]/pc.grid.x)));
    return touched(p,spread);
}
void main(){
    uint lane=gl_LocalInvocationIndex;
    if(lane==0u){
        bool first=pc.grid.w==1;
        start_x=first?pc.origin.x:intBitsToFloat(s[FRONT]);
        incident=first?pc.origin.w:intBitsToFloat(s[SPEED]);
        crush=intBitsToFloat(s[CRUSH]);
        end_x=start_x+incident*pc.units.y;
        contacts=0u;
    }
    barrier();
    if(incident<=0.)return;
    uint hits=0u;
    for(uint id=lane;id<meta[0];id+=128u)
        if(kind[id]==3u && pos[id]>=0 && fails(id,center(pos[id])))hits++;
    if(hits>0u)atomicAdd(contacts,hits);
    barrier();
    if(lane==0u){
        float mass=pc.body.x;
        float debris=float(contacts)*pc.units.z;
        float work=debris*pc.units.w;
        float kinetic=.5*mass*incident*incident;
        blocked=contacts>0u && kinetic<=work;
        // Pay for breaking the new cells, then share forward momentum
        // with their mass. A stopped body never tunnels through intact cells.
        outgoing=sqrt(max(0.,2.*(kinetic-work)/mass))*mass/(mass+debris);
        if(contacts>0u){
            if(s[HIT_TICK]==0)s[HIT_TICK]=pc.grid.w;
            if(!blocked){
                s[FRACTURES]+=int(contacts);
                s[BROKEN]+=int(contacts);
            }
            s[WORK]=floatBitsToInt(intBitsToFloat(s[WORK])+min(kinetic,work));
        }
        float lost=kinetic-.5*mass*outgoing*outgoing;
        s[CRUSH]=floatBitsToInt(min(pc.body.w,crush+lost/550000.));
        s[FRONT]=floatBitsToInt(blocked?start_x:end_x);
        float brake=s[HIT_TICK]>0 ? pc.body.z*pc.units.y : 0.;
        s[SPEED]=floatBitsToInt(max(0.,outgoing-brake));
    }
    barrier();
    if(blocked)return;
    for(uint id=lane;id<meta[0];id+=128u){
        uint k=kind[id];
        if((k!=3u && k!=8u) || pos[id]<0)continue;
        vec3 p=center(pos[id]);
        bool fresh=k==3u;
        if(fresh ? !fails(id,p) : !touched(p,0.))continue;
        int ax=motion_index(int(id),0);
        if(!fresh && speed[ax]>=outgoing)continue;
        // The moving surface also pushes previously dislodged rubble.
        // Fan fragments outwards according to their offset on the face.
        float u=variation(id+1u),v=variation(id+2081u);
        float side=clamp((p.z-pc.origin.z)*1.7,-1.,1.);
        float lift=clamp((p.y-pc.origin.y)*.75,0.,1.);
        vec3 velocity=vec3(outgoing*(.82+.36*u),
            outgoing*(.06+lift*(.14+.32*v)),outgoing*(side*(.15+.27*u)+.18*(v-.5)));
        if(!fresh){
            velocity.x=outgoing*1.04;
            velocity.y=max(speed[motion_index(int(id),1)],velocity.y*.55);
        }
        kind[id]=8u;
        for(int axis=0;axis<3;axis++){
            int address=motion_index(int(id),axis);
            speed[address]=velocity[axis];
            if(fresh)travel[address]=0.;
        }
    }
}
