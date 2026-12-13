#[compute]
#version 450
// Closed beds have no actor, mutable inventory, environment or material
// controllers. Only the current interval can move during this dispatch.
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocities { float velocity[]; };
layout(set=0,binding=2,std430) buffer Travels { float travel[]; };
layout(set=0,binding=3,std430) buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) readonly buffer Inventory { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) readonly buffer Materials { uint kind[]; };
layout(set=0,binding=7,std430) buffer Feedback { int s[]; };
layout(set=0,binding=8,std430) buffer Loops { ivec2 history[]; };
layout(push_constant,std430) uniform Params {
    ivec4 grid;
    ivec4 span; // tick, first, history enabled or dwell ticks, end
    vec4 launch_pitch;
    vec4 spread_dt;
    ivec4 outlet; // lower corner and drain height
    ivec4 extent;
} pc;
#define GRID_SIZE pc.grid.xyz
#define STORAGE_WRITE
#define RESIDENT_MOTION
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
const int WATER_MOVES=13, SWAPS=14;
const uint WATER=2u;
int tick(){return pc.span.x;}
float pitch(){return pc.launch_pitch.w;}
ivec3 dims(){return GRID_SIZE;}
bool inside(ivec3 p){return all(greaterThanEqual(p,ivec3(0))) && all(lessThan(p,GRID_SIZE));}
int flatten(ivec3 p){return p.x+GRID_SIZE.x*(p.z+GRID_SIZE.z*p.y);}
int flat_cell(ivec3 p){return flatten(p);}
ivec3 xyz(int i){int row=i/GRID_SIZE.x;return ivec3(i%GRID_SIZE.x,row/GRID_SIZE.z,row%GRID_SIZE.z);}
int token(ivec3 p){return inside(p)?read_cell(p,flatten(p)):-3;}
bool water(int raw){return raw>0 && kind[raw-1]==WATER;}
bool member(int id){return false;}
uint hash32(uint x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;return x^(x>>16);}
#include "cell_swap.glslinc"
#include "water_flow.glslinc"
#include "material_motion.glslinc"

void coast(int id){
    if(pos[id]<0)return;
    vec3 v=vec3(velocity[motion_index(id,0)],velocity[motion_index(id,1)],velocity[motion_index(id,2)]);
    if(dot(v,v)<.0009)return;
    vec3 d=get_travel(id);
    ivec3 p=xyz(pos[id]);
    int stream_y=pc.span.z!=0 ? history[id].x : 0;
    integrate_material(id,p,v,d,vec3(0.,-9.81,0.),.996,pc.spread_dt.w,stream_y);
    for(int a=0;a<3;a++){
        int slot=motion_index(id,a);
        velocity[slot]=v[a];
        travel[slot]=d[a];
    }
}

// A sealed water slab never runs chemistry. Mark its pumping range once
// and count time below the drain in active ticks. Source and drain cannot
// overlap, so each old cell has a single writer. Competing outlets use
// move_empty's atomic claim before releasing the particle's old cell.
void recirculate(int id){
    if(id>=pc.span.w || pos[id]<0 || kind[id]!=WATER)return;
    if(history[id].x==0)history[id].x=pc.outlet.w+1;
    ivec3 p=xyz(pos[id]);
    if(p.y>pc.outlet.w){
        if(history[id].y!=0)history[id].y=0;
        return;
    }
    if(history[id].y<pc.span.z){history[id].y++;return;}
    uint key=hash32(uint(id)^(uint(tick())*0x9e3779b9u));
    ivec3 size=pc.extent.xyz;
    int n=int(key%uint(size.x*size.y*size.z));
    ivec3 dest=pc.outlet.xyz+ivec3(n%size.x,(n/size.x)%size.y,n/(size.x*size.y));
    if(!move_empty(id,p,dest))return;
    // Both interpolation endpoints are now at the outlet. Keep the
    // stable ID and material and start a fresh flight without old travel.
    previous[id]=pos[id];
    history[id].y=0;
    uint r=hash32(key);
    vec3 noise=vec3(uvec3(r,r>>10u,r>>20u)&1023u)*(2./1023.)-1.;
    vec3 v=pc.launch_pitch.xyz+noise*pc.spread_dt.xyz;
    for(int a=0;a<3;++a){
        int index=motion_index(id,a);
        velocity[index]=v[a];
        travel[index]=0.;
    }
}

void main(){
    int offset=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    int phase=pc.grid.w;
    if(phase==0){if(offset==0)s[0]=tick();return;}
    int id=pc.span.y+offset;
    if(id>=pc.span.w)return;
    if(phase==25)coast(id);
    else if(phase==26)recirculate(id);
    else flow_span(id,phase,pc.span.y,pc.span.w);
}
