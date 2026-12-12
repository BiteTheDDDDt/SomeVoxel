#[compute]
#version 450
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) readonly buffer Occupancy{int cell[];};
layout(set=0,binding=1,std430) readonly buffer Materials{uint kind[];};
layout(set=0,binding=2,std430) buffer Work{int history[];};
layout(push_constant,std430) uniform Params{ivec4 size_tick,origin_phase;vec4 focus_span,units;} pc;
#define GRID_SIZE pc.size_tick.xyz
#include "storage_pages.glslinc"
const int SITES=8192,START=66;
int cell_at(ivec3 p){return p.x+GRID_SIZE.x*(p.z+GRID_SIZE.z*p.y);}
bool inside(ivec3 p){return all(greaterThanEqual(p,ivec3(0)))&&all(lessThan(p,GRID_SIZE));}
int material(ivec3 p){
    if(!inside(p))return -3;int v=read_cell(cell_at(p));return v>0?int(kind[v-1]):v;
}
vec3 elastic(ivec3 p){
    vec3 offset=pc.focus_span.xyz-(vec3(p)+.5)*pc.units.x;
    float range=max(pc.units.w,pc.units.x);
    return offset*(94.*pc.units.z*clamp((1.-dot(offset,offset)/(range*range))*2.8,0.,1.));
}
uint keyhash(uint k){k^=k>>16u;k*=0x7feb352du;k^=k>>15u;return k;}
// A sweep can expire an older collider without expiring a key farther
// down the same probe chain. A negative key is reusable, but cannot end
// a lookup. Each even candidate occurs in only one invocation this tick.
int pressure_site(int key,int t){
    uint h=keyhash(uint(key));
    uint first_gap=64u;
    for(uint probe=0u;probe<64u;++probe){
        int row=START+4*int((h+probe)&uint(SITES-1));
        if(first_gap<64u){
            int old=atomicAdd(history[row],0);
            if(old==key)return row;
            if(old==0)break;
            continue;
        }
        int old=atomicCompSwap(history[row],0,key);
        if(old==key)return row;
        if(old==0){
            history[row+1]=0;history[row+2]=t;history[row+3]=0;
            return row;
        }
        if(old<0)first_gap=probe;
    }
    // No matching active key. Other candidates could have claimed any
    // retired slot during the lookup, so retry through the remaining tail.
    for(uint probe=first_gap;probe<64u;++probe){
        int row=START+4*int((h+probe)&uint(SITES-1));
        int old=atomicAdd(history[row],0);
        if(old<=0 && atomicCompSwap(history[row],old,key)==old){
            history[row+1]=0;history[row+2]=t;history[row+3]=0;
            return row;
        }
    }
    return -1;
}
void main(){
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*64u),t=pc.size_tick.w;
    if(pc.origin_phase.w==0){
        if(id<2)history[id]=0;
        if(id<SITES && t%120==0 && t-history[START+4*id+2]>30){
            int row=START+4*id;
            if(atomicAdd(history[row],0)!=0){
                int next=START+4*((id+1)&(SITES-1));
                atomicExchange(history[row],atomicAdd(history[next],0)==0?0:-1);
            }
        }
        return;
    }
    int span=int(ceil(pc.focus_span.w/(2.*pc.units.x)))+1,side=span*2+1;
    if(id>=side*side*side)return;
    ivec3 candidate=pc.origin_phase.xyz+2*(ivec3(id%side,id/side/side,id/side%side)-ivec3(span));
    ivec3 p=candidate+ivec3((t>>1)&1,t&1,(t>>2)&1);
    if(!inside(candidate)||!inside(candidate+ivec3(1))||material(p)!=1)return;
    vec3 delta=pc.focus_span.xyz-(vec3(p)+.5)*pc.units.x;
    float coverage=1.-dot(delta,delta)/(pc.focus_span.w*pc.focus_span.w);
    if(coverage<=0.)return;
    vec3 force=elastic(p);float pressure=14000.;
    int limit=max(1,int(round(.18/pc.units.x)));
    for(int axis=0;axis<3;++axis){
        float opposite[2];
        for(int side_id=0;side_id<2;++side_id){
            int dir=side_id*2-1;ivec3 end=p;
            bool supported=false;
            for(int k=0;k<limit;++k){
                ivec3 next=end;next[axis]+=dir;int m=material(next);
                if(m!=1){supported=m!=0 && m!=2 && m!=13;break;}end=next;
            }
            opposite[side_id]=any(notEqual(end,p))?max(0.,-float(dir)*elastic(end)[axis]):0.;
            if(supported)pressure=max(pressure,1600.*.18*coverage*float(dir)*(force[axis]-(axis==1?13.:0.)));
        }
        pressure=max(pressure,1600.*.18*coverage*min(opposite[0],opposite[1]));
    }
    if(pressure<=14000.)return;
    int key=cell_at(candidate)+1;
    int slot=pressure_site(key,t);
    if(slot<0)return;
    float work=intBitsToFloat(history[slot+1]);int gap=t-history[slot+2];
    if(gap>8)work*=max(0.,1.-6.*float(gap-8)*pc.units.y);
    float elapsed=float(work>0.&&gap<=8?max(gap,1):1)*pc.units.y;
    work=min(104000.,work+(pressure-14000.)*6.*elapsed);
    history[slot+1]=floatBitsToInt(work);history[slot+2]=t;
    if(work<56000.||t<history[slot+3])return;
    int band=(float(candidate.y+1)*pc.units.x>=pc.focus_span.y)?1:0;
    int index=atomicAdd(history[band],1);
    if(index<32){history[2+32*band+index]=key-1;history[slot+3]=t+8;}
}
