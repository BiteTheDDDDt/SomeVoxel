#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) readonly buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) readonly buffer Grid { int cell[]; };
layout(set=0,binding=2,std430) buffer Material { uint kind[]; };
layout(set=0,binding=3,std430) readonly buffer Inventory { uint meta[]; };
layout(set=0,binding=4,std430) readonly buffer Events { uint events[]; };
layout(set=0,binding=5,std430) buffer Components { uint parent[]; };
layout(set=0,binding=6,std430) buffer Indirect { uint command[]; };
layout(push_constant,std430) uniform Params { ivec4 grid; uvec4 limits; } pc;
#define GRID_SIZE pc.grid.xyz
#include "storage_pages.glslinc"

bool stone(int raw) { return raw > 0 && kind[raw-1] == 3u; }
uint root(uint key) {
    // Zero is the common bedrock root. All roots monotonically decrease.
    while (key != 0u) {
        uint next=atomicAdd(parent[key-1u],0u);
        if (next == key) break;
        key=next;
    }
    return key;
}
void join(uint a,uint b) {
    for (;;) {
        a=root(a); b=root(b);
        if (a == b) return;
        uint high=max(a,b);
        if (atomicCompSwap(parent[high-1u],high,min(a,b))==high) return;
    }
}
void main() {
    uint id=gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x;
    int phase=pc.grid.w;
    if (phase==0) {
        if (id!=0u) return;
        uint groups=(meta[0]+127u)/128u, rows=max(1u,(groups+pc.limits.x-1u)/pc.limits.x);
        bool dirty=command[3]!=events[15];
        command[0]=dirty ? (groups+rows-1u)/rows : 0u;
        command[1]=rows; command[2]=1u; command[3]=events[15];
        if (dirty) command[5]++;
        return;
    }
    if (id>=meta[0] || kind[id]!=3u || pos[id]<0) return;
    if (phase==3) {
        if (root(id+1u)!=0u) { kind[id]=8u; atomicAdd(command[4],1u); }
        return;
    }
    int p=pos[id], plane=pc.grid.x*pc.grid.z, limit=plane*pc.grid.y;
    if (p>=plane && stone(read_cell(p-plane))) return;
    int x=p%pc.grid.x, z=(p/pc.grid.x)%pc.grid.z;
    uint base=id+1u;
    if (phase==1 && p>=plane && read_cell(p-plane)==-3) base=0u;
    bool prev_east=false,prev_south=false;
    for (int q=p;q<limit;q+=plane) {
        int raw=read_cell(q);
        if (!stone(raw)) { if (phase==2 && raw==-3) join(id+1u,0u); break; }
        if (phase==1) { parent[raw-1]=base; continue; }
        int east=x+1<pc.grid.x ? read_cell(q+1) : 0;
        int south=z+1<pc.grid.z ? read_cell(q+pc.grid.x) : 0;
        if (east==-3 || south==-3 || (x>0 && read_cell(q-1)==-3) || (z>0 && read_cell(q-pc.grid.x)==-3)) {
            join(id+1u,0u);
        }
        if (stone(east) && !prev_east) join(id+1u,uint(east));
        if (stone(south) && !prev_south) join(id+1u,uint(south));
        prev_east=stone(east); prev_south=stone(south);
    }
}
