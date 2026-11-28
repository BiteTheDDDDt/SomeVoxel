#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) readonly buffer Current { int pos[]; };
layout(set=0,binding=1,std430) readonly buffer Previous { int previous[]; };
layout(set=0,binding=2,std430) readonly buffer Materials { uint kind[]; };
layout(set=0,binding=3,std430) readonly buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) readonly buffer Meta { uint meta[]; };
layout(set=0,binding=5,std430) buffer Visible { uint visible_count; };
layout(set=0,binding=6,std430) buffer Draw { uint command[]; };
layout(rgba16ui,set=0,binding=7) uniform writeonly uimage2D packed_cells;
layout(push_constant,std430) uniform Params { ivec4 shape; ivec4 draw; } pc;
#define GRID_SIZE pc.shape.xyz
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"
shared uint n, base;
void write_slot(uint i,uvec4 value) {
    imageStore(packed_cells,ivec2(i%pc.draw.x,i/pc.draw.x),value);
}
uint shade_key(uint id) {
    id^=id>>16u; id*=0x7feb352du; id^=id>>15u; id*=0x846ca68bu;
    return (id^(id>>16u))&15u;
}
bool exposed(int p) {
    int nx=pc.shape.x,nz=pc.shape.z,layer=nx*nz,row=p/nx;
    ivec3 q=ivec3(p%nx,row/nz,row%nz);
    if (any(equal(q,ivec3(0))) || any(equal(q,pc.shape.xyz-1))) return true;
    int steps[6]=int[6](1,-1,nx,-nx,layer,-layer);
    for (int k=0;k<6;k++) {
        int peer=read_cell(p+steps[k]);
        // The renderer draws current cell centres. Positive IDs are opaque cubes;
        // -3 is the static scenery mesh. Air and undrawn proxies expose a face.
        if (peer<=0 && peer!=-3) return true;
    }
    return false;
}
void main() {
    uint id=gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x, lane=gl_LocalInvocationIndex;
    if (pc.shape.w==0) {
        if (id==0u) visible_count=0u;
        return;
    }
    if (pc.shape.w==2) {
        uint group_size=uint(pc.draw.y);
        if (id==0u) command[1]=(visible_count+group_size-1u)/group_size;
        uint tail=visible_count+id;
        if (id<group_size && tail<((visible_count+group_size-1u)/group_size)*group_size) write_slot(tail,uvec4(0));
        return;
    }
    if(lane==0u) n=0u;
    barrier();
    bool live=false; int p=-1; uint material=0u, slot=0u;
    if(id<meta[0] && id<uint(pc.draw.z)) {
        p=pos[id]; material=kind[id];
        // A compacted projectile protrudes beyond its single occupancy cell.
        live=p>=0 && material>0u && (material==6u || grain_extent(material)>1 || exposed(p));
    }
    if(live) slot=atomicAdd(n,1u);
    barrier();
    if(lane==0u && n>0u) base=atomicAdd(visible_count,n);
    barrier();
    if(live) {
        int old=previous[id];
        // Full 30-bit world position plus material, shade and local previous
        // displacement. Teleports span a single frame without interpolation.
        int row=p/pc.shape.x, prior=max(old,0), oldrow=prior/pc.shape.x;
        ivec3 delta=ivec3(prior%pc.shape.x-p%pc.shape.x,oldrow/pc.shape.z-row/pc.shape.z,oldrow%pc.shape.z-row%pc.shape.z);
        if(old<0 || any(greaterThan(abs(delta),ivec3(63))))delta=ivec3(0);
        uint a=uint(p);
        uint b=material | (shade_key(id)<<6u) | (uint(delta.x+63)<<10u) | (uint(delta.y+63)<<17u) | (uint(delta.z+63)<<24u);
        write_slot(base+slot,uvec4(a&65535u,a>>16u,b&65535u,b>>16u));
    }
}
