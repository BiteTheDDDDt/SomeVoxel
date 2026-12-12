#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Materials { uint kind[]; };
layout(set=0,binding=2,std430) writeonly buffer Visible {
    uint visible_count, stone_first, stone_limit, stone_end;
    uint last_fracture, last_detach, rebuild, extra_faces, stone_ids[];
};
layout(push_constant,std430) uniform Box {
    ivec4 lo_kind;
    ivec4 size_base;
    ivec2 world_xz;
    int stone_offset;
    int tile_width;
} b;
#include "grain_extent.glslinc"

// Inverse of SeedLayout.sand_offset. The last band can be shallow
// and its rightmost tile can also be narrower than a full tile.
ivec3 sand_cell(int id,ivec3 size) {
    int layer=size.x*size.z;
    int at=id%layer;
    int depth=int(gl_WorkGroupSize.x)/b.tile_width;
    int z=at/size.x/depth*depth;
    at-=z*size.x;
    depth=min(depth,size.z-z);
    int x=at/depth/b.tile_width*b.tile_width;
    at-=x*depth;
    int width=min(b.tile_width,size.x-x);
    return ivec3(x+at%width,id/layer,z+at/width);
}

void main() {
    int i=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    ivec3 d=b.size_base.xyz;
    if (i>=d.x*d.y*d.z) return;
    int id=b.size_base.w+i;
    int e=grain_extent(uint(b.lo_kind.w)), volume=e*e*e;
    if ((i % volume)!=0) { pos[id]=-1;kind[id]=0u;return; }
    ivec3 blocks=d/e;
    int ordinal=i/volume, row=ordinal/blocks.x;
    ivec3 local=ivec3(ordinal%blocks.x,row/blocks.z,row%blocks.z);
    if (b.tile_width>0) local=sand_cell(i,d);
    ivec3 q=b.lo_kind.xyz+e*local;
    pos[id]=q.x+b.world_xz.x*(q.z+b.world_xz.y*q.y);
    kind[id]=uint(b.lo_kind.w);
    if (b.stone_offset<0) return;
    // Number of strictly interior cells preceding this boundary cell in
    // X/Z/Y order. Each face writes disjoint ranks, including thin boxes.
    ivec3 core=max(d-2,ivec3(0));
    ivec3 before=clamp(local-1,ivec3(0),core);
    int skipped=before.y*core.x*core.z;
    if (local.y>0 && local.y<d.y-1) {
        skipped+=before.z*core.x;
        if (local.z>0 && local.z<d.z-1) {
            if (local.x>0 && local.x<d.x-1) return;
            skipped+=before.x;
        }
    }
    stone_ids[b.stone_offset+i-skipped]=uint(id);
}
