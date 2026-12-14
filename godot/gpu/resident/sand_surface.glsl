#[compute]
#version 450
// One writer per terrain vertex. The immutable lookup is built from the
// initial footprint so clearing the last grain reveals the actual floor,
// while bare land and adjacent water retain the supplied terrain.
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) readonly buffer Occupancy { int cell[]; };
layout(set=0,binding=1,std430) readonly buffer Regions { vec4 regions[]; };
layout(set=0,binding=2,std430) buffer Terrain {
    vec4 dims;
    vec4 spacing;
    vec4 samples[];
} soil;
layout(set=0,binding=3,std430) buffer Columns { int column[]; };
layout(push_constant,std430) uniform Params {
    ivec4 grid; // size, enabled regions
    vec4 origin; // grid origin, pitch
    ivec4 pass; // slab depth, vertex count, build lookup, awake regions
} pc;
#define GRID_SIZE pc.grid.xyz
#include "storage_pages.glslinc"

int base(int index) {
    return cell[cell.length()-GRID_SIZE.x*GRID_SIZE.z+index];
}
bool inside_slab(ivec2 p,int region) {
    return p.x>=0 && p.x<GRID_SIZE.x && p.y>=region*pc.pass.x && p.y<(region+1)*pc.pass.x;
}
int find_column(int vertex) {
    int width=int(soil.dims.x);
    vec2 world=soil.dims.zw+soil.spacing.x*vec2(vertex%width,vertex/width);
    vec2 grid=(world-pc.origin.xz)/pc.origin.w;
    // In an overlap the lowest enabled region index owns the sample.
    for(int mask=pc.grid.w;mask!=0;mask&=mask-1) {
        int r=findLSB(mask);
        ivec2 p=ivec2(floor(grid-regions[r].xz));
        if(!inside_slab(p,r)) continue;
        int i=p.x+p.y*GRID_SIZE.x, y=base(i);
        if(y<GRID_SIZE.y && read_cell(i+y*GRID_SIZE.x*GRID_SIZE.z)>0) return i;
    }
    return -1;
}

void main() {
    int i=int(gl_GlobalInvocationID.x+gl_WorkGroupID.y*gl_NumWorkGroups.x*64u);
    if(i>=pc.pass.y) return;
    if(pc.pass.z!=0) {
        column[i]=find_column(i);
        return;
    }
    int index=column[i];
    if(index<0) return;
    ivec2 centre=ivec2(index%GRID_SIZE.x,index/GRID_SIZE.x);
    int r=centre.y/pc.pass.x;
    if((pc.pass.w&(1<<r))==0) return;

    // A small footprint reduces terracing on coarser meshes. Stop at the
    // first void in each column: airborne grains cannot support a body.
    int radius=int(round(soil.spacing.x/(3.*pc.origin.w)));
    int limit=radius>0?1:0;
    float sum=0., n=0.;
    for(int z=-limit;z<=limit;z++) for(int x=-limit;x<=limit;x++) {
        ivec2 p=centre+ivec2(x,z)*radius;
        if(!inside_slab(p,r)) continue;
        int k=p.x+p.y*GRID_SIZE.x, y=base(k);
        if(y==GRID_SIZE.y) continue;
        while(y<GRID_SIZE.y && read_cell(ivec3(p.x,y,p.y),k+y*GRID_SIZE.x*GRID_SIZE.z)>0) y++;
        sum+=float(y);
        n++;
    }
    soil.samples[i].x=pc.origin.y+pc.origin.w*(regions[r].y+sum/n);
}
