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
layout(push_constant,std430) uniform Params { ivec4 shape; ivec4 draw; vec4 planes[6]; } pc;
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
// Positive IDs are opaque cubes. -3 is static scenery.
// Air and undrawn proxies expose a face.
bool empty_face(int raw) { return raw<=0 && raw!=-3; }
bool in_view(ivec3 q,uint material,ivec3 delta) {
    float width=float(grain_extent(material));
    vec3 point=vec3(q)+vec3(.5*width);
    // Conservative half extents for particles.gdshader, in cells. Reject a
    // swept box only if both interpolation endpoints miss the same plane.
    float radius=material==6u ? 1.076 : width*.501;
    for(int i=0;i<6;i++) {
        vec4 plane=pc.planes[i];
        float distance=dot(plane.xyz,point)+min(0.,dot(plane.xyz,vec3(delta)))-plane.w;
        if(distance>radius*dot(abs(plane.xyz),vec3(1.))+.002)return false;
    }
    return true;
}
int page_value(int key,int offset){
    int number=cell[8+key];
    return number==0?0:cell[cell[4]+(number-1)*512+offset];
}
bool exposed(int p,ivec3 q) {
    int nx=pc.shape.x,nz=pc.shape.z,layer=nx*nz;
    if (any(equal(q,ivec3(0))) || any(equal(q,pc.shape.xyz-1))) return true;
    if (paged_storage() && p-layer>=abs(cell[2])) {
        // Decode the directory once. For interior cells all six neighbours
        // share the same page. Only boundary lanes need adjacent pages.
        ivec2 tile=tile_and_offset(q);
        ivec3 local=q&7;
        int sx=cell[0],sy=sx*cell[1];
        int key=tile.x,offset=tile.y,page=cell[8+key];
        if (page==0) return true;
        int at=cell[4]+(page-1)*512+offset;
        return empty_face(local.x==7?page_value(key+1,offset-7):cell[at+1]) ||
               empty_face(local.x==0?page_value(key-1,offset+7):cell[at-1]) ||
               empty_face(local.z==7?page_value(key+sx,offset-56):cell[at+8]) ||
               empty_face(local.z==0?page_value(key-sx,offset+56):cell[at-8]) ||
               empty_face(local.y==7?page_value(key+sy,offset-448):cell[at+64]) ||
               empty_face(local.y==0?page_value(key-sy,offset+448):cell[at-64]);
    }
    int steps[6]=int[6](1,-1,nx,-nx,layer,-layer);
    for (int k=0;k<6;k++) if (empty_face(read_cell(p+steps[k]))) return true;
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
    ivec3 xyz=ivec3(0);
    if(id<meta[0] && id<uint(pc.draw.z)) {
        p=pos[id]; material=kind[id];
        int row=p/pc.shape.x;
        xyz=ivec3(p%pc.shape.x,row/pc.shape.z,row%pc.shape.z);
        // A compacted projectile protrudes beyond its single occupancy cell.
        live=p>=0 && material>0u && (material==6u || grain_extent(material)>1 || exposed(p,xyz));
    }
    ivec3 delta=ivec3(0);
    if(live) {
        int old=previous[id];
        // Teleports span a single frame without interpolation.
        int prior=max(old,0), oldrow=prior/pc.shape.x;
        delta=ivec3(prior%pc.shape.x,oldrow/pc.shape.z,oldrow%pc.shape.z)-xyz;
        if(old<0 || any(greaterThan(abs(delta),ivec3(63))))delta=ivec3(0);
        if(pc.draw.w!=0) live=in_view(xyz, material, delta);
    }
    if(live) slot=atomicAdd(n,1u);
    barrier();
    if(lane==0u && n>0u) base=atomicAdd(visible_count,n);
    barrier();
    if(live) {
        // X:11, Z:11, Y:10 avoids integer division in every vertex.
        // Unusually shaped grids use their full linear world index.
        uint a=uint(p);
        if (pc.shape.x<=2048 && pc.shape.z<=2048 && pc.shape.y<=1024)
            a=uint(xyz.x) | (uint(xyz.z)<<11u) | (uint(xyz.y)<<22u);
        uint b=material | (shade_key(id)<<6u) | (uint(delta.x+63)<<10u) | (uint(delta.y+63)<<17u) | (uint(delta.z+63)<<24u);
        write_slot(base+slot,uvec4(a&65535u,a>>16u,b&65535u,b>>16u));
    }
}
