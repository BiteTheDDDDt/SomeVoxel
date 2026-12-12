#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) readonly buffer Current { int pos[]; };
layout(set=0,binding=1,std430) readonly buffer Previous { int previous[]; };
layout(set=0,binding=2,std430) readonly buffer Materials { uint kind[]; };
layout(set=0,binding=3,std430) readonly buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) buffer Meta { uint meta[]; };
layout(set=0,binding=5,std430) buffer Visible {
    uint visible_count, stone_first, stone_limit, stone_end;
    uint last_fracture, last_detach, rebuild, extra_faces, stone_ids[];
};
layout(set=0,binding=6,std430) buffer Draw { uint command[]; };
layout(rgba16ui,set=0,binding=7) uniform writeonly uimage2D packed_cells;
layout(set=0,binding=8,std430) readonly buffer Events { uint events[]; };
layout(set=0,binding=9,std430) readonly buffer Support { uint support[]; };
layout(set=0,binding=10,std430) readonly buffer Regions { vec4 regions[]; };
vec3 mapped(ivec3 p) { return vec3(p)+regions[p.z/int(regions[0].w)].xyz; }
layout(push_constant,std430) uniform Params { ivec4 shape; vec4 view; vec4 planes[6]; } pc;
#define GRID_SIZE pc.shape.xyz
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"
shared uint n, base, singles, single_base;
shared uint candidates, candidate_base;
// Each unallocated ID or skipped stone core frees one texture slot.
// Leave the padding for both partially filled batches untouched.
uint split_budget() { return meta[28]-min(meta[0],meta[28])+meta[29]; }
uint last_slot() {
    ivec2 size=imageSize(packed_cells);
    return uint(size.x*size.y)-1u;
}
void write_slot(uint i,uvec4 value) {
    uint width=uint(imageSize(packed_cells).x);
    imageStore(packed_cells,ivec2(i&(width-1u),i>>findLSB(width)),value);
}
uint shade_key(uint id) {
    id^=id>>16u; id*=0x7feb352du; id^=id>>15u; id*=0x846ca68bu;
    return (id^(id>>16u))&15u;
}
// Positive IDs are opaque cubes. -3 is static scenery.
// Air and undrawn proxies expose a face.
bool empty_face(int raw) { return raw<=0 && raw!=-3; }
// Only a surviving stone from the original contiguous ID interval can
// permanently hide another. Neither loose debris nor the floor qualifies.
bool original_stone(int p) {
    int raw=read_cell(p);
    return raw>int(stone_first) && raw<=int(stone_end) && kind[raw-1]==3u;
}
bool stone_core(int p,ivec3 q) {
    if(any(equal(q,ivec3(0))) || any(equal(q,GRID_SIZE-1)))return false;
    int x=GRID_SIZE.x, layer=x*GRID_SIZE.z;
    return original_stone(p+1) && original_stone(p-1) &&
           original_stone(p+x) && original_stone(p-x) &&
           original_stone(p+layer) && original_stone(p-layer);
}
bool in_view(ivec3 q,uint material,ivec3 delta) {
    float width=float(grain_extent(material));
    vec3 point=mapped(q)+vec3(.5*width);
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
    int nx=GRID_SIZE.x,nz=GRID_SIZE.z,layer=nx*nz;
    if (any(equal(q,ivec3(0))) || any(equal(q,GRID_SIZE-1))) return true;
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
// Only water and intact stone use matching, opaque grid-aligned
// unit cubes here. Fine sand leaves gaps. Never use it as an occluder.
const uint UNSORTED=0xffffffffu;
uint sand_end;
bool filled(ivec3 q,int p) {
    int raw=read_cell(q,p);
    if(sand_end!=UNSORTED)return raw>int(sand_end);
    if(raw<=0)return false;
    uint k=kind[raw-1];
    return k==2u || k==3u;
}
uint covered_faces(int p,ivec3 q,ivec3 dir) {
    int x=GRID_SIZE.x,layer=x*GRID_SIZE.z;
    return (filled(q+ivec3(dir.x,0,0),p+dir.x)?1u:0u) |
           (filled(q+ivec3(0,dir.y,0),p+dir.y*layer)?2u:0u) |
           (filled(q+ivec3(0,0,dir.z),p+dir.z*x)?4u:0u);
}
ivec3 unpack_index(int index) {
    uint p=uint(index), row=p/uint(GRID_SIZE.x);
    return ivec3(p%uint(GRID_SIZE.x),row/uint(GRID_SIZE.z),row%uint(GRID_SIZE.z));
}
void main() {
    uint id=gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x, lane=gl_LocalInvocationIndex;
    if (pc.shape.w==0) {
        if (id==0u) {
            visible_count=0u;
            // No indirect draw runs until the third dispatch has published
            // the instance count. Temporarily count single faces here.
            command[1]=0u;
            extra_faces=0u;
            // Invalidate before packing the event frame. Wait for a quiet
            // frame so a sustained fracture rebuilds only after it ends.
            bool changed=events[15]!=last_fracture || support[2]!=last_detach;
            last_fracture=events[15]; last_detach=support[2];
            if(changed)meta[29]=0u;
            // Material IDs remain grouped only while the original sand
            // and water counts are intact. Any extra ID or detached
            // stone disables this path before the draw.
            if(meta.length()>36) {
                bool sorted=stone_end!=0u && meta[35]==meta[1] && meta[1]+meta[2]==stone_first &&
                            stone_end==meta[0] && events[15]==0u && support[2]==0u;
                meta[36]=sorted?meta[1]:UNSORTED;
            }
            rebuild=uint(!changed && stone_end!=0u && meta[29]==0u);
            if(rebuild!=0u)stone_limit=stone_first;
        }
        return;
    }
    if (pc.shape.w==2) {
        uint group_size=uint(pc.view.x), faces=3u*group_size;
        if (id==0u) {
            n=visible_count;
            singles=command[1];
            uint cubes=(n+group_size-1u)/group_size, last=last_slot();
            command[1]=cubes+(singles+faces-1u)/faces;
            // Count grains, not quads, before publishing a new stone list.
            visible_count=n+singles-min(extra_faces,split_budget());
            // Never publish a partial list. Once full, keep scanning every
            // ID because the original stone interior can only shrink.
            if(rebuild!=0u) {
                if(stone_limit>=stone_end || stone_limit-stone_first>uint(stone_ids.length()))stone_end=0u;
                else meta[29]=stone_end-stone_limit;
            }
            // One texture, one indirect command. The first batches read
            // complete cubes forwards. The rest read quads backwards.
            write_slot(0u,uvec4(cubes&65535u,cubes>>16u,last&65535u,last>>16u));
        }
        barrier();
        if (n+id<((n+group_size-1u)/group_size)*group_size)write_slot(1u+n+id,uvec4(0));
        if (singles+id<((singles+faces-1u)/faces)*faces)write_slot(last_slot()-singles-id,uvec4(0));
        return;
    }
    // Preserve the original IDs for shading and motion. The dynamic prefix
    // and suffix include all sand, water, other materials and new IDs.
    uint skipped=meta[29], count=min(meta[0],meta[28]);
    if(id-lane>=count-skipped)return; // whole workgroup, before all barriers
    if(skipped!=0u && id>=stone_first)
        id=id<stone_limit ? stone_ids[id-stone_first] : id+skipped;
    if(lane==0u) {n=0u;singles=0u;candidates=0u;}
    barrier();
    bool live=false; int p=-1; uint material=0u, slot=0u;
    uint entry=0xffffffffu;
    ivec3 xyz=ivec3(0);
    sand_end=meta.length()>36?meta[36]:UNSORTED;
    if(id<count) {
        p=pos[id];
        material=sand_end==UNSORTED?kind[id]:(id<sand_end?1u:(id<stone_first?2u:3u));
        xyz=unpack_index(p);
        // This dispatch still draws the entire world. Build the next list
        // before any exposure, camera or interpolation test.
        if(rebuild!=0u && id>=stone_first && id<stone_end) {
            if(material==3u && p>=0 && stone_core(p,xyz))material=0u;
            else entry=atomicAdd(candidates,1u);
        }
        // A compacted projectile protrudes beyond its single occupancy cell.
        live=p>=0 && material>0u && (material==6u || grain_extent(material)>1 || exposed(p,xyz));
    }
    ivec3 delta=ivec3(0);
    int face=-1, second=-1;
    uint covered=0u;
    if(live) {
        int old=previous[id];
        // Teleports span a single frame without interpolation.
        if(old!=p && old>=0) {
            delta=unpack_index(old)-xyz;
            if(any(greaterThan(abs(delta),ivec3(63))))delta=ivec3(0);
        }
        if(pc.view.w!=0.) live=in_view(xyz,material,delta);
        if(live && pc.view.w>=0. && (material==2u || material==3u) &&
           all(greaterThan(xyz,ivec3(0))) && all(lessThan(xyz,GRID_SIZE-1))) {
            uint mask=7u;
            vec3 center=mapped(xyz)+.5;
            if(pc.view.w==0.) {
                // A shared draw list must support either sign on each axis.
                // Internal quads meeting an outer edge can win a depth tie.
                covered=covered_faces(p,xyz,ivec3(1))|(covered_faces(p,xyz,ivec3(-1))<<3u);
            } else if(dot(pc.planes[0].xyz,center)<=pc.planes[0].w-3.) {
                // Keep the faces behind any neighbour the near plane could clip.
                vec3 eye=pc.view.w==2. ? pc.view.xyz : pc.view.xyz-center;
                ivec3 dir=mix(ivec3(-1),ivec3(1),greaterThanEqual(eye,vec3(0)));
                mask^=covered_faces(p,xyz,dir);
            }
            if(mask==0u) live=false;
            else if(bitCount(mask)==1) face=findLSB(mask);
            else if(bitCount(mask)==2) {
                // Each skipped or unused particle slot can hold one extra
                // face. Fall back to the complete cube after the budget.
                uint budget=split_budget();
                if(budget>0u && atomicAdd(extra_faces,1u)<budget) {
                    face=findLSB(mask);
                    second=findMSB(mask);
                } else {
                    // The packed camera already selected the front side.
                    // Repeat the hidden axis for either vertex orientation.
                    covered=(7u^mask)*9u;
                }
            }
        }
    }
    if(live) {
        if(face<0)slot=atomicAdd(n,1u);
        else slot=atomicAdd(singles,second<0?1u:2u);
    }
    barrier();
    if(lane==0u && n>0u) base=atomicAdd(visible_count,n);
    if(lane==0u && singles>0u) single_base=atomicAdd(command[1],singles);
    if(lane==0u && candidates>0u) candidate_base=atomicAdd(stone_limit,candidates)-stone_first;
    barrier();
    if(entry!=0xffffffffu && candidate_base+entry<uint(stone_ids.length()))
        stone_ids[candidate_base+entry]=id;
    if(live) {
        // X:11, Z:11, Y:10 avoids integer division in every vertex.
        // Unusually shaped grids use their full linear world index.
        uint a=uint(p);
        if (GRID_SIZE.x<=2048 && GRID_SIZE.z<=2048 && GRID_SIZE.y<=1024)
            a=uint(xyz.x) | (uint(xyz.z)<<11u) | (uint(xyz.y)<<22u);
        uint b=material | (shade_key(id)<<6u);
        uint index;
        if(face<0) {
            // Keep all three interpolation offsets exact. Long moves use
            // the ordinary 7-bit offsets and retain all three quads.
            if(covered!=0u && all(lessThanEqual(abs(delta),ivec3(15))))
                b|=0x80000000u|(covered<<25u)|(uint(delta.x+15)<<10u)|(uint(delta.y+15)<<15u)|(uint(delta.z+15)<<20u);
            else b|=(uint(delta.x+63)<<10u) | (uint(delta.y+63)<<17u) | (uint(delta.z+63)<<24u);
            index=1u+base+slot;
        } else {
            // Single faces require the current (non-interpolated) view.
            index=last_slot()-single_base-slot;
            if(second>=0) {
                uint other=b|(uint(second)<<10u);
                write_slot(index-1u,uvec4(a&65535u,a>>16u,other&65535u,other>>16u));
            }
            b|=uint(face)<<10u;
        }
        write_slot(index,uvec4(a&65535u,a>>16u,b&65535u,b>>16u));
    }
}
