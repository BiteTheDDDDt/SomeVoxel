#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) readonly buffer Current { uint current[]; };
layout(set=0,binding=1,std430) readonly buffer Previous { uint previous[]; };
layout(set=0,binding=2,std430) readonly buffer CoarseStyles { uint styles[]; };
layout(set=0,binding=3,std430) buffer FineOccupancy { uint occupied[]; };
struct Group { uint bits[4]; uint count; uint offset; };
layout(set=0,binding=4,std430) buffer Groups { Group groups[]; };
layout(set=0,binding=5,std430) buffer Blocks { uint blocks[]; };
layout(set=0,binding=6,std430) buffer Visible { uint visible; };
layout(set=0,binding=7,std430) buffer IndirectDraw { uint command[]; };
layout(rgba32f,set=0,binding=8) uniform writeonly image2D packed_cells;
layout(push_constant,std430) uniform Config {
    uvec4 shape;   // grid XYZ and fine count
    uvec4 work;    // total IDs, group count, block count, stage
    uvec4 draw;    // texture width, cubes per instance, cull
} pc;
shared uint local_bits[4];

bool sand(uint p) { return (occupied[p>>5u] & (1u<<(p&31u))) != 0u; }
bool exposed(uint p) {
    uint nx=pc.shape.x,nz=pc.shape.z,row=p/nx,layer=nx*nz;
    uvec3 q=uvec3(p%nx,row/nz,row%nz);
    if(any(equal(q,uvec3(0))) || any(equal(q,pc.shape.xyz-1u))) return true;
    return !(sand(p-1u) && sand(p+1u) && sand(p-nx) && sand(p+nx) && sand(p-layer) && sand(p+layer));
}
uint palette_index(uint id) {
    uint fine=pc.shape.w;
    uint k=(id<fine ? id : id-fine);
    k^=k>>16u; k*=0x7feb352du; k^=k>>15u; k*=0x846ca68bu; k^=k>>16u;
    return (k&255u) | ((id<fine ? 0u : styles[id-fine])<<8u);
}
void store_slot(uint slot, vec4 value) {
    imageStore(packed_cells,ivec2(slot%pc.draw.x,slot/pc.draw.x),value);
}
void main() {
    uint lane=gl_LocalInvocationIndex, group=gl_WorkGroupID.x+gl_WorkGroupID.y*gl_NumWorkGroups.x;
    uint id=group*128u+lane;
    if(group>=pc.work.y) return;
    if(pc.work.w==0u) {
        if(id<pc.shape.w) {
            uint p=current[id];
            atomicOr(occupied[p>>5u],1u<<(p&31u));
        }
    } else if(pc.work.w==1u) {
        if(lane<4u) local_bits[lane]=0u;
        barrier();
        if(id<pc.work.x && (id>=pc.shape.w || current[id]!=previous[id] || exposed(current[id])))
            atomicOr(local_bits[lane>>5u],1u<<(lane&31u));
        barrier();
        if(lane<4u) groups[group].bits[lane]=local_bits[lane];
        if(lane==0u) groups[group].count=bitCount(local_bits[0])+bitCount(local_bits[1])+bitCount(local_bits[2])+bitCount(local_bits[3]);
    } else if(pc.work.w==2u) {
        // One lane owns a contiguous block. The scan preserves CPU stable-ID draw order.
        if(id>=pc.work.z) return;
        uint base=0u, begin=id*128u, end=min(begin+128u,pc.work.y);
        for(uint g=begin;g<end;g++) {
            groups[g].offset=base;
            base+=groups[g].count;
        }
        blocks[id]=base;
    } else if(pc.work.w==3u) {
        if(id!=0u) return;
        uint n=pc.work.x;
        if(pc.draw.z!=0u) {
            n=0u;
            for(uint b=0u;b<pc.work.z;b++) {uint size=blocks[b];blocks[b]=n;n+=size;}
        }
        visible=n;
        command[1]=(n+pc.draw.y-1u)/pc.draw.y;
        for(uint i=n;i<command[1]*pc.draw.y;i++) store_slot(i,vec4(0));
    } else {
        if(id>=pc.work.x) return;
        uint slot=id;
        if(pc.draw.z!=0u) {
            uint w=lane>>5u, bit=1u<<(lane&31u), mask=groups[group].bits[w];
            if((mask&bit)==0u) return;
            slot=blocks[group>>7u]+groups[group].offset+bitCount(mask&(bit-1u));
            for(uint k=0u;k<w;k++) slot+=bitCount(groups[group].bits[k]);
        }
        // A signed-world flat index needs 31 bits. The split 23/8-bit fields
        // are exactly representable in RGBA32F on every supported resolution.
        uint p=current[id], q=previous[id];
        store_slot(slot,vec4(p>>8u,q>>8u,(p&255u)|((q&255u)<<8u),palette_index(id)+1u));
    }
}
