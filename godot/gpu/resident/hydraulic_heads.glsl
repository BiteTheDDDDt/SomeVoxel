#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocity { float velocity[]; };
layout(set=0,binding=2,std430) buffer Travel { float travel[]; };
layout(set=0,binding=3,std430) buffer Grid { int cell[]; };
layout(set=0,binding=4,std430) readonly buffer Inventory { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) readonly buffer Material { uint kind[]; };
layout(set=0,binding=7,std430) buffer Components { uint parent[]; };
// Each slot belongs to a single connected water body. One common slot permits
// narrow communicating vessels to equalise. Shards allow many free surfaces
// of a larger reservoir to transfer distinct IDs in the same update.
layout(set=0,binding=8,std430) buffer Transfers { uvec4 pairs[]; };
layout(set=0,binding=9,std430) buffer Pages { uvec2 page[]; };
const uint MOTION=1u<<26; // elements.glsl, one bit per 1024 stable IDs
layout(push_constant,std430) uniform Params { ivec4 grid; uvec4 span; } pc;
#define GRID_SIZE pc.grid.xyz
#define STORAGE_WRITE
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"

bool water(int raw) { return raw > 0 && kind[raw-1] == 2u; }
// Occupants are positive signed IDs. Reserve bit 31 for a link from a
// non-bottom cell. These links stay immutable throughout the join pass.
const uint INTERIOR = 0x80000000u;
void join(uint a, uint b) {
    // The caller's label already denotes a bottom. Follow vertical links
    // on the other side before comparing labels, even with scrambled IDs.
    do { b = atomicAdd(parent[b & ~INTERIOR],0u); } while ((b & INTERIOR) != 0u);
    // A root may link to any lower bottom, not just a lower *root*.
    // Chase only the higher side to avoid polling a shared minimum.
    while (a != b) {
        uint high = max(a,b), low = min(a,b);
        uint next = atomicCompSwap(parent[high],high,low);
        if (next == high || next == low) return;
        uint grand = atomicAdd(parent[next],0u);
        if (grand != next) atomicCompSwap(parent[high],next,grand);
        a = grand;
        b = low;
    }
}
uint mix_key(uint x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15;
    return x * 0x846ca68bu;
}
void nominate(uint component, uint lane, int outlet, int donor) {
    uint slot = mix_key(component*131u + lane) & (pc.span.z-1u);
    uint owner = component + 1u;
    uint old = atomicCompSwap(pairs[slot].x,0u,owner);
    if (old == 0u || old == owner) {
        if (outlet >= 0) atomicMax(pairs[slot].y, ~uint(outlet));
        if (donor >= 0) atomicMax(pairs[slot].z, uint(donor) + 1u);
    }
}
void balance(uint slot, int plane) {
    uvec4 pair = pairs[slot];
    if (pair.x == 0u || pair.y == 0u || pair.z == 0u) return;
    int low = int(~pair.y), high = int(pair.z)-1;
    if (high / plane <= low / plane) return;
    int donor = read_cell(high);
    if (!water(donor) || read_cell(low) != 0) return;
    int dest = reserve_cell(low);
    if (dest < 0) return;
    int source = reserve_cell(high);
    if (atomicCompSwap(cell[source],donor,0) != donor) return;
    if (atomicCompSwap(cell[dest],0,donor) != 0) {
        atomicExchange(cell[source],donor);
        return;
    }
    int id = donor-1;
    previous[id] = high;
    pos[id] = low;
    for (int axis=0; axis<3; ++axis) {
        velocity[motion_index(id,axis)] = 0.0;
        travel[motion_index(id,axis)] = 0.0;
    }
}
void spill(uint id,int p,int plane,int axis) {
    int stride = axis == 0 ? 1 : pc.grid.x;
    int width = axis == 0 ? pc.grid.x : pc.grid.z;
    int coord = (p/stride) % width;
    int dir = ((pc.span.w >> 1u) & 1u) == 0u ? 1 : -1;
    if ((coord & 1) != int(pc.span.w & 1u) || coord+dir<0 || coord+dir>=width || p<plane) return;
    int dst = p+dir*stride;
    if (read_cell(dst)!=0 || read_cell(p-plane)==0) return;
    int back = (coord-dir>=0 && coord-dir<width) ? read_cell(p-dir*stride) : 0;
    if (!water(back)) return;
    // A shallow sheet still carries discharge from the water behind it after
    // the front has crossed a sill. An isolated drop has no such backing.
    int address = reserve_cell(dst);
    if (address < 0 || atomicCompSwap(cell[address],0,int(id)+1)!=0) return;
    write_cell(p,0);
    pos[id]=dst; previous[id]=p;
    int a = axis==0 ? 0 : 2;
    velocity[motion_index(int(id),a)] = float(dir)*max(0.28,float(dir)*velocity[motion_index(int(id),a)]);
    atomicOr(page[id>>10u].x,MOTION);
}
void main() {
    uint i = gl_GlobalInvocationID.x + gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x;
    int plane = pc.grid.x*pc.grid.z;
    int phase = pc.grid.w;
    if (phase == 3) {
        if (i < pc.span.z) balance(i,plane);
        return;
    }
    uint id = pc.span.x+i;
    if (id >= min(pc.span.y,meta[0]) || kind[id] != 2u) return;
    int p = pos[id], limit = plane*pc.grid.y;
    if (p < 0) return;
    if (phase >= 4) { spill(id,p,plane,phase-4); return; }
    if (phase == 2) {
        vec3 v = vec3(velocity[motion_index(int(id),0)],velocity[motion_index(int(id),1)],velocity[motion_index(int(id),2)]);
        if (dot(v,v) > 0.25) return;
        bool free_surface = p+plane < limit && read_cell(p+plane) == 0;
        int outlet = free_surface ? p+plane : -1;
        // Pressure can feed a dry channel through an exposed vertical face as
        // well as raise a water surface. Every candidate touches this component.
        ivec2 xz = ivec2(p%pc.grid.x,(p/pc.grid.x)%pc.grid.z);
        int side[4] = int[4](xz.x>0 ? p-1 : -1, xz.x+1<pc.grid.x ? p+1 : -1,
            xz.y>0 ? p-pc.grid.x : -1, xz.y+1<pc.grid.z ? p+pc.grid.x : -1);
        uint start=mix_key(uint(p)^pc.span.w)&3u;
        for (uint j=0u;j<4u;++j) {
            int n=side[(start+j)&3u];
            if (n>=plane && read_cell(n)==0 && read_cell(n-plane)!=0) { outlet=n; break; }
        }
        if (outlet < 0) return;
        // The previous dispatch completed all unions. Readers can share
        // the cached root instead of serializing on an atomic add of zero.
        uint component = id;
        for (;;) {
            uint next = parent[component] & ~INTERIOR;
            if (next == component) break;
            component = next;
        }
        nominate(component,0u,outlet,free_surface ? p : -1);
        nominate(component,1u + ((mix_key(uint(p%plane)) ^ pc.span.w) & 63u),outlet,free_surface ? p : -1);
        return;
    }
    if (phase == 0) {
        int below = p < plane ? 0 : read_cell(p-plane);
        bool bottom = !water(below);
        int y = p / plane;
        if (!bottom && (y & 7) != 0) return;
        // One writer per vertical 8-cell segment. Every continuation
        // links directly to the water ID just below the start of the tile.
        uint base = bottom ? id : uint(below-1);
        parent[id] = bottom ? id : base | INTERIOR;
        int rows = min(8-(y&7),pc.grid.y-y);
        if (rows <= 1) return;
        int slot = existing_slot(ivec3(p%pc.grid.x,y,(p/pc.grid.x)%pc.grid.z),p);
        int stride = paged_storage() ? 64 : plane;
        for (int j=1; j<rows; ++j) {
            int q = p+j*plane;
            if (paged_storage() && intact_virtual_floor(q)) break;
            int raw = cell[slot+j*stride];
            if (!water(raw)) break;
            parent[raw-1] = base | INTERIOR;
        }
        return;
    }
    // The first voxel of an overlap is at the bottom of at least one run.
    // Visit all four faces of each bottom instead of walking the entire
    // column again. Break ties between equal bottoms with east and south.
    uint label = atomicAdd(parent[id],0u);
    if ((label & INTERIOR) != 0u) return;
    bool east = p % pc.grid.x + 1 < pc.grid.x;
    bool south = (p/pc.grid.x) % pc.grid.z + 1 < pc.grid.z;
    int e = east ? read_cell(p+1) : 0;
    int s = south ? read_cell(p+pc.grid.x) : 0;
    int w = p % pc.grid.x > 0 ? read_cell(p-1) : 0;
    int n = (p/pc.grid.x) % pc.grid.z > 0 ? read_cell(p-pc.grid.x) : 0;
    if (water(e)) join(label,uint(e-1));
    if (water(s)) join(label,uint(s-1));
    if (p < plane) return;
    if (water(w) && water(read_cell(p-1-plane))) join(label,uint(w-1));
    if (water(n) && water(read_cell(p-pc.grid.x-plane))) join(label,uint(n-1));
}
