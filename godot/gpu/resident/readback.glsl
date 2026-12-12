#[compute]
#version 450
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) readonly buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) readonly buffer Velocities { int velocity_bits[]; };
layout(set=0,binding=2,std430) readonly buffer Occupancy { int cell[]; };
layout(set=0,binding=3,std430) readonly buffer Inventory { int meta[]; };
layout(set=0,binding=4,std430) readonly buffer Materials { int kind[]; };
layout(set=0,binding=5,std430) readonly buffer Interaction { int actor[]; };
layout(set=0,binding=6,std430) readonly buffer Elements { int stats[]; };
layout(set=0,binding=7,std430) readonly buffer Draw { int visible_count; };
layout(set=0,binding=8,std430) readonly buffer Requests { int request[]; };
layout(set=0,binding=9,std430) writeonly buffer Results { int result[]; };
layout(push_constant,std430) uniform Params {
    ivec4 shape; // dimensions, particle query flag
    ivec4 words; // interaction, inventory, elements, number of queries
} pc;
#define GRID_SIZE pc.shape.xyz
#define RESIDENT_MOTION
#define MOTION_READBACK
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"

void main() {
    int i = int(gl_GlobalInvocationID.x);
    if (pc.shape.w != 0) {
        if (i >= pc.words.w) return;
        int id = request[i], out_at = 6*i;
        if (id < 0 || id >= meta[0]) {
            result[out_at] = 0; // zero extent marks an invalid ID, distinct from a hidden donor
            return;
        }
        result[out_at] = grain_extent(uint(kind[id]));
        result[out_at+1] = pos[id];
        result[out_at+2] = kind[id];
        for (int axis=0; axis<3; ++axis) result[out_at+3+axis] = velocity_bits[motion_index(id,axis)];
        return;
    }

    // Publish one contiguous packet after the last substep, including the
    // post-contact inventory and the draw count produced by this same step.
    int inventory_at = pc.words.x;
    int stats_at = inventory_at + pc.words.y;
    int draw_at = stats_at + pc.words.z;
    if (i < inventory_at) result[i] = actor[i];
    else if (i < stats_at) result[i] = meta[i-inventory_at];
    else if (i < draw_at) result[i] = stats[i-stats_at];
    else if (i == draw_at) result[i] = visible_count;
    else if (i == draw_at+1) result[i] = paged_storage() ? cell[7] : 0;

    if (i >= pc.words.w) return;
    int p = request[i], token = 0;
    if (p >= 0 && p < GRID_SIZE.x*GRID_SIZE.y*GRID_SIZE.z) token = read_cell(p);
    result[draw_at+2+2*i] = token;
    result[draw_at+3+2*i] = token <= 0 ? -token : (token <= meta[0] ? kind[token-1] : 0);
}
