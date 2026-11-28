#[compute]
#version 450

layout(local_size_x=64) in;
layout(set=0,binding=0,std430) buffer Occupancy { int cell[]; };
layout(push_constant,std430) uniform Pass { ivec4 control; } pc;

// Runs between physics steps; no solver can reserve a page during this pass.
// The directory is authoritative even if deleting a tag opens a hash-chain hole.
void main() {
    uint index = gl_GlobalInvocationID.x;
    if (pc.control.x != 0) {
        if (index == 0u) cell[7] = 0;
        return;
    }
    if (cell[7] == 0) return;
    if (index >= uint(cell[6])) return;
    int tag = cell[cell[3] + index];
    if (tag == 0) return;
    int page = cell[5] + int(index);
    int begin = cell[4] + page * 512;
    for (int offset = 0; offset < 512; ++offset) {
        if (cell[begin + offset] != 0) return;
    }
    cell[8 + tag - 1] = 0;
    cell[cell[3] + index] = 0;
}
