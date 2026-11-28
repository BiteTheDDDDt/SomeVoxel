#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Materials { uint kind[]; };
layout(push_constant,std430) uniform Box { ivec4 lo_kind; ivec4 size_base; ivec4 world; } b;
void main() {
    int i=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    ivec3 d=b.size_base.xyz;
    if (i>=d.x*d.y*d.z) return;
    int row=i/d.x;
    ivec3 q=b.lo_kind.xyz+ivec3(i%d.x,row/d.z,row%d.z);
    int id=b.size_base.w+i;
    pos[id]=q.x+b.world.x*(q.z+b.world.z*q.y);
    kind[id]=uint(b.lo_kind.w);
}
