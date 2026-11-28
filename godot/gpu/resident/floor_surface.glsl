#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Occupancy {int cell[];};
layout(rgba8,set=0,binding=1) uniform writeonly image2D cuts;
layout(push_constant,std430) uniform P {ivec4 shape;} pc;
void main(){
    int i=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*128u);
    int n=cell.length(),dirty=cell[n-2],area=pc.shape.x*pc.shape.z;
    if(pc.shape.w==1){if(i==0)cell[n-2]=0;return;}
    const int queue=4096;
    int mask=n-2-queue-area;
    int count=dirty>queue?area:dirty;
    int stride=int(gl_NumWorkGroups.x*gl_NumWorkGroups.y*gl_WorkGroupSize.x);
    for(;i<count;i+=stride){
        int col=dirty>queue?i:cell[mask+area+i];
        uint bits=uint(cell[mask+col]);
        imageStore(cuts,ivec2(col%pc.shape.x,col/pc.shape.x),vec4(uvec4(bits,bits>>8u,bits>>16u,bits>>24u)&uvec4(255u))/255.);
    }
}
