#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Occupancy {int cell[];};
layout(rgba8,set=0,binding=1) uniform writeonly image2D cuts;
layout(push_constant,std430) uniform P {ivec4 shape;} pc;
void write_column(int col,uint bits){
    imageStore(cuts,ivec2(col%pc.shape.x,col/pc.shape.x),vec4(uvec4(bits,bits>>8u,bits>>16u,bits>>24u)&uvec4(255u))/255.);
}
void main(){
    int i=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*128u);
    int n=cell.length(),area=pc.shape.x*pc.shape.z;
    if(pc.shape.w==1){if(i==0)cell[n-2]=0;return;}
    const int queue=4096;
    int mask=n-2-queue-area;
    int dirty=cell[n-2];
    int count=dirty>queue?area:dirty;
    // The immutable bedrock bit of texel (0,0) selects the cut surface
    // from the first real excavation onwards. Never change the physics mask.
    if(i==0 && dirty>0)write_column(0,uint(cell[mask])|1u);
    int stride=int(gl_NumWorkGroups.x*gl_NumWorkGroups.y*gl_WorkGroupSize.x);
    for(;i<count;i+=stride){
        int col=dirty>queue?i:cell[mask+area+i];
        if(col!=0)write_column(col,uint(cell[mask+col]));
    }
}
