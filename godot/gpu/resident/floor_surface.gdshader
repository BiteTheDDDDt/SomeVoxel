shader_type spatial;
render_mode cull_disabled;
#include "floor_stone.gdshaderinc"
varying vec3 entry;
varying vec3 eye;
varying flat mat4 from_local;
void vertex(){
    vec3 half_size=vec3(dimensions)*pitch*.5;
    entry=VERTEX+half_size;
    eye=(inverse(MODEL_MATRIX)*vec4(CAMERA_POSITION_WORLD,1.)).xyz+half_size;
    from_local=MODEL_MATRIX;
    // Keep the ray path for a camera inside the slab, even if still solid.
    bool cut=floor_is_cut();
    if(!cut && any(greaterThan(abs(eye-half_size),half_size)))VERTEX=vec3(0.);
}
void fragment(){
    vec3 direction=normalize(entry-eye);
    vec3 safe=mix(vec3(1e-8),direction,greaterThan(abs(direction),vec3(1e-8)));
    vec3 low=-eye/safe,high=(vec3(dimensions)*pitch-eye)/safe;
    vec3 near_plane=min(low,high),far_plane=max(low,high);
    float enter=max(0.,max(near_plane.x,max(near_plane.y,near_plane.z)));
    float finish=min(far_plane.x,min(far_plane.y,far_plane.z));
    float t=enter+pitch*.0001;
    ivec3 at=clamp(ivec3(floor((eye+direction*t)/pitch)),ivec3(0),dimensions-1);
    ivec3 step_dir=ivec3(sign(direction));
    vec3 edge=(vec3(at)+max(vec3(step_dir),vec3(0.)))*pitch;
    vec3 next=(edge-eye)/safe,delta=vec3(pitch)/abs(safe);
    for(int a=0;a<3;a++)if(step_dir[a]==0)next[a]=1e20;
    int face=near_plane.x>=near_plane.y&&near_plane.x>=near_plane.z?0:(near_plane.y>=near_plane.z?1:2);
    bool hit=false;
    // The untouched top or side costs one texture sample. DDA traverses
    // actual empty voxels when a ray enters an excavated patch.
    for(int count=0;count<dimensions.x+dimensions.y+dimensions.z&&t<=finish+pitch*.001;count++){
        uvec4 bytes=uvec4(round(texelFetch(cuts,at.xz,0)*255.));
        uint mask=bytes.r|(bytes.g<<8u)|(bytes.b<<16u)|(bytes.a<<24u);
        // Layer zero is always solid, including the draw flag at (0,0).
        if(at.y==0||(mask&(1u<<uint(at.y)))==0u){hit=true;break;}
        face=next.x<=next.y&&next.x<=next.z?0:(next.y<=next.z?1:2);
        t=next[face];next[face]+=delta[face];at[face]+=step_dir[face];
        if(any(lessThan(at,ivec3(0)))||any(greaterThanEqual(at,dimensions)))break;
    }
    if(!hit)discard;
    vec3 local=eye+direction*t-vec3(dimensions)*pitch*.5;
    vec3 world=(from_local*vec4(local,1.)).xyz;
    vec4 view=VIEW_MATRIX*vec4(world,1.),clip=PROJECTION_MATRIX*view;
    DEPTH=clip.z/clip.w;
    LIGHT_VERTEX=view.xyz;
    vec3 normal=vec3(0.);normal[face]=-float(step_dir[face]);
    NORMAL=normalize(mat3(VIEW_MATRIX)*mat3(from_local)*normal);
    ALBEDO=stone_color(world);
    ROUGHNESS=.93;
}
