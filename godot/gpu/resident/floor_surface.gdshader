shader_type spatial;
render_mode cull_disabled;
uniform highp sampler2D cuts: filter_nearest, repeat_disable;
uniform ivec3 dimensions;
uniform float pitch;
varying vec3 entry;
varying vec3 eye;
varying flat mat4 from_local;
void vertex(){
    vec3 half_size=vec3(dimensions)*pitch*.5;
    entry=VERTEX+half_size;
    eye=(inverse(MODEL_MATRIX)*vec4(CAMERA_POSITION_WORLD,1.)).xyz+half_size;
    from_local=MODEL_MATRIX;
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
        if((mask&(1u<<uint(at.y)))==0u){hit=true;break;}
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
    float block=fract(sin(dot(floor(world/.18+.001),vec3(23.7,83.4,53.2)))*7531.391);
    float grain=fract(sin(dot(floor(world*89.),vec3(13.8,43.8,135.7)))*4361.23);
    float stratum=sin(world.x*.9+world.z*1.7+sin(world.x*2.7))*.5+.5;
    ALBEDO=mix(vec3(.11,.132,.127),vec3(.27,.23,.16),stratum*.32+block*.21+smoothstep(.18,.65,world.y)*.43)*(.87+grain*.24);
    ROUGHNESS=.93;
}
