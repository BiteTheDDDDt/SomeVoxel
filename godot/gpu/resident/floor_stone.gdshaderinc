uniform highp sampler2D cuts: filter_nearest, repeat_disable;
uniform ivec3 dimensions;
uniform float pitch;

// The lowest bit belongs to immutable bedrock in the physics mask.
// In the display texture the first cut sets it for the whole slab.
bool floor_is_cut(){
    return (uint(round(texelFetch(cuts,ivec2(0),0).r*255.))&1u)!=0u;
}
vec3 stone_color(vec3 world){
    float block=fract(sin(dot(floor(world/.18+.001),vec3(23.7,83.4,53.2)))*7531.391);
    float grain=fract(sin(dot(floor(world*89.),vec3(13.8,43.8,135.7)))*4361.23);
    float stratum=sin(world.x*.9+world.z*1.7+sin(world.x*2.7))*.5+.5;
    return mix(vec3(.11,.132,.127),vec3(.27,.23,.16),stratum*.32+block*.21+smoothstep(.18,.65,world.y)*.43)*(.87+grain*.24);
}
