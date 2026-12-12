shader_type spatial;
render_mode cull_disabled;
#include "floor_stone.gdshaderinc"
varying vec3 world;
void vertex(){
    vec3 half_size=vec3(dimensions)*pitch*.5;
    vec3 eye=(inverse(MODEL_MATRIX)*vec4(CAMERA_POSITION_WORLD,1.)).xyz+half_size;
    bool cut=floor_is_cut();
    if(cut || all(lessThanEqual(abs(eye-half_size),half_size)))VERTEX=vec3(0.);
    world=(MODEL_MATRIX*vec4(VERTEX,1.)).xyz;
    NORMAL=round(NORMAL);
}
// Same stone as floor_surface, with native box depth and no fragment DDA.
void fragment(){
    ALBEDO=stone_color(world);
    ROUGHNESS=.93;
}
