shader_type spatial;
render_mode diffuse_burley, specular_schlick_ggx;

uniform highp usampler2D cells : filter_nearest, repeat_disable;
uniform ivec3 grid_size;
uniform float cell_size;
uniform int texture_width;
uniform int batch_size;
uniform float interpolation : hint_range(0,1) = 1.0;
varying flat vec3 tint;
varying flat float finish;

vec3 center(uint p) {
    uint row=p/uint(grid_size.x);
    return (vec3(float(p%uint(grid_size.x)),float(row/uint(grid_size.z)),float(row%uint(grid_size.z)))+0.5)*cell_size;
}
void vertex() {
    int slot=INSTANCE_ID*batch_size+int(round(UV2.x));
    uvec4 v=texelFetch(cells,ivec2(slot%texture_width,slot/texture_width),0);
    uint a=v.x|(v.y<<16u), b=v.z|(v.w<<16u), material=a>>28u;
    uint id_shade=b>>28u;
    uint mask=0x0fffffffu;
    if(grid_size.x*grid_size.y*grid_size.z>=0x10000000) {
        mask=0x3fffffffu;
        material=(a>>30u)|((b>>30u)<<2u);
        id_shade=6u;
    }
    float shade=0.92+float(id_shade)*0.011;
    vec3 point=mix(center(b&mask),center(a&mask),interpolation);
    float size=material==6u ? 2.15 : (material==1u ? 0.987 : 1.001);
    VERTEX=material==0u ? vec3(0.0) : point+VERTEX*cell_size*size;
    finish=0.88;
    if(material==1u) tint=vec3(0.51,0.32,0.16)*shade;
    else if(material==2u) {
        float crest=0.5+0.5*sin(point.x*9.0+sin(point.z*5.0)+point.z*3.0);
        float top=step(0.7,NORMAL.y);
        tint=mix(vec3(0.023,0.18,0.18),vec3(0.055,0.285,0.235),top*(0.55+0.35*crest));
        finish=0.34;
    }
    else if(material==3u || material==8u) tint=vec3(0.36,0.28,0.24)*shade;
    else if(material==4u || material==7u) tint=vec3(0.38,0.15,0.055)*shade;
    else if(material==5u || material==9u) { tint=vec3(0.34,0.72,0.82)*shade; finish=0.26; }
    else tint=vec3(0.70,0.30,0.038)*shade;
}
void fragment() {
    ALBEDO=tint; ROUGHNESS=finish;
}
