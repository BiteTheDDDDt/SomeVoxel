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
    if (grid_size.x<=2048 && grid_size.z<=2048 && grid_size.y<=1024)
        return (vec3(float(p&2047u),float(p>>22u),float((p>>11u)&2047u))+0.5)*cell_size;
    uint row=p/uint(grid_size.x);
    return (vec3(float(p%uint(grid_size.x)),float(row/uint(grid_size.z)),float(row%uint(grid_size.z)))+0.5)*cell_size;
}
void vertex() {
    int slot=INSTANCE_ID*batch_size+int(round(UV2.x));
    uvec4 v=texelFetch(cells,ivec2(slot%texture_width,slot/texture_width),0);
    uint a=v.x|(v.y<<16u), b=v.z|(v.w<<16u), material=b&63u;
    uint id_shade=(b>>6u)&15u;
    vec3 previous_offset=vec3(float((b>>10u)&127u),float((b>>17u)&127u),float((b>>24u)&127u))-vec3(63.0);
    float shade=0.92+float(id_shade)*0.011;
    float extent=material>=18u && material<=20u ? float(2u<<(material-18u)) :
        (material>=22u && material<=24u ? float(2u<<(material-22u)) : 1.0);
    vec3 point=center(a)+(previous_offset*(1.0-interpolation)+vec3((extent-1.0)*0.5))*cell_size;
    float size=material==6u ? 2.15 : (material==1u || extent>1.0 ? 0.987 : 1.001)*extent;
    // At most one face of each opposing pair is front-facing. Rotate the
    // positive face by 180 degrees when needed, preserving triangle winding.
    // Snap the compressed mesh normal to an exact axis to keep edges closed.
    vec3 axis = round(NORMAL);
    vec3 eye = PROJECTION_MATRIX[3][3] == 0.0 ? -(MODELVIEW_MATRIX * vec4(point, 1.0)).xyz : vec3(0.0,0.0,1.0);
    if (dot(MODELVIEW_NORMAL_MATRIX * axis, eye) < 0.0) {
        VERTEX *= vec3(1.0)-2.0*(axis+axis.zxy);
        NORMAL = -axis;
    }
    VERTEX=material==0u ? vec3(0.0) : point+VERTEX*cell_size*size;
    finish=0.88;
    if(material==1u || extent>1.0) tint=mix(vec3(0.51,0.32,0.16),vec3(0.39,0.23,0.12),min((extent-1.0)/8.0,1.0))*shade;
    else if(material==2u) {
        float crest=0.5+0.5*sin(point.x*9.0+sin(point.z*5.0)+point.z*3.0);
        float top=step(0.7,NORMAL.y);
        tint=mix(vec3(0.023,0.18,0.18),vec3(0.055,0.285,0.235),top*(0.55+0.35*crest));
        finish=0.34;
    }
    else if(material==3u || material==8u) tint=vec3(0.36,0.28,0.24)*shade;
    else if(material==4u || material==7u) tint=vec3(0.38,0.15,0.055)*shade;
    else if(material==5u || material==9u) { tint=vec3(0.34,0.72,0.82)*shade; finish=0.26; }
    else if(material==11u || material==15u) tint=(material==11u?vec3(.18,.36,.11):vec3(.08,.25,.07))*shade;
    else if(material==12u || material==17u) tint=(material==12u?vec3(.28,.26,.24):vec3(.075,.050,.041))*shade;
    else if(material==13u) tint=vec3(.68,.75,.78)*shade;
    else if(material==14u) tint=vec3(1.0,.18,.025)*shade;
    else if(material==16u) tint=vec3(.17,.105,.065)*shade;
    else tint=vec3(0.70,0.30,0.038)*shade;
}
void fragment() {
    ALBEDO=tint; ROUGHNESS=finish;
}
