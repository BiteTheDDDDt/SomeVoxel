shader_type spatial;
render_mode diffuse_burley, specular_schlick_ggx;

uniform highp usampler2D cells : filter_nearest, repeat_disable;
uniform ivec3 grid_size;
uniform float cell_size;
uniform int texture_shift;
uniform ivec4 corner_codes;
uniform int batch_size;
uniform float interpolation : hint_range(0,1) = 1.0;
uniform vec3 stone_tint = vec3(0.36,0.28,0.24);
uniform vec3 water_side = vec3(0.023,0.18,0.18);
uniform vec3 water_top = vec3(0.055,0.285,0.235);
uniform float course_height = 0.0;
varying vec3 masonry_position;
varying flat vec3 tint;
varying flat float finish;

vec3 grid_center(uint p) {
    if (grid_size.x<=2048 && grid_size.z<=2048 && grid_size.y<=1024)
        return vec3(float(p&2047u),float(p>>22u),float((p>>11u)&2047u))+0.5;
    uint row=p/uint(grid_size.x);
    return vec3(float(p%uint(grid_size.x)),float(row/uint(grid_size.z)),float(row%uint(grid_size.z)))+0.5;
}
void vertex() {
    uvec4 header=texelFetch(cells,ivec2(0),0);
    int cube_batches=int(header.x|(header.y<<16u));
    bool single=INSTANCE_ID>=cube_batches;
    int quad=VERTEX_ID>>2;
    int slot=single ? int(header.z|(header.w<<16u))-((INSTANCE_ID-cube_batches)*batch_size*3+quad)
                    : 1+INSTANCE_ID*batch_size+quad/3;
    uvec4 v=texelFetch(cells,ivec2(slot&((1<<texture_shift)-1),slot>>texture_shift),0);
    uint a=v.x|(v.y<<16u), b=v.z|(v.w<<16u), material=b&63u;
    uint id_shade=(b>>6u)&15u;
    float shade=0.92+float(id_shade)*0.011;
    float extent=material>=18u && material<=20u ? float(2u<<(material-18u)) :
        (material>=22u && material<=24u ? float(2u<<(material-22u)) : 1.0);
    vec3 cell_position=grid_center(a);
    bool masked=(b&0x80000000u)!=0u;
    if(!single && interpolation!=1.0) {
        vec3 previous_offset=masked ?
            vec3(float((b>>10u)&31u),float((b>>15u)&31u),float((b>>20u)&31u))-vec3(15.0) :
            vec3(float((b>>10u)&127u),float((b>>17u)&127u),float((b>>24u)&127u))-vec3(63.0);
        cell_position+=previous_offset*(1.0-interpolation);
    }
    cell_position+=vec3((extent-1.0)*0.5);
    vec3 point=cell_position*cell_size;
    float size=material==6u ? 2.15 : (material==1u || extent>1.0 ? 0.987 : 1.001)*extent;
    // At most one face of each opposing pair is front-facing. Rotate the
    // positive face by 180 degrees when needed, preserving triangle winding.
    uint side=single ? (b>>10u)&3u : uint(quad%3);
    if(single) {
        uint corner=uint(corner_codes[VERTEX_ID&3])>>(3u*side);
        VERTEX=vec3(float(corner&1u),float((corner>>1u)&1u),float((corner>>2u)&1u))-vec3(0.5);
    }
    vec3 axis=side==0u ? vec3(1.,0.,0.) : (side==1u ? vec3(0.,1.,0.) : vec3(0.,0.,1.));
    NORMAL=axis;
    vec4 center_view=MODELVIEW_MATRIX*vec4(point,1.0);
    vec3 eye = PROJECTION_MATRIX[3][3] == 0.0 ? -center_view.xyz : vec3(0.0,0.0,1.0);
    bool flip=dot(MODELVIEW_NORMAL_MATRIX * axis, eye) < 0.0;
    if (flip) {
        VERTEX *= vec3(1.0)-2.0*(axis+axis.zxy);
        NORMAL = -axis;
    }
    if(masked && interpolation==1.0) {
        uint bit=25u+uint(quad%3)+(flip?3u:0u);
        // Reverse-Z near plane. Preserve the face if a neighbour can be clipped.
        float scale=length(vec3(MODELVIEW_MATRIX[0].z,MODELVIEW_MATRIX[1].z,MODELVIEW_MATRIX[2].z));
        vec4 front=PROJECTION_MATRIX*(center_view+vec4(0.,0.,3.*cell_size*scale,0.));
        if(((b>>bit)&1u)!=0u && front.z<front.w)material=0u;
    }
    // Shared water and stone corners must round to the same world position.
    // Add integer grid offsets before scaling to avoid subpixel depth ties.
    if(material==2u || material==3u) VERTEX=(cell_position+VERTEX)*cell_size;
    else VERTEX=material==0u ? vec3(0.0) : point+VERTEX*cell_size*size;
    finish=0.88;
    masonry_position=(material==3u && course_height>0.) ? VERTEX : vec3(-1.);
    if(material==1u || extent>1.0) tint=mix(vec3(0.51,0.32,0.16),vec3(0.39,0.23,0.12),min((extent-1.0)/8.0,1.0))*shade;
    else if(material==2u) {
        float crest=0.5+0.5*sin(point.x*9.0+sin(point.z*5.0)+point.z*3.0);
        float top=step(0.7,NORMAL.y);
        tint=mix(water_side,water_top,top*(0.55+0.35*crest));
        finish=0.34;
    }
    else if(material==3u || material==8u) tint=stone_tint*shade;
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
    if(course_height>0. && masonry_position.y>=0.) {
        float row=masonry_position.y/course_height;
        float column=(masonry_position.z+masonry_position.x)/(course_height*2.25)+.5*mod(floor(row),2.);
        vec2 edge=abs(fract(vec2(row,column)+.5)-.5)*vec2(1.,2.25);
        float tone=fract(52.982*fract(dot(floor(vec2(row,column)),vec2(.06711,.00584))));
        float seam=min(edge.x,edge.y);
        ALBEDO=mix(vec3(.35,.314,.26),tint*(.76+.44*tone),smoothstep(.019,.043,seam));
    }
}
