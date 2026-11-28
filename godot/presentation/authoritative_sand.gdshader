shader_type spatial;
render_mode skip_vertex_transform, cull_back, diffuse_burley, specular_schlick_ggx;
uniform highp sampler2D endpoints : filter_nearest, repeat_disable;
uniform sampler2D grain_palette : filter_nearest, repeat_disable;
uniform ivec3 grid_size;
uniform float cell_size;
uniform float interpolation = 1.0;
uniform int batch_size;
varying vec3 albedo;

ivec3 decode_cell(uint p) {
    uint row=p/uint(grid_size.x);
    return ivec3(int(p%uint(grid_size.x)),int(row/uint(grid_size.z)),int(row%uint(grid_size.z)));
}
void vertex() {
    int slot=INSTANCE_ID*batch_size+int(round(UV2.x));
    int width=textureSize(endpoints,0).x;
    uvec4 data=uvec4(texelFetch(endpoints,ivec2(slot%width,slot/width),0));
    uint color=data.w==0u ? 0u : data.w-1u;
    int style=int(color>>8u), extent=1<<(style&3);
    vec3 current=vec3(decode_cell((data.x<<8u)|(data.z&255u)));
    vec3 previous=vec3(decode_cell((data.y<<8u)|(data.z>>8u)));
    vec3 center=(mix(previous,current,interpolation)+vec3(float(extent)*0.5))*cell_size;
    float size=float(extent)*cell_size*(extent==1 ? 0.974 : 0.98);
    VERTEX=(VIEW_MATRIX*vec4(data.w==0u ? vec3(0.0) : center+VERTEX*size,1.0)).xyz;
    NORMAL=mat3(VIEW_MATRIX)*NORMAL;
    albedo=texelFetch(grain_palette,ivec2(int(color&255u),style),0).rgb;
}
void fragment() { ALBEDO=albedo; ROUGHNESS=0.9; }
