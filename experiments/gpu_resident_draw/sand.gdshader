shader_type spatial;
render_mode unshaded, shadows_disabled;

uniform highp usampler2D cells : filter_nearest, repeat_disable;
uniform int draw_count;
uniform ivec3 crop_shape;
uniform ivec3 crop_origin;
varying flat vec3 tint;

vec3 location(uint i) {
    uint row = i / uint(crop_shape.x);
    return vec3(ivec3(int(i % uint(crop_shape.x)), int(row / uint(crop_shape.z)), int(row % uint(crop_shape.z))) + crop_origin) * 0.01;
}

void vertex() {
    int id = INSTANCE_ID * 2048 + VERTEX_ID;
    ivec2 coord = ivec2(id % 2048, id / 2048);
    uvec4 packed_cell = texelFetch(cells, coord, 0);
    uint p = packed_cell.x | (packed_cell.y << 16u);
    uint q = packed_cell.z | (packed_cell.w << 16u);
    VERTEX = (id < draw_count) ? mix(location(q), location(p), 0.75) : vec3(10000.0);
    float shade = 0.45 + 0.45 * clamp(VERTEX.y / 1.4, 0.0, 1.0);
    tint = (p == q ? vec3(0.80, 0.54, 0.23) : vec3(1.0, 0.84, 0.37)) * shade;
    POINT_SIZE = 1.0;
}

void fragment() {
    ALBEDO = tint;
}
