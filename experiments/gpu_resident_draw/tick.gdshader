shader_type canvas_item;
render_mode unshaded;

uniform highp usampler2D cells : filter_nearest, repeat_disable;
uniform ivec2 last_texel;

void fragment() {
	uint tick = texelFetch(cells, last_texel, 0).r;
	uint bit = uint(clamp(int(UV.x * 8.0), 0, 7));
	float value = float((tick >> bit) & 1u);
	COLOR = vec4(vec3(value), 1.0);
}
