shader_type spatial;
render_mode skip_vertex_transform, cull_back, diffuse_burley, specular_schlick_ggx;

uniform sampler2D grain_state : filter_nearest, repeat_disable;
uniform sampler2D grain_palette : filter_nearest, repeat_disable;
uniform ivec3 grid_shift;
uniform float cell_size;
uniform float interpolation;

varying vec3 albedo;

ivec3 decode_flat_cell(int index, int nx, int nz) {
	int line = index / nx;
	return ivec3(index % nx, line / nz, line % nz);
}

void vertex() {
	int width = textureSize(grain_state, 0).x;
	vec4 grain = texelFetch(grain_state, ivec2(INSTANCE_ID % width, INSTANCE_ID / width), 0);
	ivec3 encoded = ivec3(grain.xyz);
	int color_index = int(grain.w);
	int style = color_index >> 8;
	int extent = 1 << (style & 3);
	vec3 previous, current;
	if (grid_shift.x < 0) {
		int to_cell = (encoded.x << 8) | (encoded.z & 255);
		int from_cell = (encoded.y << 8) | (encoded.z >> 8);
		current = vec3(decode_flat_cell(to_cell, -grid_shift.x, grid_shift.z));
		previous = vec3(decode_flat_cell(from_cell, -grid_shift.x, grid_shift.z));
	} else {
		previous = vec3(encoded >> grid_shift);
		current = vec3(encoded & ((ivec3(1) << grid_shift) - ivec3(1)));
	}
	vec3 center = (mix(previous, current, interpolation) + vec3(float(extent) * 0.5)) * cell_size;
	float size = float(extent) * cell_size * (extent == 1 ? 0.974 : 0.98);
	// The batch is anchored at the voxel world's origin. Its instance slots
	// identify texels, while the texture holds all positions and sizes.
	VERTEX = (VIEW_MATRIX * vec4(center + VERTEX * size, 1.0)).xyz;
	NORMAL = mat3(VIEW_MATRIX) * NORMAL;
	albedo = texelFetch(grain_palette, ivec2(color_index & 255, style), 0).rgb;
}

void fragment() {
	ALBEDO = albedo;
	ROUGHNESS = 0.9;
}
