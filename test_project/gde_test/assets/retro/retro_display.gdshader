shader_type canvas_item;
render_mode unshaded, blend_disabled;

uniform sampler2D screen_texture : hint_screen_texture, repeat_disable, filter_nearest;
uniform int pixel_size = 3;
uniform int color_levels = 16;
uniform float dither_strength = 0.45;

void fragment() {
	vec2 resolution = 1.0 / SCREEN_PIXEL_SIZE;
	float block_size = float(pixel_size);
	vec2 cell = floor(SCREEN_UV * resolution / block_size);
	// Sample once per block, including partial blocks along resized viewport edges.
	vec2 sample_pixel = min((cell + 0.5) * block_size, resolution - 0.5);
	vec3 color = texture(screen_texture, sample_pixel * SCREEN_PIXEL_SIZE).rgb;

	// The ordered pattern stays aligned to the coarse pixel grid.
	vec2 parity = mod(cell, 2.0);
	float bayer = 2.0 * mod(parity.x + parity.y, 2.0) + parity.y;
	float threshold = (bayer + 0.5) / 4.0 - 0.5;
	float steps = float(color_levels - 1);
	color = floor(color * steps + 0.5 + threshold * dither_strength) / steps;
	COLOR = vec4(clamp(color, 0.0, 1.0), 1.0);
}
