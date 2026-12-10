shader_type spatial;

uniform sampler2D albedo_texture : source_color, filter_linear_mipmap, repeat_enable;
uniform vec4 albedo_color : source_color = vec4(1.0);
instance uniform float cutaway_coverage : hint_range(0.0, 1.0) = 1.0;
uniform bool use_texture = false;
uniform float roughness : hint_range(0.0, 1.0) = 0.85;

void fragment() {
	// Screen-space dither keeps the geometry in the opaque depth pass.
	float threshold = fract(52.9829189 * fract(dot(FRAGCOORD.xy, vec2(0.06711056, 0.00583715))));
	if (cutaway_coverage <= threshold) {
		discard;
	}
	ALBEDO = albedo_color.rgb * (use_texture ? texture(albedo_texture, UV).rgb : vec3(1.0));
	ROUGHNESS = roughness;
}
