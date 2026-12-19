extends CanvasLayer

## Applies the retro effect to the scene beneath this canvas layer.
@export var enabled := true:
	set(value):
		enabled = value
		if is_node_ready():
			visible = value

## Width and height of each coarse pixel in viewport pixels. One uses full resolution.
@export_range(1, 12, 1, "suffix:px") var pixel_size := 3:
	set(value):
		pixel_size = clampi(value, 1, 12)
		_update_material()

## Number of brightness levels per RGB channel. Lower values make color bands more pronounced.
@export_range(2, 64, 1) var color_levels := 16:
	set(value):
		color_levels = clampi(value, 2, 64)
		_update_material()

## Strength of the ordered dither between color levels. Zero gives clean color bands.
@export_range(0.0, 1.0, 0.01) var dither_strength := 0.45:
	set(value):
		dither_strength = clampf(value, 0.0, 1.0)
		_update_material()

@onready var effect_material := $Screen.material as ShaderMaterial

func _ready() -> void:
	visible = enabled
	_update_material()

func _update_material() -> void:
	if effect_material:
		effect_material.set_shader_parameter("pixel_size", pixel_size)
		effect_material.set_shader_parameter("color_levels", color_levels)
		effect_material.set_shader_parameter("dither_strength", dither_strength)
