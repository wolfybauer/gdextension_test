@tool
class_name CutawaySurface3D
extends StaticBody3D
## One visual unit. Build separate entities for pieces that should fade independently.

const PROBE_LAYER := 1 << 18
const MATERIAL_SHADER_PATH := "res://gde_test/assets/cutaway/map_cutaway.gdshader"

## Fraction of pixels kept when the surface fades. Zero hides it and one keeps it opaque.
@export_range(0, 1, 0.01) var remaining_coverage := 0.0
## Auto treats thin horizontal geometry as a floor. Wall uses camera probes and Floor also participates in overhead story cutaways.
@export_enum("Auto", "Wall", "Floor") var role := 0
# The controller rebuilds its floor graph when a map is loaded or unloaded.
static var layout_version := 0
var bounds := AABB()
var visuals: Array[MeshInstance3D] = []
var is_floor := false

func _func_godot_apply_properties(properties: Dictionary) -> void:
	remaining_coverage = clampf(float(properties.get("remaining_coverage", 0.0)), 0, 1)
	if bool(properties.get("visual_only", false)):
		collision_layer = 0
	match properties.get("classname"):
		"fade_wall": role = 1
		"fade_floor": role = 2

func _ready() -> void:
	if Engine.is_editor_hint():
		return
	collision_layer |= PROBE_LAYER
	var shader := load(MATERIAL_SHADER_PATH) as Shader
	add_to_group("cutaway_surface")
	layout_version += 1
	for child in find_children("*", "MeshInstance3D", true, false):
		var visual := child as MeshInstance3D
		if not visual.mesh:
			continue
		var box := visual.global_transform * visual.get_aabb()
		bounds = box if visuals.is_empty() else bounds.merge(box)
		visuals.append(visual)
		for i in visual.mesh.get_surface_count():
			var original := visual.get_active_material(i) as BaseMaterial3D
			if not original:
				continue
			var material := ShaderMaterial.new()
			material.shader = shader
			material.set_shader_parameter("albedo_color", original.albedo_color)
			material.set_shader_parameter("roughness", original.roughness)
			material.set_shader_parameter("use_texture", original.albedo_texture != null)
			if original.albedo_texture:
				material.set_shader_parameter("albedo_texture", original.albedo_texture)
			visual.set_surface_override_material(i, material)
	is_floor = role == 2 or (role == 0 and bounds.size.y < minf(bounds.size.x, bounds.size.z))

func set_coverage(value: float) -> void:
	for visual in visuals:
		visual.set_instance_shader_parameter("cutaway_coverage", value)

func _exit_tree() -> void:
	if not Engine.is_editor_hint():
		layout_version += 1
