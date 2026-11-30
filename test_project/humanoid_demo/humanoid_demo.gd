extends Node3D

const Models = preload("character_models.gd")

const ENEMY_SCENE = preload("enemies/enemy.tscn")
const MAX_ENEMIES := 8
const Loadout = preload("res://gde_test/assets/humanoid/equipment/weapon_loadout.gd")
const MODELS = Models.MODELS
const Interactions = preload("courtyard_interactions.gd")
const Yard = preload("courtyard_props.gd")
const LEVEL_SCENES := [
	"res://humanoid_demo/humanoid_demo.tscn",
	"res://humanoid_demo/level_solstice.tscn",
	"res://humanoid_demo/level_wicked_night.tscn",
	"res://humanoid_demo/level_mechanics_workshop.tscn",
	"res://humanoid_demo/level_torture_pit.tscn",
	"res://humanoid_demo/level_ghost_quarter.tscn",
	"res://humanoid_demo/level_the_outlands.tscn",
]
const MAP_CUTAWAY_SHADER = preload("res://trenchbroom/map_cutaway.gdshader")
const CAMERA_ZOOM_STEP := 1.15
const CAMERA_MIN_SIZE := 3.0
const CAMERA_MAX_SIZE := 32.0
const MAP_CAMERA_HEIGHT := 0.95
const MAP_CAMERA_MIN_DISTANCE := 1.0
const MAP_CAMERA_MAX_DISTANCE := 32.0
const MAP_CAMERA_CLEARANCE := 0.25
const PSX_POOL := "res://humanoid_demo/psx_characters"

@export_range(1.0, 32.0, 0.1, "suffix:m") var imported_camera_distance := 7.0
@export var level_index := 0
@export var camera_outside_map := false
@export var near_camera_fade_enabled := true:
	set(value):
		near_camera_fade_enabled = value
		for material in camera_fade_materials:
			material.set_shader_parameter("camera_cutaway", value)
@export_range(0.0, 2.0, 0.05) var imported_ambient_energy := 0.75

@export_range(0.0, 3.0, 0.05) var enemy_aim_error_scale := 1.0:
	set(value):
		enemy_aim_error_scale = value
		_update_enemy_difficulty()
@export_range(0.25, 3.0, 0.05) var enemy_attack_interval_scale := 1.2:
	set(value):
		enemy_attack_interval_scale = value
		_update_enemy_difficulty()
@export_range(0.0, 2.0, 0.05, "suffix:s") var player_hit_recovery := 0.4:
	set(value):
		player_hit_recovery = value
		if is_node_ready():
			player.hit_recovery = value

@onready var imported_level := get_node_or_null("ImportedLevel") as Node3D
@onready var player: Humanoid3D = $Player
@onready var rig = player.rig
@onready var camera: Camera3D = $Player/Camera3D
@onready var fade_target: Marker3D = $Player/FadeTarget
@onready var spawn_transform: Transform3D = player.global_transform
@onready var controller: HumanoidController3D = player.controller
var model_index := 0
var throw_preview := false
var interactions: Interactions
var appearance_rng := RandomNumberGenerator.new()
var enemy_models: Array[String] = []
var yard: Yard
var last_damage := ""
var map_camera_distance := 7.0
var map_camera_side_extent := -INF
var camera_fade_materials: Array[ShaderMaterial] = []

func _ready() -> void:
	player.hit_recovery = player_hit_recovery
	player.loadout_changed.connect(_update_controls)
	player.damaged.connect(_on_player_damaged)
	player.defeated.connect(_on_player_defeated)
	if imported_level:
		var original := $Level
		remove_child(original)
		original.queue_free()
		_setup_imported_camera()
		_measure_map_extent(imported_level)
		_soften_map_cutaways(imported_level)
		var marker := get_tree().get_first_node_in_group("map_player_start") as Node3D
		if marker:
			spawn_transform.origin = marker.global_position - Vector3.UP * 0.5
			_place_player_at_spawn()
	else:
		yard = Yard.new()
		add_child(yard)
	controller.interaction_contact.connect(_interaction_contact)
	if yard:
		interactions = Interactions.new()
		add_child(interactions)
		interactions.ignition_requested.connect(yard.ignite_crates)
	_update_controls()
	_update_health()
	appearance_rng.randomize()
	_collect_models(PSX_POOL)
	if imported_level:
		var markers := get_tree().get_nodes_in_group("map_enemy_start")
		markers.sort_custom(func(a: Node3D, b: Node3D) -> bool:
			return a.global_position.distance_squared_to(spawn_transform.origin) < b.global_position.distance_squared_to(spawn_transform.origin))
		for marker in markers.slice(0, 3):
			_spawn_enemy(marker.global_position - Vector3.UP * 0.5)
	else:
		for pos in [Vector3(2.0, 0.05, -5.0), Vector3(6.2, 0.05, -5.8), Vector3(10.0, 0.05, -4.5)]:
			_spawn_enemy(pos)

func _update_controls() -> void:
	$Controls.text = "%s  •  %s  |  1 Pistol  2 Revolver  3 Shotgun  4 SMG  5 Knife  6 Bat  7 Grenade%s\nWASD Move  •  Arrows Aim  •  Space Attack  •  E Reload  •  Shift Jump  •  Tab Swap model  •  R Spawn enemy  •  Hold/release G Throw  •  F Interact  •  K Grip tuner  •  F9 Change level  •  Scroll Zoom" % [MODELS[model_index].name, Loadout.WEAPONS[player.weapon_index].name if player.weapon else "Unarmed", "  •  H Hazards" if yard else "  •  F10 Fade %s  •  F11 Camera %s" % ["On" if near_camera_fade_enabled else "Off", "Outside" if camera_outside_map else "Room"]]

func _update_health() -> void:
	$Health.text = "Health %d / %d%s" % [player.health, player.max_health, last_damage]

func _interaction_contact(clip: StringName) -> void:
	if interactions and clip != &"pickup0":
		interactions.contact(clip, player)

func _interact() -> void:
	if not player.pickup_nearby() and interactions:
		interactions.interact(player, controller)

func _collect_models(path: String) -> void:
	for entry in ResourceLoader.list_directory(path):
		if entry.ends_with("/"):
			_collect_models(path.path_join(entry.trim_suffix("/")))
		elif entry.ends_with(".fbx"):
			enemy_models.append(path.path_join(entry))

func _spawn_enemy(pos: Vector3) -> void:
	if enemy_models.is_empty() or $Enemies.get_child_count() >= MAX_ENEMIES:
		return
	var enemy := ENEMY_SCENE.instantiate()
	enemy.position = pos
	$Enemies.add_child(enemy)
	var model := load(enemy_models[appearance_rng.randi_range(0, enemy_models.size() - 1)]) as PackedScene
	if enemy.initialize(player, model, appearance_rng, player.take_hit, player.spawn_tracer):
		enemy.set_difficulty(enemy_aim_error_scale, enemy_attack_interval_scale)
	else:
		enemy.queue_free()

func _update_enemy_difficulty() -> void:
	if is_node_ready():
		for enemy in $Enemies.get_children():
			enemy.set_difficulty(enemy_aim_error_scale, enemy_attack_interval_scale)

func _on_player_damaged(_remaining: int, amount: int, cause: String) -> void:
	last_damage = "  •  %s −%d" % [cause, amount]
	_update_health()

func _on_player_defeated(duration: float) -> void:
	throw_preview = false
	get_tree().create_timer(maxf(duration, 1.0), false).timeout.connect(_respawn)

func _place_player_at_spawn() -> void:
	PhysicsServer3D.body_set_state(player.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, spawn_transform)
	player.global_transform = spawn_transform
	player.linear_velocity = Vector3.ZERO

func _respawn() -> void:
	_place_player_at_spawn()
	player.restore_health()
	last_damage = ""
	_update_health()

func _read_input() -> void:
	var right := camera.global_basis.x
	var ground_right := Vector2(right.x, right.z).normalized()
	var ground_down := Vector2(-ground_right.y, ground_right.x)
	var move := Input.get_vector("move_left", "move_right", "move_up", "move_down")
	var aim := Input.get_vector("ui_left", "ui_right", "ui_up", "ui_down")
	controller.set_input(
		ground_right * move.x + ground_down * move.y,
		ground_right * aim.x + ground_down * aim.y,
		Input.is_physical_key_pressed(KEY_SPACE) and not throw_preview)

func _setup_imported_camera() -> void:
	var atmosphere := Environment.new()
	atmosphere.background_mode = Environment.BG_COLOR
	atmosphere.background_color = Color(0.075, 0.09, 0.12)
	atmosphere.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	atmosphere.ambient_light_color = Color(0.92, 0.95, 1.0)
	atmosphere.ambient_light_energy = imported_ambient_energy
	camera.environment = atmosphere
	map_camera_distance = imported_camera_distance
	camera.position = Vector3.UP * MAP_CAMERA_HEIGHT + camera.basis.z * map_camera_distance

func _soften_map_cutaways(map: Node) -> void:
	var copies: Dictionary[Material, ShaderMaterial] = {}
	for child in map.find_children("*", "MeshInstance3D", true, false):
		var mesh := child as MeshInstance3D
		if mesh.mesh == null:
			continue
		for surface in mesh.mesh.get_surface_count():
			var material := mesh.get_active_material(surface)
			if material is ShaderMaterial and mesh.get_parent() is FadeWall3D:
				camera_fade_materials.append(material)
			elif material is BaseMaterial3D:
				if not copies.has(material):
					var copy := ShaderMaterial.new()
					copy.shader = MAP_CUTAWAY_SHADER
					copy.set_shader_parameter("albedo_color", material.albedo_color)
					copy.set_shader_parameter("roughness", material.roughness)
					copy.set_shader_parameter("use_texture", material.albedo_texture != null)
					if material.albedo_texture:
						copy.set_shader_parameter("albedo_texture", material.albedo_texture)
					copies[material] = copy
					camera_fade_materials.append(copy)
				mesh.set_surface_override_material(surface, copies[material])
	near_camera_fade_enabled = near_camera_fade_enabled

func _measure_map_extent(map: Node) -> void:
	var axis := camera.global_basis.z.normalized()
	for child in map.find_children("*", "MeshInstance3D", true, false):
		var instance := child as MeshInstance3D
		if instance.mesh == null:
			continue
		var bounds := instance.get_aabb()
		for corner in 8:
			var point := instance.to_global(bounds.get_endpoint(corner))
			map_camera_side_extent = maxf(map_camera_side_extent, point.dot(axis))

func _update_imported_camera(delta: float) -> void:
	var focus := player.to_global(Vector3.UP * MAP_CAMERA_HEIGHT)
	var axis := camera.global_basis.z.normalized()
	if camera_outside_map:
		# The near plane needs to clear the whole map, including the edges of the view.
		var clear_distance := map_camera_side_extent - focus.dot(axis) + camera.near + 2.0
		map_camera_distance = maxf(imported_camera_distance, clear_distance)
		camera.position = Vector3.UP * MAP_CAMERA_HEIGHT + camera.basis.z * map_camera_distance
		return
	var query := PhysicsRayQueryParameters3D.create(
		focus, focus + axis * imported_camera_distance, 1, [player.get_rid()])
	var hit := get_world_3d().direct_space_state.intersect_ray(query)
	var available := imported_camera_distance
	if not hit.is_empty():
		available = maxf(camera.near + 0.02, focus.distance_to(hit.position) - MAP_CAMERA_CLEARANCE)
	# Moving along the viewing axis preserves the orthographic framing and input directions.
	map_camera_distance = minf(available, move_toward(map_camera_distance, available, 10.0 * delta))
	camera.position = Vector3.UP * MAP_CAMERA_HEIGHT + camera.basis.z * map_camera_distance

func _physics_process(delta: float) -> void:
	if imported_level:
		_update_imported_camera(delta)
	var tree := get_tree()
	FadeWall3D.check_fade_walls(tree, fade_target, camera, 5.0, 5.0, 0.25)
	FadeFloor3D.check_fade_floors(tree, player, 2.0)
	FadeFloor3D.check_fade_objects(tree, player, 2.0)
	if player.health > 0 and player.global_position.y < -12.0:
		_respawn()
	if player.health > 0:
		_read_input()
	player.step(delta)
	player.preview_throw(throw_preview)

func _unhandled_input(event: InputEvent) -> void:
	if not event is InputEventMouseButton or not event.pressed or camera.projection != Camera3D.PROJECTION_ORTHOGONAL:
		return
	var factor: float
	match event.button_index:
		MOUSE_BUTTON_WHEEL_UP:
			factor = 1.0 / CAMERA_ZOOM_STEP
		MOUSE_BUTTON_WHEEL_DOWN:
			factor = CAMERA_ZOOM_STEP
		_:
			return
	if event.shift_pressed and imported_level:
		imported_camera_distance = clampf(imported_camera_distance * factor, MAP_CAMERA_MIN_DISTANCE, MAP_CAMERA_MAX_DISTANCE)
	else:
		camera.size = clampf(camera.size * factor, CAMERA_MIN_SIZE, CAMERA_MAX_SIZE)
	get_viewport().set_input_as_handled()

func _unhandled_key_input(event: InputEvent) -> void:
	if not event is InputEventKey or event.echo:
		return
	if event.pressed and event.physical_keycode == KEY_F11 and imported_level:
		camera_outside_map = not camera_outside_map
		_update_controls()
		return
	if event.pressed and event.physical_keycode == KEY_F10 and imported_level:
		near_camera_fade_enabled = not near_camera_fade_enabled
		_update_controls()
		return
	if event.pressed and event.physical_keycode == KEY_F9:
		get_tree().change_scene_to_file(LEVEL_SCENES[(level_index + 1) % LEVEL_SCENES.size()])
		return
	if event.pressed and event.physical_keycode == KEY_K:
		get_tree().change_scene_to_file("res://humanoid_demo/grip_tuner.tscn")
		return
	if event.pressed and event.physical_keycode == KEY_H and yard:
		yard.release_hazards()
		return
	if player.health <= 0:
		return
	if event.physical_keycode == KEY_G:
		if not event.pressed and throw_preview and player.weapon:
			_read_input()
			player.throw_held_item()
		throw_preview = event.pressed and player.weapon != null and not controller.is_throwing()
		return
	if not event.pressed:
		return
	if event.physical_keycode >= KEY_1 and event.physical_keycode <= KEY_7:
		player.equip_weapon(event.physical_keycode - KEY_1)
		return
	match event.physical_keycode:
		KEY_F:
			_interact()
		KEY_TAB:
			if controller.is_throwing():
				return
			var next_index := (model_index + 1) % MODELS.size()
			var next_model: Dictionary = MODELS[next_index]
			if player.set_model(next_model.scene, next_model.positive_z):
				model_index = next_index
				_update_controls()
		KEY_SHIFT:
			controller.jump()
		KEY_SPACE:
			_read_input()
			if not throw_preview:
				controller.attack()
		KEY_E:
			_read_input()
			controller.reload()
		KEY_R:
			var spread := appearance_rng.randf_range(-0.8, 0.8)
			var spawn_position := player.global_position + controller.get_attack_direction().rotated(Vector3.UP, spread) * 5.0
			var floor_hit := get_world_3d().direct_space_state.intersect_ray(
				PhysicsRayQueryParameters3D.create(spawn_position + Vector3.UP * 1.4, spawn_position - Vector3.UP * 12.0, 1, [player.get_rid()]))
			if not floor_hit.is_empty() and floor_hit.normal.y > 0.65:
				_spawn_enemy(floor_hit.position + Vector3.UP * 0.06)
		KEY_B:
			player.blood.splatter(-rig.global_basis.z)
		KEY_ESCAPE:
			get_tree().quit()
