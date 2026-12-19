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
	"res://humanoid_demo/level_mechanics_workshop.tscn",
	"res://humanoid_demo/level_solstice.tscn",
	"res://humanoid_demo/level_wicked_night.tscn",
	"res://humanoid_demo/level_torture_pit.tscn",
	"res://humanoid_demo/level_ghost_quarter.tscn",
	"res://humanoid_demo/level_the_outlands.tscn",
]
const CAMERA_ZOOM_STEP := 1.15
const CAMERA_MIN_SIZE := 3.0
const CAMERA_MAX_SIZE := 32.0
const MAP_CAMERA_HEIGHT := 0.95
const MAP_CAMERA_MIN_DISTANCE := 1.0
const MAP_CAMERA_MAX_DISTANCE := 32.0
const PSX_POOL := "res://humanoid_demo/psx_characters"

## Minimum distance in meters from the follow point to the camera. The camera moves farther out as needed to clear the map.
@export_range(1.0, 32.0, 0.1, "suffix:m") var imported_camera_distance := 7.0
## Index of this scene in the F9 level rotation.
@export var level_index := 0
## Horizontal camera follow time in seconds. Higher values increase lag. Zero follows immediately.
@export_range(0.0, 0.5, 0.01, "suffix:s") var camera_follow_time := 0.2
## Vertical camera follow time in seconds. Higher values soften height changes such as stairs. Zero follows immediately.
@export_range(0.0, 0.5, 0.01, "suffix:s") var camera_vertical_follow_time := 0.32
## Radial deadzone for both gamepad sticks. Travel above this threshold maps to the full input range.
@export_range(0.0, 0.5, 0.01) var gamepad_deadzone := 0.18
## Aim as soon as the right stick moves. Disable to require the left trigger for firearm aim. Melee and unarmed aiming still follow the right stick.
@export var gamepad_auto_aim := true
## Ambient light energy applied to imported levels.
@export_range(0.0, 2.0, 0.05) var imported_ambient_energy := 0.75

## Multiplier for enemy aiming error. Zero removes that source of spread.
@export_range(0.0, 3.0, 0.05) var enemy_aim_error_scale := 1.0:
	set(value):
		enemy_aim_error_scale = value
		_update_enemy_difficulty()
## Multiplier for time between enemy attacks. Higher values slow their attack cadence.
@export_range(0.25, 3.0, 0.05) var enemy_attack_interval_scale := 1.2:
	set(value):
		enemy_attack_interval_scale = value
		_update_enemy_difficulty()
## Seconds between player hit reactions. Damage still reduces health during the interval.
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
var throw_slot := -1
var throw_gamepad := -1
var gamepad_attack_held := false
var interactions: Interactions
var appearance_rng := RandomNumberGenerator.new()
var enemy_models: Array[String] = []
var yard: Yard
var last_damage := ""
var map_camera_side_extent := -INF
var camera_focus := Vector3.ZERO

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
		var cutaway := CutawayController3D.new()
		cutaway.target = player
		add_child(cutaway)
		var marker := get_tree().get_first_node_in_group("map_player_start") as Node3D
		if marker:
			spawn_transform.origin = marker.global_position - Vector3.UP * 0.5
			_place_player_at_spawn()
	else:
		yard = Yard.new()
		add_child(yard)
	camera.set_as_top_level(true)
	_measure_map_extent(imported_level if imported_level else $Level)
	_update_camera_position(0.0)
	controller.interaction_contact.connect(_interaction_contact)
	if yard:
		interactions = Interactions.new()
		add_child(interactions)
		interactions.ignition_requested.connect(yard.ignite_crates)
	Input.joy_connection_changed.connect(_on_joy_connection_changed)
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
	var primary: String = Loadout.WEAPONS[player.weapon_index].name if player.weapon else "Unarmed"
	var throwable := "Empty"
	var slots := player.available_throwables()
	if throw_slot not in slots:
		throw_slot = slots.front() if not slots.is_empty() else -1
	if throw_slot >= 0:
		throwable = Loadout.WEAPONS[throw_slot].name
		if player.throw_inventory.has(throw_slot):
			throwable += " ×%d" % player.throw_inventory[throw_slot]
	var throw_label := "Throwing" if throw_preview else "Throwable"
	$Controls.text = "%s  •  %s  •  %s %s  |  1–6 Primary weapons%s\nWASD Move  •  Arrows Aim  •  Space Attack  •  E Reload  •  Shift Jump  •  Tab Swap model  •  R Spawn enemy  •  Hold/release G Throw (Q/E Select)  •  F Interact  •  K Grip tuner  •  F9 Change level  •  F8 Retro  •  Scroll Zoom" % [MODELS[model_index].name, primary, throw_label, throwable, "  •  H Hazards" if yard else ""]
	if not Input.get_connected_joypads().is_empty():
		var aim_control := "Right stick Aim" if gamepad_auto_aim else "LT Aim gun  •  Right stick Face"
		$Controls.text += "\nLeft stick Move  •  %s  •  RT Attack  •  South Jump  •  West Reload  •  North Interact" % aim_control
		$Controls.text += "\nHold RB Preview  •  Release RB Throw  •  RB + South Cancel  •  RB + West/East Select throwable  •  LB + West/East Select primary"

func _on_joy_connection_changed(device: int, connected: bool) -> void:
	if not connected and throw_preview and throw_gamepad == device:
		_finish_throw_preview(false)
	_update_controls()

func _begin_throw_preview(gamepad: int) -> void:
	if throw_preview or controller.is_throwing() or player.available_throwables().is_empty():
		return
	throw_gamepad = gamepad
	throw_preview = true
	_read_input()
	_update_controls()

func _finish_throw_preview(should_throw: bool) -> void:
	if not throw_preview:
		return
	if should_throw:
		_read_input()
		player.throw_from_slot(throw_slot)
	throw_preview = false
	throw_gamepad = -1
	player.preview_throw(false)
	_update_controls()

func _cycle_slot(slots: Array[int], current: int, direction: int) -> int:
	var index := slots.find(current)
	if index < 0:
		return slots.front() if direction > 0 else slots.back()
	return slots[posmod(index + direction, slots.size())]

func _cycle_throwable(direction: int) -> void:
	var slots := player.available_throwables()
	if not slots.is_empty():
		throw_slot = _cycle_slot(slots, throw_slot, direction)
		_update_controls()

func _cycle_primary(direction: int) -> void:
	var slots := player.available_primaries()
	if not slots.is_empty():
		player.equip_weapon(_cycle_slot(slots, player.weapon_index, direction))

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
	_finish_throw_preview(false)
	get_tree().create_timer(maxf(duration, 1.0), false).timeout.connect(_respawn)

func _place_player_at_spawn() -> void:
	PhysicsServer3D.body_set_state(player.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, spawn_transform)
	player.global_transform = spawn_transform
	player.linear_velocity = Vector3.ZERO
	_update_camera_position(0.0)

func _respawn() -> void:
	_place_player_at_spawn()
	player.restore_health()
	last_damage = ""
	_update_health()

func _gamepad_stick(x_axis: JoyAxis, y_axis: JoyAxis) -> Vector2:
	var strongest := Vector2.ZERO
	for device in Input.get_connected_joypads():
		var stick := Vector2(Input.get_joy_axis(device, x_axis), Input.get_joy_axis(device, y_axis))
		var magnitude := stick.length()
		if magnitude > gamepad_deadzone and magnitude > strongest.length():
			strongest = stick
	var strength := clampf((strongest.length() - gamepad_deadzone) / (1.0 - gamepad_deadzone), 0.0, 1.0)
	return strongest.normalized() * strength

func _gamepad_trigger_pressed(axis: JoyAxis) -> bool:
	for device in Input.get_connected_joypads():
		if Input.get_joy_axis(device, axis) > 0.5:
			return true
	return false

func _read_input() -> void:
	var right := camera.global_basis.x
	var ground_right := Vector2(right.x, right.z).normalized()
	var ground_down := Vector2(-ground_right.y, ground_right.x)
	var move := Input.get_vector("move_left", "move_right", "move_up", "move_down")
	# The built-in UI directions also bind the left stick, so read keyboard aim directly.
	var aim := Vector2(
		int(Input.is_physical_key_pressed(KEY_RIGHT)) - int(Input.is_physical_key_pressed(KEY_LEFT)),
		int(Input.is_physical_key_pressed(KEY_DOWN)) - int(Input.is_physical_key_pressed(KEY_UP))).limit_length()
	if move.is_zero_approx():
		move = _gamepad_stick(JOY_AXIS_LEFT_X, JOY_AXIS_LEFT_Y)
	var world_aim := ground_right * aim.x + ground_down * aim.y
	var stick := _gamepad_stick(JOY_AXIS_RIGHT_X, JOY_AXIS_RIGHT_Y)
	var look := ground_right * stick.x + ground_down * stick.y
	if world_aim.is_zero_approx():
		if gamepad_auto_aim or not controller.has_firearm_weapon():
			world_aim = look
		elif _gamepad_trigger_pressed(JOY_AXIS_TRIGGER_LEFT):
			world_aim = look
			if world_aim.is_zero_approx():
				var facing := controller.get_attack_direction()
				world_aim = Vector2(facing.x, facing.z)
	var throwing := throw_preview or controller.is_throwing()
	if throwing:
		if look.is_zero_approx():
			look = ground_right * aim.x + ground_down * aim.y
		world_aim = Vector2.ZERO
	var attack_held := Input.is_physical_key_pressed(KEY_SPACE) or _gamepad_trigger_pressed(JOY_AXIS_TRIGGER_RIGHT)
	controller.set_input(ground_right * move.x + ground_down * move.y,
		world_aim, attack_held and not throwing, look)

func _setup_imported_camera() -> void:
	var atmosphere := Environment.new()
	atmosphere.background_mode = Environment.BG_COLOR
	atmosphere.background_color = Color(0.075, 0.09, 0.12)
	atmosphere.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	atmosphere.ambient_light_color = Color(0.92, 0.95, 1.0)
	atmosphere.ambient_light_energy = imported_ambient_energy
	camera.environment = atmosphere

func _measure_map_extent(map: Node) -> void:
	var axis := camera.global_basis.z.normalized()
	for child in map.find_children("*", "MeshInstance3D", true, false):
		var instance := child as MeshInstance3D
		if not instance.is_inside_tree() or instance.mesh == null:
			continue
		var bounds := instance.get_aabb()
		for corner in 8:
			var point := instance.to_global(bounds.get_endpoint(corner))
			map_camera_side_extent = maxf(map_camera_side_extent, point.dot(axis))

func _update_camera_position(delta: float) -> void:
	var focus := player.to_global(Vector3.UP * MAP_CAMERA_HEIGHT)
	# Give stair rises extra damping while keeping lateral movement responsive.
	if delta > 0.0:
		var height := camera_focus.y
		camera_focus = camera_focus.lerp(focus, _follow_weight(delta, camera_follow_time))
		camera_focus.y = lerpf(height, focus.y, _follow_weight(delta, camera_vertical_follow_time))
	else:
		camera_focus = focus
	var axis := camera.global_basis.z.normalized()
	# Put the entire near plane outside the map while preserving orthographic framing.
	var clear_distance := map_camera_side_extent - camera_focus.dot(axis) + camera.near + 2.0
	var distance := maxf(imported_camera_distance, clear_distance)
	camera.global_position = camera_focus + axis * distance

func _follow_weight(delta: float, follow_time: float) -> float:
	return 1.0 - exp(-delta / follow_time) if follow_time > 0.0 else 1.0

func _process(delta: float) -> void:
	_update_camera_position(delta)

func _physics_process(delta: float) -> void:
	if not imported_level:
		var tree := get_tree()
		FadeWall3D.check_fade_walls(tree, fade_target, camera, 5.0, 5.0, 0.25)
		FadeFloor3D.check_fade_floors(tree, player, 2.0)
		FadeFloor3D.check_fade_objects(tree, player, 2.0)
	if player.health > 0 and player.global_position.y < -12.0:
		_respawn()
	var attack_pressed := _gamepad_trigger_pressed(JOY_AXIS_TRIGGER_RIGHT)
	if player.health > 0:
		_read_input()
		if attack_pressed and not gamepad_attack_held and not throw_preview:
			controller.attack()
	gamepad_attack_held = attack_pressed
	player.step(delta)
	player.preview_throw(throw_preview)

func _handle_gamepad_button(event: InputEventJoypadButton) -> void:
	if player.health <= 0:
		return
	if event.button_index == JOY_BUTTON_RIGHT_SHOULDER:
		if event.pressed:
			_begin_throw_preview(event.device)
		elif throw_gamepad == event.device:
			_finish_throw_preview(true)
		return
	if not event.pressed:
		return
	if throw_preview:
		match event.button_index:
			JOY_BUTTON_A: _finish_throw_preview(false)
			JOY_BUTTON_X: _cycle_throwable(-1)
			JOY_BUTTON_B: _cycle_throwable(1)
		return
	if event.button_index in [JOY_BUTTON_X, JOY_BUTTON_B] and Input.is_joy_button_pressed(event.device, JOY_BUTTON_LEFT_SHOULDER):
		_cycle_primary(-1 if event.button_index == JOY_BUTTON_X else 1)
		return
	match event.button_index:
		JOY_BUTTON_A:
			controller.jump()
		JOY_BUTTON_X:
			_read_input()
			controller.reload()
		JOY_BUTTON_Y:
			_interact()

func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventJoypadButton:
		_handle_gamepad_button(event)
		return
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
	if event.pressed and event.physical_keycode == KEY_F8:
		$RetroDisplay.enabled = not $RetroDisplay.enabled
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
		if event.pressed:
			_begin_throw_preview(-1)
		elif throw_gamepad == -1:
			_finish_throw_preview(true)
		return
	if not event.pressed:
		return
	if throw_preview:
		match event.physical_keycode:
			KEY_ESCAPE, KEY_SHIFT: _finish_throw_preview(false)
			KEY_Q: _cycle_throwable(-1)
			KEY_E: _cycle_throwable(1)
		return
	if event.physical_keycode >= KEY_1 and event.physical_keycode <= KEY_6:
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
