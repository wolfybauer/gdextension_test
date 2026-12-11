class_name Humanoid3D
extends RigidCharacterBody3D
## Receives movement and aim intent from the game and resolves the built-in attack events.

signal loadout_changed
signal damaged(remaining: int, amount: int, cause: String)
signal defeated(animation_seconds: float)

const Loadout = preload("equipment/weapon_loadout.gd")
const Combat = preload("combat/queries.gd")
const Throwing = preload("combat/throwing.gd")
const Tracer = preload("combat/bullet_tracer.tscn")

## Rigged model scene used for this actor. It needs the shared humanoid skeleton profile.
@export var model_scene: PackedScene = preload("models/generic_guy.glb")
## Enable for models whose forward axis is positive Z. Selects the matching animation libraries.
@export var faces_positive_z := true
## Weapon slot equipped at startup. Use -1 for unarmed, then 0–5 for pistol, revolver, shotgun, SMG, knife, and bat.
@export_range(-1, 5) var starting_weapon := 0
## Secondary throwable counts by loadout slot. Slot 6 is the grenade.
@export var starting_throwables: Dictionary[int, int] = {6: 3}
## Runs the humanoid controller every physics tick. Disable when your game calls step(delta) itself.
@export var automatic_step := true
## Fraction of regular movement speed while aiming. One keeps full speed.
@export_range(0.0, 1.0, 0.01) var aim_move_speed_multiplier := 0.75:
	set(value):
		aim_move_speed_multiplier = value
		if controller:
			controller.aim_move_speed_multiplier = value
## Seconds of falling before an unintended fall starts the animation. Intentional jumps animate immediately.
@export_range(0.0, 2.0, 0.01, "suffix:s") var fall_animation_delay := 0.25:
	set(value):
		fall_animation_delay = value
		if controller:
			controller.fall_animation_delay = value
## Health restored on spawn and when restore_health() is called.
@export var max_health := 12
## Seconds between hit reactions. Damage can still reduce health during this interval.
@export var hit_recovery := 0.4
## Group whose members can take damage from this actor. Destructible props are also valid targets.
@export var attack_target_group := &"humanoid"

@onready var rig = $Humanoid
@onready var controller: HumanoidController3D = $Controller
@onready var blood: BloodController3D = $BloodController

var health: int
var weapon_index := -1
var weapon: Node3D
var grip_profile: Dictionary
var throws: Throwing
var pickup_target: RigidBody3D
var throw_inventory: Dictionary[int, int] = {}
var dropped_primaries: Dictionary[int, bool] = {}
var pending_secondary: Node3D
var pending_secondary_slot := -1

func _ready() -> void:
	health = max_health
	rig.load_model(model_scene, faces_positive_z)
	controller.configure(self, rig)
	controller.aim_move_speed_multiplier = aim_move_speed_multiplier
	controller.fall_animation_delay = fall_animation_delay
	controller.weapon_equipped_changed.connect(_update_grip)
	controller.fire.connect(_fire)
	controller.melee_attack.connect(_melee)
	controller.item_released.connect(_release_item)
	controller.interaction_contact.connect(_pickup_contact)
	impact_damage.connect(_receive_impact)
	throws = Throwing.new()
	throws.top_level = true
	add_child(throws)
	throws.global_transform = Transform3D.IDENTITY
	throws.exploded.connect(_blast)
	for slot in starting_throwables:
		add_throwable(slot, starting_throwables[slot])
	equip_weapon(starting_weapon)

func set_model(scene: PackedScene, positive_z: bool) -> bool:
	if controller.is_throwing() or not rig.load_model(scene, positive_z):
		return false
	model_scene = scene
	faces_positive_z = positive_z
	_mount_weapon()
	return true

func set_input(movement: Vector2, aim: Vector2, attack_held := false) -> void:
	controller.set_input(movement, aim, attack_held)

func _physics_process(delta: float) -> void:
	if automatic_step:
		step(delta)

func step(delta: float) -> void:
	controller.step(delta, health > 0)
	# An interrupted throw that never reached its release frame keeps its inventory count.
	if is_instance_valid(pending_secondary) and not controller.is_throwing():
		pending_secondary.queue_free()
		pending_secondary = null
		pending_secondary_slot = -1
	if health > 0:
		_update_grip(controller.is_weapon_equipped())

func equip_weapon(index: int) -> void:
	if controller.is_throwing() or index < -1 or (index >= 0 and not available_primaries().has(index)) or (weapon and index == weapon_index):
		return
	var item := (Loadout.WEAPONS[index].scene as PackedScene).instantiate() as Node3D if index >= 0 else null
	_equip(item, index)

func _equip(item: Node3D, index: int) -> void:
	rig.set_bat_grip(null)
	if weapon:
		weapon.get_parent().remove_child(weapon)
		weapon.queue_free()
	weapon_index = index
	weapon = item
	_mount_weapon()
	loadout_changed.emit()

func _mount_weapon() -> void:
	if weapon:
		var setup: Dictionary = Loadout.WEAPONS[weapon_index]
		grip_profile = Loadout.read_grip_profile(model_scene, setup, faces_positive_z)
		Loadout.mount_weapon(rig, controller, weapon, setup, faces_positive_z, grip_profile)
	else:
		rig.configure_aim_weapon(null, Transform3D.IDENTITY, Transform3D.IDENTITY)
		controller.configure_weapon(null, HumanoidController3D.UNARMED, 0, false, 0, not faces_positive_z)
	_update_grip(controller.is_weapon_equipped())

func _update_grip(equipped: bool) -> void:
	if weapon and equipped and not controller.is_throwing():
		var stance: StringName = Loadout.WEAPONS[weapon_index].stance
		if stance == &"bat" or controller.is_smashing():
			Loadout.apply_support_grip(rig, weapon, grip_profile, stance)
			return
	rig.set_bat_grip(null)

func available_primaries() -> Array[int]:
	var slots: Array[int] = []
	for slot in Loadout.WEAPONS.size():
		if not Loadout.WEAPONS[slot].get("secondary", false) and not dropped_primaries.has(slot):
			slots.append(slot)
	return slots

func add_throwable(slot: int, count: int = 1) -> void:
	if slot < 0 or slot >= Loadout.WEAPONS.size() or not Loadout.WEAPONS[slot].get("secondary", false) or count <= 0:
		return
	throw_inventory[slot] = throw_inventory.get(slot, 0) + count
	loadout_changed.emit()

func available_throwables() -> Array[int]:
	var slots: Array[int] = []
	slots.assign(throw_inventory.keys())
	slots.sort()
	if weapon:
		slots.append(weapon_index)
	return slots

func preview_throw(enabled: bool) -> void:
	if enabled and health > 0 and not controller.is_throwing() and not available_throwables().is_empty():
		throws.preview(self, controller.get_attack_direction())
	else:
		throws.clear_preview()

func throw_held_item() -> bool:
	if health <= 0 or not weapon or not controller.throw_item(weapon):
		return false
	rig.set_bat_grip(null)
	return true

func throw_from_slot(slot: int) -> bool:
	if health <= 0 or controller.is_throwing():
		return false
	if weapon and slot == weapon_index:
		return throw_held_item()
	if throw_inventory.get(slot, 0) <= 0:
		return false

	var setup: Dictionary = Loadout.WEAPONS[slot]
	var item := (setup.scene as PackedScene).instantiate() as Node3D
	if not rig.mount_weapon(item, true) or not controller.throw_item(item):
		item.queue_free()
		return false
	var grip := Loadout.read_grip_profile(model_scene, setup, faces_positive_z)
	item.transform = Transform3D(Basis.from_euler(grip.hand_rotation * PI / 180.0), grip.hand_position)
	pending_secondary = item
	pending_secondary_slot = slot
	rig.set_bat_grip(null)
	return true

func pickup_nearby() -> bool:
	var item := throws.nearest_item(self)
	if item and controller.interact(&"pickup0", item.global_position - global_position):
		pickup_target = item
		return true
	return false

func _pickup_contact(clip: StringName) -> void:
	if clip != &"pickup0" or not is_instance_valid(pickup_target):
		return
	var item := pickup_target.get_child(1) as Node3D
	var slot: int = pickup_target.get_meta(&"slot")
	pickup_target.queue_free()
	pickup_target = null
	if Loadout.WEAPONS[slot].get("secondary", false):
		add_throwable(slot)
	else:
		dropped_primaries.erase(slot)
		_equip(item, slot)

## The native controller emits this at the release frame. Transfer the actual held mesh to the projectile.
func _release_item(item: Node3D, direction: Vector3) -> void:
	var slot: int
	if item == pending_secondary:
		slot = pending_secondary_slot
		pending_secondary = null
		pending_secondary_slot = -1
		throw_inventory[slot] -= 1
		if throw_inventory[slot] <= 0:
			throw_inventory.erase(slot)
	elif item == weapon:
		slot = weapon_index
		dropped_primaries[slot] = true
		weapon = null
		weapon_index = -1
	else:
		return
	throws.launch(self, item, direction, slot, Loadout.WEAPONS[slot].get("explosive", false))
	loadout_changed.emit()

func _fire(direction: Vector3) -> void:
	if not weapon:
		return
	var setup: Dictionary = Loadout.WEAPONS[weapon_index]
	var shotgun: bool = setup.stance == &"twohand"
	var muzzle := weapon.to_global(setup.muzzle)
	var origin := global_position + Vector3.UP * 1.05
	var spread := Combat.SHOTGUN_SPREAD if shotgun else [0.0]
	var damage: Dictionary[Node, int] = {}
	for angle in spread:
		var pellet_direction := direction.rotated(Vector3.UP, deg_to_rad(angle))
		var endpoint := origin + pellet_direction * (18.0 if shotgun else 24.0)
		var hit := Combat.trace(self, origin, endpoint)
		var target := hit.get("collider") as Node
		if target and (target.is_in_group(attack_target_group) or target.is_in_group("destructible")):
			damage[target] = damage.get(target, 0) + 1
		spawn_tracer(muzzle, pellet_direction, hit.get("position", endpoint))
	for target in damage:
		_damage_target(target, direction, damage[target], 12)

## Project hit distance onto the muzzle line so nearby hits do not tilt the tracer toward the lower damage ray.
func spawn_tracer(muzzle: Vector3, direction: Vector3, hit_point: Vector3) -> void:
	var distance := maxf((hit_point - muzzle).dot(direction), 0.0)
	var tracer := Tracer.instantiate()
	var world := get_tree().current_scene if get_tree().current_scene else get_parent()
	world.add_child(tracer)
	tracer.launch(muzzle, muzzle + direction * distance)

func _melee(direction: Vector3, style: int) -> void:
	var hits := Combat.melee_targets(self, direction, style, 3)
	for target in hits:
		if target.is_in_group(attack_target_group) or target.is_in_group("destructible"):
			_damage_target(target, hits[target], Combat.melee_damage(style), 20)

func _damage_target(target: Node, direction: Vector3, amount: int, prop_multiplier: int) -> void:
	if target.is_in_group("destructible") and target.has_method("apply_damage"):
		target.apply_damage(amount * prop_multiplier, direction)
	elif target.has_method("take_hit"):
		target.take_hit(direction, amount)

func _blast(center: Vector3) -> void:
	var targets := get_tree().get_nodes_in_group(attack_target_group)
	if self not in targets:
		targets.append(self)
	targets.append_array(get_tree().get_nodes_in_group("destructible"))
	for target in targets:
		if not target is PhysicsBody3D:
			continue
		var prop := target.is_in_group("destructible")
		var point: Vector3 = target.global_position + (Vector3.ZERO if prop else Vector3.UP * 0.85)
		if point.distance_to(center) > 2.2:
			continue
		var cover := PhysicsRayQueryParameters3D.create(center, point, 1, [target.get_rid()])
		if not get_world_3d().direct_space_state.intersect_ray(cover).is_empty():
			continue
		var outward := (point - center).normalized()
		if prop and target.has_method("ignite"):
			target.ignite()
		_damage_target(target, outward, 5 if prop else 3, 7)

func take_hit(direction: Vector3, amount: int) -> void:
	_take_damage(direction, amount, minf(2.5 + amount * 0.5, 4.5), "Combat hit")

func _receive_impact(amount: int, direction: Vector3, landing: bool) -> void:
	_take_damage(direction, amount, 0.0, "Hard landing" if landing else "Prop impact")

func _take_damage(direction: Vector3, amount: int, knockback: float, cause: String) -> void:
	if health <= 0 or amount <= 0:
		return
	health = maxi(health - amount, 0)
	blood.splatter(direction)
	damaged.emit(health, amount, cause)
	if health > 0:
		controller.react_to_hit(direction, knockback, hit_recovery)
	else:
		defeated.emit(controller.play_defeat())

func restore_health() -> void:
	health = max_health
