# Using the extension in a Godot project

Copy this entire `gde_test` directory, including `bin/`, to the root of your Godot project so it appears at `res://gde_test/`. Use a binary that matches your platform and build target. The bundled Linux debug build targets Godot 4.8 beta 4.

## Add a humanoid

Drag `assets/humanoid/humanoid_3d.tscn` from the FileSystem into your scene. The resulting `Humanoid3D` is a rigid character with its collider, rig, animation controller, and blood effects already wired. The root Inspector has the model, facing convention, starting weapon, health, aim movement slowdown, and fall animation delay. The default model and all seven held items are included.

## Import a custom model

Start with a skinned FBX or glTF model with one humanoid skeleton. If you have a mesh without a skeleton or skin weights, rig it first in a tool like Blender. For a rigged model, set up retargeting once in Godot's import settings.

1. Double-click the model in the FileSystem to open **Advanced Import Settings**, then select its `Skeleton3D`.
2. Under **Retarget**, create a **BoneMap** and set its **Profile** to **SkeletonProfileHumanoid**. Godot fills in the map automatically. Check the torso, arms, hands, and legs and correct any missed or mismatched bones. The default weapon sockets and aim use `Spine`, `RightHand`, and `Chest`.
3. Keep **Rename Bones** and **Unique Node** enabled, with **Skeleton Name** set to `GeneralSkeleton`. The bundled animation tracks address `%GeneralSkeleton`. Keep **Overwrite Axis** enabled so the bone orientations match the shared animation profile. For an A-pose model whose arms look off, try **Fix Silhouette** under **Rest Fixer**.
4. Click **Reimport**, drag the imported model into **Model Scene** on your `Humanoid3D`, and set **Faces Positive Z** to match the imported model. Run the scene and check idle, walking, and aiming.

[Godot's retargeting guide](https://docs.godotengine.org/en/latest/tutorials/assets_pipeline/retargeting_3d_skeletons.html)

## Drive the humanoid

From a player input script or NPC brain, send movement and aim as world X/Z vectors. Use zero aim to follow movement and stow the weapon. The humanoid runs a physics step automatically. Set **Automatic Step** off and call `step(delta)` after `set_input` if your game owns the tick order.

```gdscript
@onready var actor: Humanoid3D = $Humanoid3D

func drive(move: Vector2, aim: Vector2, attack_held: bool) -> void:
	actor.set_input(move, aim, attack_held)

func jump() -> void:
	actor.controller.jump()

func attack() -> void:
	actor.controller.attack()
```

Use `controller.reload()` to reload, `equip_weapon(index)` to switch items, and `preview_throw(true)` / `throw_held_item()` for throws. Call `preview_throw(false)` to dismiss the preview. Weapon slots 0–6 are pistol, revolver, shotgun, SMG, knife, bat, and grenade. Slot −1 is unarmed.

Humanoids are in the `humanoid` group by default. Set **Attack Target Group** to control which group an actor can damage. Targets receive `take_hit(direction, amount)`. Props can join `destructible` and implement `apply_damage(amount, direction)` and optionally `ignite()`. Connect `damaged` for HUD updates and `defeated` for game-specific cleanup or respawning. The extension handles animation, aim and equipment, attacks, hits, falls and impacts, and effects. The host project supplies input bindings, NPC decisions, cameras, and levels.

The rig-only scene, `assets/humanoid/humanoid.tscn`, and the native `HumanoidController3D` are available for custom setups.
