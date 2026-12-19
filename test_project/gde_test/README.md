# Using the extension in a Godot project

Copy this entire `gde_test` directory, including `bin/`, to the root of your Godot project so it appears at `res://gde_test/`. Use a binary that matches your platform and build target. The bundled Linux debug build targets Godot 4.8 beta 4.

## Add a humanoid

Drag `assets/humanoid/humanoid_3d.tscn` from the FileSystem into your scene. The resulting `Humanoid3D` is a rigid character with its collider, rig, animation controller, and blood effects already wired. The root Inspector has the model, facing convention, starting weapon, health, aim movement slowdown, and fall animation delay. The default model and all seven held items are included.

Set **Max Step Height** on the humanoid root to tune how high it can step onto a static ledge while grounded. The included humanoid uses 0.25 m (8 TrenchBroom units at the default scale). The step needs clearance for the whole collision shape and a walkable landing. Set the value to zero to disable automatic stepping.

## Import a custom model

Start with a skinned FBX or glTF model with one humanoid skeleton. If you have a mesh without a skeleton or skin weights, rig it first in a tool like Blender. For a rigged model, set up retargeting once in Godot's import settings.

1. Double-click the model in the FileSystem to open **Advanced Import Settings**, then select its `Skeleton3D`.
2. Under **Retarget**, create a **BoneMap** and set its **Profile** to **SkeletonProfileHumanoid**. Godot fills in the map automatically. Check the torso, arms, hands, and legs and correct any missed or mismatched bones. The default weapon sockets and aim use `Spine`, `RightHand`, and `Chest`.
3. Keep **Rename Bones** and **Unique Node** enabled, with **Skeleton Name** set to `GeneralSkeleton`. The bundled animation tracks address `%GeneralSkeleton`. Keep **Overwrite Axis** enabled so the bone orientations match the shared animation profile. For an A-pose model whose arms look off, try **Fix Silhouette** under **Rest Fixer**.
4. Click **Reimport**, drag the imported model into **Model Scene** on your `Humanoid3D`, and set **Faces Positive Z** to match the imported model. Run the scene and check idle, walking, and aiming.

[Godot's retargeting guide](https://docs.godotengine.org/en/latest/tutorials/assets_pipeline/retargeting_3d_skeletons.html)

## Drive the humanoid

From a player input script or NPC brain, send movement and aim as world X/Z vectors. Use zero aim to follow movement and stow the weapon. The humanoid runs a physics step automatically. Set **Automatic Step** off and call `step(delta)` after `set_input` if your game owns the tick order.


Pass analog movement vectors with lengths from zero to one. Movement magnitude controls speed and the rig crossfades between idle, walk, and run. When aiming, partial movement uses directional walk clips while the upper body stays on the aim pose. In the demo, the left stick moves, the right stick aims, and the right trigger attacks. The south face button jumps, west reloads, north interacts, and hold LB and tap West or East to cycle primary weapons. Tune **Gamepad Deadzone** on the demo scene root to compensate for stick drift. Disable **Gamepad Auto Aim** on that same node to require the left trigger for firearm aim. Without it, the right stick turns the character and uses the unarmed aim stance during movement while the gun stays stowed. Unarmed and melee aiming follow the right stick in either setting.

```gdscript
@onready var actor: Humanoid3D = $Humanoid3D

func drive(move: Vector2, aim: Vector2, attack_held: bool) -> void:
	actor.set_input(move, aim, attack_held)

func jump() -> void:
	actor.controller.jump()

func attack() -> void:
	actor.controller.attack()
```

Use `controller.reload()` to reload, `equip_weapon(index)` to switch items, and `preview_throw(true)` / `throw_held_item()` for throws. Call `preview_throw(false)` to dismiss the preview. Primary slots 0–5 are pistol, revolver, shotgun, SMG, knife, and bat. Slot −1 is unarmed. Grenades are secondary inventory in slot 6, with three at spawn by default. To grant secondary items, call `add_throwable(slot, count)`. Use `available_throwables()` and `throw_from_slot(slot)` to drive a throwable selector. The currently equipped primary can also be selected and thrown.

In the demo, hold **RB** to preview, tap **West/East** to select a throwable, then release **RB** to throw it. **South** cancels without spending an item. Throw mode takes priority over firearm aim. Keyboard uses **G** to preview and throw, **Q/E** to select during preview, and **Shift** or **Escape** to cancel.

Humanoids are in the `humanoid` group by default. Set **Attack Target Group** to control which group an actor can damage. Targets receive `take_hit(direction, amount)`. Props can join `destructible` and implement `apply_damage(amount, direction)` and optionally `ignite()`. Connect `damaged` for HUD updates and `defeated` for game-specific cleanup or respawning. The extension handles animation, aim and equipment, attacks, hits, falls and impacts, and effects. The host project supplies input bindings, NPC decisions, cameras, and levels.

The rig-only scene, `assets/humanoid/humanoid.tscn`, and the native `HumanoidController3D` are available for custom setups.

## Start a TrenchBroom level

See the [Humanoid Sandbox level authoring manual](../trenchbroom/MANUAL.md) for the full entity reference, build workflow, and mechanics test layouts.

1. Copy `test_project/gde_test/`, `test_project/addons/func_godot/`, and `test_project/trenchbroom/` from this repository into the same relative locations under your new Godot project root. For example, the map settings should appear at `res://trenchbroom/map_settings.tres`. Enable **FuncGodot** under **Project Settings → Plugins** and let Godot finish importing. Keep the LibreQuake notices with the included textures and maps.
2. Copy the **contents** of `trenchbroom/profile/` into TrenchBroom’s user games directory under `HumanoidSandbox/`. On this machine that is `~/.TrenchBroom/games/HumanoidSandbox/`. Restart TrenchBroom, choose **Humanoid Sandbox**, and set its **Game Path** to the new project’s `trenchbroom/` folder. Choose **Valve** when creating the map.
3. Create geometry on the grid (32 map units per Godot meter). Select a wall, floor slab, or roof brush and turn it into a **fade_surface** brush entity. Each entity fades as a unit. Give independently moving or fading pieces separate entities. Set **remaining_coverage** to the fraction of pixels you want to keep, e.g. `0.25` for a see-through wall or `0` for a disappearing roof.
4. Save the map under `trenchbroom/maps/`, for example as `my_level.map`. From the new Godot project root, bake it with the matching Godot executable:

   ```sh
   ~/00_apps/Godot_v4.8-beta4_linux.x86_64 --headless --editor --import --path .
   ~/00_apps/Godot_v4.8-beta4_linux.x86_64 --headless --path . \
     --script res://trenchbroom/build_maps.gd -- my_level
   ```

5. Drag `res://trenchbroom/baked/my_level.scn` into your game scene. Add one **CutawayController3D** node, assign the player body to **Target**, and give the viewport a current Camera3D. The controller expects the player origin at foot level and uses physics layer **19** for visibility probes. A cutaway brush keeps its gameplay collision while it fades. Rebake after editing the map.

### How automatic stories work

A thin, horizontal cutaway entity acts as a slab. A ray above the player's feet finds overhead slabs. Touching slab pieces in the same map join when their top heights match within 8 cm. Cutaway walls whose bases meet those slabs fade with them. Model each story's wall as a separate brush entity and leave the stairwell open in the upper slab. The controller infers this grouping directly from the geometry. The inference uses world-aligned bounds, so irregular footprints work best as several simple entities. The older `fade_floor` and `fade_wall` entities also provide explicit shape roles for unusual geometry.

Humanoids join the `humanoid` group through the packaged actor scene. Add other NPCs or props to `fade_obj`. The controller checks the surface under each object's origin and hides its visuals while that supporting story is cut away. Physics, AI, and damage continue. For the worked example, open **Mechanics Workshop** and enter the two-story building through the gap in its ground-floor wall. The ramp runs along the inside wall to the upper landing and crate.

## Where the behavior lives

| Package path | What to look for |
| --- | --- |
| `assets/humanoid/humanoid_3d.gd` | Connects the native controller’s animation and combat events to held items, hit checks, health, and blood. |
| `assets/humanoid/humanoid.gd` | Loads the facing-specific torso and leg libraries. The neighboring skeleton modifiers handle the two-handed grip and jab alignment. |
| `assets/humanoid/equipment/` and `combat/` | Weapon fits and timing, melee reach and cover, tracer presentation, throw preview and projectile lifetime. |
| `assets/cutaway/` | Brush classification, camera probes, story membership, and dithered coverage. |
| `assets/blood/` and `assets/fire/` | Particle scenes and shaders used by the native blood and fire components. |
| `gde_test.gdextension` and `bin/` | Godot loads the platform library here. In the source repository, native class registration starts in `src/register_types.cpp`. |

## Retro display

The humanoid demo starts with the retro effect enabled. Press **F8** to toggle it. Select **RetroDisplay** in the scene tree or Remote Inspector to adjust **Pixel Size**, **Color Levels**, and **Dither Strength**. The default is 3-pixel blocks, 16 brightness levels per RGB channel, and 0.45 dithering.

Instance `res://gde_test/assets/retro/retro_display.tscn` in another scene to reuse the effect. It processes the gameplay view on canvas layer −1, so the default canvas layer can draw the HUD at full resolution.
