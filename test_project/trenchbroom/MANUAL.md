# Humanoid Sandbox level authoring manual

Use TrenchBroom to draw rooms, stairs, and props. Assign brush and point entities with the **Humanoid Sandbox** profile. FuncGodot turns those entities into Godot geometry, collision, lights, and gameplay nodes. This manual covers the entities in the bundled profile and the behavior their current Godot implementation provides.

## Open or start a map

1. In TrenchBroom, select **Humanoid Sandbox** and set its **Game Path** to `test_project/trenchbroom`. If the game is missing, copy the contents of [profile/](profile/) into your TrenchBroom user games directory under `HumanoidSandbox/` and restart TrenchBroom. On this machine the directory is `~/.TrenchBroom/games/HumanoidSandbox/`.
2. Open [mechanics_workshop.map](maps/mechanics_workshop.map). To make a variation, use **Save As** and save it under `trenchbroom/maps/` with a new filename, such as `stairs_lab.map`. For a blank map, choose the **Valve** format.
3. Draw solid geometry with brushes. For a gameplay brush, select the brush or brushes, then use the viewport context menu to create a brush entity of the desired class. Select the resulting entity and edit its keys in the **Entity** inspector. To place a point entity, choose a class such as `light` or `info_player_start` and place it in the viewport.
4. Work at **32 map units per meter**. An 8-unit rise is 0.25 m, a 32-unit width is 1 m, and a 96-unit story is 3 m.

## Build and play

A build reads the saved `.map` and generates Godot nodes. Run it after saving changes you want to play. If you add textures, let Godot import them first. The profile looks for map textures in [textures/](textures/).

**From the repository root**, use the Godot executable installed on your machine. This example uses the local 4.8 stable binary.

```sh
~/00_apps/Godot_v4.8-stable_linux.x86_64 --headless --editor --import --path test_project
~/00_apps/Godot_v4.8-stable_linux.x86_64 --headless --path test_project \
  --script res://trenchbroom/build_maps.gd -- stairs_lab
```

The second command writes `test_project/trenchbroom/baked/stairs_lab.scn`. For the Workshop source, pass `mechanics_workshop` instead. In the Godot editor, you can also add a **FuncGodotMap** node, assign **Local Map File** and `res://trenchbroom/map_settings.tres` under **Map Settings**, click **Build Map**, and save the scene.

To play a new map with the existing humanoid controls, save a copy of the small [Ghost Quarter scene wrapper](../humanoid_demo/level_ghost_quarter.tscn) under a new name. Replace its `ImportedLevel` child with an instance of your baked `.scn` and name the child `ImportedLevel`. Keep it as a packed scene instance so rebakes update the playable level. Run the wrapper with **F6**. The inherited demo script supplies the player, camera, cutaway controller, and enemy spawning. The Workshop scene currently has scene-local edits under its imported map instance. A fresh wrapper gives you a direct view of the latest map bake.

## Geometry and collision

| Entity or texture | How to use it | Current behavior |
| --- | --- | --- |
| `worldspawn` | Leave normal brushes as world geometry. Start here for the ground and permanent structure. | Visible and solid. Use a cutaway entity for geometry that should reveal the player. |
| `func_geo` | Tie static detail brushes together when you also want render occlusion. | Solid geometry that contributes to engine occlusion culling. Use it for surfaces that stay visible. |
| `func_detail` | Tie solid trim, stairs, and detail brushes to a separate entity. | Solid geometry without an occluder. |
| `func_wall`, `func_detail_wall` | Create a separate static, solid brush entity. | Both build ordinary collidable geometry. The names are useful when importing old maps. |
| `func_detail_illusionary` | Use for decorative geometry you can walk through. | Visible, with no gameplay collider or render occluder. |
| `func_illusionary` | Use for decorative geometry that should also help occlude the view. | Visible and non-solid, with a render occluder. |
| `func_group` | Organize brushes with TrenchBroom grouping. | Editor organization. TrenchBroom structural groups are merged into the world by FuncGodot. |
| `clip` | Paint every face of a brush with this texture. Useful for a collision ramp over decorative treads. | Invisible collision. |
| `skip` | Paint faces you want omitted from the visual mesh. | Face-level build utility. Use `clip` when you specifically want invisible solid geometry. |
| `origin` | For a brush entity that needs an explicit pivot, add an origin brush with all faces painted `origin`. | Uses the origin brush to define the pivot. |

Some stock geometry classes also expose **Phong Shading**, **Vertex Merge Distance**, and **Cull Interior Faces**. Use these for smoothing, seam cleanup, or removing coincident internal faces. The defaults are fine for simple rooms.

## Cutaway walls, floors, and decoration

Use `fade_surface` for solid geometry between the player and camera. Each entity fades as a unit. Camera probes can trigger several entities along the same line of sight.

- **Keep a little of the wall visible.** Set `remaining_coverage` to `0.25` for a dithered wall with roughly a quarter of its pixels retained. The default `0` lets it disappear completely. A value of `1` leaves it opaque. Solid brushes still block movement while faded.
- **Fade several brushes together.** Select them together and create one `fade_surface` entity. Any probe hit on that entity fades all its brushes. Keep walls and slabs in separate entities when you want reliable automatic floor detection, which uses their combined bounds.
- **Build an upper story.** Make the upper floor and roof thin horizontal `fade_surface` entities and leave an opening for the stairs. Nearby slabs with touching footprints and matching top heights can join into one story. Mark upper walls separately and put their bases at the top of the slab if you want them included in its story cutaway. The inference uses bounding boxes and works best with simple brush pieces.
- **Force the role for unusual shapes.** Use `fade_wall` for a camera-only wall or `fade_floor` for an explicitly overhead floor. Both run through the same cutaway system in a new build.
- **Fade non-solid trim.** Set `visual_only` to **Yes** on a `fade_surface`. The brush still responds to cutaway probes and the player can walk through it.

Humanoids and nodes in the `fade_obj` group can hide when their supporting floor is cut away. Imported burnable and breakable props already join that group. The game continues simulating affected bodies. A standalone scene needs a **CutawayController3D** with the player body assigned as **Target** and a current camera.

## Fire and destruction

| Entity | Setup | Current behavior |
| --- | --- | --- |
| `func_breakable` | Make a brush prop with a visible texture. Set `health` and `mass` as needed. | Creates a movable rigid body. Attacks from the humanoid demo damage it and it fractures when health runs out. |
| `func_burnable` | Use the same setup. Set `start_fire` to **Yes** on one prop and place other burnables close by to test spread. | Adds fire to the destructible rigid body. It can ignite, spread fire, take burn damage, and fracture. |

Both default to **75 health** and **5 kg**. Health clamps to at least 1 and mass to at least 0.1 kg. `start_fire` only takes effect on a burnable brush. Start with simple crate-shaped props so fracture and fire are easy to inspect. The brush settings expose health, mass, and starting ignition. Fire grid and fracture tuning live on the Godot components.

## Doors, lifts, and teleporters

| Entity | How to use it | Current behavior |
| --- | --- | --- |
| `func_door` | Build it in the closed position. Use `angle` to choose travel direction, `speed` in map units per second, `wait` in seconds, and `lip` in map units. Default values are 0, 100, 1, and 8. | Proximity opens it for the `map_player` body. It slides by its size along the travel direction minus the lip, with a minimum travel of 8 units. Angle 0 moves along Godot +X, 90 along −Z, −1 up, and −2 down. |
| `func_plat` | Build the platform at the **upper stop**. Give it a positive `height` in map units to set its travel. Start with the same speed and wait values as a door. | Starts lowered and rises when the player is nearby. Direction is always up. If height is zero, travel is inferred from thickness and lip. Set a positive height for a predictable floor-to-floor lift. |
| `trigger_teleport` | Build a volume the player can enter and set `target` to a unique name, such as `return_pad`. | Teleports the player to the matching marker, keeps their facing, and clears their linear velocity. |
| `info_teleport_destination` | Place a point over clear ground and set its `targetname` to the trigger’s `target`. | Receives the player just above the marker. Leave space for the full collision shape and keep the destination clear of trigger volumes. |

Doors and lifts use local proximity. Key locks, linked buttons, and Quake’s target chains would need game-side logic. If a platform moves correctly but the rider behavior needs tuning, check **Platform Move With** on the player's rigid character in Godot.

## Spawn points and lighting

| Entity | How to use it | Current behavior |
| --- | --- | --- |
| `info_player_start` | Place one point over walkable ground. In the demo, start about 16 map units above the floor. | The humanoid demo uses the first marker and subtracts 0.5 m to find the player body origin. |
| `info_player_deathmatch` | Put a few points around the test area, about 16 units above their floors. | The demo uses up to three markers nearest the player start as enemy starts. The map supplies positions, while the demo supplies enemy behavior and loadouts. |
| `light` | Put a point clear of walls and set its `light` value. Start with 180. | Builds a Godot omni light. The value controls both range and energy. Shadows are off for these lights. Use the Godot scene for overall environment lighting. |

## Import placeholders

These are present so older maps can load their entity placements. Use the working entities above for gameplay tests.

| Entities | What the build provides |
| --- | --- |
| `func_button` | Solid brush geometry. The courtyard’s interactive switch is a separate Godot scene feature. |
| `trigger_once`, `trigger_push`, `trigger_relay` | Imported trigger placeholders. Target routing and push behavior require game logic. |
| `ambient_comp_hum`, `ambient_drip`, `ambient_light_buzz`, `ambient_swamp1`, `ambient_swamp2` | Placement markers for future audio behavior. |
| `light_flame_large_yellow`, `light_flame_small_white`, `light_flame_small_yellow` | Flame placement markers. Use `light` for a real point light or a burnable prop for simulated fire. |
| `info_intermission` | Placement marker. |
| `item_armor1`, `item_armor2`, `item_armorInv`, `item_artifact_invulnerability`, `item_artifact_invisibility`, `item_artifact_super_damage`, `item_cells`, `item_health`, `item_rockets`, `item_shells`, `item_spikes` | Placement markers for items. |
| `weapon_grenadelauncher`, `weapon_lightning`, `weapon_nailgun`, `weapon_rocketlauncher`, `weapon_supernailgun`, `weapon_supershotgun` | Placement markers for Quake weapon pickups. |

## Set up a useful mechanics test

Start with distinct lanes so you can see which mechanic is causing each result.

1. Build straight runs of stairs with **6-, 8-, and 10-unit risers**. Keep the treads the same depth across the runs. Add a fourth run with a `clip` ramp over the same visible treads. The demo humanoid's step-up default is 8 units. Tune **Max Step Height** on the player in Godot. Step-up is usable for ledges, and repeated stair rises still have visible jerk.
2. Make one two-story room with a 96-unit landing. Give the front wall 0.25 coverage and the roof zero coverage. Place a burnable crate or enemy marker upstairs and check visibility from below, on the stairs, and on the landing.
3. Put one ignited crate next to a row of unlit burnables. Put plain breakables in a separate lane so you can test combat damage without fire affecting the result.
4. Put a lift next to the landing and a teleporter at the far end of the map with a clear return destination. That gives you a quick way to repeat the tests.

For project setup outside this repository, see the [GDExtension setup guide](../gde_test/README.md). The [exported profile](profile/HumanoidSandbox.fgd) lists the actual editor keys and defaults.
