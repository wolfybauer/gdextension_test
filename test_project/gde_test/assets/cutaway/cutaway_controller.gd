class_name CutawayController3D
extends Node3D

## Body to keep visible from the active viewport camera. Its origin should be at foot level.
@export var target: PhysicsBody3D
## Enables camera and overhead cutaways. Disable to restore affected surfaces and objects.
@export var enabled := true
## Maximum distance in meters to search upward for overhead floors.
@export_range(1, 200, 1, "suffix:m") var overhead_range := 40.0
## Seconds to keep a cutaway active after it stops blocking a probe. Reduces edge flicker.
@export_range(0, 1, 0.01, "suffix:s") var hold_seconds := 0.10

# Each state stores current pixel coverage (x) and seconds of hold remaining (y).
var layout_version := -1
var neighbors: Dictionary[CutawaySurface3D, Array] = {}
var fades: Dictionary[CutawaySurface3D, Vector2] = {}
var hidden_objects: Dictionary[Node3D, bool] = {}

func _physics_process(delta: float) -> void:
	var hits: Dictionary[CutawaySurface3D, bool] = {}
	var overhead: Dictionary[CutawaySurface3D, bool] = {}
	var camera := get_viewport().get_camera_3d()
	if enabled and is_instance_valid(target) and camera:
		if layout_version != CutawaySurface3D.layout_version:
			_index_stories()
		var feet := target.global_position
		var side := camera.global_basis.x * 0.31
		for offset: Vector3 in [Vector3.UP * 0.18, Vector3.UP, Vector3.UP - side, Vector3.UP + side, Vector3.UP * 1.62]:
			var sample := feet + offset
			if not camera.is_position_behind(sample):
				var pixel := camera.unproject_position(sample)
				_collect(sample, camera.project_position(pixel, camera.near), hits, false)
		# A slab over the feet is overhead even when the camera can see around its edge.
		var start := feet + Vector3.UP * 0.42
		_collect(start, start + Vector3.UP * overhead_range, overhead, true)
		# Follow connected slab tiles across the landing, then include walls resting on it.
		var pending := overhead.keys()
		while not pending.is_empty():
			var surface: CutawaySurface3D = pending.pop_back()
			for neighbor: CutawaySurface3D in neighbors.get(surface, []):
				if neighbor.is_floor and not overhead.has(neighbor):
					overhead[neighbor] = true
					pending.append(neighbor)
				hits[neighbor] = true
		hits.merge(overhead)
	for surface in hits:
		if not fades.has(surface):
			fades[surface] = Vector2(1, 0)
	for surface in fades.keys():
		if not is_instance_valid(surface):
			fades.erase(surface)
			continue
		var state := fades[surface]
		state.y = hold_seconds if hits.has(surface) else maxf(0, state.y - delta)
		var goal: float = surface.remaining_coverage if hits.has(surface) or (enabled and state.y > 0) else 1.0
		state.x = move_toward(state.x, goal, delta * (11.0 if goal < state.x else 3.5))
		surface.set_coverage(state.x)
		if state.x == 1.0 and goal == 1.0:
			fades.erase(surface)
		else:
			fades[surface] = state
	_update_objects(overhead)

# Static architecture only. Join tiles sharing an edge at the same elevation;
# attach walls whose base meets the slab. Different map instances stay independent.
func _index_stories() -> void:
	layout_version = CutawaySurface3D.layout_version
	neighbors.clear()
	var surfaces := get_tree().get_nodes_in_group("cutaway_surface")
	for floor_piece: CutawaySurface3D in surfaces:
		if not floor_piece.is_floor:
			continue
		var connected: Array[CutawaySurface3D] = []
		var slab := floor_piece.bounds
		for other: CutawaySurface3D in surfaces:
			if floor_piece == other or floor_piece.get_parent() != other.get_parent():
				continue
			var box := other.bounds
			var elevation := box.end.y if other.is_floor else box.position.y
			if absf(slab.end.y - elevation) > 0.08:
				continue
			var overlap_x := minf(slab.end.x, box.end.x) - maxf(slab.position.x, box.position.x)
			var overlap_z := minf(slab.end.z, box.end.z) - maxf(slab.position.z, box.position.z)
			if minf(overlap_x, overlap_z) >= -0.02 and maxf(overlap_x, overlap_z) > 0.02:
				connected.append(other)
		neighbors[floor_piece] = connected

func _collect(start: Vector3, end: Vector3, hits: Dictionary[CutawaySurface3D, bool], floors_only: bool) -> void:
	var query := PhysicsRayQueryParameters3D.create(start, end, CutawaySurface3D.PROBE_LAYER)
	query.hit_back_faces = true
	query.hit_from_inside = true
	var excluded: Array[RID] = []
	var space := get_world_3d().direct_space_state
	while true:
		var hit := space.intersect_ray(query)
		if hit.is_empty():
			return
		excluded.append(hit.rid)
		query.exclude = excluded
		var surface := hit.collider as CutawaySurface3D
		if surface and (not floors_only or surface.is_floor):
			hits[surface] = true

func _update_objects(overhead: Dictionary[CutawaySurface3D, bool]) -> void:
	var hidden_now: Dictionary[Node3D, bool] = {}
	if not overhead.is_empty():
		var candidates := get_tree().get_nodes_in_group("fade_obj")
		for actor in get_tree().get_nodes_in_group("humanoid"):
			if actor not in candidates:
				candidates.append(actor)
		for node in candidates:
			var object := node as Node3D
			if not object or object == target or (not object.visible and not hidden_objects.has(object)):
				continue
			var excluded: Array[RID] = []
			if object is CollisionObject3D:
				excluded.append(object.get_rid())
			var feet := object.global_position
			var query := PhysicsRayQueryParameters3D.create(feet + Vector3.UP * 0.2, feet - Vector3.UP * 1.5, 1 | CutawaySurface3D.PROBE_LAYER, excluded)
			var hit := get_world_3d().direct_space_state.intersect_ray(query)
			var support := hit.get("collider") as CutawaySurface3D
			if support and overhead.has(support):
				hidden_now[object] = true
				object.hide()
	for object in hidden_objects:
		if is_instance_valid(object) and not hidden_now.has(object):
			object.show()
	hidden_objects = hidden_now

func _exit_tree() -> void:
	for surface in fades:
		if is_instance_valid(surface):
			surface.set_coverage(1.0)
	for object in hidden_objects:
		if is_instance_valid(object):
			object.show()
	fades.clear()
	hidden_objects.clear()
