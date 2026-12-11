#include "rigid_character_body_3d.hpp"
#include "godot_cpp/classes/animatable_body3d.hpp"
#include "godot_cpp/classes/object.hpp"
#include "godot_cpp/classes/static_body3d.hpp"
#include "godot_cpp/classes/physics_test_motion_parameters3d.hpp"
#include "godot_cpp/classes/physics_test_motion_result3d.hpp"
#include "godot_cpp/core/class_db.hpp"
#include "godot_cpp/core/math.hpp"
#include "godot_cpp/variant/vector3.hpp"
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>

using namespace godot;

VARIANT_ENUM_CAST(RigidCharacterBody3D::PlatformOnExit);


void RigidCharacterBody3D::_try_step_up(PhysicsDirectBodyState3D *state) {
    const Vector3 up = up_direction.normalized();
    const Vector3 motion = target_velocity.slide(up);
    const Vector3 velocity = state->get_linear_velocity();
    if (up.is_zero_approx() || motion.is_zero_approx() || velocity.dot(up) > 0.05f) {
        return;
    }

    const Transform3D start = state->get_transform();
    const float floor_dot = Math::cos(floor_max_angle_rad);
    bool grounded = false;
    for (int i = 0; i < state->get_contact_count(); ++i) {
        if (start.basis.xform(state->get_contact_local_normal(i)).normalized().dot(up) >= floor_dot) {
            grounded = true;
            break;
        }
    }
    if (!grounded) {
        return;
    }

    Ref<PhysicsTestMotionParameters3D> parameters;
    parameters.instantiate();
    Ref<PhysicsTestMotionResult3D> result;
    result.instantiate();
    PhysicsServer3D *server = PhysicsServer3D::get_singleton();
    const auto sweep = [&](const Transform3D &from, const Vector3 &displacement) {
        parameters->set_from(from);
        parameters->set_motion(displacement);
        return server->body_test_motion(get_rid(), parameters, result);
    };

    const Vector3 forward = motion.normalized();
    const float tick_travel = Math::clamp(float(motion.length() * state->get_step()), 0.025f, 0.12f);
    if (!sweep(start, forward * tick_travel) || result->get_collision_normal().dot(up) >= floor_dot ||
            !Object::cast_to<StaticBody3D>(result->get_collider()) ||
            Object::cast_to<AnimatableBody3D>(result->get_collider())) {
        return;
    }
    const RID obstacle = result->get_collider_rid();
    constexpr float CLEARANCE = 0.005f;
    const Vector3 lift = up * (max_step_height + CLEARANCE);
    if (sweep(start, lift)) {
        return;
    }

    Transform3D raised = start;
    raised.origin += lift;
    // The rounded foot needs to clear the lip before the down sweep can find a walkable normal.
    for (float distance = tick_travel; distance <= tick_travel + 0.30f; distance += 0.05f) {
        if (sweep(raised, forward * distance)) {
            break;
        }
        Transform3D above_step = raised;
        above_step.origin += forward * distance;
        if (!sweep(above_step, -lift) || result->get_collider_rid() != obstacle ||
                result->get_collision_normal().dot(up) < floor_dot) {
            continue;
        }
        Transform3D landing = above_step;
        landing.origin += result->get_travel();
        const float rise = (landing.origin - start.origin).dot(up);
        if (rise > CLEARANCE && rise <= max_step_height + CLEARANCE) {
            // Contact reporting can lag the swept landing. Preserve floor support briefly.
            step_support_left = 0.15f;
            state->set_transform(landing);
            state->set_linear_velocity(velocity.slide(up));
            return;
        }
    }
}

void RigidCharacterBody3D::_integrate_forces(PhysicsDirectBodyState3D *state) {
    step_support_left = MAX(0.0f, step_support_left - float(state->get_step()));
    if (state->get_linear_velocity().dot(up_direction.normalized()) > 0.1f) {
        step_support_left = 0.0f;
    }
    if (max_step_height > 0.0f) {
        _try_step_up(state);
    }
    if (impact_energy_threshold <= 0.0f && safe_landing_speed <= 0.0f) {
        return;
    }
    constexpr float MIN_OBJECT_SPEED = 1.5f;
    constexpr float JOULES_PER_DAMAGE = 12.0f;
    constexpr float DAMAGE_COOLDOWN = 0.35f;
    const Vector3 up = up_direction.normalized();
    const Basis basis = state->get_transform().basis;
    const float fall_speed = MAX(0.0f, -state->get_linear_velocity().dot(up));
    damage_cooldown = MAX(0.0f, damage_cooldown - float(state->get_step()));
    bool supported = false;
    float severity = 0.0f;
    Vector3 direction;
    bool landing = false;

    for (int i = 0; i < state->get_contact_count(); ++i) {
        const Vector3 normal = basis.xform(state->get_contact_local_normal(i)).normalized();
        const Vector3 object_velocity = state->get_contact_collider_velocity_at_position(i);
        if (normal.dot(up) >= Math::cos(floor_max_angle_rad)) {
            supported = true;
            const float approach = MAX(fall_speed, previous_fall_speed) + object_velocity.dot(up);
            if (!had_support && safe_landing_speed > 0.0f && approach > safe_landing_speed) {
                const float excess = (approach * approach - safe_landing_speed * safe_landing_speed) * 0.5f;
                const float landing_severity = 1.0f + excess / JOULES_PER_DAMAGE;
                if (landing_severity > severity) {
                    severity = landing_severity;
                    direction = -up;
                    landing = true;
                }
            }
        }
        if (impact_energy_threshold <= 0.0f) {
            continue;
        }
        Object *collider = state->get_contact_collider_object(i);
        auto *prop = Object::cast_to<RigidBody3D>(collider);
        if (!prop || prop->is_freeze_enabled() || Object::cast_to<RigidCharacterBody3D>(collider)) {
            continue;
        }
        const float incoming = object_velocity.dot(normal);
        if (incoming < MIN_OBJECT_SPEED) {
            continue;
        }
        const float closing = MAX(0.0f,
                (object_velocity - state->get_contact_local_velocity_at_position(i)).dot(normal));
        const float effective_mass = get_mass() * prop->get_mass() / (get_mass() + prop->get_mass());
        const float energy = 0.5f * effective_mass * closing * closing;
        if (energy >= impact_energy_threshold) {
            const float impact_severity = 1.0f + (energy - impact_energy_threshold) / JOULES_PER_DAMAGE;
            if (impact_severity > severity) {
                severity = impact_severity;
                direction = normal;
                landing = false;
            }
        }
    }
    previous_fall_speed = supported ? 0.0f : fall_speed;
    had_support = supported;
    if (severity >= 1.0f && damage_cooldown <= 0.0f) {
        damage_cooldown = DAMAGE_COOLDOWN;
        const int damage = int(Math::clamp(severity, 1.0f, 12.0f));
        call_deferred("emit_signal", StringName("impact_damage"), damage, direction, landing);
    }
}

void RigidCharacterBody3D::_detect_ceiling_floor_wall() {
    PhysicsServer3D * serv = PhysicsServer3D::get_singleton();
    if (!serv) {
        return;
    }
    _floor_normal = Vector3(0,0,0);
    _state = serv->body_get_direct_state(get_rid());
    _is_on_floor = false;
    _is_on_ceiling = false;
    _is_on_wall = false;
    if (!_state) {
        return;
    }

    AnimatableBody3D * moving_platform = nullptr;
    AnimatableBody3D * ab;

    for(int i=0; i<_state->get_contact_count(); i++) {
        Object * collider = _state->get_contact_collider_object(i);
        if(!collider) {
            // TODO error + abort
        }

        Vector3 contact_pos = to_local(_state->get_contact_collider_position(i));
        Vector3 normal = _state->get_contact_local_normal(i);
        float contact_angle_rad = Math::acos(normal.dot(up_direction));

        // check on wall
        if(
            contact_pos.y > floor_knee_height &&
            contact_pos.y < neck_height &&
            contact_angle_rad > floor_max_angle_rad &&
            contact_angle_rad < ceiling_min_angle_rad
        ) {
            _is_on_wall = true;
            continue;
        }

        // check on ceiling
        if(
            contact_pos.y >= neck_height &&
            (contact_angle_rad >= ceiling_min_angle_rad ||
            Math::is_equal_approx(contact_angle_rad, ceiling_min_angle_rad))
        ) {
            _is_on_ceiling= true;
            continue;
        }

        // check moving platform
        if(normal.y > _floor_normal.y) {
            _floor_normal = normal;
            ab = Object::cast_to<AnimatableBody3D>(collider);
            if(ab != nullptr) {
                moving_platform = ab;
            } else {
                moving_platform = nullptr;
            }
        }

        // check on floor, apply slide
        if(contact_angle_rad <= floor_max_angle_rad || Math::is_equal_approx(contact_angle_rad, floor_max_angle_rad)) {
            _is_on_floor = true;

            if(!floor_stop_on_slope) {
                continue;
            }

            Vector3 normal_force = -get_gravity().length() * get_mass() * Vector3(0,-1,0).slide(normal);
            apply_central_force(normal_force);
        }
    }

    if (!_is_on_floor && step_support_left > 0.0f) {
        _is_on_floor = true;
    }

    if(!platform_move_with) {
        return;
    }

    // move body if on moving platform
    if(moving_platform != nullptr) {
        reparent(moving_platform);
    } else if(_is_on_floor && _initial_parent != nullptr) {
        reparent(_initial_parent);
    }

    Node * p = get_parent();
    ab = Object::cast_to<AnimatableBody3D>(p);
    if(ab == nullptr) {
        return;
    }

    Vector3 platform_vel = serv->body_get_state(ab->get_rid(), PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY);
    Vector3 lin_vel = get_linear_velocity();
    if(!_is_on_floor && lin_vel.dot(platform_vel) <= 0.0f) {
        if(platform_on_exit == PLATFORM_ADD_VEL) {
            lin_vel += platform_vel;
            set_linear_velocity(lin_vel);
        } else if(platform_on_exit == PLATFORM_ADD_UP_VEL && platform_vel.y > 0.0f) {
            lin_vel.y += platform_vel.y;
            set_linear_velocity(lin_vel);
        }
    }
}

void RigidCharacterBody3D::move_and_slide() {
    _detect_ceiling_floor_wall();

    if(target_velocity.is_zero_approx()) {
        return;
    }

    float move_mag = get_mass() * acceleration_magnitude;
    Vector3 move_force = move_mag * target_velocity.normalized();
    float target_speed = target_velocity.length();

    move_force = modify_move_force(move_force);

    if(_is_on_floor) {
        if(_floor_normal.is_normalized() && move_force.normalized().dot(_floor_normal) > 0.1f) {
            move_force = move_force.slide(_floor_normal);
        }
        if(!floor_constant_speed && target_velocity.normalized().dot(_floor_normal) < -0.1f) {
            move_force *= Math::clamp<float>(_floor_normal.dot(up_direction), -1.0f, 1.0f);
            target_speed = target_velocity.slide(_floor_normal).length();
        }
    }

    Vector3 lin_vel = get_linear_velocity();
    Vector3 hor_vel = Vector3(lin_vel.x, 0.0f, lin_vel.z);
    if (target_speed <= CMP_EPSILON) {
        return;
    }
    const Vector3 drag_force = -hor_vel * (move_mag / target_speed);
    // Bound the feedback at very low analog speeds so it can settle within a physics tick.
    const float speed_change = _state ? acceleration_magnitude * _state->get_step() : 0.0f;
    const float response = speed_change > target_speed ? target_speed / speed_change : 1.0f;
    apply_force((move_force + drag_force) * response);
}

Vector3 RigidCharacterBody3D::modify_move_force(Vector3 force) {
    if (has_method("_modify_move_force")) {
        Variant ret = call("_modify_move_force", force);
        if (ret.get_type() == Variant::VECTOR3) {
            return ret;
        }
    }
    return force;
}


void RigidCharacterBody3D::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_max_step_height", "height"), &RigidCharacterBody3D::set_max_step_height);
    ClassDB::bind_method(D_METHOD("get_max_step_height"), &RigidCharacterBody3D::get_max_step_height);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_step_height", PROPERTY_HINT_RANGE, "0,1,0.01,or_greater,suffix:m"),
            "set_max_step_height", "get_max_step_height");

    ClassDB::bind_method(D_METHOD("set_impact_energy_threshold", "joules"), &RigidCharacterBody3D::set_impact_energy_threshold);
    ClassDB::bind_method(D_METHOD("get_impact_energy_threshold"), &RigidCharacterBody3D::get_impact_energy_threshold);
    ClassDB::bind_method(D_METHOD("set_safe_landing_speed", "speed"), &RigidCharacterBody3D::set_safe_landing_speed);
    ClassDB::bind_method(D_METHOD("get_safe_landing_speed"), &RigidCharacterBody3D::get_safe_landing_speed);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "impact_energy_threshold", PROPERTY_HINT_RANGE, "0,100,0.1,or_greater,suffix:J"),
            "set_impact_energy_threshold", "get_impact_energy_threshold");
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "safe_landing_speed", PROPERTY_HINT_RANGE, "0,30,0.1,or_greater,suffix:m/s"),
            "set_safe_landing_speed", "get_safe_landing_speed");
    ADD_SIGNAL(MethodInfo("impact_damage", PropertyInfo(Variant::INT, "damage"),
            PropertyInfo(Variant::VECTOR3, "direction"), PropertyInfo(Variant::BOOL, "landing")));

	// methods
	ClassDB::bind_method(D_METHOD("move_and_slide"), &RigidCharacterBody3D::move_and_slide);
    // ClassDB::bind_method(D_METHOD("_modify_move_force", "force"), &RigidCharacterBody3D::modify_move_force);

	ClassDB::bind_method(D_METHOD("is_on_ceiling"), &RigidCharacterBody3D::is_on_ceiling);
	ClassDB::bind_method(D_METHOD("is_on_ceiling_only"), &RigidCharacterBody3D::is_on_ceiling_only);
	ClassDB::bind_method(D_METHOD("is_on_floor"), &RigidCharacterBody3D::is_on_floor);
	ClassDB::bind_method(D_METHOD("is_on_floor_only"), &RigidCharacterBody3D::is_on_floor_only);
	ClassDB::bind_method(D_METHOD("is_on_wall"), &RigidCharacterBody3D::is_on_wall);
	ClassDB::bind_method(D_METHOD("is_on_wall_only"), &RigidCharacterBody3D::is_on_wall_only);

	// properties
    ClassDB::bind_method(D_METHOD("set_target_velocity", "velocity"), &RigidCharacterBody3D::set_target_velocity);
	ClassDB::bind_method(D_METHOD("get_target_velocity"), &RigidCharacterBody3D::get_target_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "target_velocity"), "set_target_velocity", "get_target_velocity");

    ClassDB::bind_method(D_METHOD("set_acceleration_magnitude", "height"), &RigidCharacterBody3D::set_acceleration_magnitude);
	ClassDB::bind_method(D_METHOD("get_acceleration_magnitude"), &RigidCharacterBody3D::get_acceleration_magnitude);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "acceleration_magnitude"), "set_acceleration_magnitude", "get_acceleration_magnitude");

	ClassDB::bind_method(D_METHOD("set_up_direction", "direction"), &RigidCharacterBody3D::set_up_direction);
	ClassDB::bind_method(D_METHOD("get_up_direction"), &RigidCharacterBody3D::get_up_direction);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "up_direction"), "set_up_direction", "get_up_direction");

	ClassDB::bind_method(D_METHOD("set_neck_height", "height"), &RigidCharacterBody3D::set_neck_height);
	ClassDB::bind_method(D_METHOD("get_neck_height"), &RigidCharacterBody3D::get_neck_height);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "neck_height"), "set_neck_height", "get_neck_height");

	ClassDB::bind_method(D_METHOD("set_ceiling_min_angle_rad", "radians"), &RigidCharacterBody3D::set_ceiling_min_angle_rad);
	ClassDB::bind_method(D_METHOD("get_ceiling_min_angle_rad"), &RigidCharacterBody3D::get_ceiling_min_angle_rad);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ceiling_min_angle", PROPERTY_HINT_RANGE, "0,180,1,radians_as_degrees"), "set_ceiling_min_angle_rad", "get_ceiling_min_angle_rad");

	ClassDB::bind_method(D_METHOD("set_floor_stop_on_slope", "enabled"), &RigidCharacterBody3D::set_floor_stop_on_slope);
	ClassDB::bind_method(D_METHOD("get_floor_stop_on_slope"), &RigidCharacterBody3D::get_floor_stop_on_slope);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "floor_stop_on_slope"), "set_floor_stop_on_slope", "get_floor_stop_on_slope");

	ClassDB::bind_method(D_METHOD("set_floor_constant_speed", "enabled"), &RigidCharacterBody3D::set_floor_constant_speed);
	ClassDB::bind_method(D_METHOD("get_floor_constant_speed"), &RigidCharacterBody3D::get_floor_constant_speed);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "floor_constant_speed"), "set_floor_constant_speed", "get_floor_constant_speed");

	ClassDB::bind_method(D_METHOD("set_floor_knee_height", "height"), &RigidCharacterBody3D::set_floor_knee_height);
	ClassDB::bind_method(D_METHOD("get_floor_knee_height"), &RigidCharacterBody3D::get_floor_knee_height);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "floor_knee_height"), "set_floor_knee_height", "get_floor_knee_height");

	ClassDB::bind_method(D_METHOD("set_floor_max_angle_rad", "radians"), &RigidCharacterBody3D::set_floor_max_angle_rad);
	ClassDB::bind_method(D_METHOD("get_floor_max_angle_rad"), &RigidCharacterBody3D::get_floor_max_angle_rad);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "floor_max_angle", PROPERTY_HINT_RANGE, "0,180,1,radians_as_degrees"), "set_floor_max_angle_rad", "get_floor_max_angle_rad");

	ClassDB::bind_method(D_METHOD("set_platform_move_with", "enabled"), &RigidCharacterBody3D::set_platform_move_with);
	ClassDB::bind_method(D_METHOD("get_platform_move_with"), &RigidCharacterBody3D::get_platform_move_with);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "platform_move_with"), "set_platform_move_with", "get_platform_move_with");

	ClassDB::bind_method(D_METHOD("set_platform_on_exit", "mode"), &RigidCharacterBody3D::set_platform_on_exit);
	ClassDB::bind_method(D_METHOD("get_platform_on_exit"), &RigidCharacterBody3D::get_platform_on_exit);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "platform_on_exit", PROPERTY_HINT_ENUM,
		"Add Velocity,Add Up Velocity,Do Nothing"),
		"set_platform_on_exit", "get_platform_on_exit");

	// enum
	BIND_ENUM_CONSTANT(PLATFORM_ADD_VEL);
	BIND_ENUM_CONSTANT(PLATFORM_ADD_UP_VEL);
	BIND_ENUM_CONSTANT(PLATFORM_DO_NOTHING);
}


void RigidCharacterBody3D::_on_ready() {
    if(Engine::get_singleton()->is_editor_hint()) {
        return;
    }

    // ok if is null
    _initial_parent = get_parent();

    _phys_mat.instantiate();
    _phys_mat->set_friction(0.0f);
    set_physics_material_override(_phys_mat);

    // so character doesn't tip over
    set_axis_lock(PhysicsServer3D::BODY_AXIS_ANGULAR_X, true);
    set_axis_lock(PhysicsServer3D::BODY_AXIS_ANGULAR_Y, true);
    set_axis_lock(PhysicsServer3D::BODY_AXIS_ANGULAR_Z, true);

    set_contact_monitor(true);
    set_max_contacts_reported(16);
}

void RigidCharacterBody3D::_notification(int p_what) {
    switch (p_what) {
		case NOTIFICATION_READY: {
            _on_ready();
            break;
        }
        default:
            break;
    }
}
