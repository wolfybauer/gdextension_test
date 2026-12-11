#include "humanoid/humanoid_rig_3d.hpp"

#include "godot_cpp/classes/animation.hpp"
#include "godot_cpp/classes/animation_player.hpp"

#include <array>
#include "godot_cpp/classes/bone_attachment3d.hpp"
#include "godot_cpp/classes/look_at_modifier3d.hpp"
#include "godot_cpp/classes/skeleton3d.hpp"
#include "godot_cpp/core/class_db.hpp"
#include "godot_cpp/core/math.hpp"
#include "godot_cpp/variant/utility_functions.hpp"

namespace godot {
namespace {

bool play_clip(AnimationPlayer *player, const StringName &clip, double blend, double speed) {
    const StringName qualified = String("main/") + String(clip);
    if (!player || !player->has_animation(qualified)) {
        return false;
    }
    player->play(qualified, blend, speed);
    return true;
}

double closest_stride_time(const Ref<Animation> &previous, double previous_time, const Ref<Animation> &next) {
    const std::array<NodePath, 4> stride_bones = {
        NodePath("%GeneralSkeleton:LeftUpperLeg"), NodePath("%GeneralSkeleton:LeftLowerLeg"),
        NodePath("%GeneralSkeleton:RightUpperLeg"), NodePath("%GeneralSkeleton:RightLowerLeg"),
    };
    std::array<Quaternion, 4> previous_pose;
    std::array<int, 4> next_tracks;
    for (size_t i = 0; i < stride_bones.size(); ++i) {
        const int previous_track = previous->find_track(stride_bones[i], Animation::TYPE_ROTATION_3D);
        next_tracks[i] = next->find_track(stride_bones[i], Animation::TYPE_ROTATION_3D);
        if (previous_track < 0 || next_tracks[i] < 0) {
            return previous_time / previous->get_length() * next->get_length();
        }
        previous_pose[i] = previous->rotation_track_interpolate(previous_track, previous_time);
    }

    // Walk and run cycles can start on different feet. Match the leg pose once at the gait change.
    constexpr int SAMPLES = 24;
    double best_score = -1.0;
    double best_time = 0.0;
    for (int sample = 0; sample < SAMPLES; ++sample) {
        const double time = next->get_length() * sample / SAMPLES;
        double score = 0.0;
        for (size_t i = 0; i < stride_bones.size(); ++i) {
            const Quaternion rotation = next->rotation_track_interpolate(next_tracks[i], time);
            score += Math::abs(rotation.dot(previous_pose[i]));
        }
        if (score > best_score) {
            best_score = score;
            best_time = time;
        }
    }
    return best_time;
}

AnimationPlayer *add_layer(Node3D *model, const StringName &name, const Ref<AnimationLibrary> &library) {
    auto *player = memnew(AnimationPlayer);
    player->set_name(name);
    player->set_root_node(NodePath(".."));
    player->add_animation_library("main", library);
    model->add_child(player);
    return player;
}

BoneAttachment3D *add_socket(Skeleton3D *skeleton, const StringName &name, const StringName &bone) {
    auto *socket = memnew(BoneAttachment3D);
    socket->set_name(name);
    socket->set_bone_name(bone);
    skeleton->add_child(socket);
    return socket;
}

} // namespace

bool HumanoidRig3D::configure(const Ref<PackedScene> &model_scene, const Ref<AnimationLibrary> &torso_library,
        const Ref<AnimationLibrary> &legs_library, bool faces_positive_z,
        const StringName &chest_bone, const StringName &hand_bone, const StringName &stow_bone) {
    if (!is_inside_tree() || model_scene.is_null() || torso_library.is_null() || legs_library.is_null()) {
        UtilityFunctions::push_warning("HumanoidRig3D needs to be in the scene tree with a model and both animation libraries.");
        return false;
    }

    Node *instance = model_scene->instantiate();
    if (!instance) {
        return false;
    }
    Node3D *new_model = Object::cast_to<Node3D>(instance);
    const TypedArray<Node> skeletons = instance->find_children("*", "Skeleton3D", true, false);
    Skeleton3D *new_skeleton = skeletons.size() == 1 ? Object::cast_to<Skeleton3D>(skeletons[0]) : nullptr;
    if (!new_model || !new_skeleton || new_skeleton->find_bone(chest_bone) < 0 ||
            new_skeleton->find_bone(hand_bone) < 0 || new_skeleton->find_bone(stow_bone) < 0) {
        UtilityFunctions::push_warning("HumanoidRig3D needs a Node3D model with one skeleton and valid chest, hand, and stow bones.");
        memdelete(instance);
        return false;
    }

    for (const Variant &node : instance->find_children("*", "AnimationPlayer", true, false)) {
        auto *imported = Object::cast_to<AnimationPlayer>(node);
        imported->set_autoplay("");
        imported->set_active(false);
    }

    auto *new_torso = add_layer(new_model, "TorsoPlayer", torso_library);
    auto *new_legs = add_layer(new_model, "LegsPlayer", legs_library);
    auto *new_hand = add_socket(new_skeleton, "HandSocket", hand_bone);
    auto *new_stow = add_socket(new_skeleton, "StowSocket", stow_bone);

    auto *new_target = memnew(Node3D);
    new_target->set_name("AimTarget");
    new_model->add_child(new_target);

    auto *new_aim = memnew(LookAtModifier3D);
    new_aim->set_name("ChestAim");
    new_aim->set_active(false);
    new_aim->set_bone_name(chest_bone);
    new_aim->set_forward_axis(faces_positive_z ? SkeletonModifier3D::BONE_AXIS_PLUS_Z : SkeletonModifier3D::BONE_AXIS_MINUS_Z);
    new_skeleton->add_child(new_aim);

    if (faces_positive_z) {
        new_model->rotate_y(Math::deg_to_rad(180.0f));
    }
    add_child(new_model);
    new_aim->set_target_node(new_aim->get_path_to(new_target));
    if (model) {
        // Keep gear attached across a model swap without recreating the gear nodes.
        while (hand->get_child_count() > 0) {
            hand->get_child(0)->reparent(new_hand, false);
        }
        while (stow->get_child_count() > 0) {
            stow->get_child(0)->reparent(new_stow, false);
        }
        remove_child(model);
        model->queue_free();
    }

    model = new_model;
    skeleton = new_skeleton;
    torso = new_torso;
    legs = new_legs;
    hand = new_hand;
    stow = new_stow;
    aim = new_aim;
    aim_target = new_target;
    torso->connect("animation_finished", callable_mp(this, &HumanoidRig3D::on_torso_finished));
    update_aim_weapon_mount();
    return true;
}

bool HumanoidRig3D::play_torso(const StringName &clip, double blend, double speed) {
    return play_clip(torso, clip, blend, speed);
}

bool HumanoidRig3D::play_legs(const StringName &clip, double blend, double speed) {
    return play_clip(legs, clip, blend, speed);
}

bool HumanoidRig3D::play_locomotion(const Vector2 &local_motion, const StringName &stance, double blend) {
    String prefix = "aim_";
    if (Math::abs(local_motion.x) > Math::abs(local_motion.y)) {
        prefix = local_motion.x > 0.0f ? "right_" : "left_";
    } else if (!Math::is_zero_approx(local_motion.y)) {
        prefix = local_motion.y > 0.0f ? "fwd_" : "back_";
    }
    const String run_clip = prefix + String(stance);
    const float strength = local_motion.length();
    if (!legs) {
        return false;
    }
    if (local_motion.is_zero_approx()) {
        return play_legs(StringName(run_clip), blend, 1.0);
    }

    // Give the gait change a small dead band so a steady stick does not restart the blend.
    const StringName previous_name = legs->get_current_animation();
    const bool walking = String(previous_name).begins_with("main/walk_");
    const float run_threshold = walking ? 0.69f : 0.55f;
    const String walk_clip = "walk_" + prefix.trim_suffix("_");
    const bool next_is_walk = strength < run_threshold && legs->has_animation(StringName("main/" + walk_clip));
    const StringName clip = next_is_walk ? walk_clip : run_clip;
    const double cadence = next_is_walk ? Math::clamp(double(strength) / 0.50, 0.45, 1.35) :
            Math::clamp(double(strength), 0.65, 1.0);

    const bool gait_changed = walking != next_is_walk && (walking || previous_name == StringName("main/" + run_clip));
    const StringName next_name = String("main/") + String(clip);
    if (!gait_changed || !legs->has_animation(previous_name) || !legs->has_animation(next_name)) {
        return play_legs(clip, blend, cadence);
    }

    const Ref<Animation> previous = legs->get_animation(previous_name);
    const Ref<Animation> next = legs->get_animation(next_name);
    const double entry = closest_stride_time(previous, legs->get_current_animation_position(), next);
    play_legs(clip, MAX(blend, 0.28), cadence);
    legs->seek(entry);
    return true;
}

bool HumanoidRig3D::mount_weapon(Node3D *weapon, bool equipped) {
    BoneAttachment3D *socket = equipped ? hand : stow;
    if (!weapon || !socket || weapon == socket || weapon->is_ancestor_of(socket)) {
        return false;
    }
    if (weapon->get_parent() == socket) {
        return true;
    }
    if (weapon->get_parent()) {
        weapon->reparent(socket, false);
    } else {
        socket->add_child(weapon);
    }
    return weapon->get_parent() == socket;
}

void HumanoidRig3D::configure_aim_weapon(Node3D *weapon, const Transform3D &grip, const Transform3D &stow_mount) {
    aim_weapon_id = weapon ? ObjectID(weapon->get_instance_id()) : ObjectID();
    weapon_grip = grip;
    weapon_stow = stow_mount;
    update_aim_weapon_mount();
}

void HumanoidRig3D::set_weapon_aiming(bool aiming) {
    if (weapon_aiming != aiming) {
        weapon_aiming = aiming;
        update_aim_weapon_mount();
    }
}

void HumanoidRig3D::update_aim_weapon_mount() {
    if (!aim_weapon_id.is_valid()) {
        return;
    }
    auto *weapon = Object::cast_to<Node3D>(ObjectDB::get_instance(aim_weapon_id));
    if (mount_weapon(weapon, weapon_aiming)) {
        weapon->set_transform(weapon_aiming ? weapon_grip : weapon_stow);
    }
}

void HumanoidRig3D::set_aim_target(const Vector3 &world_position) {
    if (aim) {
        aim_target->set_global_position(world_position);
        aim->set_active(true);
    }
}

void HumanoidRig3D::clear_aim() {
    if (aim) {
        aim->set_active(false);
    }
}

Skeleton3D *HumanoidRig3D::get_skeleton() const { return skeleton; }
AnimationPlayer *HumanoidRig3D::get_torso_player() const { return torso; }
AnimationPlayer *HumanoidRig3D::get_legs_player() const { return legs; }
BoneAttachment3D *HumanoidRig3D::get_hand_socket() const { return hand; }
BoneAttachment3D *HumanoidRig3D::get_stow_socket() const { return stow; }

void HumanoidRig3D::on_torso_finished(const StringName &clip) {
    emit_signal("torso_animation_finished", clip);
}

void HumanoidRig3D::_bind_methods() {
    ClassDB::bind_method(D_METHOD("configure", "model_scene", "torso_library", "legs_library", "faces_positive_z",
                                 "chest_bone", "hand_bone", "stow_bone"),
            &HumanoidRig3D::configure, DEFVAL(false), DEFVAL(StringName("Chest")), DEFVAL(StringName("RightHand")), DEFVAL(StringName("Spine")));
    ClassDB::bind_method(D_METHOD("play_torso", "clip", "blend", "speed"), &HumanoidRig3D::play_torso, DEFVAL(-1.0), DEFVAL(1.0));
    ClassDB::bind_method(D_METHOD("play_legs", "clip", "blend", "speed"), &HumanoidRig3D::play_legs, DEFVAL(-1.0), DEFVAL(1.0));
    ClassDB::bind_method(D_METHOD("play_locomotion", "local_motion", "stance", "blend"), &HumanoidRig3D::play_locomotion, DEFVAL(0.15));
    ClassDB::bind_method(D_METHOD("mount_weapon", "weapon", "equipped"), &HumanoidRig3D::mount_weapon);
    ClassDB::bind_method(D_METHOD("configure_aim_weapon", "weapon", "grip", "stow_mount"), &HumanoidRig3D::configure_aim_weapon);
    ClassDB::bind_method(D_METHOD("set_weapon_aiming", "aiming"), &HumanoidRig3D::set_weapon_aiming);
    ClassDB::bind_method(D_METHOD("set_aim_target", "world_position"), &HumanoidRig3D::set_aim_target);
    ClassDB::bind_method(D_METHOD("clear_aim"), &HumanoidRig3D::clear_aim);
    ClassDB::bind_method(D_METHOD("get_skeleton"), &HumanoidRig3D::get_skeleton);
    ClassDB::bind_method(D_METHOD("get_torso_player"), &HumanoidRig3D::get_torso_player);
    ClassDB::bind_method(D_METHOD("get_legs_player"), &HumanoidRig3D::get_legs_player);
    ClassDB::bind_method(D_METHOD("get_hand_socket"), &HumanoidRig3D::get_hand_socket);
    ClassDB::bind_method(D_METHOD("get_stow_socket"), &HumanoidRig3D::get_stow_socket);
    ADD_SIGNAL(MethodInfo("torso_animation_finished", PropertyInfo(Variant::STRING_NAME, "clip")));
}

} // namespace godot
