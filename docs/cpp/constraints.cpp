#include <stdio.h>

#include "tumble/tumble.h"

using namespace tumble;

static bool near(float a, float b, float tolerance) { return a - b <= tolerance && b - a <= tolerance; }

static void steps(World &world, int count) {
    for (int i = 0; i < count; i++) world::step(world, 1.0f / 60.0f);
}

int main() {
    dispatch::init();
    WorldSettings settings = world_settings::create();
    const uint32_t moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    const uint32_t not_moving = world_settings::add_object_layer(settings, world_settings::add_broadphase_layer(settings));
    world_settings::enable_collision(settings, moving, not_moving);
    World *world = world::create(settings);
    Ref<Shape> nothing = empty::create();
    Ref<Shape> door_shape = box::create({.half_extents = vec3f::make(0.5f, 1.0f, 0.05f)});
    Ref<Shape> ball_shape = sphere::create({.radius = 0.25f});
    Ref<Shape> block_shape = box::create({.half_extents = vec3f::make(0.5f, 0.1f, 0.5f)});

    {
        /* SNIPPET_START: hinge */
        // a door hinged along y at its left edge. it opens a quarter turn at most, and its motor
        // drives it open. a motor's torque is unbounded unless you limit it. an unbounded motor
        // pushes past the hinge limit, so this one has a limit
        BodyId frame = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(0.0f, 1.0f, 0.0f),
        });
        BodyId door = rigid_body::create(*world, {
            .shape = door_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(0.5f, 1.0f, 0.0f),
        });
        const ConstraintId hinge_id = hinge_constraint::create(*world, frame, door, {
            .point_a = vec3f::make(0.0f, 1.0f, 0.0f),
            .point_b = vec3f::make(0.0f, 1.0f, 0.0f),
            .hinge_axis_a = vec3f::make(0.0f, 1.0f, 0.0f),
            .hinge_axis_b = vec3f::make(0.0f, 1.0f, 0.0f),
            .normal_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
            .normal_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
            .limits_min = 0.0f,
            .limits_max = 0.5f * scalar::PI,
            .motor_settings = {.min_torque_limit = -100.0f, .max_torque_limit = 100.0f},
        });

        // the id names the constraint. get returns its record for changes, valid until the next
        // hinge create
        HingeConstraint *hinge = hinge_constraint::get(*world, hinge_id);
        hinge_constraint::set_motor_state(*hinge, MotorState::VELOCITY);
        hinge_constraint::set_target_angular_velocity(*hinge, 2.0f);
        /* SNIPPET_END: hinge */
        /* HIDE_START */
        steps(*world, 90);
        if (!near(hinge_constraint::get_current_angle(*hinge_constraint::get(*world, hinge_id)), 0.5f * scalar::PI, 0.05f)) return 1;
        /* HIDE_END */

        /* SNIPPET_START: remove */
        // remove it, or remove either body. after that, the id resolves to nothing
        constraints::remove(*world, hinge_id);
        /* SNIPPET_END: remove */
        /* HIDE_START */
        if (hinge_constraint::get(*world, hinge_id) != nullptr || constraints::remove(*world, hinge_id)) return 1;
        rigid_body::remove(*world, door);
        rigid_body::remove(*world, frame);
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: point */
        // a pendulum. the ball hangs 2 m below the point it swings about. a static body with an
        // empty shape is the anchor
        BodyId anchor = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(10.0f, 5.0f, 0.0f),
        });
        BodyId bob = rigid_body::create(*world, {
            .shape = ball_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(12.0f, 5.0f, 0.0f),
        });
        point_constraint::create(*world, anchor, bob, {
            .point_a = vec3f::make(10.0f, 5.0f, 0.0f),
            .point_b = vec3f::make(10.0f, 5.0f, 0.0f),
        });
        /* SNIPPET_END: point */
        /* HIDE_START */
        steps(*world, 90);
        const float dx = vec3f::x(rigid_body::get_position(*world, bob)) - 10.0f, dy = vec3f::y(rigid_body::get_position(*world, bob)) - 5.0f;
        if (!near(scalar::sqrt(dx * dx + dy * dy), 2.0f, 0.02f) || vec3f::y(rigid_body::get_position(*world, bob)) > 4.9f) return 1;
        /* HIDE_END */

        /* SNIPPET_START: distance */
        // a bungee. a spring pulls it back past 3 m. a min or max of -1 keeps the starting distance
        BodyId jumper = rigid_body::create(*world, {
            .shape = ball_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(14.0f, 5.0f, 0.0f),
        });
        distance_constraint::create(*world, anchor, jumper, {
            .point_a = vec3f::make(10.0f, 5.0f, 0.0f),
            .point_b = vec3f::make(14.0f, 5.0f, 0.0f),
            .min_distance = 0.0f,
            .max_distance = 3.0f,
            .spring_settings = {
                .mode = SpringMode::FREQUENCY_AND_DAMPING,
                .frequency_or_stiffness = 2.0f,
                .damping = 0.5f,
            },
        });
        /* SNIPPET_END: distance */
        /* HIDE_START */
        steps(*world, 240);
        const float jx = vec3f::x(rigid_body::get_position(*world, jumper)) - 10.0f, jy = vec3f::y(rigid_body::get_position(*world, jumper)) - 5.0f;
        if (scalar::sqrt(jx * jx + jy * jy) > 3.3f) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: slider */
        // a lift. the platform slides along y only, and its position motor holds it 2 m up the
        // rail. a position motor drives through a spring, so a load makes it sag. at 10 Hz this
        // spring sags by only millimetres
        BodyId rail = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(20.0f, 0.0f, 0.0f),
        });
        BodyId platform = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(20.0f, 0.0f, 0.0f),
        });
        const ConstraintId lift_id = slider_constraint::create(*world, rail, platform, {
            .slider_axis_a = vec3f::make(0.0f, 1.0f, 0.0f),
            .slider_axis_b = vec3f::make(0.0f, 1.0f, 0.0f),
            .normal_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
            .normal_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
            .auto_detect_point = true,
            .limits_min = 0.0f,
            .limits_max = 5.0f,
            .motor_settings = {.spring = {.frequency_or_stiffness = 10.0f, .damping = 1.0f}},
        });

        SliderConstraint *lift = slider_constraint::get(*world, lift_id);
        slider_constraint::set_motor_state(*lift, MotorState::POSITION);
        slider_constraint::set_target_position(*lift, 2.0f);
        /* SNIPPET_END: slider */
        /* HIDE_START */
        steps(*world, 240);
        if (!near(slider_constraint::get_current_position(*world, *slider_constraint::get(*world, lift_id)), 2.0f, 0.005f)) return 1;
        if (!near(vec3f::y(rigid_body::get_position(*world, platform)), 2.0f, 0.005f)) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: fixed */
        // a weld. the two bodies keep their relative pose and move as one
        BodyId left = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(30.0f, 3.0f, 0.0f),
        });
        BodyId right = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(31.0f, 3.0f, 0.0f),
        });
        fixed_constraint::create(*world, left, right, {.auto_detect_point = true});
        /* SNIPPET_END: fixed */
        /* HIDE_START */
        steps(*world, 60);
        const Vec3f apart = vec3f::subtract(rigid_body::get_position(*world, right), rigid_body::get_position(*world, left));
        if (!near(vec3f::x(apart), 1.0f, 0.01f) || !near(vec3f::y(apart), 0.0f, 0.01f) || vec3f::y(rigid_body::get_position(*world, left)) > 2.5f) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: ragdoll */
        // a shoulder. the arm swings within a 45 degree cone around the twist axis, here x. it
        // twists up to 30 degrees either way. a cone constraint is the same without the twist limits
        BodyId torso = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(40.0f, 3.0f, 0.0f),
        });
        BodyId arm = rigid_body::create(*world, {
            .shape = ball_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(40.5f, 3.0f, 0.0f),
        });
        swing_twist_constraint::create(*world, torso, arm, {
            .point_a = vec3f::make(40.0f, 3.0f, 0.0f),
            .point_b = vec3f::make(40.0f, 3.0f, 0.0f),
            .twist_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
            .plane_axis_a = vec3f::make(0.0f, 0.0f, 1.0f),
            .twist_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
            .plane_axis_b = vec3f::make(0.0f, 0.0f, 1.0f),
            .normal_half_cone_angle = 0.25f * scalar::PI,
            .plane_half_cone_angle = 0.25f * scalar::PI,
            .twist_min_angle = -scalar::PI / 6.0f,
            .twist_max_angle = scalar::PI / 6.0f,
        });
        /* SNIPPET_END: ragdoll */
        /* HIDE_START */
        steps(*world, 120);
        // gravity pulls the arm down until the cone stops it 45 degrees below the twist axis
        const float ax = vec3f::x(rigid_body::get_position(*world, arm)) - 40.0f, ay = vec3f::y(rigid_body::get_position(*world, arm)) - 3.0f;
        if (!near(scalar::atan2(-ay, ax), 0.25f * scalar::PI, 0.05f)) return 1;
        BodyId cone_arm = rigid_body::create(*world, {
            .shape = ball_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(40.5f, 6.0f, 0.0f),
        });
        BodyId cone_anchor = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(40.0f, 6.0f, 0.0f),
        });
        /* HIDE_END */

        /* SNIPPET_START: cone */
        cone_constraint::create(*world, cone_anchor, cone_arm, {
            .point_a = vec3f::make(40.0f, 6.0f, 0.0f),
            .twist_axis_a = vec3f::make(1.0f, 0.0f, 0.0f),
            .point_b = vec3f::make(40.0f, 6.0f, 0.0f),
            .twist_axis_b = vec3f::make(1.0f, 0.0f, 0.0f),
            .half_cone_angle = 0.25f * scalar::PI,
        });
        /* SNIPPET_END: cone */
        /* HIDE_START */
        steps(*world, 120);
        const float cx = vec3f::x(rigid_body::get_position(*world, cone_arm)) - 40.0f, cy = vec3f::y(rigid_body::get_position(*world, cone_arm)) - 6.0f;
        if (!near(scalar::atan2(-cy, cx), 0.25f * scalar::PI, 0.05f)) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: six-dof */
        // each axis has its own setting. here the body slides along x up to a metre either way and
        // turns about y. the other axes are locked
        BodyId base = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(50.0f, 3.0f, 0.0f),
        });
        BodyId cart = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(50.0f, 3.0f, 0.0f),
        });

        SixDOFConstraintSettings rails;
        rails.point_a = vec3f::make(50.0f, 3.0f, 0.0f);
        rails.point_b = vec3f::make(50.0f, 3.0f, 0.0f);
        for (uint32_t axis = 0; axis < SixDOFConstraint::Axis::NUM; axis++) {
            rails.limit_min[axis] = 0.0f;
            rails.limit_max[axis] = 0.0f;
        }
        rails.limit_min[SixDOFConstraint::Axis::TRANSLATION_X] = -1.0f;
        rails.limit_max[SixDOFConstraint::Axis::TRANSLATION_X] = 1.0f;
        rails.limit_min[SixDOFConstraint::Axis::ROTATION_Y] = -scalar::PI;
        rails.limit_max[SixDOFConstraint::Axis::ROTATION_Y] = scalar::PI;
        six_dof_constraint::create(*world, base, cart, rails);

        rigid_body::set_linear_velocity(*world, cart, vec3f::make(5.0f, 0.0f, 0.0f));
        /* SNIPPET_END: six-dof */
        /* HIDE_START */
        steps(*world, 60);
        // held up against gravity, stopped at the end of its rail
        if (!near(vec3f::y(rigid_body::get_position(*world, cart)), 3.0f, 0.02f) || vec3f::x(rigid_body::get_position(*world, cart)) > 51.05f) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: breaking */
        // a breakable joint. a constraint whose force or torque reaches its threshold in a step
        // makes a joint event for that step. here each one disables its constraint, so it holds
        // nothing until you enable it again
        BodyId hook = rigid_body::create(*world, {
            .shape = nothing,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(60.0f, 5.0f, 0.0f),
        });
        BodyId weight = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(60.0f, 4.0f, 0.0f),
        });
        const ConstraintId rope = point_constraint::create(*world, hook, weight, {
            .point_a = vec3f::make(60.0f, 5.0f, 0.0f),
            .point_b = vec3f::make(60.0f, 5.0f, 0.0f),
            .force_threshold = 5000.0f,
        });
        for (int i = 0; i < 120; i++) {
            if (i >= 60) rigid_body::add_force(*world, weight, vec3f::make(0.0f, -100000.0f, 0.0f), true);
            world::step(*world, 1.0f / 60.0f);
            for (uint32_t j = 0; j < world->events.joints.length; j++) {
                const ConstraintId overloaded = world->events.joints[j].constraint_id;
                constraints::get(world->constraints, overloaded)->enabled = false;
            }
            // or read the force it holds with, N, and its torque, N m
            const Vec3f force = constraints::get_constraint_force(world->constraints, rope);
            /* HIDE_START */
            if (i == 59 && (!constraints::get(world->constraints, rope)->enabled ||
                            !near(vec3f::y(force), 9.81f * rigid_body::get_mass(*world, weight), 10.0f))) {
                return 1;
            }
            /* HIDE_END */
        }
        /* SNIPPET_END: breaking */
        /* HIDE_START */
        if (constraints::get(world->constraints, rope)->enabled || vec3f::y(rigid_body::get_position(*world, weight)) > 3.0f) return 1;
        /* HIDE_END */
    }

    {
        /* SNIPPET_START: collide-connected */
        // a lid hinged to the box it rests on. bodies a constraint joins do not collide unless it has
        // collide_connected, so without it the lid would swing down through the box
        BodyId crate = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = not_moving,
            .motion_type = MotionType::STATIC,
            .position = vec3f::make(70.0f, 0.9f, 0.0f),
        });
        BodyId lid = rigid_body::create(*world, {
            .shape = block_shape,
            .object_layer = moving,
            .motion_type = MotionType::DYNAMIC,
            .position = vec3f::make(70.0f, 1.1f, 0.0f),
        });
        const ConstraintId lid_hinge = hinge_constraint::create(*world, crate, lid, {
            .point_a = vec3f::make(69.5f, 1.0f, 0.0f),
            .point_b = vec3f::make(69.5f, 1.0f, 0.0f),
            .hinge_axis_a = vec3f::axis_z(),
            .hinge_axis_b = vec3f::axis_z(),
            .normal_axis_a = vec3f::axis_x(),
            .normal_axis_b = vec3f::axis_x(),
            .collide_connected = true,
        });
        /* SNIPPET_END: collide-connected */
        steps(*world, 60);
        if (!near(vec3f::y(rigid_body::get_position(*world, lid)), 1.1f, 0.02f)) return 1;
        /* SNIPPET_START: collide-connected-off */
        // turned off, the pair between them and its contacts are dropped at once. it wakes neither body
        constraints::set_collide_connected(*world, lid_hinge, false);
        rigid_body::wake(*world, lid);
        /* SNIPPET_END: collide-connected-off */
        steps(*world, 60);
        if (vec3f::x(rigid_body::get_position(*world, lid)) > 69.9f || constraints::get_collide_connected(world->constraints, lid_hinge)) return 1;
    }

    world::destroy(world);
    block_shape = nullptr;
    ball_shape = nullptr;
    door_shape = nullptr;
    nothing = nullptr;
    return 0;
}
