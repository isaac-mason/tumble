#pragma once

#include <stdint.h>

#include "tumble/config.h"
#include "tumble/math/scalar.h"
#include "tumble/physics/constraints/constraint_part/spring_settings.h"

TUMBLE_NAMESPACE_BEGIN

enum class MotorState : uint32_t {
    /** free spinning */
    OFF = 0,
    /** drives to a target velocity */
    VELOCITY = 1,
    /** drives to a target position through the spring */
    POSITION = 2,
    /** drives to both the target position and the target velocity */
    POSITION_AND_VELOCITY = 3,
};

struct MotorSettings {
    /** drives the position motor; unused by a velocity motor. 2 hz, critically damped by default */
    SpringSettings spring = {SpringMode::FREQUENCY_AND_DAMPING, 2.0f, 1.0f};
    /** the most force a linear velocity motor applies either way, N; 0 by default, so a velocity motor does nothing until it is given one */
    float max_motor_force = 0.0f;
    /** the most torque an angular velocity motor applies either way, N m; 0 by default, so a velocity motor does nothing until it is given one */
    float max_motor_torque = 0.0f;
    /** the most force the spring of a linear position motor applies either way, N */
    float max_spring_force = scalar::FLOAT_MAX;
    /** the most torque the spring of an angular position motor applies either way, N m */
    float max_spring_torque = scalar::FLOAT_MAX;
};

namespace motor_settings {

inline MotorSettings create() { return {}; }

inline bool is_valid(const MotorSettings &settings) {
    return settings.spring.frequency_or_stiffness >= 0.0f && settings.spring.damping >= 0.0f &&
           settings.max_motor_force >= 0.0f && settings.max_motor_torque >= 0.0f && settings.max_spring_force >= 0.0f &&
           settings.max_spring_torque >= 0.0f;
}

}  // namespace motor_settings

TUMBLE_NAMESPACE_END
