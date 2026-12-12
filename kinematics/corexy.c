/*
  corexy.c - corexy kinematics implementation

  Part of grblHAL

  Copyright (c) 2019-2026 Terje Io
  Copyright (c) 2011-2016 Sungeun K. Jeon for Gnea Research LLC

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "../grbl.h"

#if COREXY

#include <math.h>

#include "../hal.h"
#include "../settings.h"
#include "../planner.h"
#include "interface.h"

// CoreXY motor assignments. DO NOT ALTER.
// NOTE: If the A and B motor axis bindings are changed, this effects the CoreXY equations.
#define A_MOTOR X_AXIS // Must be X_AXIS
#define B_MOTOR Y_AXIS // Must be Y_AXIS

static on_report_options_ptr on_report_options;
static travel_limits_ptr check_travel_limits;

// Returns x or y-axis "steps" based on CoreXY motor steps.
inline static int32_t corexy_convert_to_a_motor_steps (mpos_t *steps)
{
    return (steps->values[A_MOTOR] + steps->values[B_MOTOR]) >> 1;
}

inline static int32_t corexy_convert_to_b_motor_steps (mpos_t *steps)
{
    return (steps->values[A_MOTOR] - steps->values[B_MOTOR]) >> 1;
}

// Returns machine position of axis 'idx'. Must be sent a 'step' array.
static coord_data_t *corexy_convert_array_steps_to_mpos (coord_data_t *position, mpos_t *steps)
{
    uint_fast8_t idx;

    position->x = corexy_convert_to_a_motor_steps(steps) / settings.axis[X_AXIS].steps_per_mm;
    position->y = corexy_convert_to_b_motor_steps(steps) / settings.axis[Y_AXIS].steps_per_mm;

    for(idx = Z_AXIS; idx < N_AXIS; idx++)
        position->values[idx] = steps->values[idx] / settings.axis[idx].steps_per_mm;

    return position;
}

// Transform position from cartesian coordinate system to corexy coordinate system
static inline coord_data_t *transform_from_cartesian (coord_data_t *target, coord_data_t *position)
{
    uint_fast8_t idx;

    target->x = position->x + position->y;
    target->y = position->x - position->y;

    for(idx = Z_AXIS; idx < N_AXIS; idx++)
        target->values[idx] = position->values[idx];

    return target;
}

// Transform position from motor (corexy) coordinate system to cartesian coordinate system
static inline coord_data_t *transform_to_cartesian (coord_data_t *target, coord_data_t *position)
{
    uint_fast8_t idx;

    target->x = (position->x + position->y) * 0.5f;
    target->y = (position->x - position->y) * 0.5f;

    for(idx = Z_AXIS; idx < N_AXIS; idx++)
        target->values[idx] = position->values[idx];

    return target;
}

static uint_fast8_t corexy_limits_get_axis_mask (uint_fast8_t idx)
{
    return ((idx == A_MOTOR) || (idx == B_MOTOR)) ? (bit(X_AXIS) | bit(Y_AXIS)) : bit(idx);
}

static void corexy_limits_set_target_pos (uint_fast8_t idx) // fn name?
{
    int32_t axis_position;

    switch(idx) {
        case X_AXIS:
            axis_position = corexy_convert_to_b_motor_steps((mpos_t *)sys.position);
            sys.position[A_MOTOR] = axis_position;
            sys.position[B_MOTOR] = -axis_position;
            break;
        case Y_AXIS:
            sys.position[A_MOTOR] = sys.position[B_MOTOR] = corexy_convert_to_a_motor_steps((mpos_t *)sys.position);
            break;
        default:
            sys.position[idx] = 0;
            break;
    }
}

// Checks and reports if target array exceeds machine travel limits. Returns false if check failed.
// NOTE: target for axes X and Y are in motor coordinates if is_cartesian is false.
static bool corexy_check_travel_limits (float *target, axes_signals_t axes, bool is_cartesian, work_envelope_t *envelope)
{
    if(is_cartesian)
        return check_travel_limits(target, axes, true, envelope);

    coord_data_t cartesian_coords;

    transform_to_cartesian(&cartesian_coords, (coord_data_t *)target);

    return check_travel_limits(cartesian_coords.values, axes, true, envelope);
}

// Set machine positions for homed limit switches. Don't update non-homed axes.
// NOTE: settings.max_travel[] is stored as a negative value.
static void corexy_limits_set_machine_positions (axes_signals_t cycle)
{
    uint_fast8_t idx = N_AXIS;

    if(settings.homing.flags.force_set_origin) {
        do {
            if(cycle.mask & bit(--idx)) switch(idx) {
                case X_AXIS:
                    sys.position[A_MOTOR] = corexy_convert_to_b_motor_steps((mpos_t *)sys.position);
                    sys.position[B_MOTOR] = - sys.position[A_MOTOR];
                    break;
                case Y_AXIS:
                    sys.position[A_MOTOR] = corexy_convert_to_a_motor_steps((mpos_t *)sys.position);
                    sys.position[B_MOTOR] = sys.position[A_MOTOR];
                    break;
                default:
                    sys.position[idx] = 0;
                    break;
            }
        } while (idx);
    } else do {

         coord_data_t *pulloff = limits_homing_pulloff(NULL);

         if(cycle.mask & bit(--idx)) {
             int32_t off_axis_position;
             int32_t set_axis_position = bit_istrue(settings.homing.dir_mask.value, bit(idx))
                                          ? lroundf((settings.axis[idx].max_travel + pulloff->values[idx]) * settings.axis[idx].steps_per_mm)
                                          : lroundf(-pulloff->values[idx] * settings.axis[idx].steps_per_mm);
             switch(idx) {
                 case X_AXIS:
                     off_axis_position = corexy_convert_to_b_motor_steps((mpos_t *)sys.position);
                     sys.position[A_MOTOR] = set_axis_position + off_axis_position;
                     sys.position[B_MOTOR] = set_axis_position - off_axis_position;
                     break;
                 case Y_AXIS:
                     off_axis_position = corexy_convert_to_a_motor_steps((mpos_t *)sys.position);
                     sys.position[A_MOTOR] = off_axis_position + set_axis_position;
                     sys.position[B_MOTOR] = off_axis_position - set_axis_position;
                     break;
                 default:
                     sys.position[idx] = set_axis_position;
                     break;
             }
         }
    } while(idx);
}

static inline float get_distance (coord_data_t *p0, coord_data_t *p1)
{
    uint_fast8_t idx = N_AXIS;
    float distance = 0.0f;

    do {
        idx--;
        distance += (p0->values[idx] - p1->values[idx]) * (p0->values[idx] - p1->values[idx]);
    } while(idx);

    return sqrtf(distance);
}

// called from mc_line() to segment lines if not overridden, default implementation for pass-through
static coord_data_t *kinematics_segment_line (coord_data_t *target, coord_data_t *position, plan_line_data_t *pl_data, bool init)
{
    static uint_fast8_t iterations;
    static coord_data_t trsf;

    if(init) {

        iterations = 2;

        transform_from_cartesian(&trsf, target);

        if(!pl_data->condition.rapid_motion) {

            uint_fast8_t idx;
            coord_data_t cpos;

            cpos.x = (position->x + position->y) * .5f;
            cpos.y = (position->x - position->y) * .5f;
            for(idx = Z_AXIS; idx < N_AXIS; idx++)
                cpos.values[idx] = position->values[idx];

            pl_data->feed_rate *= get_distance(&trsf, position) / get_distance(target, &cpos);
        }
    }

    return iterations-- == 0 ? NULL : &trsf;
}

static axes_signals_t homing_cycle_validate (axes_signals_t cycle)
{
    return (cycle.mask & (X_AXIS_BIT|Y_AXIS_BIT)) == 0 || cycle.mask < 3 ? cycle : (axes_signals_t){0};
}

static float homing_cycle_get_feedrate (axes_signals_t cycle, float feedrate, homing_mode_t mode)
{
    return feedrate * sqrtf(2.0f);
}

static void report_options (bool newopt)
{
    on_report_options(newopt);

    if(!newopt)
        hal.stream.write("[KINEMATICS:CoreXY v2.02]" ASCII_EOL);
}

// Initialize API pointers for CoreXY kinematics
void corexy_init (void)
{
    kinematics.limits_set_target_pos = corexy_limits_set_target_pos;
    kinematics.limits_get_axis_mask = corexy_limits_get_axis_mask;
    kinematics.limits_set_machine_positions = corexy_limits_set_machine_positions;
    kinematics.transform_from_cartesian = transform_from_cartesian;
    kinematics.transform_steps_to_cartesian = corexy_convert_array_steps_to_mpos;
    kinematics.segment_line = kinematics_segment_line;
    kinematics.homing_cycle_validate = homing_cycle_validate;
    kinematics.homing_cycle_get_feedrate = homing_cycle_get_feedrate;

    check_travel_limits = grbl.check_travel_limits;
    grbl.check_travel_limits = corexy_check_travel_limits;

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = report_options;
}

#endif
