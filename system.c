/*
  system.c - Handles system level commands and real-time processes

  Part of grblHAL

  Copyright (c) 2017-2026 Terje Io
  Copyright (c) 2014-2016 Sungeun K. Jeon for Gnea Research LLC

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

#include <math.h>
#include <string.h>

#include "hal.h"
#include "motion_control.h"
#include "protocol.h"
#include "tool_change.h"
#include "state_machine.h"
#include "machine_limits.h"
#ifdef KINEMATICS_API
#include "kinematics/interface.h"
#endif

static uint8_t n_axis = N_AXIS;

/*! \internal \brief Simple hypotenuse computation function.
\param x length
\param y height
\returns length of hypotenuse
 */
inline static float hypot_f (float x, float y)
{
    return sqrtf(x * x + y * y);
}

FLASHMEM uint8_t system_claim_axis (void)
{
    return n_axis > 3 ? n_axis-- : 0;
}

uint8_t system_n_axis (void)
{
    return n_axis;
}

FLASHMEM uint8_t system_axis_mask (void)
{
    uint8_t axis_mask = 0;
    uint_fast32_t idx = n_axis;

    while(idx--)
        axis_mask = (axis_mask << 1) | 1;

    return axis_mask;
}

void system_init_switches (void)
{
    control_signals_t signals = hal.control.get_state();

    sys.flags.block_delete_enabled = signals.block_delete;
    sys.flags.single_block = signals.single_block;
    sys.flags.optional_stop_enable = signals.stop_enable;
}

/*! \brief Pin change interrupt handler for pin-out commands, i.e. cycle start, feed hold, reset etc.
Mainly sets the realtime command execute variable to have the main program execute these when
its ready. This works exactly like the character-based realtime commands when picked off
directly from the incoming data stream.
\param signals a \a control_signals_t union holding status of the signals.
*/
ISR_CODE void ISR_FUNC(control_interrupt_handler)(control_signals_t signals)
{
    ISR_FLASH_CONST control_signals_t onoff_signals = {
       .block_delete = On,
       .single_block = On,
       .stop_enable = On,
       .deasserted = On
    };
    ISR_FLASH_CONST control_signals_t critical_signals = {
       .reset = On,
       .e_stop = On,
       .motor_fault = On
    };

    if(signals.deasserted) {
        if(signals.probe_disconnected) {
            signals.probe_disconnected = Off;
            task_add_immediate(probe_connected_event, (void *)1);
        }
        signals.bits &= onoff_signals.bits;
    }

    if(signals.bits) {

        control_signals_t event_signals = {};

        sys.last_event.control.bits = signals.bits;

        if(signals.bits & critical_signals.bits) {
            if(state_get() != STATE_ESTOP)
                mc_reset();
        } else {

            if(signals.safety_door_ajar && hal.signals_cap.safety_door_ajar && !gc_state.flags.tool_change) {
                sys.flags.is_parking = false;
                if(settings.safety_door.flags.ignore_when_idle) {
                    // Only stop the spindle (laser off) when idle or jogging,
                    // this to allow positioning the controlled point (spindle) when door is open.
                    // NOTE: at least for lasers there should be an external interlock blocking laser power.
                    if(state_get() != STATE_IDLE && state_get() != STATE_JOG)
                        system_set_exec_state_flag(EXEC_SAFETY_DOOR);
                    if(gc_spindle_get(0)->hal->cap.laser) // Turn off spindle immediately (laser) when in laser mode
                        spindle_all_off(true);
                } else
                    system_set_exec_state_flag(EXEC_SAFETY_DOOR);
            }

            if(signals.probe_overtravel || signals.tls_overtravel) {
                event_signals.probe_overtravel = On;
                event_signals.tls_overtravel = signals.tls_overtravel;
                limit_signals_t overtravel = { .min.z = On};
                hal.limits.interrupt_callback(overtravel);
                // TODO: add message?
            } else if(signals.probe_triggered) {
                if(sys.probing_state == Probing_Off && (state_get() & (STATE_CYCLE|STATE_JOG))) {
                    system_set_exec_state_flag(EXEC_STOP);
                    sys.alarm_pending = Alarm_ProbeProtect;
                } else
                    hal.probe.configure(false, false);
            } else if(signals.probe_disconnected) {
                event_signals.probe_disconnected = On;
                if(sys.probing_state == Probing_Active && state_get() == STATE_CYCLE) {
                    system_set_exec_state_flag(EXEC_FEED_HOLD);
                    sys.alarm_pending = Alarm_ProbeProtect;
                } else
                    task_add_immediate(probe_connected_event, NULL);
            } else if(signals.feed_hold)
                system_set_exec_state_flag(EXEC_FEED_HOLD);
            else if(signals.cycle_start)
                event_signals.cycle_start = On;

            if(signals.block_delete)
                sys.flags.block_delete_enabled = !signals.deasserted;

            if(signals.single_block)
                sys.flags.single_block = !signals.deasserted;

            if(signals.stop_enable)
                sys.flags.optional_stop_enable = !signals.deasserted;

            event_signals.bits |= (signals.bits & (control_signals_t){ .block_delete = On, .single_block = On, .stop_enable = On }.bits);

            if(event_signals.bits) {

                if(grbl.on_control_signals_changed)
                    grbl.on_control_signals_changed(signals);

                if(event_signals.cycle_start) {
                    system_set_exec_state_flag(EXEC_CYCLE_START);
                    report_add_realtime(Report_CycleStart);
                    gc_state.flags.tool_change = false;
                    if(grbl.on_cycle_start)
                        grbl.on_cycle_start();
                }
            }
        }
    }
}

/*! \brief Executes user startup scripts, if stored.
*/
FLASHMEM void system_execute_startup (void *data)
{
    if(hal.nvs.type != NVS_None) {

        uint_fast8_t idx;
        char line[sizeof(stored_line_t)];
        bool single_block = sys.flags.single_block;
        sys.flags.single_block = Off; // Disable single block mode when executing startup code.

        for(idx = 0; idx < N_STARTUP_LINE; idx++) {
            if(!settings_read_startup_line(idx, line))
                report_execute_startup_message(line, Status_SettingReadFail);
            else {
                char *block = strtok(line, "|");
                while(block) {
                    report_execute_startup_message(block, gc_execute_block(block));
                    block = strtok(NULL, "|");
                };
            }
        }

        sys.flags.single_block = single_block;
    }
}

FLASHMEM static status_code_t read_int (char *s, int32_t *value)
{
    uint_fast8_t counter = 0;
    float parameter;
    if(!read_float(s, &counter, &parameter))
        return Status_BadNumberFormat;

    if(parameter - truncf(parameter) != 0.0f)
        return Status_InvalidStatement;

    *value = (int32_t)parameter;

    return Status_OK;
}

//
// System commands
//

// Reset spindle encoder data
FLASHMEM static status_code_t spindle_reset_data (sys_state_t state, char *args)
{
    spindle_t *spindle = gc_spindle_get(-1);

    if(spindle->hal->reset_data)
        spindle->hal->reset_data();

    return spindle->hal->reset_data ? Status_OK : Status_InvalidStatement;
}

FLASHMEM static status_code_t jog (sys_state_t state, char *args)
{
    if(!(state == STATE_IDLE || (state & (STATE_JOG|STATE_TOOL_CHANGE))))
         return Status_IdleError;

    if(args != NULL) {
        *(--args) = '=';
        args -= 2;
    }

    return args == NULL ? Status_InvalidStatement : gc_execute_block(args); // NOTE: $J= is ignored inside g-code parser and used to detect jog motions.
}

FLASHMEM static status_code_t enumerate_alarms (sys_state_t state, char *args)
{
    return report_alarm_details(false);
}

FLASHMEM static status_code_t enumerate_alarms_grblformatted (sys_state_t state, char *args)
{
    return report_alarm_details(true);
}

FLASHMEM static status_code_t enumerate_errors (sys_state_t state, char *args)
{
    return report_error_details(false);
}

FLASHMEM static status_code_t enumerate_errors_grblformatted (sys_state_t state, char *args)
{
    return report_error_details(true);
}

FLASHMEM static status_code_t enumerate_groups (sys_state_t state, char *args)
{
    return report_setting_group_details(true, NULL);
}

FLASHMEM static status_code_t enumerate_settings (sys_state_t state, char *args)
{
    return report_settings_details(SettingsFormat_MachineReadable, Setting_SettingsAll, Group_All);
}

FLASHMEM static status_code_t enumerate_settings_grblformatted (sys_state_t state, char *args)
{
    return report_settings_details(SettingsFormat_Grbl, Setting_SettingsAll, Group_All);
}

FLASHMEM static status_code_t enumerate_settings_halformatted (sys_state_t state, char *args)
{
    return report_settings_details(SettingsFormat_grblHAL, Setting_SettingsAll, Group_All);
}

FLASHMEM static status_code_t enumerate_all (sys_state_t state, char *args)
{
    report_alarm_details(false);
    report_error_details(false);
    report_setting_group_details(true, NULL);
    return report_settings_details(SettingsFormat_MachineReadable, Setting_SettingsAll, Group_All);
}

FLASHMEM static status_code_t output_settings (sys_state_t state, char *args)
{
    status_code_t retval = Status_OK;

    if(args) {
        int32_t id;
        retval = read_int(args, &id);
        if(retval == Status_OK && id >= 0)
            retval = report_settings_details(SettingsFormat_HumanReadable, (setting_id_t)id, Group_All);
    } else if (state & (STATE_CYCLE|STATE_HOLD))
        retval = Status_IdleError; // Block during cycle. Takes too long to print.
    else
#if COMPATIBILITY_LEVEL <= 1
    report_grbl_settings(true, NULL);
#else
    report_grbl_settings(false, NULL);
#endif

    return retval;
}

FLASHMEM static status_code_t output_setting_description (sys_state_t state, char *args)
{
    status_code_t retval = Status_BadNumberFormat;

    if(args) {
        int32_t id;
        retval = read_int(args, &id);
        if(retval == Status_OK && id >= 0)
            retval = report_setting_description(SettingsFormat_MachineReadable, (setting_id_t)id);
    }

    return retval;
}

FLASHMEM static status_code_t output_all_settings (sys_state_t state, char *args)
{
    status_code_t retval = Status_OK;

    if(args) {
        int32_t id;
        retval = read_int(args, &id);
        if(retval == Status_OK && id >= 0)
            retval = report_settings_details(SettingsFormat_HumanReadable, (setting_id_t)id, Group_All);
    } else if (state & (STATE_CYCLE|STATE_HOLD))
        retval = Status_IdleError; // Block during cycle. Takes too long to print.
    else
        report_grbl_settings(true, NULL);

    return retval;
}

FLASHMEM static status_code_t output_parser_state (sys_state_t state, char *args)
{
    report_gcode_modes(hal.stream.write);
    report_add_realtime(Report_Homed); // Report homed state on next realtime report

    return Status_OK;
}

FLASHMEM static status_code_t toggle_single_block (sys_state_t state, char *args)
{
    if(!hal.signals_cap.single_block) {
        sys.flags.single_block = !sys.flags.single_block;
        grbl.report.feedback_message(sys.flags.single_block ? Message_Enabled : Message_Disabled);
        if(grbl.on_control_signals_changed)
            grbl.on_control_signals_changed((control_signals_t){ .single_block = On });
    }

    return hal.signals_cap.single_block ? Status_InvalidStatement : Status_OK;
}

FLASHMEM static status_code_t toggle_block_delete (sys_state_t state, char *args)
{
    if(!hal.signals_cap.block_delete) {
        sys.flags.block_delete_enabled = !sys.flags.block_delete_enabled;
        grbl.report.feedback_message(sys.flags.block_delete_enabled ? Message_Enabled : Message_Disabled);
        if(grbl.on_control_signals_changed)
            grbl.on_control_signals_changed((control_signals_t){ .block_delete = On });
    }

    return hal.signals_cap.block_delete ? Status_InvalidStatement : Status_OK;
}

FLASHMEM static status_code_t toggle_optional_stop (sys_state_t state, char *args)
{
    if(!hal.signals_cap.stop_enable) {
        sys.flags.optional_stop_enable = !sys.flags.optional_stop_enable;
        grbl.report.feedback_message(sys.flags.optional_stop_enable ? Message_Enabled : Message_Disabled);
        if(grbl.on_control_signals_changed)
            grbl.on_control_signals_changed((control_signals_t){ .stop_enable = On });
    }

    return hal.signals_cap.stop_enable ? Status_InvalidStatement : Status_OK;
}

FLASHMEM static status_code_t check_mode (sys_state_t state, char *args)
{
    if (state == STATE_CHECK_MODE) {
        // Perform reset when toggling off. Check g-code mode should only work if grblHAL
        // is idle and ready, regardless of alarm locks. This is mainly to keep things
        // simple and consistent.
        mc_reset();
        grbl.report.feedback_message(Message_Disabled);
    } else if (state == STATE_IDLE) { // Requires idle mode.
        state_set(STATE_CHECK_MODE);
        grbl.report.feedback_message(Message_Enabled);
    } else
        return Status_IdleError;

    return Status_OK;
}

FLASHMEM static status_code_t check_status (bool homing)
{
    status_code_t status = Status_OK;

    control_signals_t control_signals = hal.control.get_state();

    // Block if self-test failed
    if(sys.alarm == Alarm_SelftestFailed)
        status = Status_SelfTestFailed;
    // Block if e-stop is active.
    else if(control_signals.e_stop)
        status = Status_EStop;
    // Block if safety door is ajar.
    else if(control_signals.safety_door_ajar && !settings.safety_door.flags.ignore_when_idle)
        status = Status_CheckDoor;
    // Block if safety reset is active.
    else if(control_signals.reset)
        status = Status_Reset;

    if(status == Status_OK) {
        if(homing) {
            if(control_signals.motor_fault)
                status = Status_MotorFault;
            else if(!(settings.homing.flags.enabled && (sys.homing.mask || settings.homing.flags.single_axis_commands || settings.homing.flags.manual)))
                status = Status_HomingDisabled;
        } else if(settings.limits.flags.hard_enabled && settings.limits.flags.check_at_init && limit_signals_merge(hal.limits.get_state()).value)
            status = Status_LimitsEngaged;
        else if(limits_homing_required(false))
            status = Status_HomingRequired;
    }

    return status;
}

FLASHMEM static status_code_t disable_lock (sys_state_t state, char *args)
{
    status_code_t retval = Status_OK;

    if(state & (STATE_ALARM|STATE_ESTOP)) {

        if((retval = check_status(false)) == Status_OK) {
            state_set(STATE_IDLE);
            if(sys.alarm_pending)
                system_raise_alarm(sys.alarm_pending);
            else
                grbl.report.feedback_message(Message_AlarmUnlock);
        }
        // Don't run startup script. Prevents stored moves in startup from causing accidents.
    } // Otherwise, no effect.

    return retval;
}

FLASHMEM static status_code_t output_help (sys_state_t state, char *args)
{
    return report_help(args);
}

FLASHMEM static status_code_t enumerate_spindles (sys_state_t state, char *args)
{
    return report_spindles(false);
}

FLASHMEM static status_code_t enumerate_spindles_mr (sys_state_t state, char *args)
{
    return report_spindles(true);
}

FLASHMEM static status_code_t go_home (sys_state_t state, axes_signals_t axes)
{
    if(axes.mask && !settings.homing.flags.single_axis_commands)
        return Status_HomingDisabled;

    if(!(state_get() == STATE_IDLE || state_get() == STATE_ALARM))
        return Status_IdleError;

    status_code_t retval = Status_OK;

    if((retval = check_status(true)) == Status_OK)
        retval = mc_homing_cycle(axes); // Home axes according to configuration

    if(retval == Status_OK && !sys.abort) {
        state_set(STATE_IDLE);  // Set to IDLE when complete.
        st_go_idle();           // Set steppers to the settings idle state before returning.
        grbl.report.feedback_message(Message_None);
        // Execute startup scripts after successful homing.
        if(sys.homing.mask && (sys.homing.mask & sys.homed.mask) == sys.homing.mask) {
            sys.flags.homing_required = Off;
            system_execute_startup(NULL);
        } else if(limits_homing_required(false)) { // Keep alarm state active if homing is required and not all axes homed.
            sys.alarm = Alarm_HomingRequired;
            state_set(STATE_ALARM);
        }
    }

    return retval == Status_Unhandled ? Status_OK : retval;
}

FLASHMEM static status_code_t home (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){0});
}

FLASHMEM static status_code_t home_x (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){X_AXIS_BIT});
}

FLASHMEM static status_code_t home_y (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){Y_AXIS_BIT});
}

FLASHMEM static status_code_t home_z (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){Z_AXIS_BIT});
}

#ifdef A_AXIS
FLASHMEM static status_code_t home_a (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){A_AXIS_BIT});
}
#endif

#ifdef B_AXIS
FLASHMEM static status_code_t home_b (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){B_AXIS_BIT});
}
#endif

#ifdef C_AXIS
FLASHMEM static status_code_t home_c (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){C_AXIS_BIT});
}
#endif

#ifdef U_AXIS
FLASHMEM static status_code_t home_u (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){U_AXIS_BIT});
}
#endif

#ifdef V_AXIS
FLASHMEM static status_code_t home_v (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){V_AXIS_BIT});
}
#endif

#ifdef W_AXIS
FLASHMEM static status_code_t home_w (sys_state_t state, char *args)
{
    return go_home(state, (axes_signals_t){W_AXIS_BIT});
}
#endif

FLASHMEM static status_code_t enter_sleep (sys_state_t state, char *args)
{
    if(!settings.flags.sleep_enable)
        return Status_InvalidStatement;
    else if(!(state == STATE_IDLE || state == STATE_ALARM))
        return Status_IdleError;
    else
        system_set_exec_state_flag(EXEC_SLEEP); // Set to execute enter_sleep mode immediately

    return Status_OK;
}

FLASHMEM static status_code_t set_tool_reference (sys_state_t state, char *args)
{
    if(sys.flags.probe_succeeded) {
#if TOOL_LENGTH_OFFSET_AXIS >= 0
        sys.tlo_reference_set.mask = bit(TOOL_LENGTH_OFFSET_AXIS);
#else
        plane_t plane;
        gc_get_plane_data(&plane, gc_state.modal.plane_select);
        sys.tlo_reference_set.mask |= bit(plane.axis_linear);
#endif
        memcpy(sys.tlo_reference, sys.probe_position, sizeof(sys.probe_position[0]) * N_AXIS);
    } else
        sys.tlo_reference_set.mask = 0;

    report_add_realtime(Report_TLOReference);

    return Status_OK;
}

FLASHMEM static status_code_t tool_probe_workpiece (sys_state_t state, char *args)
{
    return tc_probe_workpiece();
}

FLASHMEM static status_code_t output_ngc_parameters (sys_state_t state, char *args)
{
    status_code_t retval = Status_OK;

    if(args) {
        int32_t id;
        retval = read_int(args, &id);
        if(retval == Status_OK && id >= 0)
            retval = report_ngc_parameter((ngc_param_id_t)id);
        else
            retval = report_named_ngc_parameter(args);
    } else
        report_ngc_parameters();

    return retval;
}

FLASHMEM static status_code_t build_info (sys_state_t state, char *args)
{
    if (!(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP|STATE_SLEEP|STATE_CHECK_MODE))))
        return Status_IdleError;

    if (args == NULL) {
        char info[sizeof(stored_line_t)];
        settings_read_build_info(info);
        report_build_info(info, false);
    } else
 #if !DISABLE_BUILD_INFO_WRITE_COMMAND
    if(!settings_write_build_info(args))
 #endif
        return Status_InvalidStatement;

    return Status_OK;
}

FLASHMEM static status_code_t output_all_build_info (sys_state_t state, char *args)
{
    char info[sizeof(stored_line_t)];

    settings_read_build_info(info);
    report_build_info(info, true);

    return Status_OK;
}

FLASHMEM static status_code_t settings_downgrade (sys_state_t state, char *args)
{
    settings.version.build = settings.version.build == 0 ? (GRBL_BUILD - 20000000UL) : 0;

    if((settings.flags.settings_downgrade = settings.version.build == 0)) {

    }

    settings_write_global();

    return Status_OK;
}

FLASHMEM static status_code_t settings_reset (sys_state_t state, char *args)
{
    settings_restore_t restore = {0};
    status_code_t retval = Status_OK;

    if (!(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP))))
        retval = Status_IdleError;

    else switch (*args) {

      #if ENABLE_RESTORE_NVS_DEFAULT_SETTINGS
        case '$':
            restore.defaults = On;
            break;
      #endif

      #if ENABLE_RESTORE_NVS_CLEAR_PARAMETERS
        case '#':
            restore.parameters = On;
            break;
      #endif

      #if ENABLE_RESTORE_NVS_WIPE_ALL
        case '*':
            restore.mask = settings_all.mask;
            break;
      #endif

      #if ENABLE_RESTORE_NVS_DRIVER_PARAMETERS
        case '&':
            restore.driver_parameters = On;
            break;
      #endif

        default:
            retval = Status_InvalidStatement;
            break;
    }

    if(retval == Status_OK && restore.mask) {
        settings_restore(restore);
        grbl.report.feedback_message(Message_RestoreDefaults);
        mc_reset(); // Force reset to ensure settings are initialized correctly.
    }

    return retval;
}


FLASHMEM static status_code_t output_to_stream (sys_command_ptr fn, sys_state_t state, char *args, stream_write_ptr write)
{
    stream_write_ptr out = hal.stream.write;
    hal.stream.write = write;

    status_code_t status = fn(state, args);

    hal.stream.write = out;

    return status;
}

FLASHMEM static status_code_t output_grbl_setting (setting_id_t id, void *data, stream_write_ptr write)
{
    stream_write_ptr out = NULL;

    if(write != hal.stream.write) {
        out = hal.stream.write;
        hal.stream.write = write;
    }

    status_code_t status = report_grbl_setting(id, data);

    if(out)
        hal.stream.write = out;

    return status;
}

FLASHMEM static status_code_t output_startup_lines (sys_state_t state, char *args)
{
    if (!(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP|STATE_CHECK_MODE))))
        return Status_IdleError;

    // Print startup lines

    uint_fast8_t counter;
    char line[sizeof(stored_line_t)];

    for (counter = 0; counter < N_STARTUP_LINE; counter++) {
        if (!(settings_read_startup_line(counter, line)))
            grbl.report.status_message(Status_SettingReadFail);
        else
            report_startup_line(counter, line);
    }

    return Status_OK;
}

FLASHMEM static status_code_t set_startup_line (sys_state_t state, char *args, uint_fast8_t lnr)
{
    if(args == NULL)
        return Status_InvalidStatement;

    // Store startup line [IDLE Only] Prevents motion during ALARM.
    if(*args && !(state == STATE_IDLE || (state & (STATE_ALARM|STATE_ESTOP|STATE_CHECK_MODE))))
        return Status_IdleError;

    status_code_t retval = Status_OK;

    args = gc_normalize_block(args, &retval, NULL);

    if(retval == Status_OK) {
        if(strlen(args) >= (sizeof(stored_line_t) - 1))
            retval = Status_Overflow;
        else {

            if(*args) {

                char line[sizeof(stored_line_t)], *block;

                strcpy(line, args);

                if((block = strtok(line, "|"))) do {
                    retval = gc_execute_block(block); // Execute gcode block to ensure block is valid.
                } while(retval == Status_OK && (block = strtok(NULL, "|")));
            }

            if(retval == Status_OK)
                settings_write_startup_line(lnr, args);
        }
    }

    return retval;
}

FLASHMEM static status_code_t set_startup_line0 (sys_state_t state, char *args)
{
    return set_startup_line(state, args, 0);
}

FLASHMEM static status_code_t set_startup_line1 (sys_state_t state, char *args)
{
    return set_startup_line(state, args, 1);
}

FLASHMEM static status_code_t rtc_action (sys_state_t state, char *args)
{
    status_code_t retval;

    if((retval = hal.driver_cap.rtc ? Status_OK : Status_InvalidStatement) == Status_OK) {

        if(args == NULL)
            retval = report_time();

        else if(hal.rtc.set_datetime) {

            struct tm *time = get_datetime(args);

            if(time == NULL)
                retval = Status_BadNumberFormat;
            else if(!hal.rtc.set_datetime(time))
                retval = Status_InvalidStatement;
        } else
            retval = Status_InvalidStatement;
    }

    return retval;
}

FLASHMEM static status_code_t reboot_system (sys_state_t state, char *args)
{
    if (hal.reboot) {
        report_message("Rebooting controller, communication may be lost", Message_Warning);
        hal.delay_ms(100, NULL);

        hal.reboot();
    }
    
    return hal.reboot ? Status_OK : Status_InvalidStatement;
}

#ifdef DEBUG

#include "nvs_buffer.h"

FLASHMEM static status_code_t output_memmap (sys_state_t state, char *args)
{
    nvs_memmap();

    return Status_OK;
}

#endif

FLASHMEM const char *help_rst (const char *cmd)
{
#if ENABLE_RESTORE_NVS_WIPE_ALL
    hal.stream.write("$RST=* - restore/reset all settings." ASCII_EOL);
#endif
#if ENABLE_RESTORE_NVS_DEFAULT_SETTINGS
    hal.stream.write("$RST=$ - restore default settings." ASCII_EOL);
#endif
#if ENABLE_RESTORE_NVS_DRIVER_PARAMETERS
    if(settings_get_details()->next)
        hal.stream.write("$RST=& - restore driver and plugin default settings." ASCII_EOL);
#endif
#if ENABLE_RESTORE_NVS_CLEAR_PARAMETERS
    if(grbl.tool_table.n_tools)
        hal.stream.write("$RST=# - reset offsets and tool data." ASCII_EOL);
    else
        hal.stream.write("$RST=# - reset offsets." ASCII_EOL);
#endif

    return NULL;
}

FLASHMEM const char *help_rtc (const char *cmd)
{
    if(hal.driver_cap.rtc) {
        hal.stream.write("$RTC - output current time." ASCII_EOL);
        hal.stream.write("$RTC=<ISO8601 datetime> - set current time." ASCII_EOL);
    }

    return NULL;
}

FLASHMEM const char *help_spindle (const char *cmd)
{
    spindle_ptrs_t *spindle = gc_spindle_get(0)->hal;

    if(cmd[1] == 'R' && spindle->reset_data)
        hal.stream.write("$SR - reset spindle encoder data." ASCII_EOL);

    if(cmd[1] == 'D' && spindle->get_data)
        hal.stream.write("$SD - output spindle encoder data." ASCII_EOL);

    return NULL;
}

FLASHMEM const char *help_steppers (const char *cmd)
{
    return hal.stepper.status ? "output stepper driver status" : NULL;
}

FLASHMEM const char *help_pins (const char *cmd)
{
    return hal.enumerate_pins ? "enumerate pin bindings" : NULL;
}

FLASHMEM const char *help_pin_state (const char *cmd)
{
    return ioports_can_do().io ? "output auxiliary pin states" : NULL;
}

FLASHMEM const char *help_switches (const char *cmd)
{
    const char *help = NULL;

    switch(*cmd) {

        case 'B':
            if(!hal.signals_cap.block_delete)
                help = "toggle block delete switch";
            break;

        case 'O':
            if(!hal.signals_cap.stop_enable)
                help = "toggle optional stop switch (M1)";
            break;

        case 'S':
            if(!hal.signals_cap.single_block)
                help = "toggle single stepping switch";
            break;
    }

    return help;
}

FLASHMEM const char *help_homing (const char *cmd)
{
    if(settings.homing.flags.enabled)
        hal.stream.write("$H - home configured axes." ASCII_EOL);

    if(settings.homing.flags.single_axis_commands)
        hal.stream.write("$H<axisletter> - home single axis." ASCII_EOL);

    return NULL;
}

FLASHMEM const char *help_reboot (const char *cmd)
{
    return hal.reboot ? "reboot (hard reset) controller" : NULL;
}

/*! \brief Command dispatch table
 */
PROGMEM static const sys_command_t sys_commands[] = {
    { "G", output_parser_state, { .noargs = On, .allow_blocking = On, .allow_redirect = On }, { .str = "output parser state" } },
    { "J", jog, {}, { .str = "$J=<gcode> - jog machine" } },
    { "#", output_ngc_parameters, { .noargs = On, .allow_blocking = On, .allow_redirect = On }, {
        .str = "output offsets, tool table, probing and home position"
     ASCII_EOL "$#=<n> - output value for parameter <n>"
    } },
    { "$", output_settings, { .noargs = On, .allow_blocking = On }, {
        .str = "$<n> - output setting <n> value"
     ASCII_EOL "$<n>=<value> - assign <value> to settings <n>"
     ASCII_EOL "$$ - output all setting values"
     ASCII_EOL "$$=<n> - output setting details for setting <n>"
    } },
    { "+", output_all_settings, { .noargs = On,.allow_blocking = On }, { .str = "output all setting values" } },
    { "SED", output_setting_description, { .noargs = On, .allow_blocking = On }, { .str = "$SED=<n> - output settings description for setting <n>" } },
    { "B", toggle_block_delete, { .noargs = On, .help_fn = On }, { .fn = help_switches } },
    { "S", toggle_single_block, { .noargs = On, .help_fn = On }, { .fn = help_switches } },
    { "O", toggle_optional_stop, { .noargs = On, .help_fn = On }, { .fn = help_switches } },
    { "C", check_mode, { .noargs = On }, { .str = "enable check mode, <Reset> to exit" } },
    { "X", disable_lock, { .noargs = On, .allow_redirect = On }, { .str = "unlock machine" } },
    { "H", home, { .noargs = On, .help_fn = On }, { .fn = help_homing } },
    { "HX", home_x, { .noargs = On } },
    { "HY", home_y, { .noargs = On } },
    { "HZ", home_z, { .noargs = On } },
#ifdef A_AXIS
    { "HA", home_a, { .noargs = On } },
#endif
#ifdef B_AXIS
    { "HB", home_b, { .noargs = On } },
#endif
#ifdef C_AXIS
    { "HC", home_c, { .noargs = On } },
#endif
#ifdef U_AXIS
    { "HU", home_u, { .noargs = On } },
#endif
#ifdef V_AXIS
    { "HV", home_v, { .noargs = On } },
#endif
#ifdef W_AXIS
    { "HW", home_w, { .noargs = On } },
#endif
    { "HSS", report_current_home_signal_state, { .noargs = On, .allow_blocking = On }, { .str = "report homing switches status" } },
    { "HELP", output_help, { .noargs = On, .allow_blocking = On }, {
        .str = "$HELP - output help topics"
     ASCII_EOL "$HELP <topic> - output help for <topic>"
    } },
    { "SPINDLES", enumerate_spindles, { .noargs = On, .allow_blocking = On }, { .str = "enumerate spindles, human readable" } },
    { "SPINDLESH", enumerate_spindles_mr, { .noargs = On, .allow_blocking = On }, { .str = "enumerate spindles, machine readable" } },
    { "SLP", enter_sleep, { .noargs = On }, { .str = "enter sleep mode" } },
    { "TLR", set_tool_reference, { .noargs = On }, { .str = "set tool offset reference" } },
    { "TPW", tool_probe_workpiece, { .noargs = On }, { .str = "probe tool plate" } },
    { "I", build_info, { .noargs = On, .allow_blocking = On }, {
        .str = "output system information"
#if !DISABLE_BUILD_INFO_WRITE_COMMAND
     ASCII_EOL "$I=<string> - set build info string"
#endif
    } },
    { "I+", output_all_build_info, { .noargs = On, .allow_blocking = On }, { .str = "output extended system information" } },
    { "RST", settings_reset, { .allow_blocking = On, .help_fn = On }, { .fn = help_rst } },
    { "N", output_startup_lines, { .noargs = On, .allow_blocking = On }, { .str = "output startup lines" } },
    { "N0", set_startup_line0, {}, { .str = "N0=<gcode> - set startup line 0" } },
    { "N1", set_startup_line1, {}, { .str = "N1=<gcode> - set startup line 1" } },
    { "EA", enumerate_alarms, { .noargs = On, .allow_blocking = On }, { .str = "enumerate alarms" } },
    { "EAG", enumerate_alarms_grblformatted, { .noargs = On, .allow_blocking = On }, { .str = "enumerate alarms, Grbl formatted" } },
    { "EE", enumerate_errors, { .noargs = On, .allow_blocking = On }, { .str = "enumerate status codes" } },
    { "EEG", enumerate_errors_grblformatted, { .noargs = On, .allow_blocking = On }, { .str = "enumerate status codes, Grbl formatted" } },
    { "EG", enumerate_groups, { .noargs = On, .allow_blocking = On }, { .str = "enumerate setting groups" } },
    { "ES", enumerate_settings, { .noargs = On, .allow_blocking = On }, { .str = "enumerate settings" } },
    { "ESG", enumerate_settings_grblformatted, { .noargs = On, .allow_blocking = On }, { .str = "enumerate settings, Grbl formatted" } },
    { "ESH", enumerate_settings_halformatted, { .noargs = On, .allow_blocking = On }, { .str = "enumerate settings, grblHAL formatted" } },
    { "E*", enumerate_all, { .noargs = On, .allow_blocking = On }, { .str = "enumerate alarms, status codes and settings" } },
    { "PINS", report_pins, { .noargs = On, .allow_blocking = On, .help_fn = On }, { .fn = help_pins } },
    { "PINSTATE", report_pin_states, { .noargs = On, .allow_blocking = On, .help_fn = On }, { .fn = help_pin_state } },
    { "PORTS", report_uart_ports, { .noargs = On, .allow_blocking = On }, { .str = "enumerate serial (UART) ports" } },
    { "LEV", report_last_signals_event, { .noargs = On, .allow_blocking = On }, { .str = "output last control signal events" } },
    { "LIM", report_current_limit_state, { .noargs = On, .allow_blocking = On }, { .str = "output current limit pins" } },
    { "SD", report_spindle_data, { .noargs = On, .help_fn = On }, { .fn = help_spindle } },
    { "SR", spindle_reset_data, { .noargs = On, .help_fn = On }, { .fn = help_spindle } },
    { "SDS", report_stepper_status, { .noargs = On, .allow_blocking = On, .help_fn = On }, { .fn = help_steppers } },
    { "REBOOT", reboot_system, { .noargs = On, .allow_blocking = On, .help_fn = On }, { .fn = help_reboot } },
    { "RTC", rtc_action, { .noargs = On, .allow_blocking = On, .help_fn = On }, { .fn = help_rtc } },
    { "DWNGRD", settings_downgrade, { .noargs = On, .allow_blocking = On }, { .str = "toggle setting flags for downgrade" } },
#ifdef DEBUG
    { "Q", output_memmap, { .noargs = On }, { .str = "output NVS memory allocation" } },
#endif
};

static sys_commands_t core_commands = {
    .n_commands = sizeof(sys_commands) / sizeof(sys_command_t),
    .commands = sys_commands,
};

static sys_commands_t *commands_root = &core_commands;

FLASHMEM void system_register_commands (sys_commands_t *commands)
{
    commands->next = commands_root;
    commands_root = commands;
}

FLASHMEM void _system_output_help (sys_commands_t *commands, bool traverse)
{
    const char *help;
    uint_fast8_t idx;

    while(commands) {
        for(idx = 0; idx < commands->n_commands; idx++) {

            if(commands->commands[idx].help.str) {

                if(commands->commands[idx].flags.help_fn)
                    help = commands->commands[idx].help.fn(commands->commands[idx].command);
                else
                    help = commands->commands[idx].help.str;

                if(help) {
                    if(*help != '$') {
                        hal.stream.write_char('$');
                        hal.stream.write(commands->commands[idx].command);
                        hal.stream.write(" - ");
                    }
                    hal.stream.write(help);
                    hal.stream.write("." ASCII_EOL);
                }
            }
        }
        commands = traverse && commands->next != &core_commands ? commands->next : NULL;
    }
}

// Deprecated, to be removed.
FLASHMEM void system_output_help (const sys_command_t *commands, uint32_t num_commands)
{
    sys_commands_t cmd = {
         .commands = commands,
         .n_commands = num_commands
    };

    _system_output_help(&cmd, false);
}

FLASHMEM void system_command_help (void)
{
    _system_output_help(&core_commands, false);
    if(commands_root != &core_commands)
        _system_output_help(commands_root, true);
}

/*! \brief Directs and executes one line of input from protocol_process.

While mostly incoming streaming g-code blocks, this also executes grblHAL internal commands, such as
settings, initiating the homing cycle, and toggling switch states. This differs from
the realtime command module by being susceptible to when grblHAL is ready to execute the
next line during a cycle, so for switches like block delete, the switch only effects
the lines that are processed afterward, not necessarily real-time during a cycle,
since there are motions already stored in the buffer. However, this 'lag' should not
be an issue, since these commands are not typically used during a cycle.
If the command is not known to the core a grbl.on_unknown_sys_command event is raised
so that plugin code can check if it is a command it supports.

__NOTE:__ Code calling this function needs to provide the command in a writable buffer since
 the first part of the command (up to the first = character) is changed to uppercase and having
 spaces removed.

\param line pointer to the command string.
\param write \a stream_write_ptr pointer to the function to receive output, typically hal.stream.write.
\returns \a status_code_t enum value; #Status_OK if successfully handled, another relevant status code if not.
*/
FLASHMEM status_code_t system_execute_line (char *line, stream_write_ptr write)
{
    if(line[1] == '\0') {
        grbl.report.help_message();
        return Status_OK;
    }

    status_code_t retval = Status_Unhandled;

    char c, *s1, *s2;
    bool base_stream = write == hal.stream.write;

    s1 = s2 = ++line;

    c = *s1;
    while(c && c != '=') {
        if(c != ' ')
            *s2++ = CAPS(c);
        c = *++s1;
    }

    while((c = *s1++))
        *s2++ = c;

    *s2 = '\0';

    if(!strncmp(line, "HELP", 4))
        return report_help(&line[4]);

    char *args = strchr(line, '=');

    if(args)
        *args++ = '\0';

    uint_fast8_t idx;
    sys_commands_t *cmd = commands_root;
    do {
        for(idx = 0; idx < cmd->n_commands; idx++) {
            if(!strcmp(line, cmd->commands[idx].command)) {
                if(sys.blocking_event && !cmd->commands[idx].flags.allow_blocking) {
                    retval = Status_NotAllowedCriticalEvent;
                    break;
                } else if(!base_stream && !cmd->commands[idx].flags.allow_redirect) {
                    retval = Status_AccessDenied;
                    break;
                } else if(args || cmd->commands[idx].flags.noargs) {
                    if((retval = base_stream ? cmd->commands[idx].execute(state_get(), args) : output_to_stream(cmd->commands[idx].execute, state_get(), args, write)) != Status_Unhandled)
                        break;
                }
            }
        }
        cmd = retval == Status_Unhandled ? cmd->next : NULL;
    } while(cmd);

    // Let user code have a peek at system commands before check for global setting
    if(retval == Status_Unhandled && base_stream && grbl.on_unknown_sys_command) {
        if(args)
            *(--args) = '=';

        retval = grbl.on_unknown_sys_command(state_get(), line);

        if(args)
            *args++ = '\0';
    }

    if(retval == Status_Unhandled) {
        // Check for global setting, store or report if so
        if(!base_stream || state_get() == STATE_IDLE || (state_get() & (STATE_ALARM|STATE_ESTOP|STATE_CHECK_MODE))) {
            uint_fast8_t counter = 0;
            float parameter;
            if(read_float(line, &counter, &parameter) && parameter >= 0.0f && isintf(parameter))
                retval = args ? (base_stream ? settings_store_setting((setting_id_t)parameter, args) : Status_AccessDenied)
                              : output_grbl_setting((setting_id_t)parameter, NULL, write);
            else
                retval = Status_InvalidStatement;
        } else
            retval = Status_IdleError;
    }

    return retval;
}

// End system $-commands

/*! \brief Called on homing state changes.

Clears the tool length offset (TLO) when linear axis or X- or Z-axis is homed in lathe mode.
Typically called on the grbl.on_homing complete event.
\param id a \a axes_signals_t holding the axis flags that homed status was changed for.
*/
FLASHMEM void system_clear_tlo_reference (axes_signals_t homing_cycle)
{
    plane_t plane;

#if TOOL_LENGTH_OFFSET_AXIS >= 0
    plane.axis_linear = TOOL_LENGTH_OFFSET_AXIS;
#else
    gc_get_plane_data(&plane, gc_state.modal.plane_select);
#endif
    if(homing_cycle.mask & (settings.mode == Mode_Lathe ? (X_AXIS_BIT|Z_AXIS_BIT) : bit(plane.axis_linear))) {
        if(sys.tlo_reference_set.mask != 0) {
            sys.tlo_reference_set.mask = 0;  // Invalidate tool length offset reference
            report_add_realtime(Report_TLOReference);
        }
    }
}

/*! \brief Called on a work coordinate (WCO) changes.

If configured waits for the planner buffer to empty then fires the
grbl.on_wco_changed event and sets the #Report_WCO flag to add
the WCO report element to the next status report.
*/
FLASHMEM void system_flag_wco_change (void)
{
    if(settings.status_report.sync_on_wco_change)
        protocol_buffer_synchronize();

    if(grbl.on_wco_changed)
        grbl.on_wco_changed();

    report_add_realtime(Report_WCO);
}

/*! \brief Sets machine position. Must be sent a 'step' array.

__NOTE:__ If motor steps and machine position are not in the same coordinate frame,
          this function serves as a central place to compute the transformation.
\param position pointer to the target float array for the machine position.
\param steps pointer to the source step count array to transform.
 */
void system_convert_array_steps_to_mpos (float *position, int32_t *steps)
{
#ifdef KINEMATICS_API
    kinematics.transform_steps_to_cartesian((coord_data_t *)position, (mpos_t *)steps);
#else
    uint_fast8_t idx = N_AXIS;
    do {
        idx--;
        position[idx] = steps[idx] / settings.axis[idx].steps_per_mm;
    } while(idx);
#endif
}

/*! \brief Checks if position is within the coordinate system position with given tolerance.
\param pos a \a point_2d_t, the position to check.
\param skip_axis the axis index of the axis to exclude from the check, typically the linear (tool) axis.
\param id a \a coord_system_id_t, typically #CoordinateSystem_G59_3.
\param tolerance as the allowed radius the current position has to be within.
\returns \a false if tolerance is 0 or position is outside the allowed radius, otherwise \a true.
*/
FLASHMEM bool system_pos_at_fixture (point_2d_t pos, uint8_t skip_axis, coord_system_id_t id, float tolerance)
{
    bool ok = false;
    coord_system_data_t target;

    if(skip_axis <= Z_AXIS && tolerance > 0.0f && settings_read_coord_data(id, &target)) {

        uint_fast8_t idx = 0, n = 0;
        do {
            if(idx != skip_axis)
                pos.values[n++] -= target.coord.values[idx];
            idx++;
        } while(n < 2);

        ok = hypot_f(pos.values[0], pos.values[1]) <= tolerance;
    }

    return ok;
}

/*! \brief Checks if the current 2D position is within coordinate system with given tolerance.
\param skip_axis the axis index of the axis to exclude from the check, typically the linear (tool) axis.
\param id a \a coord_system_id_t, typically #CoordinateSystem_G59_3.
\param tolerance as the allowed radius the current position has to be within.
\returns \a false if tolerance is 0 or position is outside the allowed radius, otherwise \a true.
*/
FLASHMEM bool system_at_fixture (uint8_t skip_axis, coord_system_id_t id, float tolerance)
{
    point_2d_t pos;
    coord_data_t mpos;
    uint_fast8_t idx = 0, n = 0;

    system_convert_array_steps_to_mpos(mpos.values, sys.position);

    do {
        if(idx != skip_axis)
            pos.values[n++] = mpos.values[idx];
        idx++;
    } while(n < 2);

    return system_pos_at_fixture(pos, skip_axis, id, tolerance);
}

/*! \brief Checks if the current XY position is within coordinate system XY with given tolerance.
\param id a \a coord_system_id_t, typically #CoordinateSystem_G59_3.
\param tolerance as the allowed radius the current position has to be within.
\returns \a false if tolerance is 0 or position is outside the allowed radius, otherwise \a true.
*/
FLASHMEM bool system_xy_at_fixture (coord_system_id_t id, float tolerance)
{
    coord_data_t position;
    system_convert_array_steps_to_mpos(position.values, sys.position);

    return system_pos_at_fixture((point_2d_t){ .x = position.x, .y = position.y }, Z_AXIS, id, tolerance);
}

/*! \brief Raise and report a system alarm.
\param a #alarm_code_t enum representing the alarm code.
 */
void system_raise_alarm (alarm_code_t alarm)
{
    if(state_get() == STATE_HOMING && !(sys.rt_exec_state & EXEC_RESET))
        system_set_exec_alarm(alarm);
    else if(sys.alarm != alarm) {
        if(!(state_get() == STATE_ESTOP || sys.blocking_event)) {
            if((sys.alarm = alarm) == sys.alarm_pending)
                sys.alarm_pending = Alarm_None;
            sys.blocking_event = alarm_is_critical(sys.alarm);
            state_set(alarm == Alarm_EStop ? STATE_ESTOP : STATE_ALARM);
            if(sys.driver_started || sys.alarm == Alarm_SelftestFailed)
                grbl.report.alarm_message(alarm);
        } else
            sys.alarm_pending = alarm;
    }
}
