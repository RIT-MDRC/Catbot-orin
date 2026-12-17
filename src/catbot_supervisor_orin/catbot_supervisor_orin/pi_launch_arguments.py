"""Pi launch argument names the Orin may override; values live on the Pi.

The Pi launch (catbot_supervisor_pi rpi.launch.py) owns every default.
The Orin forwards only explicit operator/scenario overrides, so this
module is a name contract for declaration and validation, never a copy
of Pi default values. Changing a Pi default needs no Orin change;
adding, removing, or renaming a Pi launch argument updates this list.
"""

PI_LAUNCH_FILE_ARGUMENT_NAMES = (
    "hardware_config_file",
    "protocol_config_file",
)

PI_LAUNCH_ARGUMENT_NAMES = (
    "action_age",
    "arm_timeout_seconds",
    "body_timeout",
    "calibration_accel_cap_motor_turns_s2",
    "calibration_speed_cap_motor_turns_s",
    "calibration_timeout_seconds",
    "clear_errors_timeout_seconds",
    "compute_warning_interval_seconds",
    "controller_reconnect_timeout",
    "emergency_retry_seconds",
    "encoder_log_period_seconds",
    "encoder_timeout_seconds",
    "error_request_period_seconds",
    "freshness_latch_seconds",
    "front_flexion_clearance_degrees",
    "future_tolerance",
    "health_period_seconds",
    "health_wait_timeout_seconds",
    "heartbeat_age",
    "heartbeat_recovery_seconds",
    "heartbeat_timeout_seconds",
    "homing_delay_seconds",
    "homing_timeout_seconds",
    "job_restart_timeout_seconds",
    "limits_publish_period_seconds",
    "manual_drag_timeout",
    "manual_limits_timeout_seconds",
    "manual_move_timeout_seconds",
    "max_jitter",
    "max_rtt",
    "max_temperature_c",
    "min_cpu_headroom_percent",
    "motor_arm_timeout_seconds",
    "operator_timeout_seconds",
    "policy_enable_blend_seconds",
    "policy_job_timeout_seconds",
    "policy_link_timeout_seconds",
    "policy_startup_timeout_seconds",
    "policy_stop_timeout_seconds",
    "position_move_timeout_seconds",
    "position_state_period_seconds",
    "position_tolerance_degrees",
    "probe_period_seconds",
    "recovery_timeout_seconds",
    "remote_stop_retry_seconds",
    "script_step_timeout_seconds",
    "shutdown_timeout_seconds",
    "state_check_period_seconds",
    "state_transition_timeout_seconds",
    "tick_period_seconds",
    "velocity_tolerance_degrees_s",
    "zero_ready_timeout_seconds",
    *PI_LAUNCH_FILE_ARGUMENT_NAMES,
)
