"""Pi launch defaults the Orin must send, vendored with a pin test.

RPI_DEFAULTS is owned by catbot_supervisor_pi.rpi_configuration
and FOUNDATION_DEFAULTS by foundation.configuration, both in the
Pi repo, which is not part of the Orin workspace. The launcher
still needs the values as launch-argument defaults, so they are
vendored here as data. tests/test_pi_defaults.py pins them
against the test-only Catbot checkout in CI; edit the Pi repo
first, then update this file in the pin-bump PR. Same pattern as
orin_supervisor.yaml vs ORIN_DEFAULTS.
"""

RPI_DEFAULTS = {'action_age': 0.5,
 'arm_timeout_seconds': 3.0,
 'body_timeout': 0.5,
 'calibration_accel_cap_motor_turns_s2': 20.0,
 'calibration_speed_cap_motor_turns_s': 10.0,
 'calibration_timeout_seconds': 60.0,
 'clear_errors_timeout_seconds': 3.0,
 'compute_warning_interval_seconds': 30.0,
 'controller_reconnect_timeout': 10.0,
 'emergency_retry_seconds': 1.0,
 'freshness_latch_seconds': 1.0,
 'front_flexion_clearance_degrees': 30.0,
 'future_tolerance': 0.05,
 'health_period_seconds': 1.0,
 'health_wait_timeout_seconds': 5.0,
 'heartbeat_age': 1.0,
 'heartbeat_recovery_seconds': 1.0,
 'homing_delay_seconds': 15.0,
 'homing_timeout_seconds': 30.0,
 'job_restart_timeout_seconds': 8.0,
 'manual_drag_timeout': 0.5,
 'manual_limits_timeout_seconds': 3.0,
 'manual_move_timeout_seconds': 15.0,
 'max_jitter': 0.05,
 'max_rtt': 0.15,
 'max_temperature_c': 80.0,
 'min_cpu_headroom_percent': 10.0,
 'operator_timeout_seconds': 120.0,
 'policy_enable_blend_seconds': 0.5,
 'policy_job_timeout_seconds': 30.0,
 'policy_link_timeout_seconds': 60.0,
 'policy_startup_timeout_seconds': 120.0,
 'policy_stop_timeout_seconds': 8.0,
 'position_move_timeout_seconds': 15.0,
 'position_tolerance_degrees': 1.0,
 'probe_period_seconds': 0.1,
 'recovery_timeout_seconds': 3.0,
 'remote_stop_retry_seconds': 1.0,
 'script_step_timeout_seconds': 3.0,
 'shutdown_timeout_seconds': 3.0,
 'state_transition_timeout_seconds': 3.0,
 'tick_period_seconds': 0.02,
 'velocity_tolerance_degrees_s': 1.0,
 'zero_ready_timeout_seconds': 5.0}

FOUNDATION_DEFAULTS = {'encoder_log_period_seconds': 1.0,
 'encoder_timeout_seconds': 0.25,
 'error_request_period_seconds': 1.0,
 'gain_scale_step': 0.05,
 'gain_update_period_seconds': 0.1,
 'heartbeat_timeout_seconds': 0.5,
 'limits_publish_period_seconds': 1.0,
 'motor_arm_timeout_seconds': 0.5,
 'position_state_period_seconds': 0.02,
 'state_check_period_seconds': 0.05}
