# Pi settings from the Orin launch

The physical launch forwards Pi settings with the `rpi_` prefix:

```bash
ros2 launch catbot_launcher physical_orin.launch.py \
  rpi_heartbeat_timeout_seconds:=1.0 \
  rpi_encoder_timeout_seconds:=0.5
```

These are startup overrides. Restart the existing hardware launch to apply them;
omitting an override leaves the Pi-owned default in place. The Orin declares
override names only and sends no default values. A larger budget accepts older
feedback; it does not remove the CAN receive backlog.

Each node retains its own settings: Pi action/link and state-stream limits are
separate from Foundation's per-motor freshness budgets and Orin policy feedback
limits. Only shared firmware meanings, such as motor-state numbers, use the same
Foundation protocol data.

`rpi_hardware_config_file` selects the existing Foundation `pinconfig.json` on the
Pi. It owns CAN bus settings, actuator axis IDs, controller board representatives
and motion profiles. `rpi_protocol_config_file` selects Foundation's protocol JSON
and referenced DBC on the Pi. File paths are remote Pi paths, not Orin paths.

See [the complete Pi configuration reference](https://github.com/RIT-MDRC/Catbot/blob/dev/src/catbot_supervisor_pi/CONFIGURATION.md)
for the remaining health, recovery, script, homing and scheduler settings.
Pi default values are owned by the Pi launch; inspect them on the Pi with
`ros2 launch catbot_supervisor_pi rpi.launch.py --show-args`. Use
`ros2 launch catbot_launcher physical_orin.launch.py --show-args` to inspect the
Orin override arguments without starting robot nodes.
