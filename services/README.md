# Orin boot service

Run these commands **on Orin**, from this repository's checkout, after building
the workspace and preparing its normal physical launch dependencies:

```bash
sudo ./services/install.sh
```

The installer uses the checkout containing `services/` as the workspace and
`SUDO_USER` as the service account. Running directly as root requires `--user`.
Override either setting if needed:

```bash
sudo ./services/install.sh --user catbot --workspace /home/catbot/projects/ros2_ws
```

The installer checks the account's access to `/opt/ros/humble/setup.bash` and
`<workspace>/install/setup.bash`, renders and verifies the unit, then stops any
existing instance. It deletes and reinstalls only
`/etc/systemd/system/catbot-orin.service`, `/etc/catbot-orin/environment`, and
`/etc/sudoers.d/catbot-orin-system-control`, without backups. Unrelated services
and scripts are left alone. It reloads systemd, resets the attempt counter,
and enables the service for the next boot. It does **not** start the service,
including on reinstallation.

## Launch and configuration

The service runs as the selected non-root account, sources the single
environment file [`ros_environment.bash`](ros_environment.bash) (ROS Humble,
the workspace overlay, and the DDS discovery settings), changes into the
workspace, and executes exactly:

```bash
ros2 launch catbot_launcher physical_orin.launch.py
```

It waits for `network-online.target`; this is boot ordering, not a check that
the Pi, DDS peers, camera, or Policy worker are ready. Existing supervisor and
operator controls govern policy startup and motion. No Pi service is installed.

Boot does not source `.bashrc`, which is why the service sources
`ros_environment.bash` explicitly. Interactive shells should source the same
file from `.bashrc` so `ros2 topic list` and manual launches see the same
graph as the service:

```bash
source /home/catbot/projects/ros2_ws/services/ros_environment.bash
```

Edit the version-controlled [`environment`](environment) template for the
workspace/host settings or `CATBOT_LAUNCH_DEFAULTS` needed by your deployment,
and `ros_environment.bash` for ROS/DDS settings, then rerun the installer.
The account's `.local/bin` and `.cargo/bin` are included in `PATH` for tools
such as `uv`. Installation overwrites edits made directly to the installed
environment file.

## Attempts and shutdown

`Restart=on-failure` retries nonzero exits and abnormal process termination;
exit code 0 and explicit stops do not trigger retries. The delay is 10 seconds.
`StartLimitIntervalSec=infinity` and `StartLimitBurst=3` allow one initial attempt
and two retries across the boot, even if attempts are hours apart. Manual starts
also consume this budget. The enabled unit is referenced by `multi-user.target`,
and failed state is retained. Once exhausted, it remains failed until a reboot
or the dev helper's `restart` command resets the counter.

Only the top-level launch process is monitored. An error logged by a child, or
a child exiting while the launcher stays running or exits cleanly, does not
trigger a retry. This does not add camera watchdog behavior or change ROS launch
exit propagation. Systemd status reports process state, not robot readiness.

Stopping sends SIGINT to ROS launch and gives it 30 seconds to clean up its
children before systemd kills any remaining service processes.

## ROS restart and reboot services

The Orin Supervisor exposes two `std_srvs/Trigger` services that act through
this unit rather than killing their own process tree:

```bash
ros2 service call /orin/supervisor/restart_ros std_srvs/srv/Trigger "{}"
ros2 service call /orin/supervisor/reboot_system std_srvs/srv/Trigger "{}"
```

`restart_ros` runs `systemctl restart catbot-orin.service`; `reboot_system`
runs `systemctl reboot` for the Orin machine (on boot this unit waits for the
Pi to answer ping, then relaunches the whole system). Both are scheduled 2 s
ahead via a detached `systemd-run` transient unit so the service reply lands
first, and both bring the system back disarmed with no auto-resume.

Both refuse unless the Pi Supervisor's fresh status shows the robot disarmed
(Pi mode `idle`, no script running) or in operator emergency (Pi mode
`emergency`, reason `operator emergency`, no script running). Any other state,
or a missing/stale Pi status, is refused with the reason in the response.

The supervisor process is unprivileged, so the installer also writes
`/etc/sudoers.d/catbot-orin-system-control` (mode 0440, checked with
`visudo -cf` before install): the service account may run, via `sudo -n`,
exactly the two delayed `systemd-run` command lines above and nothing else.
Re-run `sudo ./services/install.sh` on the Orin after pulling this change so
the rule is installed; without it the services refuse with the sudo error.

## Development controls

```bash
./services/dev.sh status
./services/dev.sh logs
./services/dev.sh follow
./services/dev.sh logs --since '10 min ago'
./services/dev.sh start
./services/dev.sh stop
./services/dev.sh restart
```

The helper uses sudo when needed. `start` honors the remaining attempt budget;
`restart` stops the service, calls `systemctl reset-failed`, and starts it with a
fresh three-attempt budget. Plain `systemctl restart` does not reset an exhausted
start counter. An inactive or failed `status` returns systemctl's nonzero status.

To turn off automatic boot startup and stop it:

```bash
sudo systemctl disable --now catbot-orin.service
```

Systemd semantics: [restart policy](https://www.freedesktop.org/software/systemd/man/systemd.service.html#Restart=)
and [start limits](https://www.freedesktop.org/software/systemd/man/systemd.unit.html#StartLimitIntervalSec=).
