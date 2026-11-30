# Changelog

The newest version is first. This version, every `package.xml` and
`aero_offboard_checks` (`setup.py`, `__version__`) must match
(`test/test_versions.py`).

## 2.0.0

One repository, renamed packages, one configuration directory, strict
parameters. Breaking: package, executable, node and parameter names and
launch files all change; topic names do not.

- **Monorepo.** The submodules autonomy_park_viz, minimal_startup_air,
  px4_safety_lib, px4_telemetry and px4_teleop are merged in with their
  history (`git subtree`), and apark_safety moved in from
  autonomy_park_sitl. `swarm_interfaces`, unused, is gone.
- **Renamed:** minimal_startup_air → `aero_bringup`, px4_telemetry →
  `aero_px4_interface`, px4_teleop → `aero_teleop`, px4_safety_lib →
  `aero_barrier_functions`, autonomy_park_viz → `aero_viz`, apark_safety →
  `aero_offboard_checks`. New: `aero_parameters`.
- **The park pose** comes from PX4's local position (floats) and its EKF
  origin, not from `global_position/global`, whose lat/lon MAVLink rounds to
  about 1 cm. **z is the height above the ground at the park origin**, the
  same on every boot once RTK is fixed (it was relative to the altitude
  PX4's EKF captured at boot). `origin_ground_height_m` must be measured
  (README).
- **The park frame** is a latitude, longitude and rotation from true east
  (33.83072 deg), the same frame as the old UTM one within 6.5 mm across
  the net. Velocity, setpoints and yaw were rotated by the UTM angle, 0.67
  deg off. SITL uses the same frame (autonomy_park_sitl's world rotates the
  park instead of Gazebo's frame); `sim_mode` is gone.
- **Configuration** is all in `aero_bringup/config`, with units in every
  parameter name. **No parameter has a default, and unknown parameters stop
  the node** (`aero_parameters`). That surfaced teleop obstacle lists that
  had never applied.
- **Launch files:** `teleop.launch.py` (one controller, one or more
  vehicles; `aero_px4_interface` on board or here), `px4_interface.launch.py`,
  `sitl.launch.py`, `viz.launch.py`, `watch.launch.py`, replacing 20.
- **One controller, several vehicles:** `joy_router` (R1 switches; the
  vehicle left behind holds).
- **The controller is a white DualSense** (README figure).
- `aero_px4_interface`'s view-only copies no longer act on the joystick.
  Joystick presses are ignored until the pose and altitude have arrived
  (they were only logged as ignored).
- RViz draws the 120 x 60 ft net, as the SITL world does.
- One README, one changelog, MPL-2.0, unit tests (park frame, strict
  parameters, offboard checks) and CI.

## Before 2.0.0

Each package was its own repository with its own history (in this
repository's git history), versioned 0.0.0 in `package.xml`; apark_safety
was 0.1.0.
