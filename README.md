# aero_common

The ROS 2 stack the UF Autonomy Park's quadcopters fly with: the Freefly
Astros and the custom-built Homebrews, through PX4 and MAVROS. It converts
PX4's position and velocity into the park's frame, relays park-frame commands back to
PX4's global frame, flies the vehicles by joystick with "safety" given by artificial potential functions. It also draw the park in RViz, and offers checks any offboard program can use. Your
experiment's code (an offboard program) runs next to it.

<img alt="Trajectory tracking" src="docs/trajectory_tracking.gif">

ROS 2 Humble, Ubuntu 22.04. On a Homebrew's Jetson, it runs automatically as a part of
[homebrew_docker](https://github.com/UFL-Autonomy-Park/homebrew_docker). Use the Gazebo SITL
[autonomy_park_sitl](https://github.com/UFL-Autonomy-Park/autonomy_park_sitl) to test this with your code in simulation before deploying on a real quadcopter!
Freefly Astros needed this running on the ground station since running code on-board is cumbersome and untested.

## Packages

| Package | What it does |
|---|---|
| `aero_bringup` | Launch files, and every configuration file (`config/`) |
| `aero_px4_interface` | PX4's position and velocity in the park frame (`autonomy_park/pose`, `twist`); relays park-frame setpoints to MAVROS; joystick arm, takeoff, land |
| `aero_teleop` | Joystick velocity commands in the park frame, through the barrier functions; `joy_router` lets one controller fly several vehicles |
| `aero_barrier_functions` | Potential-field barrier functions: keep velocity commands inside the enclosure and away from other vehicles |
| `aero_viz` | The park's net for RViz |
| `aero_offboard_checks` | Checks for offboard programs (telemetry freshness, MAVROS link, RTK, battery, rangefinder, clock sync); pure Python |
| `aero_parameters` | Strict ROS parameters: no defaults, unknown parameters refused |

## Build

**On the lab PC**, in a ROS 2 workspace whose `src` holds this repository:

```bash
cd ~/autonomy_park_sitl/ros2_ws
colcon build
source install/setup.bash
```

The Jetsons build it with homebrew_docker (its README).

## Flying

### Teleop

Plug in the controller (below). **On the lab PC**, for a Homebrew, whose
`aero_px4_interface` runs on its Jetson:

```bash
ros2 launch aero_bringup teleop.launch.py vehicles:=homebrew08 px4_interface:=onboard
```

For an Astro, which cannot run it on board:

```bash
ros2 launch aero_bringup teleop.launch.py vehicles:=astro1 px4_interface:=here
```

Several vehicles, one controller (R1 switches which one it flies; the
others hold position), on the lab PC:

```bash
ros2 launch aero_bringup teleop.launch.py vehicles:=homebrew08,homebrew09 px4_interface:=onboard
```

Each vehicle's barrier functions treat the other listed vehicles as
obstacles. The launch also starts the park viz and RViz.

**One `aero_px4_interface` per vehicle.** It relays commands to PX4, and two
copies for one vehicle both stop relaying (below). So `px4_interface:=here`
is only for vehicles that do not run it on board.

### Controller

A white DualSense (PS5) controller, over USB or Bluetooth. The numbers are
joy_node's, with the Linux kernel's driver (`config/dualsense.yaml`).

<img alt="DualSense mapping" src="docs/dualsense.svg" width="800">

Presses are ignored until the vehicle's position has arrived.

### An offboard program

Your program reads `autonomy_park/pose` and `autonomy_park/twist` and
publishes park-frame setpoints on `autonomy_park/setpoint_raw/local` (or
`autonomy_park/setpoint_velocity/cmd_vel`); `aero_px4_interface` relays them
(below). `aero_offboard_checks` has checks to refuse to arm or to land on,
and `config/enclosure.yaml` the box to stay in. autonomy_park_sitl's
`apark_rise_controller` is a complete example.

On a Homebrew it runs on the Jetson, next to `aero_px4_interface`
(homebrew_docker's README). For an Astro, run it on the lab PC with, **on
the lab PC**:

```bash
ros2 launch aero_bringup px4_interface.launch.py vehicle:=astro1
```

Don't run teleop for a vehicle while an offboard program flies it:
`aero_teleop` streams setpoints all the time.

### Watching

**On the lab PC**, the park in RViz; vehicles appear once their
`aero_px4_interface` runs:

```bash
ros2 launch aero_bringup viz.launch.py
```

Or every real vehicle that is up, starting a view-only `aero_px4_interface`
here for those without one:

```bash
ros2 launch aero_bringup watch.launch.py discovery_s:=3.0
```

The view-only copies publish `autonomy_park/viz_pose` and `viz_twist`, never
`pose` and `twist`, and never relay commands or act on the controller. The
lab PC needs the discovery-server SUPER_CLIENT profile to see every vehicle
(homebrew_docker README). Vehicles that start later need a relaunch.

### Gazebo SITL

With autonomy_park_sitl's Gazebo and PX4 running (its README), **on the lab
PC**, for an offboard program:

```bash
ros2 launch aero_bringup sitl.launch.py teleop:=false
```

For teleop:

```bash
ros2 launch aero_bringup sitl.launch.py teleop:=true
```

Both start MAVROS and `aero_px4_interface` for `homebrew_sim_0`.

## Configuration

Every setting is in `aero_bringup/config`. Parameter names end in their
unit. **No parameter has a default, and a node refuses any parameter it
does not know** (`aero_parameters`): a missing, misspelled or misplaced
parameter stops the node at startup, naming it. ROS on its own would use a
default, or silently ignore the typo. A file used by several nodes addresses
each by name (`/**/teleop:`); a file whose every parameter is for every node
that loads it uses `/**:`.

| File | Used by | Holds |
|---|---|---|
| `park_frame.yaml` | `aero_px4_interface` | The park frame (below) |
| `park_frame_sim.yaml` | `aero_px4_interface` in SITL, after `park_frame.yaml` | The simulated ground's height |
| `dualsense.yaml` | `joy`, `aero_px4_interface`, `aero_teleop`, `joy_router` | The controller mapping |
| `teleop.yaml` | `aero_teleop` | Velocity at full stick |
| `enclosure.yaml` | `aero_teleop`'s barrier functions, offboard programs | The box vehicles stay in: inside the 120 x 60 ft, 5.0 m net, with a 4.0 m ceiling |
| `barrier_functions.yaml` | `aero_teleop` | Barrier gains |
| `park_geometry.yaml` | `aero_viz` | The net's posts |

## The park frame

- **Origin:** `origin_lat_deg`, `origin_lon_deg`, the middle of the park.
- **x, y:** meters on the WGS-84 ellipsoid's tangent plane at the origin,
  with +x `origin_rotation_deg` clockwise (seen from above) from east: +x
  away from the shed, +y toward SW 23rd Terrace.
- **z:** meters above the ground at the origin (`origin_ground_height_m`),
  the same on every boot once RTK is fixed.
- **Yaw:** 0 faces +x.

| Parameter | Value | Where it comes from |
|---|---|---|
| `origin_lat_deg` | 29.628147 | The point the old UTM origin was converted from (NOAA NCAT) |
| `origin_lon_deg` | -82.360333 | Same |
| `origin_rotation_deg` | 33.83072 | The old UTM `origin_r` (34.50332 deg from grid east) minus the UTM grid convergence at the origin (0.67260 deg): the same frame. Both come from a Google Earth estimate of the net's heading |
| `origin_ground_height_m` | measured | Below |

### How `aero_px4_interface` computes the pose

PX4 sends its position two ways. `mavros/global_position/global` is
latitude and longitude rounded by MAVLink to 1e-7 degrees, about 1 cm here,
so a hovering vehicle's x and y repeat for many messages, then step.
`mavros/local_position/pose` is floats, measured from PX4's EKF origin: the
point where the EKF first passed its GNSS checks, a different place and
altitude every boot. `aero_px4_interface` uses the local position:

1. **The EKF origin** comes from `mavros/global_position/gp_origin`. PX4
   sends it only when it changes, so the node asks for it every second
   (MAV_CMD_REQUEST_MESSAGE through `mavros/cmd/command`). Until it arrives,
   no pose is published, with a warning every 5 s.
2. **x, y:** PX4 measures its local position on a sphere, so the node turns
   it back into latitude and longitude with PX4's own formula
   (MapProjection::reproject, PX4 v1.16.2), then onto the park's tangent
   plane (GeographicLib), then rotates. Against the old UTM frame this is
   within 7 mm everywhere in the net, including the origin's own 1e-7
   degree rounding (at most 0.6 cm, constant for a boot).
3. **z** = EKF origin altitude + local z - `origin_ground_height_m`. With
   `EKF2_HGT_REF` GPS, PX4 sets the origin altitude to the first GNSS
   altitude after its checks pass, often long before RTK is fixed, then
   lets its altitude follow the GNSS; adding the origin altitude back makes z
   the same on every boot.
4. **Stamp:** PX4's sample time (MAVROS-synchronized), not the time of
   publishing, so consumers can tell how old it is.

The math is in `aero_px4_interface`'s `ParkFrame`, with unit tests. Altitudes
are WGS-84 ellipsoidal (MAVROS converts PX4's AMSL with the egm96-5 geoid);
`origin_ground_height_m` is measured through the same chain, so the models'
differences cancel.

### Measuring `origin_ground_height_m`

Once, and again after changing the GPS module, the NTRIP mountpoint, or
PX4's `EKF2_GPS_POS_*` or `EKF2_IMU_POS_*`. Until it is set,
`aero_px4_interface` refuses to start on a real vehicle.

1. Set the vehicle on the ground at the park origin, level, with RTK fixed.
2. Measure `h`: the height above the ground of PX4's body origin, the point
   `EKF2_GPS_POS_*` and `EKF2_IMU_POS_*` are measured from. With all six at 0
   (PX4's default), that is the GPS antenna.
3. Read the altitude for a few seconds and note a typical value. **On the
   lab PC:**

   ```bash
   ros2 topic echo --field altitude /homebrew08/mavros/global_position/global
   ```

4. Add `origin_ground_height_m: <reading - h>` to
   `aero_bringup/config/park_frame.yaml`, and rebuild where it runs.

To check, **on the lab PC:**

```bash
ros2 topic echo --field pose.position /homebrew08/autonomy_park/pose
```

At the origin, x and y read about 0 and z reads about `h`.

### SITL

SITL uses the vehicle's park frame. autonomy_park_sitl's world keeps
Gazebo's frame east, north, up (`heading_deg` 0), as PX4 assumes, and places
the net, shed, trees and hill rotated by `origin_rotation_deg`, as on the
real park. `park_frame_sim.yaml` only sets `origin_ground_height_m` 0.0: the
world's elevation, 29.2059 m, is minus the EGM96 geoid height at the origin,
so the simulated ground's ellipsoidal height is 0.

## Topics

All under the vehicle's namespace (MAVROS 2.16 names, e.g.
`/homebrew08/mavros/...`), in the `autonomy_park` frame, except
`/active_vehicle`.

| Topic | Type | From | Contents |
|---|---|---|---|
| `autonomy_park/pose` | `geometry_msgs/PoseStamped` | `aero_px4_interface` | Above |
| `autonomy_park/twist` | `geometry_msgs/TwistStamped` | `aero_px4_interface` | `mavros/local_position/velocity_local` rotated into the park frame, PX4's sample time |
| TF `autonomy_park` → `<namespace>` | | `aero_px4_interface` | Same as the pose |
| `autonomy_park/setpoint_velocity/cmd_vel` | `geometry_msgs/TwistStamped` | `aero_teleop` | Velocity command, park frame |
| `joy` | `sensor_msgs/Joy` | `joy_router` | The controller, while it flies this vehicle |
| `/active_vehicle` | `std_msgs/String` | `joy_router` | The vehicle the controller flies (latched) |

### Setpoint relay

Commanders (`aero_teleop`, offboard programs) publish in the park frame;
`aero_px4_interface` rotates and republishes to MAVROS:

| Input (park frame) | Output (to MAVROS) | Converted |
|---|---|---|
| `autonomy_park/setpoint_velocity/cmd_vel` | `mavros/setpoint_velocity/cmd_vel` | linear and angular x, y |
| `autonomy_park/setpoint_raw/local` (`mavros_msgs/PositionTarget`) | `mavros/setpoint_raw/local` | velocity, acceleration, yaw |

Each command is republished as it arrives, with its stamp, never on a
timer: when a commander stops, the setpoints to PX4 stop too, so PX4's
offboard-loss failsafe still applies. `setpoint_raw/local` is relayed only
with `coordinate_frame` `FRAME_LOCAL_NED` and the position fields ignored
(`IGNORE_PX/PY/PZ`): a position would also need PX4's local origin, which
the relay does not convert. Anything else is dropped, with an error.

**One relay per vehicle.** Two copies for one vehicle would each send every
command. So `aero_px4_interface` watches the two MAVROS setpoint topics, and
the first message there from any publisher but its own relay stops its relay
for the rest of the session, with a FATAL log line; the other copy stops the
same way, and PX4's offboard-loss failsafe takes over. It watches traffic,
not the ROS graph, because a discovery-server client may not see the whole
graph. Restart it, in one place, to relay again.

## Barrier functions

`aero_teleop` adds, to each joystick velocity command, a velocity away from
each side of the enclosure and from each other vehicle, growing as the
vehicle nears it (`aero_barrier_functions`, gains in
`config/barrier_functions.yaml`): `a`, `b` shape the push, `p_m` is where it
starts to fall off, and `max_influence_mps` caps it. Obstacle vehicles push
in x and y only. A stand-in for control barrier functions.

## Offboard checks

`aero_offboard_checks`, pure Python (no ROS), so every check is unit tested
without a vehicle:

| Module | What it does |
|---|---|
| `safety_checks` | Checks fed one sample per message and asked for their status: `Check` (keeps arriving, keeps being good), `StalenessCheck`, `TimesyncCheck` (MAVROS link round trip, clock offset), `RtkFixCheck`, `RangeCheck`, `BatteryCheck`, and `SafetyMonitor` to evaluate a set |
| `clock_sync` | Is this machine's clock in sync with the lab time server (kernel flag plus an NTP query), as homebrew_docker's entrypoint checks |
| `system_stats` | CPU, RAM, GPU load, hottest thermal zone and CPU clocks, sampled once a second in a background thread; for logs, never a failsafe |

Nothing in it commands a vehicle: each program decides what an unhealthy
check means (refuse to arm, or land).

## Tests

**On the lab PC**, in the workspace:

```bash
colcon build
colcon test
colcon test-result --verbose
```

GitHub Actions runs the same on every push, plus `test/test_versions.py`
(`.github/workflows/ci.yml`).

## Versions and license

One version for the whole repository: `CHANGELOG.md` and every
`package.xml` (`test/test_versions.py` checks they match). Mozilla Public
License 2.0 (`LICENSE`).
