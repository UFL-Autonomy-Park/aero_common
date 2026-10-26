# px4_telemetry

ROS 2 node that converts PX4's position and velocity (from MAVROS) into the
Autonomy Park frame, and relays park-frame setpoints back to MAVROS. It is
the only place that conversion happens: px4_teleop and apark_rise_controller
work in the park frame only. One runs per vehicle, under the vehicle's
namespace (MAVROS 2.16 topic names, e.g. `/homebrew08/mavros/...`).

## The park frame

- **Origin:** `origin_lat`, `origin_lon`, the middle of the park.
- **x and y:** meters on the WGS-84 ellipsoid's tangent plane at the origin,
  with +x `origin_rotation_deg` clockwise (seen from above) from east.
- **z:** meters above the ground at the origin (`origin_ground_height`), the
  same on every boot once RTK is fixed.
- **Yaw:** 0 faces +x.

All four are in `param/park_coordinates.yaml`, with no defaults: the node
refuses to start without them, naming the missing one.

| Parameter | Value | Where it comes from |
|---|---|---|
| `origin_lat` | 29.628147 | The point the old UTM origin was converted from (NOAA NCAT) |
| `origin_lon` | -82.360333 | Same |
| `origin_rotation_deg` | 33.83072 | The old UTM `origin_r` (34.50332 deg from grid east) minus the UTM grid convergence at the origin (0.67260 deg), so the same frame. Both come from a Google Earth estimate of the net's heading |
| `origin_ground_height` | measured | Below |

## How the pose is computed

PX4 sends its position two ways. `mavros/global_position/global` is latitude
and longitude rounded by MAVLink to 1e-7 degrees, about 1 cm here, so a
hovering vehicle's x and y repeat for many messages and then step.
`mavros/local_position/pose` is floats, measured from PX4's EKF origin: the
point where the EKF first passed its GNSS checks, a different place and
altitude every boot. This node uses the local position:

1. **The EKF origin** comes from `mavros/global_position/gp_origin`. PX4
   sends it only when it changes, so a MAVROS started after that never gets
   it unaided: the node asks PX4 for it (MAV_CMD_REQUEST_MESSAGE through
   `mavros/cmd/command`) every second. Until it arrives, no pose is
   published, with a warning every 5 s.
2. **x and y:** PX4 measures its local position on a sphere, not the
   ellipsoid, so the node turns it back into latitude and longitude with
   PX4's own formula (MapProjection::reproject, PX4 v1.16.2), then onto the
   park's tangent plane (GeographicLib's LocalCartesian), then rotates.
   Against the old UTM frame this is within 7 mm everywhere in the net,
   including the origin's own 1e-7 degree rounding (at most 0.6 cm, constant
   for a boot).
3. **z** = EKF origin altitude + local z - `origin_ground_height`. With
   `EKF2_HGT_REF` GPS, PX4 sets the origin altitude to the first GNSS
   altitude after its checks pass, often long before RTK is fixed, then lets
   its altitude follow the GNSS. Local z alone therefore shifts from boot to
   boot; adding the origin altitude back removes that.
4. **Stamp:** PX4's sample time of the local position (MAVROS-synchronized),
   not the time of publishing, so consumers can tell how old it is.

Altitudes here are WGS-84 ellipsoidal: MAVROS converts PX4's AMSL with the
egm96-5 geoid. `origin_ground_height` is measured through the same chain, so
the models' differences cancel.

### Measuring `origin_ground_height`

Once, and again after changing the GPS module, the NTRIP mountpoint, or
PX4's `EKF2_GPS_POS_*` or `EKF2_IMU_POS_*`.

1. Set the vehicle on the ground at the park origin, level, with RTK fixed.
2. Measure `h`: the height above the ground of PX4's body origin, the point
   `EKF2_GPS_POS_*` and `EKF2_IMU_POS_*` are measured from. With all six at
   0 (PX4's default), that is the GPS antenna.
3. Read the altitude for a few seconds and note a typical value.

   **On the lab PC:**

   ```bash
   ros2 topic echo --field altitude /homebrew08/mavros/global_position/global
   ```

4. Put `origin_ground_height: <reading - h>` in `param/park_coordinates.yaml`
   and copy the package to the Jetson.

To check, **on the lab PC:**

```bash
ros2 topic echo --field pose.position /homebrew08/autonomy_park/pose
```

At the origin, x and y read about 0 and z reads about `h`.

### Gazebo SITL

SITL uses the vehicle's park frame. autonomy_park_sitl's world keeps
Gazebo's frame east, north, up (`heading_deg` 0), as PX4 assumes, and places
the net, shed, trees and hill rotated by `origin_rotation_deg`, as on the
real park. The SITL launch files in minimal_startup_air and px4_teleop load
`param/park_coordinates_sim.yaml` after `park_coordinates.yaml`; it only sets
`origin_ground_height` 0.0 (the world's elevation, 29.2059 m, is minus the
EGM96 geoid height at the origin, so the simulated ground's ellipsoidal
height is 0).

## Published topics

All under the vehicle namespace, in the `autonomy_park` frame.

| Topic | Type | Contents |
|---|---|---|
| `autonomy_park/pose` | `geometry_msgs/PoseStamped` | From `mavros/local_position/pose` and `mavros/global_position/gp_origin` (above) |
| `autonomy_park/twist` | `geometry_msgs/TwistStamped` | `mavros/local_position/velocity_local` rotated by `origin_rotation_deg`, stamped with PX4's sample time |
| TF `autonomy_park` → `<namespace>` | | Same as the pose |

## Setpoint relay

Commanders (px4_teleop, apark_rise_controller) publish in the park frame,
and this node rotates the commands by `origin_rotation_deg` and republishes
them to MAVROS:

| Input (park frame) | Output (to MAVROS) | Converted |
|---|---|---|
| `autonomy_park/setpoint_velocity/cmd_vel` (`geometry_msgs/TwistStamped`) | `mavros/setpoint_velocity/cmd_vel` | linear and angular x, y |
| `autonomy_park/setpoint_raw/local` (`mavros_msgs/PositionTarget`) | `mavros/setpoint_raw/local` | velocity, acceleration, yaw (park yaw minus `origin_rotation_deg`) |

Each command is republished as it arrives, with its stamp, and never on a
timer: when a commander stops, the setpoints to PX4 stop too, so PX4's
offboard-loss failsafe still applies. `setpoint_raw/local` is relayed only
with `coordinate_frame` `FRAME_LOCAL_NED` and the position fields ignored
(`IGNORE_PX/PY/PZ`): a position would also need PX4's local origin, which
this relay does not convert. Anything else is dropped, with an error.

**One relay per vehicle.** Two copies of this node for one vehicle (say one
on the Jetson from homebrew_docker's `rise.experiment.yml` and one on the lab
PC from `teleop.launch.py`) would each send every command. So the node
watches the two MAVROS setpoint topics, and the first message there from any
publisher other than its own relay (a second copy, or a node still
publishing to MAVROS directly) stops its relay for the rest of the session,
with a FATAL log line. The other copy stops the same way, so PX4's
offboard-loss failsafe takes over. It watches the traffic rather than
counting publishers because a discovery-server client may not see the whole
ROS graph. Restart px4_telemetry, in one place, to relay again. View-only
copies (`relay_setpoints:=false`, as in minimal_startup_air's
`watch_all.launch.py`) neither relay nor watch; they still request the EKF
origin, which only asks PX4 to resend a message.

## Joystick

With `param/button_config.yaml` (DualSense): `arm_button` arms, or takes off
2 m when armed; `disarm_button` disarms on the ground, or switches to Hold
and lands in the air. Button 0 toggles OFFBOARD and Hold. Presses are
ignored until the pose and the altitude have arrived.

## Other parameters

| Parameter | Default | Description |
|---|---|---|
| `relay_setpoints` | `true` | Relay park-frame setpoints to MAVROS. `false` for a view-only copy, which must never command the vehicle |
| `arm_button`, `disarm_button` | -1 | Joystick buttons (above) |

## Dependencies

- ROS 2 Humble
- `mavros`, `mavros_msgs`
- `geographiclib`
- `sensor_msgs`, `geometry_msgs`, `geographic_msgs`
- `tf2`, `tf2_ros`, `tf2_geometry_msgs`

## Build

**In the ROS 2 workspace (`ros2_ws`):**

```bash
colcon build --packages-select px4_telemetry
```
