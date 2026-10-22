# PX4_Telemetry
ROS2 node that handles conversions from global gpos fixes in LLA to the local Autonomy Park frame. It converts a GPS fix from WGS-84 into UTM easting/northing, 
subtracts out the park x/y origin, then rotates about the heading offset origin_r.

Orientation is taken from `mavros/global_position/local` (odometry), and global position it taken from `mavros/global_position/global` (MAVROS 2.16 names, under the vehicle namespace).

## Published topics

All under the vehicle namespace, in the `autonomy_park` frame, stamped with
PX4's sample time (MAVROS-synchronized), not the time they were published,
so a consumer can tell how old the data is.

| Topic | Type | Contents |
|---|---|---|
| `autonomy_park/pose` | `geometry_msgs/PoseStamped` | x, y from `mavros/global_position/global`; z from `mavros/altitude` (`local`); orientation from `mavros/global_position/local` |
| `autonomy_park/twist` | `geometry_msgs/TwistStamped` | `mavros/local_position/velocity_local` rotated by `origin_r` into the park frame. In `sim_mode` it is passed through unrotated: PX4 in Gazebo ignores the world's `heading_deg`, so the simulated velocity is already park-aligned |
| TF `autonomy_park` → `<namespace>` | | Same as the pose |

## Setpoint relay

This node is the only place that converts between the park frame and PX4's
frame. Commanders (px4_teleop, apark_rise_controller) publish in the park
frame, and this node rotates the commands by `origin_r` (not in `sim_mode`)
and republishes them to MAVROS:

| Input (park frame) | Output (to MAVROS) | Converted |
|---|---|---|
| `autonomy_park/setpoint_velocity/cmd_vel` (`geometry_msgs/TwistStamped`) | `mavros/setpoint_velocity/cmd_vel` | linear and angular x, y |
| `autonomy_park/setpoint_raw/local` (`mavros_msgs/PositionTarget`) | `mavros/setpoint_raw/local` | velocity, acceleration, yaw (park yaw minus `origin_r`) |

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
`watch_all.launch.py`) neither relay nor watch.

**Pose stamp: the older of two sample times.** x and y come from one MAVROS
topic and z from another, so the pose is stamped with the older of the two
sample times. If the altitude stopped arriving while the global position kept
going, z would otherwise be frozen under a fresh-looking stamp, and a
staleness check (apark_rise_controller's) would not notice. Until the first
altitude arrives the stamp is 0, so the pose reads as stale.

## Dependencies
 
- ROS2 (tested on Humble)
- `mavros`, `mavros_msgs`
- `geodesy`, `geographiclib` (egm96-5 geoid dataset required at runtime)
- `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `geographic_msgs`
- `tf2`, `tf2_ros`, `tf2_geometry_msgs`
 
## Build
 
```bash
colcon build --packages-select px4_telemetry
source install/setup.bash
```

### `park_coordinates.yaml`
 
Defines the park origin in UTM and its heading offset relative to UTM north.
 
| Parameter | Description |
|---|---|
| `origin_x` | Park origin UTM easting (meters) |
| `origin_y` | Park origin UTM northing (meters) |
| `origin_z` | Park origin altitude AMSL (meters) |
| `origin_r` | Park heading offset from UTM north (radians) |
| `utm_zone` | UTM zone number |
| `utm_band` | UTM band letter |

### Runtime parameter
 
| Parameter | Default | Description |
|---|---|---|
| `sim_mode` | `false` | Gazebo SITL only: PX4 in Gazebo ignores the world's `heading_deg`, so its frame is already park-aligned. Velocities and relayed commands pass through unrotated instead of being rotated by `origin_r` (the SITL launch files in minimal_startup_air set it). Positions are unaffected: they come from the GPS fix |
| `relay_setpoints` | `true` | Relay park-frame setpoints to MAVROS. `false` for a view-only copy, which must never command the vehicle |
