# minimal_startup_air

Collection of launch files and helper scripts to bring up the UAV stack for Autonomy Park.
Covers single/multi agent hardware and simulation flight. The launch files run MAVROS,
'px4_telemetry', 'px4_teleop', 'px4_safety_lib', and 'autonomy_park_viz' at once to avoid opening multiple terminals.

## Prerequisites

- ROS2 with 'mavros', 'joy', 'px4_teleop', 'px4_safety_lib', 'fleet_manager', and 'autonomy_park_viz' built in your workspace.
- PX4-Autopilot built at '~/PX4-Autopilot'
- Gazebo Harmonic

## Simulation Scripts

These scripts handle bringing up multiple instances of PX4 in Gazebo.

## Launch Files

The launch files handle spinning up all required packages for running the base UAV stack for single 
and multi-agent flight. For single-agents mavros is included in the launch file. For multiple agents, 
you would run the multi-agent teleop launch file as well as the multi-agent mavros launch file to spin up 
multiple instances of mavros. 

### Per-vehicle launch files (lab PC)

All take the vehicle's MAVROS namespace as an argument:

| Launch file | Starts |
|---|---|
| `teleop.launch.py namespace:=homebrew08` | Park viz, RViz, px4_telemetry, joy and px4_teleop for one vehicle |
| `rise.launch.py namespace:=homebrew08` | Park viz and RViz for an apark_rise_controller run. px4_telemetry runs on board next to the controller, so it is not started here; `telemetry:=here` starts it (only when the controller also runs on this PC) |
| `watch_all.launch.py` | Park viz and RViz, and every real vehicle that is up (namespaces `homebrewNN`, `astroN` with a running MAVROS; not `sim` ones). Vehicles without a px4_telemetry get a viewing copy here that publishes `autonomy_park/viz_pose` and `viz_twist`, never `pose` and `twist`, so it can never feed a controller, and it never relays commands (`relay_setpoints:=false`). Vehicles that start later need a relaunch |

They replace the `<vehicle>_teleop.launch.py` and `<vehicle>_rise.launch.py`
files, which differed only in the namespace.

Gazebo SITL (`homebrew_sim_0`, started by the SITL repository's
`scripts/launch_ros2_autonomy_stack.sh`): `singleagent_homebrew_teleop.launch.py`
(MAVROS, px4_telemetry, joy, px4_teleop) for teleop flights,
`singleagent_homebrew_rise.launch.py` (MAVROS and px4_telemetry only) for an
apark_rise_controller run.

**One px4_telemetry per vehicle.** px4_telemetry also relays the park-frame
commands from px4_teleop and apark_rise_controller to MAVROS (px4_telemetry
README), so don't run `teleop.launch.py` for a vehicle whose px4_telemetry
already runs on board (homebrew_docker's `rise.experiment.yml`). If two
copies run, both detect it and stop relaying, and PX4's offboard-loss
failsafe takes over.

## Typical workflow

```bash
# Open QGroundControl - Gazebo typically requires QGC be running before it will finish initializing PX4

# Terminal 1 — start Gazebo & PX4
./scripts/swarm-launch-gazebo.sh
 
# Terminal 2 — start MAVROS for all three instances
ros2 launch minimal_startup_air mavros_multisim.launch
 
# Terminal 4 — start autonomy stack
ros2 launch minimal_startup_air multiagent_teleop.launch.py
```
