# Runtime Object Commands

The world manager exposes runtime object mutation through:

- Add service: `/world_manager/add`
- Remove service: `/world_manager/remove`
- Add alias: `/world_manager/spawn`
- Add type: `simulation_interfaces/srv/SpawnEntity`
- Remove type: `simulation_interfaces/srv/DeleteEntity`

The add service request uses:

- `uri`: spawn type, one of `drone`, `person`, `carter`, `animal`, `object`
- `name`: spawned entity name
- `entity_namespace`: optional ROS namespace for this instance. For drones this
  also becomes the AUSPEX-AERO `platform_id`.
- `resource_string`: JSON object with the same config fields used by the normal spawners

The remove service request uses:

- `entity`: spawned entity name, ROS namespace, or absolute stage path

## Setup

`source_ros` sources system ROS Humble and sets the domain/RMW. The service type
also requires `simulation_interfaces` to be installed for the system `ros2` CLI:

```bash
sudo apt-get install ros-humble-simulation-interfaces
source_ros
ros2 interface show simulation_interfaces/srv/SpawnEntity
ros2 interface show simulation_interfaces/srv/DeleteEntity
ros2 service type /world_manager/add
ros2 service type /world_manager/remove
```

The services should report:

```text
simulation_interfaces/srv/SpawnEntity
simulation_interfaces/srv/DeleteEntity
```

For AUSPEX-AERO action commands, the shell also needs the AUSPEX message
packages. Run this in every terminal where you use `ros2 action send_goal`:

```bash
source_ros
source /home/qnc/AUSPEX/AUSPEX-MSGS/install/local_setup.bash
source /home/qnc/AUSPEX/AUSPEX-AERO/install/local_setup.bash
echo "AUSPEX_ROS_DOMAIN_ID=${AUSPEX_ROS_DOMAIN_ID}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
ros2 interface list | grep -E 'auspex_msgs/action/ExecuteSequence|auspex_aero_msgs/action/(Takeoff|Fly2D|Fly3D|Land)'
```

If the interfaces are not sourced, `ros2 action send_goal` prints:

```text
The passed action type is invalid
```

If the interfaces exist but `ros2 action list | grep drone_1` is empty, or
`ros2 action send_goal` waits forever with:

```text
Waiting for an action server to become available...
```

check the ROS domain in the AERO log:

```bash
tail -n 30 /tmp/auspex_aero/drone_1.log | grep ros_domain_id
```

If it does not match the current shell, set the shell to the logged value and
retry:

```bash
source /opt/ros/humble/setup.bash
source /home/qnc/AUSPEX/AUSPEX-MSGS/install/local_setup.bash
source /home/qnc/AUSPEX/AUSPEX-AERO/install/local_setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 action list | grep drone_1
ros2 action send_goal /drone_1/fm/takeoff auspex_aero_msgs/action/Takeoff \
'{height_agl_m: 8.0}' --feedback
```

## Spawn Carter

Spawns a native Isaac ROS2 Carter at the GPS coordinate. With no explicit
`entity_namespace`, the Carter USD keeps the native Isaac topics such as
`/cmd_vel` and `/chassis/odom`.

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: carter, name: carter_runtime, resource_string: "{\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"init_yaw\":0.0,\"control_mode\":\"ros2\",\"spawn_in_glade\":false}"}'
```

Check the native Carter ROS graph:

```bash
ros2 topic list | grep -E 'cmd_vel|chassis|odom|tf|hawk|lidar'
ros2 topic echo /chassis/odom
```

Drive the native ROS2 Carter:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
'{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

Auspex waypoint mode subscribes to `/carter_name/set_target` and publishes drive
commands to `/cmd_vel` by default. This keeps it compatible with the same native
Carter graph that responds to manual `/cmd_vel`.

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: carter, name: carter_patrol_runtime, resource_string: "{\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"control_mode\":\"waypoint\",\"speed\":1.0,\"loop\":true,\"targets_gps\":[{\"lat\":47.836302,\"lon\":11.614320,\"alt\":0.0},{\"lat\":47.836292,\"lon\":11.614330,\"alt\":0.0}]}"}'
```

## Spawn Person

Spawns an idle person at the GPS coordinate.

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: person, name: person_runtime, entity_namespace: person_runtime, resource_string: "{\"lat\":47.836302,\"lon\":11.614320,\"alt\":0.0,\"init_yaw\":0.0,\"character_name\":\"male_adult_police_04\",\"speed\":1.0,\"loop\":false,\"spawn_in_glade\":true}"}'
```

Person with GPS waypoints:

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: person, name: person_patrol_runtime, entity_namespace: person_patrol_runtime, resource_string: "{\"lat\":47.836302,\"lon\":11.614320,\"alt\":0.0,\"character_name\":\"male_adult_police_04\",\"speed\":1.0,\"loop\":true,\"targets_gps\":[{\"lat\":47.836312,\"lon\":11.614330,\"alt\":0.0},{\"lat\":47.836302,\"lon\":11.614340,\"alt\":0.0}]}"}'
```

## Spawn And Control Drones With AUSPEX-AERO

Spawns Iris/PX4 drones and starts one AUSPEX-AERO instance per spawned drone.
Use a unique `vehicle_id` for each runtime drone. Set
`px4_mavlink_backend.px4_dir` to the PX4-Autopilot checkout used by
IsaacSim/Pegasus. If this field is omitted while the active scene config has no
top-level `px4_dir`, PX4 autolaunch can fail with a path like
`None/build/px4_sitl_default/bin/px4`.

The AUSPEX-AERO MAVSDK connection port must match the drone `vehicle_id`:
`vehicle_id=N` maps to `udpin://127.0.0.1:1454N`, for example
`vehicle_id=4` maps to `udpin://127.0.0.1:14544`.

Runtime drone spawn automatically launches an AERO instance in the
`vas_primum` container. The AERO `platform_id` is derived from
`entity_namespace` / `ros_namespace` / `name`, so the AERO actions for
`drone_1` appear under `/drone_1/...`. Logs are written to
`/tmp/auspex_aero/<platform_id>.log`.

The `vas_primum` container must be running before you spawn the runtime drone:

```bash
docker ps --filter name=vas_primum
OBC_TYPE=DESKTOP /home/qnc/AUSPEX/AUSPEX-VASA/scripts/vasa_run_systemd.sh
```

If the drone was spawned while `vas_primum` was missing, remove and respawn that
drone after starting the container. A new terminal with `source_ros` only
discovers action servers that are already running.

The world-manager AERO launcher disables the stock AERO RTSP bridge by default
because stock AERO binds RTSP to port `8554` for every single-drone launch.
Flight control and AERO action servers still run. To try RTSP for one drone
only, add `"aero":{"enable_rtsp":true}` inside that drone's `resource_string`.

Spawn two drones:

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: drone, name: drone_1, entity_namespace: drone_1, resource_string: "{\"lat\":47.836322,\"lon\":11.614340,\"alt\":1.0,\"publish_pose_ros\":true,\"spawn_in_glade\":true,\"px4_mavlink_backend\":{\"vehicle_id\":4,\"px4_autolaunch\":true,\"px4_dir\":\"/home/qnc/Desktop/PX4-Autopilot\",\"enable_lockstep\":false,\"num_rotors\":4}}"}'
```

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: drone, name: drone_2, entity_namespace: drone_2, resource_string: "{\"lat\":47.836352,\"lon\":11.614300,\"alt\":1.0,\"publish_pose_ros\":true,\"spawn_in_glade\":true,\"px4_mavlink_backend\":{\"vehicle_id\":5,\"px4_autolaunch\":true,\"px4_dir\":\"/home/qnc/Desktop/PX4-Autopilot\",\"enable_lockstep\":false,\"num_rotors\":4}}"}'
```

Watch the AERO logs:

```bash
tail -F /tmp/auspex_aero/drone_1.log /tmp/auspex_aero/drone_2.log
```

Check that the AERO action servers are up:

```bash
ros2 action list | grep -E '/drone_(1|2)/(action_sequence|fm/(takeoff|fly_2d|fly_3d|land))'
```

Expected action names include:

```text
/drone_1/action_sequence
/drone_1/fm/takeoff
/drone_1/fm/fly_2d
/drone_1/fm/fly_3d
/drone_1/fm/land
/drone_2/action_sequence
/drone_2/fm/takeoff
/drone_2/fm/fly_2d
/drone_2/fm/fly_3d
/drone_2/fm/land
```

### Direct AERO Flight-Manager Actions

Before sending AERO actions, make sure the current terminal has sourced both
AUSPEX interface workspaces from the setup section above.

Take off:

```bash
ros2 action send_goal /drone_1/fm/takeoff auspex_aero_msgs/action/Takeoff \
'{height_agl_m: 8.0}' --feedback
```

```bash
ros2 action send_goal /drone_2/fm/takeoff auspex_aero_msgs/action/Takeoff \
'{height_agl_m: 8.0}' --feedback
```

Send GPS waypoints while keeping the current altitude:

```bash
ros2 action send_goal /drone_1/fm/fly_2d auspex_aero_msgs/action/Fly2D \
'{target_lat_deg: 47.836342, target_lon_deg: 11.614360, speed_m_s: 3.0, heading_offset_deg: 0.0, goal_yaw_deg: 0.0}' --feedback
```

```bash
ros2 action send_goal /drone_2/fm/fly_2d auspex_aero_msgs/action/Fly2D \
'{target_lat_deg: 47.836372, target_lon_deg: 11.614320, speed_m_s: 3.0, heading_offset_deg: 0.0, goal_yaw_deg: 0.0}' --feedback
```

To command a waypoint with an absolute AMSL altitude, use `Fly3D`:

```bash
ros2 action send_goal /drone_1/fm/fly_3d auspex_aero_msgs/action/Fly3D \
'{target_lat_deg: 47.836342, target_lon_deg: 11.614360, target_alt_amsl_m: 15.0, speed_m_s: 3.0, heading_offset_deg: 0.0, goal_yaw_deg: 0.0}' --feedback
```

Land:

```bash
ros2 action send_goal /drone_1/fm/land auspex_aero_msgs/action/Land '{}' --feedback
```

```bash
ros2 action send_goal /drone_2/fm/land auspex_aero_msgs/action/Land '{}' --feedback
```

### AERO Action Sequences

Use `/drone_N/action_sequence` to send a complete sequence to the offboard
controller. The `fly_2D` argument order is:

```text
from_lat, from_lon, to_lat, to_lon, speed_m_s, heading_offset_deg, goal_yaw_deg
```

Drone 1: take off, fly two waypoint legs, hover, then land:

```bash
ros2 action send_goal /drone_1/action_sequence auspex_msgs/action/ExecuteSequence \
'{actions: [
  {name: "take_off", args: ["8.0"], task_id: 1, id: 1, status: ""},
  {name: "fly_2D", args: ["47.836322", "11.614340", "47.836342", "11.614360", "3.0", "0.0", "0.0"], task_id: 1, id: 2, status: ""},
  {name: "fly_2D", args: ["47.836342", "11.614360", "47.836322", "11.614380", "3.0", "0.0", "0.0"], task_id: 1, id: 3, status: ""},
  {name: "hover", args: ["3000"], task_id: 1, id: 4, status: ""},
  {name: "land", args: [], task_id: 1, id: 5, status: ""}
]}' --feedback
```

Drone 2: take off, fly two waypoint legs, hover, then land:

```bash
ros2 action send_goal /drone_2/action_sequence auspex_msgs/action/ExecuteSequence \
'{actions: [
  {name: "take_off", args: ["8.0"], task_id: 2, id: 1, status: ""},
  {name: "fly_2D", args: ["47.836352", "11.614300", "47.836372", "11.614320", "3.0", "0.0", "0.0"], task_id: 2, id: 2, status: ""},
  {name: "fly_2D", args: ["47.836372", "11.614320", "47.836352", "11.614340", "3.0", "0.0", "0.0"], task_id: 2, id: 3, status: ""},
  {name: "hover", args: ["3000"], task_id: 2, id: 4, status: ""},
  {name: "land", args: [], task_id: 2, id: 5, status: ""}
]}' --feedback
```

Pause or resume a running sequence:

```bash
ros2 service call /drone_1/action_sequence/pause auspex_msgs/srv/PauseExecution '{}'
```

```bash
ros2 service call /drone_1/action_sequence/resume auspex_msgs/srv/ResumeExecution '{}'
```

To disable automatic AERO launch for a specific runtime drone, add
`"aero":{"enabled":false}` inside `resource_string`.

## Remove Runtime Objects

Remove by the runtime name/stage prefix used at add time:

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: carter_runtime}'
```

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: person_runtime}'
```

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: drone_1}'
```

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: drone_2}'
```

Removing a runtime drone also stops the AUSPEX-AERO process that world manager
launched for that drone.

Generic objects and animals use the same remove service:

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: axe_runtime}'
```

Absolute stage paths also work:

```bash
ros2 service call /world_manager/remove simulation_interfaces/srv/DeleteEntity \
'{entity: /World/Carter/carter_runtime/nova_carter}'
```

There is no string-topic fallback for removal; use the `DeleteEntity` service.

## Plain String Topic Fallback

If the service type is not installed in the shell yet, publish the same JSON to
the string topic. In this path the JSON must include `type`.

```bash
ros2 topic pub --once /world_manager/spawn_string std_msgs/msg/String \
'{data: "{\"type\":\"carter\",\"name\":\"carter_runtime\",\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"control_mode\":\"ros2\"}"}'
```

```bash
ros2 topic pub --once /world_manager/spawn_string std_msgs/msg/String \
'{data: "{\"type\":\"person\",\"name\":\"person_runtime\",\"lat\":47.836302,\"lon\":11.614320,\"alt\":0.0,\"character_name\":\"male_adult_police_04\"}"}'
```

```bash
ros2 topic pub --once /world_manager/spawn_string std_msgs/msg/String \
'{data: "{\"type\":\"drone\",\"name\":\"drone_runtime\",\"lat\":47.836312,\"lon\":11.614330,\"alt\":1.0,\"publish_pose_ros\":true,\"px4_mavlink_backend\":{\"vehicle_id\":3,\"px4_autolaunch\":true,\"px4_dir\":\"/home/qnc/Desktop/PX4-Autopilot\",\"enable_lockstep\":false}}"}'
```


# all sourcing_required:


 source_ros
  source /home/qnc/AUSPEX/AUSPEX-MSGS/install/local_setup.bash
  source /home/qnc/AUSPEX/AUSPEX-AERO/install/local_setup.bash
  ros2 action list | grep -E '/drone_1/(action_sequence|fm/(takeoff|fly_2d|fly_3d|land))'



# how to test: 

source /opt/ros/humble/setup.bash
  source /home/qnc/AUSPEX/AUSPEX-MSGS/install/local_setup.bash
  source /home/qnc/AUSPEX/AUSPEX-AERO/install/local_setup.bash

  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

  cd /home/qnc/Desktop/isaacsim_integration_project

  python3 webots_skillsets/uav_ranger/uav_ranger_manager/scripts/auspex_aero_bridge.py --ros-args \
    -r /auspex_aero_bridge/takeoff:=/drone_1/fm/takeoff \
    -r /auspex_aero_bridge/land:=/drone_1/fm/land \
    -r /auspex_aero_bridge/fly_3d:=/drone_1/fm/fly_3d

  2. In another terminal, verify the remap

  source /opt/ros/humble/setup.bash
  source /home/qnc/AUSPEX/AUSPEX-MSGS/install/local_setup.bash
  source /home/qnc/AUSPEX/AUSPEX-AERO/install/local_setup.bash

  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

  ros2 node info /auspex_aero_bridge

  You want to see:

  Action Clients:
    /drone_1/fm/takeoff
    /drone_1/fm/land
    /drone_1/fm/fly_3d

  If it still shows /auspex_aero_bridge/takeoff, the remap did not apply.

  Also check that the bridge exposes a service, not a /takeoff action:

  ros2 service list | grep takeoff_bridge

  Expected:

  /auspex_aero_bridge/takeoff_bridge

  3. Call the bridge

  ros2 service call /auspex_aero_bridge/takeoff_bridge std_srvs/srv/Trigger '{}' --feedback

  Watch the bridge terminal. You should see:

  Receiving takeoff request...
  Takeoff accepted

  Important: if it says Takeoff accepted but then hangs or throws an AttributeError, the remap worked, but the bridge script has a result-handling bug. The code currently reads future.result() from the goal-send future, which
  returns a goal handle, not the action result.