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
- `entity_namespace`: optional ROS namespace for this instance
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

## Spawn Carter

Spawns a native Isaac ROS2 Carter at the GPS coordinate. In this mode the
Carter USD owns the ROS graph, so control/odom topics are the Isaac Carter
topics such as `/cmd_vel` and `/chassis/odom`, not `/carter_runtime/...`.

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: carter, name: carter_runtime, entity_namespace: carter_runtime, resource_string: "{\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"init_yaw\":0.0,\"control_mode\":\"ros2\",\"spawn_in_glade\":false}"}'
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

Auspex waypoint mode is separate. Use it when you want the local Auspex
controller to drive GPS waypoints through `/carter_name/set_target` style
control instead of the native Isaac `/cmd_vel` graph:

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: carter, name: carter_patrol_runtime, entity_namespace: carter_patrol_runtime, resource_string: "{\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"control_mode\":\"waypoint\",\"speed\":1.0,\"loop\":true,\"targets_gps\":[{\"lat\":47.836302,\"lon\":11.614320,\"alt\":0.0},{\"lat\":47.836292,\"lon\":11.614330,\"alt\":0.0}]}"}'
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

## Spawn Drone

Spawns an Iris/PX4 drone. Use a unique `vehicle_id` for each runtime drone.

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: drone, name: drone_runtime, entity_namespace: drone_runtime, resource_string: "{\"lat\":47.836312,\"lon\":11.614330,\"alt\":1.0,\"publish_pose_ros\":true,\"spawn_in_glade\":true,\"px4_mavlink_backend\":{\"vehicle_id\":3,\"px4_autolaunch\":true,\"enable_lockstep\":false,\"num_rotors\":4}}"}'
```

Drone with a ROS RGB camera:

```bash
ros2 service call /world_manager/add simulation_interfaces/srv/SpawnEntity \
'{uri: drone, name: drone_camera_runtime, entity_namespace: drone_camera_runtime, resource_string: "{\"lat\":47.836322,\"lon\":11.614340,\"alt\":1.0,\"publish_pose_ros\":true,\"spawn_in_glade\":true,\"px4_mavlink_backend\":{\"vehicle_id\":4,\"px4_autolaunch\":true,\"enable_lockstep\":false,\"num_rotors\":4},\"camera_defaults\":{\"FPS\":10,\"Width\":320,\"Height\":240},\"sensors\":{\"publish_mode\":\"ros\",\"zmq_base_port\":5555,\"cameras\":[{\"name\":\"front_camera\",\"type\":\"camera\",\"publisher\":\"ros\",\"ros2_topic\":\"/drone_camera_runtime/front_camera/image_raw\",\"X\":0.2,\"Y\":0.0,\"Z\":0.0,\"Roll\":0.0,\"Pitch\":0.0,\"Yaw\":0.0}]}}"}'
```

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
'{entity: drone_runtime}'
```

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
'{data: "{\"type\":\"drone\",\"name\":\"drone_runtime\",\"lat\":47.836312,\"lon\":11.614330,\"alt\":1.0,\"publish_pose_ros\":true,\"px4_mavlink_backend\":{\"vehicle_id\":3,\"px4_autolaunch\":true}}"}'
```
