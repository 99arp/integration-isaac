# AUSPEX Platform Interface

This Isaac Sim extension automatically spawns PX4 multirotors from AirSim settings.json configuration files and attaches follow cameras for simulation.

## Features

- Spawns drones from AirSim settings.json format
- Auto-spawn on timeline play (configurable)
- Automatic follow camera attachment
- PX4 MAVLink backend integration
- Optional ROS2 backend support
- Configurable via extension settings

## Configuration

The extension reads configuration from:
- **AirSim Settings**: `~/Documents/AirSim/settings.json` (default)
- **PX4 Directory**: Path to PX4 installation (optional)
- **ROS2 Integration**: Enable/disable ROS2 backends
- **Auto-spawn**: Automatically spawn drones when timeline plays

## Usage

1. Configure your AirSim settings.json with PX4Multirotor vehicles
2. Load your simulation stage in Isaac Sim
3. Enable this extension
4. Press Play - drones will spawn automatically (if auto-spawn enabled)

## Runtime World Manager

Set `spawn_objects.on_play` to `false` to build the terrain/world shell without
spawning configured drones, people, carters, animals, or props at startup. The
extension exposes `/world_manager/spawn` as
`simulation_interfaces/srv/SpawnEntity`. It also accepts plain JSON strings on
`/world_manager/spawn_string` as `std_msgs/msg/String`.

For the service, put the spawn type (`drone`, `person`, `carter`, `animal`,
`object`) in `uri`, and put the normal per-object config JSON in
`resource_string`. The JSON can also include `type`; if it is absent, `uri` is
used. For `animal` and `object`, provide `model` instead of `usd_path`; if
`model` is absent, the runtime spawner also tries `name` as the model key. The
key is looked up in the runtime model registry for `/home/qnc/Desktop/3dModels`.
Animal models: `elephant`, `rhino`, `zebra`. Object models: `axe`, `bear_trap`.

Service example:

```bash
ros2 service call /world_manager/spawn simulation_interfaces/srv/SpawnEntity \
'{uri: object, name: axe_runtime, resource_string: "{\"model\":\"axe\",\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"target_length_m\":0.8,\"snap_to_terrain\":true}"}'
```

Plain `/opt/ros/humble` may not include `simulation_interfaces`; it is bundled
with Isaac Sim's ROS2 bridge for Isaac's Python runtime, but the system `ros2`
CLI needs the Humble package installed separately:

```bash
sudo apt-get install ros-humble-simulation-interfaces
source_ros
ros2 interface show simulation_interfaces/srv/SpawnEntity
```

If your shell cannot resolve that service type yet, use the string topic:

```bash
ros2 topic pub --once /world_manager/spawn_string std_msgs/msg/String \
'{data: "{\"type\":\"object\",\"name\":\"axe_runtime\",\"model\":\"axe\",\"lat\":47.836292,\"lon\":11.614310,\"alt\":0.0,\"target_length_m\":0.8,\"snap_to_terrain\":true}"}'
```

## Settings Schema

The extension supports the following settings:
- `auspex.platform_interface.airsim_settings`: Path to AirSim settings file
- `auspex.platform_interface.px4_dir`: PX4 installation directory
- `auspex.platform_interface.enable_ros2`: Enable ROS2 backend integration
- `auspex.platform_interface.publish_graphical_sensors`: Publish sensor data via ROS2
- `auspex.platform_interface.auto_spawn_on_play`: Auto-spawn on timeline play
