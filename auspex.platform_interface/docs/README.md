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

## Settings Schema

The extension supports the following settings:
- `auspex.platform_interface.airsim_settings`: Path to AirSim settings file
- `auspex.platform_interface.px4_dir`: PX4 installation directory
- `auspex.platform_interface.enable_ros2`: Enable ROS2 backend integration
- `auspex.platform_interface.publish_graphical_sensors`: Publish sensor data via ROS2
- `auspex.platform_interface.auto_spawn_on_play`: Auto-spawn on timeline play