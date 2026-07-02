# AUSPEX-ISAAC

Isaac Sim extension bundle for the AUSPEX Platform Interface.


## Prerequisites
- Isaac Sim with Python entry point exposed as `ISAAC_PYTHON`
- Pegasus simulator installed
- PX4 installation if running PX4 locally (optional)
- ROS2 + `rclpy` if using ROS2 backend (optional)
- ot api key for terrain generation (optional, see `auspex.platform_interface/config/sections/terrain.libsonnet`)
- px4 path in integration  config/profiles/integration_config.libsonnet set to your px4 installation path if running PX4 locally

## Additional step: 
1. This repo simplifies the  previous extension. The easiest way is to get rid of that extension and use this one.

## Install
1) Add this repo to Isaac Sim's extension search path (via UI or kit config):
	 ```
	 /home/user/.../auspex-isaac
	 ```
2) Enable the extension `auspex.platform_interface` inside Isaac Sim.

## Configuration (extension settings)
- `auspex.platform_interface.airsim_settings`: path to AirSim `settings.json` (default `~/Documents/AirSim/settings.json`).
- `auspex.platform_interface.px4_dir`: PX4 install directory (optional if PX4 runs elsewhere).
- `auspex.platform_interface.enable_ros2`: enable ROS2 backend.
- `auspex.platform_interface.publish_graphical_sensors`: publish camera data via ROS2.
- `auspex.platform_interface.auto_spawn_on_play`: auto-spawn when the timeline plays.

## Quick start
1. Ensure `settings.json` contains your `PX4Multirotor` vehicles with correct ports.
2. Launch Isaac Sim, open your stage, and enable `auspex.platform_interface`.
3. Press Play. If auto-spawn is on, drones spawn and follow cameras attach.
4. To pick up changes to `settings.json`, toggle Play or reload the extension.

## Repository layout
- `auspex.platform_interface/` — Isaac Sim extension code and config
- `auspex.platform_interface/docs/README.md` — extension-specific docs
- `auspex.platform_interface/config/extension.toml` — extension manifest

## Troubleshooting
- Drones do not spawn: check the `airsim_settings` path and that vehicles are `PX4Multirotor` entries.
- PX4 connection issues: verify PX4 is running and ports match `settings.json`.
- ROS2 topics missing: confirm `enable_ros2` and `publish_graphical_sensors` are set and ROS2 domain matches.






We need following libraries:

```
PIL
jsonnet
geometry_msgs
geopandas
imageio
logmux
osmnx
pymavlink
pyproj
rasterio
shapely


```

and extensions on isaacsim
- Environment Core
- Environment Window Widgets


# Requirements: 
 Install requirements with pip install -r requirements.txt


# AUSPEX AERO settings

Auspex aero glue is in aero folder. Scripts.py contains the code to launch the aero process. perform changes here to change the way aero is launched. Read more in the multiple_teams.md file about how to configure multiple teams. 

# YOLO 

yolo has been trained using SDG with classes in data.yaml. 

# NOTES:
- For real terrain, we at least need to have 250m x 250m area to spawn the drones.