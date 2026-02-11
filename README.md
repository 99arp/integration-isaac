# AUSPEX-ISAAC

Isaac Sim extension bundle for the AUSPEX Platform Interface. It spawns PX4 multirotors defined in AirSim `settings.json`, attaches follow cameras, and can publish data over ROS2.

## Features
- Spawn drones from AirSim `settings.json` (`PX4Multirotor` entries)
- Auto-spawn on timeline play (configurable)
- Follow cameras with optional graphical sensor publishing
- PX4 MAVLink backend integration; optional ROS2 backend
- Configurable via Isaac Sim extension settings

## Prerequisites
- Isaac Sim with Python entry point exposed as `ISAAC_PYTHON`
- AirSim `settings.json` with `PX4Multirotor` vehicles
- PX4 installation if running PX4 locally (optional)
- ROS2 + `rclpy` if using ROS2 backend (optional)
- ZeroMQ in the Isaac Sim Python environment:
	```
	$ISAAC_PYTHON -m pip install zmq
	```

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



# Notes

1. gps_dev contains dev for gps scene
2. dev contains ground plane. 


# TODOS
1. A follow me camera for a drone. 

# Test light_side

```

Usage:
    python test_light_side.py on
    python test_light_side.py off

import sys
import time
from pymavlink import mavutil

# ── Parse argument ───────────────────────────────────────────────
if len(sys.argv) != 2 or sys.argv[1].lower() not in ("on", "off"):
    print(f"Usage: {sys.argv[0]} <on|off>")
    sys.exit(1)

action = sys.argv[1].lower()
pwm_value = 2000 if action == "on" else 1000

# ── Sideband test (PX4 NOT in the loop) ──────────────────────────
# Talks directly to our backend's UDP port, no arming needed.
SIDEBAND_PORT = 15541          # 15540 + vehicle_id (1)

print(f"Connecting to sideband port {SIDEBAND_PORT} …")
conn = mavutil.mavlink_connection(f"udpout:localhost:{SIDEBAND_PORT}")

print(f"Sending LIGHT {action.upper()}  (servo ch9, PWM {pwm_value}) …")
conn.mav.command_long_send(0, 0, 183, 0,  9, pwm_value,  0, 0, 0, 0, 0)
print(f"→ Check Isaac Sim console for: [AuspexPX4Backend] Sideband light … → {action.upper()}")
print(f"→ And: [DroneLight] … → {action.upper()}")
time.sleep(3)

print("\nDone.")


```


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

 # For search area: 
 1. in config.jsonnet: right now we define visible property of search area patches to be true. Set this to false so that it cannot be seen.   `visible: true` in line 371. 
 2. To import this configuration in other programs (non-python) the easiest way to do so is by generating json file from jsonnet. To do that first: `sudo apt install jsonnet` and then `jsonnet config.jsonnet > config.json ` or `config.yaml`. Then use that file. 
 3. In that file  ` config.json ` there is also example of concrete values of dynamically defined lat lon in jsonnet. The mental picture is that Jsonnet is the source  of truth used by IsaacSim. The corresponding Json can contains the same info and can be loaded into other toolchains that may not support jsonnet. 
