# AUSPEX Profiling

This folder contains the headless profiling driver for the
`auspex.platform_interface` extension.

Files:
- `auspex_headless_profile.py`: runs Isaac Sim headless, captures Tracy, and writes a JSON summary
- `results/`: created automatically for `.tracy`, `.json`, and progress logs

## Run From This Extension

```bash
cd ~/Desktop/pip_isaacsim/env_isaacsim/lib/python3.11/site-packages/isaacsim/extsUser/auspex.platform_interface
```

Activate the Isaac Sim environment first:

```bash
source /home/qnc/Desktop/pip_isaacsim/env_isaacsim/bin/activate
export ISAAC_SIM_PATH="$HOME/Desktop/pip_isaacsim/env_isaacsim/lib/python3.11/site-packages/isaacsim"
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export AMENT_PREFIX_PATH="$ISAAC_SIM_PATH/exts/isaacsim.ros2.bridge/humble"
export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$ISAAC_SIM_PATH/exts/isaacsim.ros2.bridge/humble/lib"
```

If Pegasus is installed somewhere else, override it:

```bash
export PEGASUS_EXT_ROOT="/path/to/PegasusSimulator/extensions"
```

Run the default full-scene profile:

```bash
python profiler/auspex_headless_profile.py
```

Shorter run:

```bash
AUSPEX_PROFILE_CAPTURE_SEC=8 \
AUSPEX_PROFILE_WARMUP_SEC=4 \
python profiler/auspex_headless_profile.py
```

## Scenarios

Set `AUSPEX_PROFILE_SCENARIO` to one of:

- `full`
- `no_follow_cameras`
- `no_drone_cameras`
- `no_drones`
- `no_forest`
- `no_people_carters`
- `terrain_only`

Example:

```bash
AUSPEX_PROFILE_SCENARIO=no_follow_cameras \
AUSPEX_PROFILE_CAPTURE_SEC=8 \
AUSPEX_PROFILE_WARMUP_SEC=4 \
python profiler/auspex_headless_profile.py
```

## Outputs

Results are written to `profiler/results/`:

- `summary_<scenario>.json`
- `progress_<scenario>.log`
- `tracy_<scenario>.tracy`

Example:

```bash
ls -lh profiler/results/
```

## Useful Overrides

- `AUSPEX_PROFILE_CONFIG=/abs/path/config.jsonnet`
- `AUSPEX_PROFILE_OUTPUT_DIR=/abs/path/output_dir`
- `AUSPEX_PROFILE_CAPTURE_SEC=8`
- `AUSPEX_PROFILE_WARMUP_SEC=4`
- `AUSPEX_PROFILE_STARTUP_TIMEOUT_SEC=240`
- `AUSPEX_EXT_ROOT=/abs/path/auspex.platform_interface`

## Notes

- The script treats this extension directory as its base path.
- It still requires the normal Isaac Sim Python environment to be active.
- Tracy output can be opened directly in the Tracy viewer after the run finishes.
