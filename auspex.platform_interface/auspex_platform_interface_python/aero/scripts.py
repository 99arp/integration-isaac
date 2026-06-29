from __future__ import annotations

from .config import AeroLaunchConfig


LAUNCH_SCRIPT = r'''
set -e
source /opt/ros/humble/setup.bash
for ws in AUSPEX-MSGS AUSPEX-AERO; do
    source "/root/AUSPEX/$ws/install/local_setup.bash"
done

rm -rf "$AERO_HOME"
mkdir -p "$AERO_HOME/AUSPEX"
for path in /root/AUSPEX/*; do
    name="${path##*/}"
    [ "$name" = "params" ] && continue
    ln -s "$path" "$AERO_HOME/AUSPEX/$name"
done
cp -a /root/AUSPEX/params "$AERO_HOME/AUSPEX/params"

config="$AERO_HOME/AUSPEX/params/platform_properties/platform_properties.yaml"
sed -i -E "s#^([[:space:]]*platform_id:).*#\1 $AERO_PLATFORM_ID#" "$config"
sed -i -E "s#^([[:space:]]*flight_controller_address:).*#\1 $AERO_FC_ADDRESS#" "$config"
if [ "${AERO_ENABLE_RTSP:-0}" != "1" ]; then
    python3 - "$config" <<'PY'
import sys
import yaml

path = sys.argv[1]
with open(path, "r") as f:
    config = yaml.safe_load(f) or {}
for device in config.get("peripheral_devices", []) or []:
    if isinstance(device, dict):
        device.pop("rtsp_publishing_settings", None)
with open(path, "w") as f:
    yaml.safe_dump(config, f, sort_keys=False)
PY
fi

export HOME="$AERO_HOME"
echo "AUSPEX-AERO world-manager launch"
echo "platform_id=$AERO_PLATFORM_ID"
echo "flight_controller_address=$AERO_FC_ADDRESS"
echo "ros_domain_id=${ROS_DOMAIN_ID:-}"
echo "rmw_implementation=${RMW_IMPLEMENTATION:-}"
echo "rtsp_enabled=${AERO_ENABLE_RTSP:-0}"
echo "config=$config"
echo "$$" > "$AERO_HOME/aero.pid"
exec ros2 launch auspex_aero auspex_aero.launch.py count:=1 log_level:="$AERO_LOG_LEVEL"
'''.strip()


STOP_SCRIPT = r'''
set +e
pid_file="$AERO_HOME/aero.pid"
if [ -f "$pid_file" ]; then
    pid="$(cat "$pid_file" 2>/dev/null)"
    case "$pid" in
        ''|*[!0-9]*) pid="" ;;
    esac
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        kill -TERM "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
        for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.1
        done
        kill -0 "$pid" 2>/dev/null && {
            kill -KILL "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
        }
    fi
fi
rm -rf "$AERO_HOME"
'''.strip()


def launch_command(config: AeroLaunchConfig) -> list[str]:
    return [
        "docker",
        "exec",
        "-i",
        "-e",
        f"FASTDDS_BUILTIN_TRANSPORTS={config.fastdds_builtin_transports}",
        "-e",
        f"ROS_DOMAIN_ID={config.ros_domain_id}",
        "-e",
        f"RMW_IMPLEMENTATION={config.rmw_implementation}",
        "-e",
        f"AERO_HOME={config.container_home}",
        "-e",
        f"AERO_PLATFORM_ID={config.platform_id}",
        "-e",
        f"AERO_FC_ADDRESS={config.fc_address}",
        "-e",
        f"AERO_LOG_LEVEL={config.log_level}",
        "-e",
        f"AERO_ENABLE_RTSP={1 if config.enable_rtsp else 0}",
        config.container,
        "/bin/bash",
        "-lc",
        LAUNCH_SCRIPT,
    ]


def stop_command(container: str, container_home: str) -> list[str]:
    return [
        "docker",
        "exec",
        "-e",
        f"AERO_HOME={container_home}",
        container,
        "/bin/bash",
        "-lc",
        STOP_SCRIPT,
    ]
