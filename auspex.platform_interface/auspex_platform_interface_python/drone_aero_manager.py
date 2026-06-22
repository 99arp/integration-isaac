from __future__ import annotations

import os
import re
import subprocess
from dataclasses import dataclass
from typing import Callable


@dataclass
class _AeroLaunch:
    process: subprocess.Popen
    container: str
    container_home: str


class DroneAeroManager:
    """Launch and stop per-drone AUSPEX-AERO processes."""

    def __init__(
        self,
        config: dict | None,
        warn: Callable[[str], None],
        info: Callable[[str], None],
    ) -> None:
        self._config = config or {}
        self._warn = warn
        self._info = info
        self._processes: dict[str, _AeroLaunch] = {}
        self._aliases: dict[str, str] = {}

    def launch_for_drone(self, spawn_config: dict) -> None:
        aero_config = self._aero_config(spawn_config)
        if not self._truthy(aero_config.get("enabled", True)):
            return

        try:
            platform_id = self._aero_platform_id(spawn_config, aero_config)
            vehicle_id = self._aero_vehicle_id(spawn_config)
            fc_address = str(
                aero_config.get("flight_controller_address")
                or spawn_config.get("aero_fc_address")
                or f"udpin://127.0.0.1:{14540 + vehicle_id}"
            )
            log_level = str(
                aero_config.get("log_level")
                or spawn_config.get("aero_log_level")
                or "info"
            )
            container = self._aero_container(aero_config)
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to build AERO launch config: {exc}")
            return

        if not self._docker_container_running(container):
            self._warn(
                "[WorldManager] AUSPEX-AERO not launched for "
                f"{platform_id}: Docker container {container!r} is not running. "
                "Start VASA/vas_primum, then remove and respawn the runtime drone."
            )
            return

        key = self._aero_key(platform_id)
        existing = self._processes.get(key)
        if existing is not None and existing.process.poll() is None:
            self._info(f"[WorldManager] AUSPEX-AERO already running for {platform_id}")
            return

        command, log_path, container_home = self._aero_command(
            platform_id=platform_id,
            fc_address=fc_address,
            log_level=log_level,
            aero_config=aero_config,
            container=container,
        )

        try:
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
            log_file = open(log_path, "ab", buffering=0)
            try:
                process = subprocess.Popen(
                    command,
                    stdout=log_file,
                    stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL,
                    start_new_session=True,
                )
            finally:
                log_file.close()
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to launch AUSPEX-AERO for {platform_id}: {exc}")
            return

        self._processes[key] = _AeroLaunch(
            process=process,
            container=container,
            container_home=container_home,
        )
        for alias in self._aliases_for_spawn(spawn_config, platform_id):
            self._aliases[self._aero_key(alias)] = key
        self._warn_if_camera_port_will_not_match(spawn_config, platform_id)
        self._info(
            "[WorldManager] AUSPEX-AERO launched for "
            f"{platform_id}: fc={fc_address}, log={log_path}"
        )

    def stop_for_entity(self, entity: str) -> None:
        key = self._aliases.get(self._aero_key(entity), self._aero_key(entity))
        launch = self._processes.pop(key, None)
        if launch is None:
            return
        self._aliases = {
            alias: target for alias, target in self._aliases.items() if target != key
        }
        self._stop_container_launch(launch.container, launch.container_home)
        process = launch.process
        if process.poll() is not None:
            return
        try:
            process.terminate()
            process.wait(timeout=5.0)
        except Exception:
            try:
                process.kill()
            except Exception:
                pass

    def shutdown(self) -> None:
        for key in list(self._processes):
            self.stop_for_entity(key)

    def _aero_config(self, spawn_config: dict) -> dict:
        configured = self._config
        if not isinstance(configured, dict):
            configured = {}
        per_spawn = spawn_config.get("aero") or {}
        if not isinstance(per_spawn, dict):
            per_spawn = {}
        merged = dict(configured)
        merged.update(per_spawn)
        return merged

    def _aero_platform_id(self, spawn_config: dict, aero_config: dict) -> str:
        raw = (
            aero_config.get("platform_id")
            or spawn_config.get("aero_platform_id")
            or spawn_config.get("ros_topic_identifier")
            or spawn_config.get("ros_namespace")
            or spawn_config.get("entity_namespace")
            or spawn_config.get("name")
        )
        platform_id = self._safe_ros_name(raw)
        if not platform_id:
            raise ValueError("drone spawn config does not provide a usable AERO platform id")
        return platform_id

    @staticmethod
    def _aero_vehicle_id(spawn_config: dict) -> int:
        backend = spawn_config.get("px4_mavlink_backend") or {}
        if not isinstance(backend, dict):
            raise ValueError("drone px4_mavlink_backend must be an object")
        vehicle_id = int(backend.get("vehicle_id", 1))
        if vehicle_id < 0:
            raise ValueError(f"vehicle_id must be non-negative: {vehicle_id}")
        return vehicle_id

    def _aero_command(
        self,
        *,
        platform_id: str,
        fc_address: str,
        log_level: str,
        aero_config: dict,
        container: str,
    ) -> tuple[list[str], str, str]:
        fastdds = str(
            aero_config.get("fastdds_builtin_transports")
            or os.environ.get("FASTDDS_BUILTIN_TRANSPORTS")
            or "UDPv4"
        )
        ros_domain_id = str(
            aero_config.get("ros_domain_id")
            or os.environ.get("ROS_DOMAIN_ID")
            or "0"
        )
        rmw_implementation = str(
            aero_config.get("rmw_implementation")
            or os.environ.get("RMW_IMPLEMENTATION")
            or "rmw_fastrtps_cpp"
        )
        enable_rtsp = self._truthy(aero_config.get("enable_rtsp", False))
        host_log_dir = str(aero_config.get("host_log_dir") or "/tmp/auspex_aero")
        container_home_root = str(aero_config.get("container_home_root") or "/tmp/world_manager_aero")
        safe_id = self._aero_key(platform_id)
        log_path = os.path.join(host_log_dir, f"{safe_id}.log")
        container_home = f"{container_home_root}/{safe_id}"

        script = r'''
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

        return (
            [
                "docker",
                "exec",
                "-i",
                "-e",
                f"FASTDDS_BUILTIN_TRANSPORTS={fastdds}",
                "-e",
                f"ROS_DOMAIN_ID={ros_domain_id}",
                "-e",
                f"RMW_IMPLEMENTATION={rmw_implementation}",
                "-e",
                f"AERO_HOME={container_home}",
                "-e",
                f"AERO_PLATFORM_ID={platform_id}",
                "-e",
                f"AERO_FC_ADDRESS={fc_address}",
                "-e",
                f"AERO_LOG_LEVEL={log_level}",
                "-e",
                f"AERO_ENABLE_RTSP={1 if enable_rtsp else 0}",
                container,
                "/bin/bash",
                "-lc",
                script,
            ],
            log_path,
            container_home,
        )

    def _stop_container_launch(self, container: str, container_home: str) -> None:
        if not container or not container_home:
            return
        if not self._docker_container_running(container):
            return

        script = r'''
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

        try:
            subprocess.run(
                [
                    "docker",
                    "exec",
                    "-e",
                    f"AERO_HOME={container_home}",
                    container,
                    "/bin/bash",
                    "-lc",
                    script,
                ],
                capture_output=True,
                text=True,
                timeout=5.0,
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Failed to stop AUSPEX-AERO in {container!r}: {exc}")

    @staticmethod
    def _aero_container(aero_config: dict) -> str:
        return str(aero_config.get("container") or "vas_primum")

    def _docker_container_running(self, container: str) -> bool:
        try:
            result = subprocess.run(
                ["docker", "inspect", "-f", "{{.State.Running}}", container],
                capture_output=True,
                text=True,
                timeout=3.0,
            )
        except Exception as exc:
            self._warn(f"[WorldManager] Could not inspect Docker container {container!r}: {exc}")
            return False
        return result.returncode == 0 and result.stdout.strip().lower() == "true"

    def _warn_if_camera_port_will_not_match(self, spawn_config: dict, platform_id: str) -> None:
        sensors = spawn_config.get("sensors") or {}
        if not isinstance(sensors, dict):
            return
        try:
            zmq_base_port = int(sensors.get("zmq_base_port", 5555))
        except Exception:
            return
        if zmq_base_port != 5555:
            self._warn(
                "[WorldManager] AUSPEX-AERO was launched without modifying AERO; "
                f"{platform_id} SIM_IS camera will still listen on ZMQ 5555, "
                f"but the spawned drone uses zmq_base_port={zmq_base_port}"
            )

    def _aliases_for_spawn(self, spawn_config: dict, platform_id: str) -> set[str]:
        aliases = {platform_id}
        for field in ("name", "ros_topic_identifier", "ros_namespace", "entity_namespace"):
            value = spawn_config.get(field)
            if value:
                aliases.add(str(value))
        name = spawn_config.get("name")
        if name:
            aliases.add(f"/World/Drones/{name}")
        return aliases

    @staticmethod
    def _safe_ros_name(value) -> str:
        text = str(value or "").strip().strip("/")
        text = re.sub(r"[^0-9A-Za-z_]+", "_", text)
        text = re.sub(r"_+", "_", text).strip("_")
        if text and text[0].isdigit():
            text = f"n_{text}"
        return text

    @staticmethod
    def _aero_key(value) -> str:
        key = re.sub(r"[^0-9A-Za-z_]+", "_", str(value or "").strip().strip("/").lower())
        return re.sub(r"_+", "_", key).strip("_")

    @staticmethod
    def _truthy(value) -> bool:
        if isinstance(value, bool):
            return value
        if value is None:
            return False
        if isinstance(value, (int, float)):
            return value != 0
        return str(value).strip().lower() not in {"", "0", "false", "no", "off"}
