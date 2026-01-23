import subprocess
import sys
from pathlib import Path


class LogViewer:
    def __init__(self, drone_configs, warn, info):
        self._drone_configs = drone_configs or []
        self._warn = warn
        self._info = info
        self._process = None

    def _get_log_ports(self) -> list[int]:
        ports = []
        for drone_cfg in self._drone_configs:
            port = drone_cfg.get("px4_log_zmq_port")
            if port is not None:
                ports.append(port)
        return ports

    def start(self) -> None:
        self.stop()

        ports = self._get_log_ports()
        if not ports:
            self._warn("[Spawner] No px4_log_zmq_port configured, log viewer not started")
            return

        utils_dir = Path(__file__).resolve().parent
        viewer_script = utils_dir / "logmux_zmq_viewer.py"

        if not viewer_script.exists():
            self._warn(f"[Spawner] Log viewer script not found: {viewer_script}")
            return

        ports_str = " ".join(str(p) for p in ports)
        viewer_cmd = f"cd {utils_dir} && {sys.executable} {viewer_script} --ports {ports_str}"

        terminal_cmds = [
            ["gnome-terminal", "--", "bash", "-c", f"{viewer_cmd}; exec bash"],
        ]

        for term_cmd in terminal_cmds:
            try:
                self._process = subprocess.Popen(
                    term_cmd,
                    start_new_session=True,
                )
                self._info(f"[Spawner] Started log viewer (PID {self._process.pid}) on ports {ports}")
                return
            except FileNotFoundError:
                continue
            except Exception as e:
                self._warn(f"[Spawner] Terminal {term_cmd[0]} failed: {e}")
                continue

        self._warn("[Spawner] No terminal found, running log viewer in background (no UI)")
        cmd = [
            sys.executable,
            str(viewer_script),
            "--ports",
        ] + [str(p) for p in ports]

        try:
            self._process = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                cwd=str(utils_dir),
            )
            self._info(f"[Spawner] Started log viewer (PID {self._process.pid}) on ports {ports}")
        except Exception as e:
            self._warn(f"[Spawner] Failed to start log viewer: {e}")
            self._process = None

    def stop(self) -> None:
        try:
            subprocess.run(
                ["pkill", "-f", "logmux_zmq_viewer.py"],
                check=False,
                capture_output=True,
            )
            self._info("[Spawner] Log viewer stopped")
        except Exception as e:
            self._warn(f"[Spawner] Error stopping log viewer: {e}")

        self._process = None
