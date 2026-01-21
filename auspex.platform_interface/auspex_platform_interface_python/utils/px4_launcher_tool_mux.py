from __future__ import annotations

import asyncio
import os
import subprocess
import tempfile
from asyncio.subprocess import PIPE, STDOUT
from typing import Optional

import omni.kit.async_engine  # schedules coroutines on Kit's main loop :contentReference[oaicite:3]{index=3}

from pegasus.simulator.logic.backends.tools.px4_launch_tool import PX4LaunchTool
from .log_publisher import LogPublisher


class PX4LaunchToolMuxed(PX4LaunchTool):
    def __init__(
        self,
        px4_dir: str,
        *,
        vehicle_id: int,
        px4_model: str,
        log_publisher: Optional[LogPublisher],
        stream: str,
    ):
        # IMPORTANT: PX4LaunchTool uses os.environ directly; don’t share that across drones.
        # We’ll reimplement init bits here safely.
        self.px4_process = None
        self.vehicle_id = vehicle_id
        self.px4_dir = px4_dir
        self.rc_script = self.px4_dir + "/ROMFS/px4fmu_common/init.d-posix/rcS"
        self.root_fs = tempfile.TemporaryDirectory()

        self.environment = os.environ.copy()
        self.environment["PX4_SIM_MODEL"] = px4_model

        self._publisher = log_publisher
        self._stream = stream
        self._reader_task: Optional[asyncio.Task] = None

    def launch_px4(self):
        # Run async subprocess + stream reader on Kit main loop (non-blocking).
        omni.kit.async_engine.run_coroutine(self._launch_and_stream())  # :contentReference[oaicite:4]{index=4}

    async def _launch_and_stream(self):
        self.px4_process = await asyncio.create_subprocess_exec(
            self.px4_dir + "/build/px4_sitl_default/bin/px4",
            self.px4_dir + "/ROMFS/px4fmu_common/",
            "-s",
            self.rc_script,
            "-i",
            str(self.vehicle_id),
            cwd=self.root_fs.name,
            env=self.environment,
            stdout=PIPE,
            stderr=STDOUT,
        )

        if self._publisher is not None:
            self._publisher.write(
                self._stream,
                f"[px4] started (vehicle_id={self.vehicle_id})",
                level="INFO",
                source="px4",
                vehicle_id=self.vehicle_id,
            )           

        async def pump():
            assert self.px4_process is not None
            assert self.px4_process.stdout is not None
            while True:
                line = await self.px4_process.stdout.readline()
                if not line:
                    break
                if self._publisher is not None:
                    self._publisher.write(
                        self._stream,
                        line.decode("utf-8", "replace").rstrip("\n"),
                        level="INFO",
                        source="px4",
                        vehicle_id=self.vehicle_id,
                    )

        self._reader_task = asyncio.create_task(pump())

    def kill_px4(self):
        if self.px4_process is not None:
            try:
                self.px4_process.kill()
            except ProcessLookupError:
                # Process already gone
                pass
            finally:
                self.px4_process = None

        # Fallback: use pkill to ensure any daemon with this vehicle_id is killed
        try:
            subprocess.run(
                ["pkill", "-9", "-f", f"px4_sitl_default/bin/px4.*-i {self.vehicle_id}( |$)"],
                check=False,
                capture_output=True,
            )
        except Exception:
            pass

    async def shutdown(self):
        """Best-effort async shutdown of PX4 and log streaming.

        This is intended to be awaited from Drone.cleanup so that PX4
        processes are actually terminated before the extension is
        restarted.
        """
        if self._reader_task is not None:
            self._reader_task.cancel()
            try:
                await self._reader_task
            except asyncio.CancelledError:
                pass
            finally:
                self._reader_task = None

        if self.px4_process is not None:
            try:
                self.px4_process.kill()
            except ProcessLookupError:
                pass

            try:
                await self.px4_process.wait()
            except Exception:
                # Don't let shutdown crash if the process is already reaped
                pass
            finally:
                self.px4_process = None

        try:
            self.root_fs.cleanup()
        except Exception:
            pass

    def __del__(self):
        try:
            self.kill_px4()
        finally:
            try:
                self.root_fs.cleanup()
            except Exception:
                pass
