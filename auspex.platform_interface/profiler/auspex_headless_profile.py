import json
import os
import statistics
import sys
import time
from collections import defaultdict
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
AUSPEX_EXT_ROOT = Path(
    os.environ.get("AUSPEX_EXT_ROOT", str(SCRIPT_DIR.parent))
).resolve()
PEGASUS_EXT_ROOT = os.environ.get(
    "PEGASUS_EXT_ROOT",
    str(Path.home() / "PegasusSimulator" / "extensions"),
)
CONFIG_PATH = os.environ.get(
    "AUSPEX_PROFILE_CONFIG",
    str(
        AUSPEX_EXT_ROOT
        / "auspex_platform_interface_python"
        / "config"
        / "config.jsonnet"
    ),
)
OUTPUT_DIR = Path(
    os.environ.get("AUSPEX_PROFILE_OUTPUT_DIR", str(SCRIPT_DIR / "results"))
)
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

SCENARIO = os.environ.get("AUSPEX_PROFILE_SCENARIO", "full")
CAPTURE_SEC = int(os.environ.get("AUSPEX_PROFILE_CAPTURE_SEC", "12"))
WARMUP_SEC = int(os.environ.get("AUSPEX_PROFILE_WARMUP_SEC", "8"))
STARTUP_TIMEOUT_SEC = int(os.environ.get("AUSPEX_PROFILE_STARTUP_TIMEOUT_SEC", "240"))
CARTER_CAMERA_LIMIT = int(os.environ.get("AUSPEX_PROFILE_CARTER_CAMERA_LIMIT", "0"))
CARTER_CAMERA_RES_WIDTH = int(os.environ.get("AUSPEX_PROFILE_CARTER_CAMERA_WIDTH", "640"))
CARTER_CAMERA_RES_HEIGHT = int(os.environ.get("AUSPEX_PROFILE_CARTER_CAMERA_HEIGHT", "480"))

TRACY_FILE = str(OUTPUT_DIR / f"tracy_{SCENARIO}.tracy")
SUMMARY_FILE = OUTPUT_DIR / f"summary_{SCENARIO}.json"
PROGRESS_FILE = OUTPUT_DIR / f"progress_{SCENARIO}.log"


def log(msg: str) -> None:
    timestamp = time.strftime("%H:%M:%S")
    line = f"[{timestamp}] {msg}"
    print(line, flush=True)
    with PROGRESS_FILE.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def mean_or_zero(values):
    return round(statistics.fmean(values), 3) if values else 0.0


def p95_or_zero(values):
    if not values:
        return 0.0
    if len(values) == 1:
        return round(values[0], 3)
    return round(statistics.quantiles(values, n=20, method="inclusive")[18], 3)


def top_n(summary_map, count=15):
    rows = []
    for name, payload in summary_map.items():
        rows.append(
            {
                "name": name,
                "avg_ms": round(payload["total_ms"] / max(payload["samples"], 1), 3),
                "max_ms": round(payload["max_ms"], 3),
                "samples": payload["samples"],
            }
        )
    rows.sort(key=lambda row: row["avg_ms"], reverse=True)
    return rows[:count]


def summarize_drone_cameras(config_dict):
    drones = (config_dict.get("objects", {}) or {}).get("drones", []) or []
    camera_count = 0
    cameras_per_drone = {}
    for drone in drones:
        name = drone.get("name", "<unnamed>")
        sensors = drone.get("sensors", {}) or {}
        cameras = sensors.get("cameras", []) or []
        cameras_per_drone[name] = len(cameras)
        camera_count += len(cameras)
    return {
        "drone_count": len(drones),
        "drone_camera_count": camera_count,
        "cameras_per_drone": cameras_per_drone,
    }


def is_follow_camera_entry(camera_entry):
    if not isinstance(camera_entry, dict) or not camera_entry:
        return False
    camera_name, camera_settings = next(iter(camera_entry.items()))
    if "followCamera" in str(camera_name):
        return True
    if isinstance(camera_settings, dict):
        if "followCamera" in str(camera_settings.get("name", "")):
            return True
        if "/follow_camera/" in str(camera_settings.get("ros2_topic", "")):
            return True
    return False


def list_camera_prims_under(stage, root_path: str) -> list[str]:
    from pxr import Usd, UsdGeom

    root = stage.GetPrimAtPath(root_path)
    if not root or not root.IsValid():
        return []
    camera_paths = []
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdGeom.Camera):
            camera_paths.append(str(prim.GetPath()))
    camera_paths.sort()
    return camera_paths


def build_carter_render_products(stage):
    import omni.replicator.core as rep

    camera_paths = list_camera_prims_under(stage, "/World/Carter")
    if CARTER_CAMERA_LIMIT > 0:
        camera_paths = camera_paths[:CARTER_CAMERA_LIMIT]

    render_products = []
    render_product_paths = []
    for camera_path in camera_paths:
        render_product = rep.create.render_product(
            camera_path,
            resolution=(CARTER_CAMERA_RES_WIDTH, CARTER_CAMERA_RES_HEIGHT),
        )
        render_products.append(render_product)
        render_product_paths.append(getattr(render_product, "path", str(render_product)))
    return render_products, camera_paths, render_product_paths


sys.path.insert(0, str(AUSPEX_EXT_ROOT))

from isaacsim.simulation_app import SimulationApp


def get_last_gpu_time_ms(hydra_engine_stats):
    if hydra_engine_stats is None:
        return 0.0
    device_nodes = hydra_engine_stats.get_gpu_profiler_result()
    total_time = 0.0
    device_count = 0
    for device in device_nodes:
        device_count += 1
        for node in device:
            if node["indent"] == 0:
                total_time += node["duration"]
    return total_time / device_count if device_count else 0.0


sim = SimulationApp(
    {
        "headless": True,
        "hide_ui": True,
        "renderer": "RaytracedLighting",
        "sync_loads": True,
        "profiler_backend": ["tracy"],
        "fast_shutdown": False,
        "create_new_stage": True,
        "extra_args": ["--ext-folder", PEGASUS_EXT_ROOT],
    }
)

log("simulation_app_ready")

import carb
import carb.settings
import carb.profiler
import omni.kit.app
import omni.timeline

app = omni.kit.app.get_app()
ext_manager = app.get_extension_manager()
settings = carb.settings.get_settings()


class FrameCollector:
    def __init__(self):
        self.app_frametimes_ms = []
        self.gpu_frametimes_ms = []
        self.physics_frametimes_ms = []
        self.render_frametimes_ms = []
        self._last_main_ns = 0
        self._last_render_ns = 0
        self._subscription = None
        self._render_subscription = None
        self._physx_subscription = None
        self._hydra_engine_stats = None
        self._physx_benchmarks_iface = None
        try:
            from omni.hydra.engine.stats import HydraEngineStats

            self._hydra_engine_stats = HydraEngineStats("", "rtx")
        except Exception as exc:
            log(f"frame_collector_hydra_unavailable:{exc}")
        try:
            import omni.physx

            self._physx_benchmarks_iface = omni.physx.get_physx_benchmarks_interface()
        except Exception as exc:
            log(f"frame_collector_physx_unavailable:{exc}")

    def _on_update(self, event):
        now = time.perf_counter_ns()
        self.app_frametimes_ms.append((now - self._last_main_ns) / 1_000_000.0)
        self._last_main_ns = now
        if self._hydra_engine_stats is not None:
            self.gpu_frametimes_ms.append(get_last_gpu_time_ms(self._hydra_engine_stats))

    def _on_render_update(self, event):
        now = time.perf_counter_ns()
        self.render_frametimes_ms.append((now - self._last_render_ns) / 1_000_000.0)
        self._last_render_ns = now

    def _on_physx_stats(self, profile_stats):
        for stat in profile_stats or []:
            if getattr(stat, "zone_name", "") == "PhysX Update":
                self.physics_frametimes_ms.append(float(stat.ms))

    def start(self):
        self.app_frametimes_ms = []
        self.gpu_frametimes_ms = []
        self.physics_frametimes_ms = []
        self.render_frametimes_ms = []
        self._last_main_ns = time.perf_counter_ns()
        self._last_render_ns = time.perf_counter_ns()
        dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._subscription = dispatcher.observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_PRE_UPDATE,
            on_event=self._on_update,
            observer_name="auspex_profile_update",
        )
        self._render_subscription = dispatcher.observe_event(
            event_name="runloop:rendering_0:update",
            on_event=self._on_render_update,
            observer_name="auspex_profile_render_update",
        )
        if self._physx_benchmarks_iface is not None:
            self._physx_subscription = self._physx_benchmarks_iface.subscribe_profile_stats_events(
                self._on_physx_stats
            )

    def stop(self):
        self._subscription = None
        self._render_subscription = None
        self._physx_subscription = None
        if self.app_frametimes_ms:
            self.app_frametimes_ms.pop(0)
        if self.gpu_frametimes_ms:
            self.gpu_frametimes_ms.pop(0)
        if self.physics_frametimes_ms:
            self.physics_frametimes_ms.pop(0)
        if self.render_frametimes_ms:
            self.render_frametimes_ms.pop(0)


def enable_extension(ext_name: str) -> None:
    log(f"enabling_extension:{ext_name}")
    ext_manager.set_extension_enabled_immediate(ext_name, True)


enable_extension("pegasus.simulator")
log("pegasus_enabled")
enable_extension("omni.kit.environment.core")
log("environment_core_enabled")

from auspex_platform_interface_python.config.config_loader import ConfigLoader
from auspex_platform_interface_python.spawner import Spawner

log("auspex_imports_ready")

config_loader = ConfigLoader(CONFIG_PATH)
config = config_loader.get_config()

if SCENARIO == "no_forest":
    forest = config.get("objects", {}).get("forest", {})
    forest["canopy_max_instances"] = 0
    forest["grass_max_instances"] = 0
    forest["shrubs_max_instances"] = 0
    forest["canopy_density_per_m2"] = 0.0
    forest["grass_density_per_m2"] = 0.0
    forest["shrubs_density_per_m2"] = 0.0
elif SCENARIO == "no_drones":
    config.get("objects", {})["drones"] = []
elif SCENARIO == "no_drone_cameras":
    for drone in (config.get("objects", {}) or {}).get("drones", []) or []:
        sensors = drone.get("sensors", {}) or {}
        sensors["cameras"] = []
        drone["sensors"] = sensors
elif SCENARIO == "no_follow_cameras":
    for drone in (config.get("objects", {}) or {}).get("drones", []) or []:
        sensors = drone.get("sensors", {}) or {}
        cameras = sensors.get("cameras", []) or []
        sensors["cameras"] = [cam for cam in cameras if not is_follow_camera_entry(cam)]
        drone["sensors"] = sensors
elif SCENARIO == "no_people_carters":
    objects = config.get("objects", {})
    objects["people"] = []
    objects["carters"] = []
elif SCENARIO == "terrain_only":
    objects = config.get("objects", {})
    objects["forest"] = {}
    objects["drones"] = []
    objects["people"] = []
    objects["carters"] = []

spawner = Spawner(config)
log(f"spawner_created scenario={SCENARIO}")

timeline = omni.timeline.get_timeline_interface()
timeline.play()
spawner.on_play()
log("timeline_play_started")

startup_deadline = time.monotonic() + STARTUP_TIMEOUT_SEC
while time.monotonic() < startup_deadline:
    sim.update()
    if spawner._play_task is not None and spawner._play_task.done():
        break
else:
    raise RuntimeError(f"startup timeout after {STARTUP_TIMEOUT_SEC}s")

log(
    "spawn_task_done "
    f"spawn_complete={spawner._spawn_complete} "
    f"play_task_done={spawner._play_task.done() if spawner._play_task else False}"
)

carter_render_product_handles = []
carter_render_product_info = {
    "enabled": False,
    "camera_count": 0,
    "render_product_count": 0,
    "camera_paths": [],
    "render_product_paths": [],
    "resolution": [CARTER_CAMERA_RES_WIDTH, CARTER_CAMERA_RES_HEIGHT],
}
if SCENARIO == "with_carter_render_products":
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    (
        carter_render_product_handles,
        carter_render_product_info["camera_paths"],
        carter_render_product_info["render_product_paths"],
    ) = build_carter_render_products(stage)
    carter_render_product_info["enabled"] = True
    carter_render_product_info["camera_count"] = len(carter_render_product_info["camera_paths"])
    carter_render_product_info["render_product_count"] = len(
        carter_render_product_info["render_product_paths"]
    )
    log(
        "carter_render_products_created "
        f"camera_count={carter_render_product_info['camera_count']} "
        f"render_product_count={carter_render_product_info['render_product_count']} "
        f"resolution={CARTER_CAMERA_RES_WIDTH}x{CARTER_CAMERA_RES_HEIGHT}"
    )

for _ in range(max(WARMUP_SEC * 60, 1)):
    sim.update()
log(f"warmup_complete after {WARMUP_SEC}s")

settings.set("/exts/omni.kit.profiler.tracy/enableAutoCapture", True)
settings.set("/exts/omni.kit.profiler.tracy/autoCaptureFile", TRACY_FILE)
settings.set("/exts/omni.kit.profiler.tracy/autoCaptureDurationInSec", CAPTURE_SEC)
enable_extension("omni.kit.profiler.tracy")
log(f"tracy_capture_started file={TRACY_FILE}")

collector = FrameCollector()
collector.start()

profile_monitor = None
try:
    profile_monitor = carb.profiler.acquire_profile_monitor_interface()
except Exception as exc:
    log(f"profile_monitor_unavailable:{exc}")

profiler_cpu = None
try:
    profiler_cpu = carb.profiler.acquire_profiler_interface(plugin_name="carb.profiler-cpu.plugin")
except Exception as exc:
    log(f"profiler_cpu_unavailable:{exc}")

if profiler_cpu and hasattr(profiler_cpu, "set_capture_mask"):
    try:
        profiler_cpu.set_capture_mask(1)
    except Exception as exc:
        log(f"profiler_cpu_capture_mask_failed:{exc}")

engine_stats = None
try:
    from omni.hydra.engine.stats import HydraEngineStats

    engine_stats = HydraEngineStats("", "rtx")
except Exception as exc:
    log(f"hydra_engine_stats_unavailable:{exc}")

cpu_nodes = defaultdict(lambda: {"total_ms": 0.0, "max_ms": 0.0, "samples": 0})
gpu_nodes = defaultdict(lambda: {"total_ms": 0.0, "max_ms": 0.0, "samples": 0})
fps_samples = []

capture_end = time.monotonic() + CAPTURE_SEC
frame_count = 0

while time.monotonic() < capture_end:
    frame_start = time.perf_counter()
    sim.update()
    frame_ms = (time.perf_counter() - frame_start) * 1000.0
    fps_samples.append(1000.0 / frame_ms if frame_ms > 0.0 else 0.0)
    frame_count += 1

    if profile_monitor is not None:
        try:
            events = profile_monitor.get_last_profile_events()
            thread_id = events.get_main_thread_id()
            for node in events.get_profile_events(thread_id):
                name = node.get("name") or f"query-{node.get('query', 0)}"
                if not name:
                    continue
                if node.get("indent", 99) > 2:
                    continue
                duration = float(node.get("duration", 0.0))
                row = cpu_nodes[name]
                row["total_ms"] += duration
                row["max_ms"] = max(row["max_ms"], duration)
                row["samples"] += 1
        except Exception:
            pass

    if engine_stats is not None:
        try:
            for device in engine_stats.get_gpu_profiler_result():
                for node in device:
                    name = node.get("name") or f"query-{node.get('query', 0)}"
                    if not name:
                        continue
                    if node.get("indent", 99) > 2:
                        continue
                    duration = float(node.get("duration", 0.0))
                    row = gpu_nodes[name]
                    row["total_ms"] += duration
                    row["max_ms"] = max(row["max_ms"], duration)
                    row["samples"] += 1
        except Exception:
            pass

collector.stop()

summary = {
    "scenario": SCENARIO,
    "tracy_file": TRACY_FILE,
    "frames_captured": frame_count,
    "avg_fps_sampled": round(mean_or_zero(fps_samples), 3),
    "p95_fps_sampled": round(p95_or_zero(fps_samples), 3),
    "app_ms_avg": mean_or_zero(collector.app_frametimes_ms),
    "app_ms_p95": p95_or_zero(collector.app_frametimes_ms),
    "gpu_ms_avg": mean_or_zero(collector.gpu_frametimes_ms),
    "gpu_ms_p95": p95_or_zero(collector.gpu_frametimes_ms),
    "physics_ms_avg": mean_or_zero(collector.physics_frametimes_ms),
    "physics_ms_p95": p95_or_zero(collector.physics_frametimes_ms),
    "render_ms_avg": mean_or_zero(collector.render_frametimes_ms),
    "render_ms_p95": p95_or_zero(collector.render_frametimes_ms),
    **summarize_drone_cameras(config),
    "carter_render_products": carter_render_product_info,
    "top_cpu_nodes": top_n(cpu_nodes),
    "top_gpu_nodes": top_n(gpu_nodes),
}

SUMMARY_FILE.write_text(json.dumps(summary, indent=2), encoding="utf-8")
log(f"summary_written file={SUMMARY_FILE}")
log(json.dumps(summary, indent=2))

os._exit(0)
