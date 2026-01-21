import asyncio
import os
import subprocess
import sys
from pathlib import Path
from typing import Optional

from .utils.terminal_logger import warn, info
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from .objects.drone import Drone
from .objects.carter import CarterRobot
from .objects.carter_controller import SimpleCarterController
from .objects.people import Person
from .objects.people_controller import SimplePeopleController
from .objects.sensors.camera import CameraSensor
from .objects.vegetation import Forest
from .core.default_scene_manager import DefaultSceneManager
from pegasus.simulator.logic.vehicle_manager import VehicleManager
from .objects.forest_config import ForestConfig, forest_config_from_dict
from .utils.physics import setup_physics
from .utils.position_helper import snap_to_terrain, ensure_terrain_collider

import rclpy
import omni.kit.app
class Spawner:

    def __init__(self, config):
        warn("Spawner initialized")
        self.config = config
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._pegasus_ready = False
        self._play_task = None
        self._spawn_task = None 
        self._spawn_started = False
        self._spawn_complete = False
        self._drone_configs = self.config.get("objects", {}).get("drones", [])
        self._people_configs = self.config.get("objects", {}).get("people", [])
        self._carter_configs = self.config.get("objects", {}).get("carters", [])
        self._forest_config = self.config.get("objects", {}).get("forest", {})
        self._terrain_config = self.config.get("objects", {}).get("terrain_config", {})
        self._px4_dir = self.config.get("px4_dir", None)
        self._default_scene_manager = DefaultSceneManager(config_loader=self.config)
        self.spawned_drones = []
        try:
            rclpy.init()
        except Exception:
            warn("RCLPY already initialized")
        # Log viewer subprocess management
        self._log_viewer_process: Optional[subprocess.Popen] = None
       # self._start_log_viewer()

    def _get_log_ports(self) -> list[int]:
        """Extract px4_log_zmq_port from each drone config."""
        ports = []
        for drone_cfg in self._drone_configs:
            port = drone_cfg.get("px4_log_zmq_port")
            if port is not None:
                ports.append(port)
        return ports

    def _start_log_viewer(self) -> None:
        """Start the logmux_zmq_viewer as a separate process."""
        # Kill any existing viewer first
        self._stop_log_viewer()

        ports = self._get_log_ports()
        if not ports:
            warn("[Spawner] No px4_log_zmq_port configured, log viewer not started")
            return

        # Path to the viewer script
        utils_dir = Path(__file__).parent / "utils"
        viewer_script = utils_dir / "logmux_zmq_viewer.py"

        if not viewer_script.exists():
            warn(f"[Spawner] Log viewer script not found: {viewer_script}")
            return

        # Build command with ports
        ports_str = " ".join(str(p) for p in ports)
        viewer_cmd = f"cd {utils_dir} && {sys.executable} {viewer_script} --ports {ports_str}"

        # Try to open in a new terminal window
        # Support common Linux terminals
        terminal_cmds = [
            ["gnome-terminal", "--", "bash", "-c", f"{viewer_cmd}; exec bash"],
        ]

        for term_cmd in terminal_cmds:
            try:
                self._log_viewer_process = subprocess.Popen(
                    term_cmd,
                    start_new_session=True,
                )
                info(f"[Spawner] Started log viewer (PID {self._log_viewer_process.pid}) on ports {ports}")
                return
            except FileNotFoundError:
                continue
            except Exception as e:
                warn(f"[Spawner] Terminal {term_cmd[0]} failed: {e}")
                continue

        # Fallback: run without a visible terminal (logs still work, just no UI)
        warn("[Spawner] No terminal found, running log viewer in background (no UI)")
        cmd = [
            sys.executable,
            str(viewer_script),
            "--ports",
        ] + [str(p) for p in ports]

        try:
            # Start viewer in a new process group so it can be cleanly killed
            self._log_viewer_process = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,  # Creates new process group
                cwd=str(utils_dir),  # Run from utils dir so relative imports work
            )
            info(f"[Spawner] Started log viewer (PID {self._log_viewer_process.pid}) on ports {ports}")
        except Exception as e:
            warn(f"[Spawner] Failed to start log viewer: {e}")
            self._log_viewer_process = None

    def _stop_log_viewer(self) -> None:
        """Stop the log viewer subprocess if running."""
        # Kill any logmux_zmq_viewer.py processes
        try:
            subprocess.run(
                ["pkill", "-f", "logmux_zmq_viewer.py"],
                check=False,
                capture_output=True,
            )
            info("[Spawner] Log viewer stopped")
        except Exception as e:
            warn(f"[Spawner] Error stopping log viewer: {e}")

        self._log_viewer_process = None

    async def _ensure_pegasus_ready(self) -> None:
        if self._pegasus_ready:
            return

        # Pegasus requires its world/simulation context to be initialized before
        # vehicles are created (otherwise world/stage can be None).
        self.pegasus_interface.initialize_world()
        await self.pegasus_interface.world.initialize_simulation_context_async()
        self._pegasus_ready = True

    async def _on_play_async(self) -> None:
        try:
            #TODO : Move phyics to default secene manager and make input configurable via config file
            setup_physics(hz=60) 
            #self._default_scene_manager.load_gps_scene(self._terrain_config)
            # ensure_terrain_collider()
            self._default_scene_manager.load_gps_scene(config=self._terrain_config)
            await self._ensure_pegasus_ready()
            # cook colliders 
            await self.pegasus_interface.world.reset_async()
            await omni.kit.app.get_app().next_update_async() 
            
            #await self.spawn_drones(self._drone_configs)
            await self.spawn_people(self._people_configs)
            await self.spawn_carters(self._carter_configs)
            await self.spawn_forest(self.config.get("objects", {}).get("forest", {}))
            setup_physics(hz=60) # defaults to 60 Hz and /World/PhysicsScene
        except Exception as e:
            warn(f"Spawner PLAY failed: {e}")

    def on_play(self):
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        if self._spawn_complete:
            return
        

        # Isaac Sim uses an asyncio loop; initialize Pegasus asynchronously.
        if self._play_task is None or self._play_task.done():
            self._play_task = asyncio.ensure_future(self._on_play_async())
    def on_stop(self):
        warn("Stop event received")

    def on_pause(self):
        warn("Pause event received")
    
    def shutdown(self):
        # Stop the log viewer first
        self._stop_log_viewer()

        try:
            for drone in self.spawned_drones:
                drone.destroy()
             
        except Exception as e:
            warn(f"VehicleManager cleanup error: {e}")

        self.pegasus_interface.world.clear_all_callbacks()
        self._default_scene_manager.cleanup()
    

    async def spawn_drones(self, drone_configs):
        if self._spawn_complete:
            return
        
        if self._spawn_started and not (self._spawn_task and self._spawn_task.done()):
            return
        self._spawn_task = asyncio.current_task()
        self._spawn_started = True
        
        warn(f"Spawning {len(drone_configs)} drones")
        for drone_cfg in drone_configs:
            name = drone_cfg.get("name")
            position = drone_cfg.get("position", [0.0, 0.0, 0.0])
            px4_dir = self._px4_dir
            drone = Drone(
                pegasus_interface=self.pegasus_interface,
                px4_dir=px4_dir,
                drone_config=drone_cfg,
            )
            self.spawned_drones.append(drone)
        await self.pegasus_interface.world.reset_async()
        self._spawn_complete = True

    async def spawn_people(self, person_configs):
        warn(f"Spawning {len(person_configs)} people")
        for person_cfg in person_configs:
            stage_prefix = person_cfg.get("stage_prefix")
            position = person_cfg.get("init_pos", [0.0, 0.0, 0.0])
            stage = self.pegasus_interface.world.stage
            
            position, normal = snap_to_terrain(stage, self._terrain_config.get("terrain_path", "/World/Terrain"), position)
            
            character_name = person_cfg.get("character_name", None)
            
            controller  = SimplePeopleController()
            person = Person(
                stage_prefix=stage_prefix,
                character_name=character_name,
                init_pos=position,
                controller=controller,)

            targets = person_cfg.get("targets")
            if targets:
                loop = bool(person_cfg.get("loop", True))
                speed = person_cfg.get("speed", 1.0)
                controller.set_targets(targets, loop=loop, speed=speed)

            
        await self.pegasus_interface.world.reset_async()

    async def spawn_carters(self, carter_configs):
        if not carter_configs:
            return

        warn(f"Spawning {len(carter_configs)} carters")
        for carter_cfg in carter_configs:
            stage_prefix = carter_cfg.get("stage_prefix")
            position = carter_cfg.get("init_pos", [0.0, 0.0, 0.0])
            stage = self.pegasus_interface.world.stage
            
            
            # TODO: snap does not work yet. Right now, we offset by 1m to avoid collsion. 
            position, normal = snap_to_terrain(stage, self._terrain_config.get("terrain_path", "/World/Terrain"), position, z_offset = 0.2)
            yaw = carter_cfg.get("init_yaw", 0.0)
            usd_path = carter_cfg.get("usd_path")

            controller = SimpleCarterController(default_speed=carter_cfg.get("speed", 1.0))
            CarterRobot(
                stage_prefix=stage_prefix,
                init_pos=position,
                init_yaw=yaw,
                usd_path=usd_path,
                controller=controller,
                max_linear_speed=carter_cfg.get("max_linear_speed", 1.0),
                max_angular_speed=carter_cfg.get("max_angular_speed", 2.0),
                arrival_tolerance=carter_cfg.get("arrival_tolerance", 0.2),
            )

            targets = carter_cfg.get("targets")
            if targets:
                loop = bool(carter_cfg.get("loop", True))
                speed = carter_cfg.get("speed", 1.0)
                controller.set_targets(targets, loop=loop, speed=speed)

        await self.pegasus_interface.world.reset_async()

    async def spawn_forest(self, forest_config):
        warn("Spawning forest")
        forest_config = forest_config_from_dict(forest_config)
        forest = Forest(forest_config=forest_config)
        
