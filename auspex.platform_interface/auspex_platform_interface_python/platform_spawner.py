

import asyncio
import json
import numpy as np
import subprocess
import signal
import os
from pathlib import Path
from typing import List, Dict, Any
import omni.timeline
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.vehicle_manager import VehicleManager
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.params import ROBOTS
from omni.isaac.core.world import World
from scipy.spatial.transform import Rotation
import isaacsim.core.utils.numpy.rotations as rot_utils
from isaacsim.sensors.camera import Camera
from .camera_zmq_publisher import CameraZMQPublisher

timeline = omni.timeline.get_timeline_interface()

class PlatformSpawner:
    """Spawns drones using Pegasus Python API, not USD references."""
    def __init__(self, airsim_settings_path: str, px4_dir: str = None, enable_ros2: bool = False, 
                 publish_graphical_sensors: bool = True, enable_zmq_cameras: bool = True, zmq_base_port: int = 5555):
        self._settings_path = Path(airsim_settings_path).expanduser()
        self._px4_dir = Path(px4_dir).expanduser() if px4_dir else None
        self._enable_ros2 = enable_ros2
        self._publish_graphical_sensors = publish_graphical_sensors
        self._enable_zmq_cameras = enable_zmq_cameras
        self._zmq_base_port = zmq_base_port
        self._vehicles: Dict[str, Dict[str, Any]] = {}
        self._spawned: List[str] = []
        self._pegasus = None
        self._camera_publishers: List[CameraZMQPublisher] = []
        self._camera_objects: Dict[str, Camera] = {}
        self._origin_geopoint: Dict[str, float] = {
            "Latitude": 48.137154,
            "Longitude": 11.576124,
            "Altitude": 520.0
        }
        self._camera_defaults: Dict[str, Any] = {
            "Width": 800,
            "Height": 600,
            "FPS": 30.0,
            "FOV_Degrees": 60.0
        }

    def load_settings(self) -> None:
        if not self._settings_path.is_file():
            return
        with self._settings_path.open("r", encoding="utf-8") as f:
            data = json.load(f)
        
        self._vehicles = data.get("Vehicles", {}) or {}
        
        # Extract GPS origin point if available
        origin_geopoint = data.get("OriginGeopoint", {})
        if origin_geopoint:
            self._origin_geopoint = {
                "Latitude": origin_geopoint.get("Latitude", self._origin_geopoint["Latitude"]),
                "Longitude": origin_geopoint.get("Longitude", self._origin_geopoint["Longitude"]),
                "Altitude": origin_geopoint.get("Altitude", self._origin_geopoint["Altitude"])
            }
            print(f"Loaded GPS origin from settings: {self._origin_geopoint}")
        
        # Extract camera defaults
        camera_defaults = data.get("CameraDefaults", {})
        if camera_defaults:
            capture_settings = camera_defaults.get("CaptureSettings", [])
            if capture_settings and len(capture_settings) > 0:
                first_capture = capture_settings[0]
                self._camera_defaults = {
                    "Width": first_capture.get("Width", self._camera_defaults["Width"]),
                    "Height": first_capture.get("Height", self._camera_defaults["Height"]),
                    "FPS": first_capture.get("FPS", self._camera_defaults["FPS"]),
                    "FOV_Degrees": first_capture.get("FOV_Degrees", self._camera_defaults["FOV_Degrees"])
                }
                print(f"Loaded camera defaults from settings: {self._camera_defaults}")

    def _get_takeoff_platform_position(self) -> np.ndarray:
        """Find TakeoffPlatform in the stage and return its position."""
        if self._pegasus is None:
            return np.array([0.0, 0.0, 0.0])
        
        stage = self._pegasus.world.stage
        platform_path = "/World/TakeoffPlatform"
        
        # Try to find the TakeoffPlatform prim
        platform_prim = stage.GetPrimAtPath(platform_path)
        if not platform_prim or not platform_prim.IsValid():
            print(f"Warning: TakeoffPlatform not found at {platform_path}, using origin (0,0,0)")
            return np.array([0.0, 0.0, 0.0])
        
        # Get the transform
        try:
            from pxr import UsdGeom, Gf
            xformable = UsdGeom.Xformable(platform_prim)
            if not xformable:
                print(f"Warning: TakeoffPlatform at {platform_path} is not transformable, using origin")
                return np.array([0.0, 0.0, 0.0])
            
            # Get world transform matrix
            world_matrix = xformable.ComputeLocalToWorldTransform(0)
            translation = world_matrix.ExtractTranslation()
            
            position = np.array([translation[0], translation[1], translation[2]])
            return position
            
        except Exception as e:
            print(f"Error getting TakeoffPlatform position: {e}, using origin")
            return np.array([0.0, 0.0, 0.0])

    async def spawn_all(self) -> List[str]:
        """Spawn all vehicles described in the AirSim settings file using Pegasus API."""
        self.load_settings()
        
        if self._pegasus is None:
            try:
                self._pegasus = PegasusInterface()
                self._pegasus.initialize_world()
                await self._pegasus.world.initialize_simulation_context_async()
                self._world = self._pegasus.world

                # Set global coordinates using GPS origin from settings
                self._pegasus.set_global_coordinates(
                    latitude=self._origin_geopoint["Latitude"],
                    longitude=self._origin_geopoint["Longitude"], 
                    altitude=self._origin_geopoint["Altitude"]
                )
                print(f"Set Pegasus global coordinates: lat={self._origin_geopoint['Latitude']}, "
                      f"lon={self._origin_geopoint['Longitude']}, alt={self._origin_geopoint['Altitude']}")

                print("PegasusInterface initialized")
            except Exception as e:
                print(f"Error initializing PegasusInterface: {e}")
                return []

        # Get TakeoffPlatform base position
        base_position = self._get_takeoff_platform_position()
        print(f"TakeoffPlatform base position: {base_position}")
        print(f"Spawning {len(self._vehicles)} vehicles from settings: {list(self._vehicles.keys())}")

        for idx, (name, cfg) in enumerate(self._vehicles.items()):
            if "#" in name:
                continue
            prim_path = f"/World/{name}"
            # Remove any existing drone with this name
            await self._delete_drone(prim_path)
            
            # Position: Base position + AirSim settings as offset + height clearance
            # AirSim NED (X,Y,Zdown) to Isaac Sim (X,Y,Zup) for offsets
            # Translate from corner-based to center-based coordinates (3x3m platform)
            offset = np.array([cfg.get("X", 0.0), cfg.get("Y", 0.0), -cfg.get("Z", 0.0)])
            center_translation = np.array([-1.5, -1.5, 0.0])  # Move origin from corner to center
            final_position = base_position + offset + center_translation
            final_position[2] += 0.27  # Add 27 cm height clearance above platform

            print(f"Drone {name}: base={base_position}, offset={offset}, center_trans={center_translation}, final={final_position}")
            await self._load_drone(name, final_position, idx, cfg)
            self._spawned.append(prim_path)

        try:
            await self._pegasus.world.reset_async()   
        except Exception as e:
            print(f"Error resetting world: {e}")

        return self._spawned

    async def _load_drone(self, drone_name: str, drone_position: np.ndarray, vehicle_id: int, vehicle_config: Dict[str, Any]):
        drone_prim = f"/World/{drone_name}"
        
        cfg = MultirotorConfig()

        # Configure PX4 backend only if PX4 directory is valid
        backends = []
        if self._px4_dir and self._px4_dir.is_dir():
            try:
                px4_config = PX4MavlinkBackendConfig({
                    "vehicle_id": vehicle_id,
                    "px4_autolaunch": True,
                    "px4_dir": str(self._px4_dir),
                    "px4_vehicle_model": self._pegasus.px4_default_airframe,
                    "enable_lockstep": True,
                    "num_rotors": 4,
                    "input_offset": [0.0, 0.0, 0.0, 0.0],
                    "input_scaling": [1000.0, 1000.0, 1000.0, 1000.0],
                    "zero_position_armed": [100.0, 100.0, 100.0, 100.0],
                    "update_rate": 250.0,
                    })
                
                backends.append(PX4MavlinkBackend(px4_config))

                print(f"PX4 backend configured for {drone_name} with vehicle_id {vehicle_id}")
            except Exception as e:
                print(f"Failed to configure PX4 backend for {drone_name}: {e}")
                print("Drone will spawn without PX4 backend")
        else:
            print(f"PX4 directory not configured or invalid, spawning {drone_name} without PX4 backend")
        
        cfg.backends = backends
        
        # Create the multirotor vehicle
        quad = Multirotor(
            drone_prim,
            ROBOTS["Iris"],
            0,
            drone_position,
            Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
            config=cfg,
        )
        
        # Create cameras based on AirSim settings
        cameras_config = vehicle_config.get("Cameras", {})
        for camera_name, camera_settings in cameras_config.items():
            await self._create_camera(drone_prim, camera_name, camera_settings)

    async def _create_camera(self, drone_prim: str, camera_name: str, camera_settings: Dict[str, Any]):
        """Create a camera based on AirSim settings."""
        camera_prim_path = f"{drone_prim}/body/{camera_name}"
        camera_instance_name = f"{drone_prim}_{camera_name}"
        
        # Extract position and orientation from AirSim settings
        # AirSim uses NED coordinate system, Isaac Sim uses standard XYZ
        position = [
            camera_settings.get("X", 0.0),
            camera_settings.get("Y", 0.0), 
            -camera_settings.get("Z", 0.0)  # Convert from NED Z-down to Z-up
        ]
        
        # Get raw values from AirSim settings
        airsim_roll = np.radians(-camera_settings.get("Roll", 0.0))
        airsim_pitch = np.radians(-camera_settings.get("Pitch", 0.0))
        airsim_yaw = np.radians(-camera_settings.get("Yaw", 0.0))

        # Create camera with settings from AirSim
        cam = Camera(
            prim_path=camera_prim_path,
            name=camera_instance_name,
            orientation=rot_utils.euler_angles_to_quats([airsim_roll, airsim_pitch, airsim_yaw], degrees=False),
            frequency=self._camera_defaults["FPS"],
            resolution=(self._camera_defaults["Width"], self._camera_defaults["Height"]),
        )
        
        # Set camera position relative to drone body
        cam.set_local_pose(position, rot_utils.euler_angles_to_quats([airsim_roll, airsim_pitch, airsim_yaw], degrees=False))
        cam.initialize()
        
        # Store camera reference
        self._camera_objects[camera_instance_name] = cam
        
        # Setup ZMQ publisher if enabled
        if self._enable_zmq_cameras and "observer" not in camera_instance_name.lower():
            # Calculate unique port for this camera
            camera_index = len(self._camera_publishers)
            zmq_port = self._zmq_base_port + camera_index
            
            # Create and start ZMQ publisher
            publisher = CameraZMQPublisher(
                camera=cam,
                camera_name=camera_instance_name,
                zmq_port=zmq_port,
                frequency=self._camera_defaults["FPS"]
            )
            
            self._camera_publishers.append(publisher)
            
            # Wait a bit for camera to be ready, then start publisher
            await asyncio.sleep(0.5)
            publisher.start()
            
            print(f"Created camera '{camera_name}' for {drone_prim} at position {position} "
                  f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']} "
                  f"publishing on ZMQ port {zmq_port}")
        else:
            print(f"Created camera '{camera_name}' for {drone_prim} at position {position} "
                  f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']}")

    async def _delete_drone(self, prim_path: str):
        """Remove a previously-spawned drone (prims + bookkeeping)."""
        if self._pegasus is None:
            return
        
        stage = self._pegasus.world.stage
        scene = self._pegasus.world.scene

        # Stop and remove from VehicleManager first
        try:
            vm = VehicleManager.get_vehicle_manager()
            vehicle = vm.get_vehicle(prim_path)
            if vehicle:
                print(f"vehicle {prim_path} found, removing backends...")
                for backend in getattr(vehicle, "_backends", []):
                    try:
                        backend.stop()
                    except Exception as e:
                        print(f"Backend cleanup error: {e}")
                # Remove from VehicleManager
                vm.remove_vehicle(prim_path)
                print(f"Removed {prim_path} from VehicleManager")
                
        except Exception as e:
            print(f"VehicleManager cleanup error: {e}")

        # Remove from scene
        try:
            scene_obj = scene.get_object(prim_path)
            if scene_obj:
                scene.remove_object(prim_path)
                print(f"Removed {prim_path} from scene")
        except Exception as e:
            print(f"Scene cleanup error: {e}")

        # Remove prim from stage - try multiple methods
        prim = stage.GetPrimAtPath(prim_path)
        if prim and prim.IsValid():
            print("removing prim")
            stage.RemovePrim(prim_path) 

    async def cleanup_all(self, prim_paths: List[str]):
        """Clean up all spawned drones without triggering timeline events."""
        print("Starting drone cleanup...")
        
        # Stop all ZMQ camera publishers first
        for publisher in self._camera_publishers:
            publisher.stop()
        self._camera_publishers.clear()
        self._camera_objects.clear()
        
        # Clean up each drone thoroughly
        for prim_path in prim_paths:
            await self._delete_drone(prim_path)

        self._pegasus.world.clear_all_callbacks()
        
        # Clear internal tracking
        self._spawned.clear()

    def shutdown(self):
        """Properly shutdown and cleanup Pegasus interface to prevent memory leaks."""
        # Stop all ZMQ publishers
        for publisher in self._camera_publishers:
            publisher.stop()
        self._camera_publishers.clear()
        self._camera_objects.clear()
        
        if self._pegasus is not None:
            try:
                # Clear any remaining spawned vehicles
                self._spawned.clear()
                
                # Try to stop/cleanup the world context
                if hasattr(self._pegasus, 'world') and self._pegasus.world is not None:
                    if hasattr(self._pegasus.world, 'stop'):
                        self._pegasus.world.stop()
                    
                    # Clear simulation context
                    if hasattr(self._pegasus.world, '_simulation_context'):
                        sim_context = self._pegasus.world._simulation_context
                        if sim_context is not None and hasattr(sim_context, 'stop'):
                            sim_context.stop()
                
                print("PegasusInterface cleaned up")
                self._pegasus = None
                
            except Exception as e:
                print(f"Error during Pegasus cleanup: {e}")
                self._pegasus = None
    
    def get_camera_zmq_info(self) -> Dict[str, int]:
        """Get mapping of camera names to their ZMQ ports."""
        camera_ports = {}
        for i, publisher in enumerate(self._camera_publishers):
            camera_ports[publisher.camera_name] = self._zmq_base_port + i
        return camera_ports
