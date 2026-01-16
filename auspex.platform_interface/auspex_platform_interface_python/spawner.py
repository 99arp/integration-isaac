import carb
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

from .objects.drone import Drone
from .objects.sensors.camera import CameraSensor


class Spawner:

    def __init__(self, config):
        carb.log_warn("Spawner initialized")
        self.config = config
        self.pegasus_interface = PegasusInterface() # First init in spawn_drones
        self._drone_configs = self.config.get("objects", {}).get("drones", [])
        self._px4_dir = self.config.get("px4_dir", None)
    def on_play(self):
        self.spawn_drones(self._drone_configs)
    def on_stop(self):
        carb.log_warn("Stop event received")

    def on_pause(self):
        carb.log_warn("Pause event received")
    
    def shutdown(self):
        carb.log_warn("Spawner shutdown")
    

    def spawn_drones(self, drone_configs):
        carb.log_warn(f"Spawning {len(drone_configs)} drones")
        for drone_cfg in drone_configs:
            name = drone_cfg.get("name")
            position = drone_cfg.get("position", [0.0, 0.0, 0.0])
            drone_prim = f"/World/Drones/{name}"
            px4_dir = self._px4_dir
            drone = Drone(
                drone_prim=drone_prim,
                pegasus_interface=self.pegasus_interface,
                px4_dir=px4_dir,
            )


