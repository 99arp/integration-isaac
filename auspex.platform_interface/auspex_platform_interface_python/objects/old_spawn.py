import asyncio, numpy as np
from scipy.spatial.transform import Rotation
import isaacsim.core.utils.numpy.rotations Canned Chūhaias rot_utils
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.backends.px4_mavlink_backend import *
from pegasus.simulator.logic.vehicles.multirotor import *
from pegasus.simulator.params import ROBOTS
from isaacsim.sensors.camera import Camera
from pegasus.simulator.logic.vehicle_manager import VehicleManager
import omni.kit.app  # kit’s asyncio helpers



# Synthetic data imports

import omni.syntheticdata._syntheticdata as sd
import omni.replicator.core as rep
import omni.graph.core as og

from omni.timeline import TimelineEventType


# Imports for spot

import numpy as np
import omni.appwindow  # Contains handle to keyboard
from isaacsim.core.utils.prims import define_prim, get_prim_at_path
from isaacsim.robot.policy.examples.robots import SpotFlatTerrainPolicy
from isaacsim.storage.native import get_assets_root_path


first_step = True
reset_needed = False
i_step = 0
spot = None
base_command = np.zeros(3)
_needs_reinit = False

#for joint for camera

from omni.physx.scripts import utils



def _on_timeline_event(event):
    global _needs_reinit
    # event.type is an int: compare against .value
    if event.type == TimelineEventType.PLAY.value:
        # timeline just started playing -> re-init Spot on next physics step
        _needs_reinit = True

# initialize robot on first step, run robot advance
def on_spot_physics_step(step_size) -> None:
    
    global first_step
    global reset_needed
    # print("physics step")

    if first_step or _needs_reinit:
        spot.initialize()
        first_step = False
    elif reset_needed:
        reset_needed = False
        first_step = True
        print("calling back")
    else:
        spot.forward(step_size, base_command)


def load_spot(pg: PegasusInterface):
    print("loading spot")
    _delete_spot(pg)
    global spot
    spot = SpotFlatTerrainPolicy(
        prim_path="/World/Spot",
        name="Spot",
        position=np.array([6, 0, 0.8]),
    )
    print("finished loading")
    pg.world.add_physics_callback("spot_callback", on_spot_physics_step)

    print("added callback")
    asyncio.create_task(spot_command_loop())

async def spot_command_loop():
    """Coroutine that updates Spot's desired base_command every sim frame."""
    global base_command, i_step
    while omni.kit.app.get_app().is_running():
        if 0 <= i_step < 80:
            base_command = np.array([2.0, 0.0, 0.0])  # walk forward
        elif 80 <= i_step < 130:
            base_command = np.array([1.0, 0.0, 2.0])  # forward + yaw
        elif 130 <= i_step < 200:
            base_command = np.array([0.0, 1.0, 0.0])  # side‑step
        else:
            base_command = np.zeros(3)  # stand still
        i_step = (i_step + 1) % 201
        await omni.kit.app.next_update_async() 

def publish_rgb(camera:Camera, freq: int):

        render_product = camera._render_product_path
        step_size = int(60/freq)
        print("camera name is", camera.name)
        topic_name = camera.name+"_rgb"
        queue_size = 1
        node_namespace = ""
        frame_id = camera.prim_path.split("/")[-1] # This matches what the TF tree is publishing.

        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(
            frameId=frame_id,
            nodeNamespace=node_namespace,
            queueSize=queue_size,
            topicName=topic_name
        )
        writer.attach([render_product])

        # Set step input of the Isaac Simulation Gate nodes upstream of ROS publishers to control their execution rate
        gate_path = omni.syntheticdata.SyntheticData._get_node_path(
            rv + "IsaacSimulationGate", render_product
        )
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)
        print("printing in ROS")

        return


def _delete_drone(pg: PegasusInterface, stage_prefix: str):
    """Remove a previously-spawned drone (prims + bookkeeping)."""
    stage = pg.world.stage
    scene = pg.world.scene


    vm = VehicleManager.get_vehicle_manager()
    vehicle = vm.get_vehicle(stage_prefix)
    if vehicle:
        print("vehicle there")
        for be in getattr(vehicle, "_backends", []):
            try:

                be.stop()
            except Exception:
                pass
        vm.remove_vehicle(stage_prefix)       

    if scene.get_object(stage_prefix):          # exact key match
        scene.remove_object(stage_prefix)  

    prim = stage.GetPrimAtPath(stage_prefix)
    if prim and prim.IsValid():
        print("removing prim")
        stage.RemovePrim(stage_prefix) 
    print("deleting finished")


def _delete_spot(pg:PegasusInterface, prim_path:str="World/Spot"):
    try:
        pg.world.remove_physics_callback("spot_callback")
        print("Removed Spot physics callback")
    except Exception:
        pass
    
    stage = pg.world.stage
    prim = stage.GetPrimAtPath(prim_path)
    if prim and prim.IsValid():
        stage.RemovePrim(prim_path)
    
    global spot, first_step, reset_needed, i_step, base_command
    spot = None
    first_step = True
    reset_needed = False
    i_step = 0
    base_command = np.zeros(3)
    print("Cleared Spot state")

async def load_drone(pg: PegasusInterface, drone_name: str, drone_position:list, id:int):
    drone_name =f"/World/{drone_name}"
    camera_prim_path =drone_name+"/body/camera"
    camera_name = drone_name+"Camera"
    vehicle_id = id
    _delete_drone(pg, drone_name)

    cfg = MultirotorConfig()
    cfg.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig({
        "vehicle_id": vehicle_id,
        "px4_autolaunch": True,
        "px4_dir": pg.px4_path,
        "px4_vehicle_model": pg.px4_default_airframe,
    }))]

    quad = Multirotor(
        drone_name,
        ROBOTS["Iris"],
        0,
        drone_position,
        Rotation.from_euler("XYZ", [0, 0, 0], True).as_quat(),
        config=cfg,
    )

    cam = Camera(
        prim_path=camera_prim_path,
        name=camera_name,
        orientation=rot_utils.euler_angles_to_quats([0, 0, 0], degrees=True),
        frequency=5,
        resolution=(800, 600),
    )
    # joint_prim = createJoint(stage, "D6", body_prim, camera_mount.GetPrim())
    cam.set_local_pose([0.11303, -0.001, 0.00878], [0, 0, 0, 1])
    cam.initialize()

    publish_rgb(camera=cam, freq=5)

async def main():
    pg = PegasusInterface()
    pg.initialize_world()


    await pg.world.initialize_simulation_context_async()
    # await pg.world.reset_async() leaving this hear. doing this will cause reset errors   
    await load_drone(pg, "droneOne", np.array([1420.25,1177.57,149.60]), 0) 
    await load_drone(pg, "droneTwo", np.array([1419.25,1172.61,147.78]), 1)
    #await load_drone(pg, "droneThree",np.array([2, 4.0, 0.1 ]), 2 )
    # await load_drone(pg, "droneFour", np.array([3,0.0,0.1]), 3) 
    # await load_drone(pg, "droneFive", np.array([5,0.0,0.1]), 4)
    # await load_drone(pg, "droneSix",np.array([6, 4.0, 0.1 ]), 5 )
    # await load_drone(pg, "droneSeven", np.array([7,0.0,0.1]), 6) 
    # await load_drone(pg, "droneEight", np.array([8.5,0.0,0.1]), 7)
    # await load_drone(pg, "droneThNine",np.array([9, 4.0, 0.1 ]), 8 )
    # load_spot(pg)      
    await pg.world.reset_async()   

asyncio.ensure_future(main())