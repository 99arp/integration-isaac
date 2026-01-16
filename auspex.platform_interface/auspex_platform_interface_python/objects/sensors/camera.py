import asyncio
from typing import Any, Dict, List

import numpy as np
import isaacsim.core.utils.numpy.rotations as rot_utils
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata as sd
from isaacsim.sensors.camera import Camera

from ...camera_zmq_publisher import CameraZMQPublisher
from .sensor import Sensor


class CameraSensor(Sensor):
    """Camera sensor implementation."""

    def __init__(
        self,
        drone_prim: str,
        camera_name: str,
        camera_settings: Dict[str, Any],
        camera_defaults: Dict[str, Any],
        enable_zmq_cameras: bool,
        enable_ros_publisher: bool,
        zmq_base_port: int,
        camera_publishers: List[CameraZMQPublisher],
        camera_objects: Dict[str, Camera],
    ) -> None:
        self._drone_prim = drone_prim
        self._camera_name = camera_name
        self._camera_settings = camera_settings
        self._camera_defaults = camera_defaults
        self._enable_zmq_cameras = enable_zmq_cameras
        self._enable_ros_publisher = enable_ros_publisher
        self._zmq_base_port = zmq_base_port
        self._camera_publishers = camera_publishers
        self._camera_objects = camera_objects

    async def attach(self) -> None:
        camera_prim_path = f"{self._drone_prim}/body/{self._camera_name}"
        camera_instance_name = f"{self._drone_prim}_{self._camera_name}"

        position = [
            self._camera_settings.get("X", 0.0),
            self._camera_settings.get("Y", 0.0),
            -self._camera_settings.get("Z", 0.0),
        ]

        airsim_roll = np.radians(-self._camera_settings.get("Roll", 0.0))
        airsim_pitch = np.radians(-self._camera_settings.get("Pitch", 0.0))
        airsim_yaw = np.radians(-self._camera_settings.get("Yaw", 0.0))

        cam = Camera(
            prim_path=camera_prim_path,
            name=camera_instance_name,
            orientation=rot_utils.euler_angles_to_quats([airsim_roll, airsim_pitch, airsim_yaw], degrees=False),
            frequency=self._camera_defaults["FPS"],
            resolution=(self._camera_defaults["Width"], self._camera_defaults["Height"]),
        )

        cam.set_local_pose(
            position,
            rot_utils.euler_angles_to_quats([airsim_roll, airsim_pitch, airsim_yaw], degrees=False),
        )
        cam.initialize()

        self._camera_objects[camera_instance_name] = cam

        publisher_type = self._camera_settings.get("publisher", "zmq" if self._enable_zmq_cameras else "ros")
        if publisher_type == "zmq" and self._enable_zmq_cameras and "observer" not in camera_instance_name.lower():
            camera_index = len(self._camera_publishers)
            zmq_port = self._zmq_base_port + camera_index

            publisher = CameraZMQPublisher(
                camera=cam,
                camera_name=camera_instance_name,
                zmq_port=zmq_port,
                frequency=self._camera_defaults["FPS"],
            )

            self._camera_publishers.append(publisher)
            await asyncio.sleep(0.5)
            publisher.start()

            print(
                f"Created camera '{self._camera_name}' for {self._drone_prim} at position {position} "
                f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']} "
                f"publishing on ZMQ port {zmq_port}"
            )
        elif publisher_type == "ros" and self._enable_ros_publisher:
            self._publish_ros(cam, self._camera_defaults["FPS"])
            print(
                f"Created camera '{self._camera_name}' for {self._drone_prim} at position {position} "
                f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']} "
                f"publishing on ROS"
            )
        else:
            print(
                f"Created camera '{self._camera_name}' for {self._drone_prim} at position {position} "
                f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']}"
            )

    def _publish_ros(self, camera: Camera, freq: int) -> None:
        render_product = camera._render_product_path
        step_size = int(60 / freq)
        print("camera name is", camera.name)
        topic_name = camera.name + "_rgb"
        queue_size = 1
        node_namespace = ""
        frame_id = camera.prim_path.split("/")[-1]

        rv = sd.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(
            frameId=frame_id,
            nodeNamespace=node_namespace,
            queueSize=queue_size,
            topicName=topic_name,
        )
        writer.attach([render_product])

        gate_path = sd.SyntheticData._get_node_path(rv + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)
