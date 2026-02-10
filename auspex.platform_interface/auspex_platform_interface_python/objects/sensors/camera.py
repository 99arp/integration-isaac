import asyncio
from typing import Any, Dict, List

import numpy as np
import isaacsim.core.utils.numpy.rotations as rot_utils
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata
import omni.syntheticdata._syntheticdata as sd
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

    @staticmethod
    def _parse_publish_modes(publisher_field) -> set:
        """Normalise the ``publisher`` config value to a set of modes.

        Accepts:
          * ``"zmq"``  / ``"ros"``  / ``"both"``
          * ``["zmq", "ros"]``  (list form)
        Returns a set like ``{"zmq"}`` or ``{"zmq", "ros"}``.
        """
        if isinstance(publisher_field, list):
            return set(publisher_field)
        if publisher_field == "both":
            return {"zmq", "ros"}
        return {publisher_field}

    async def attach(self) -> None:
        camera_prim_path = f"{self._drone_prim}/body/{self._camera_name}"
        # Use just the camera_name as the instance name – it already
        # contains the drone name (e.g. "Drone_1_frontCamera").
        camera_instance_name = self._camera_name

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

        # --- Wait for the render product to become ready ------------------
        # Both ZMQ (get_rgba) and ROS (writer.attach to render_product)
        # need the render pipeline to be initialised first.
        for _ in range(10):
            await asyncio.sleep(0.5)
            try:
                rp = cam._render_product_path
                if rp and cam.get_rgba() is not None:
                    break
            except Exception:
                pass

        # --- Determine which publish transports to activate ---------------
        publisher_field = self._camera_settings.get(
            "publisher", "zmq" if self._enable_zmq_cameras else "ros"
        )
        modes = self._parse_publish_modes(publisher_field)

        publish_info: List[str] = []  # for the summary print

        # ── ZMQ ───────────────────────────────────────────────────────────
        if "zmq" in modes and "observer" not in camera_instance_name.lower():
            camera_index = len(self._camera_publishers)
            zmq_port = self._camera_settings.get("zmq_port") or (self._zmq_base_port + camera_index)

            publisher = CameraZMQPublisher(
                camera=cam,
                camera_name=camera_instance_name,
                zmq_port=zmq_port,
                frequency=self._camera_defaults["FPS"],
            )
            self._camera_publishers.append(publisher)
            publisher.start()
            publish_info.append(f"ZMQ port {zmq_port}")

        # ── ROS 2 ─────────────────────────────────────────────────────────
        if "ros" in modes:
            try:
                self._publish_ros(cam, self._camera_defaults["FPS"])
                topic = self._camera_settings.get("ros2_topic") or (camera_instance_name + "_rgb")
                publish_info.append(f"ROS topic {topic}")
            except Exception as e:
                print(
                    f"[CameraSensor] Failed to set up ROS publisher for "
                    f"'{camera_instance_name}': {e}  "
                    f"(is the isaacsim.ros2.bridge extension enabled?)"
                )

        transport_str = ", ".join(publish_info) if publish_info else "no publisher"
        print(
            f"Created camera '{self._camera_name}' for {self._drone_prim} "
            f"at position {position} "
            f"with resolution {self._camera_defaults['Width']}x{self._camera_defaults['Height']} "
            f"publishing on {transport_str}"
        )

    def _publish_ros(self, camera: Camera, freq: int) -> None:
        render_product = camera._render_product_path
        step_size = int(60 / freq)
        print("camera name is", camera.name)

        # Prefer the explicit ros2_topic from the config; fall back to
        # a name derived from the camera instance name.
        topic_name = self._camera_settings.get("ros2_topic") or (camera.name + "_rgb")
        queue_size = 1
        node_namespace = ""
        frame_id = camera.prim_path.split("/")[-1]

        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(
            frameId=frame_id,
            nodeNamespace=node_namespace,
            queueSize=queue_size,
            topicName=topic_name,
        )
        writer.attach([render_product])

        gate_path = omni.syntheticdata.SyntheticData._get_node_path(rv + "IsaacSimulationGate", render_product)
        og.Controller.attribute(gate_path + ".inputs:step").set(step_size)
