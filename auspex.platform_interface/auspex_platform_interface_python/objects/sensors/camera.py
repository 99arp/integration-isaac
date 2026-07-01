import asyncio
from typing import Any, Dict, List

import numpy as np
import isaacsim.core.utils.numpy.rotations as rot_utils
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata
import omni.syntheticdata._syntheticdata as sd
from isaacsim.sensors.camera import Camera

from .sensor import Sensor


class CameraSensor(Sensor):
    """Camera sensor implementation."""

    def __init__(
        self,
        drone_prim: str,
        camera_name: str,
        camera_settings: Dict[str, Any],
        camera_defaults: Dict[str, Any],
        camera_objects: Dict[str, Camera],
    ) -> None:
        self._drone_prim = drone_prim
        self._camera_name = camera_name
        self._camera_settings = camera_settings
        self._camera_defaults = camera_defaults
        self._camera_objects = camera_objects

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
        for _ in range(10):
            await asyncio.sleep(0.5)
            try:
                rp = cam._render_product_path
                if rp and cam.get_rgba() is not None:
                    break
            except Exception:
                pass

        publish_info: List[str] = []  # for the summary print

        # ── ROS 2 ─────────────────────────────────────────────────────────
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
