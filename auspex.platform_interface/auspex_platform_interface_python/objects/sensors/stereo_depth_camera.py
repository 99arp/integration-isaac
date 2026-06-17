"""Stereoscopic depth camera – SingleViewDepthSensor + ROS 2 publishers."""

import asyncio
from typing import Any, Dict

import numpy as np
import isaacsim.core.utils.numpy.rotations as rot_utils
import omni.graph.core as og
import omni.replicator.core as rep
import omni.syntheticdata
import omni.syntheticdata._syntheticdata as sd
from isaacsim.sensors.camera import Camera, SingleViewDepthSensor

from .sensor import Sensor


class StereoDepthCameraSensor(Sensor):

    def __init__(self, drone_prim, camera_name, camera_settings,
                 camera_defaults, camera_objects, baseline_mm=55.0, **_kw):
        self._drone_prim = drone_prim
        self._camera_name = camera_name
        self._camera_settings = camera_settings
        self._camera_defaults = camera_defaults
        self._camera_objects = camera_objects
        self._baseline_mm = baseline_mm

    @staticmethod
    def _positive_int(value, default: int) -> int:
        try:
            return max(1, int(value))
        except Exception:
            return max(1, int(default))

    async def attach(self) -> None:
        prim_path = f"{self._drone_prim}/body/{self._camera_name}"
        name = self._camera_name
        s = self._camera_settings
        d = self._camera_defaults

        # Pose – same convention as CameraSensor
        position = [s.get("X", 0.0), s.get("Y", 0.0), -s.get("Z", 0.0)]
        orientation = rot_utils.euler_angles_to_quats(
            [np.radians(-s.get("Roll", 0.0)),
             np.radians(-s.get("Pitch", 0.0)),
             np.radians(-s.get("Yaw", 0.0))],
            degrees=False,
        )
        freq = d.get("FPS", 10)
        width = self._positive_int(d.get("Width", 640), 640)
        configured_height = self._positive_int(d.get("Height", 480), 480)
        depth_layers = self._positive_int(
            s.get(
                "depth_layers",
                s.get("DepthLayers", d.get("DepthLayers", d.get("depth_layers", 1))),
            ),
            1,
        )
        height = min(configured_height, depth_layers)

        # 1. Create depth sensor (it IS a Camera)
        cam = SingleViewDepthSensor(
            prim_path=prim_path, name=name,
            orientation=orientation, frequency=freq,
            resolution=(width, height),
        )
        cam.set_local_pose(position, orientation)
        cam.initialize(attach_rgb_annotator=True)
        cam.set_baseline_mm(self._baseline_mm)
        cam.attach_annotator("DepthSensorDistance")
        self._camera_objects[name] = cam

        # 2. Wait for render pipeline (same pattern as CameraSensor)
        for _ in range(10):
            await asyncio.sleep(0.5)
            try:
                rp = cam._render_product_path
                if rp and cam.get_rgba() is not None:
                    break
            except Exception:
                pass
        rp = cam.get_render_product_path()

        # 3. ROS 2 publishers
        step = max(1, int(60 / freq))
        fid = prim_path.split("/")[-1]
        self._publish_ros(rp, step, fid, name, sd.SensorType.DistanceToImagePlane,
                          s.get("ros2_topic_depth") or f"/{name}/depth")
        self._publish_ros(rp, step, fid, name, sd.SensorType.Rgb,
                          s.get("ros2_topic_rgb") or f"/{name}/rgb")

        print(f"[StereoDepthCamera] '{name}' on {self._drone_prim} "
              f"({width}x{height} @{freq}fps, baseline={self._baseline_mm}mm, "
              f"depth_layers={height})")

    def _publish_ros(self, render_product, step, frame_id, name, sensor_type, topic):
        rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(
            sensor_type.name
        )
        writer = rep.writers.get(rv + "ROS2PublishImage")
        writer.initialize(frameId=frame_id, nodeNamespace="",
                          queueSize=1, topicName=topic)
        writer.attach([render_product])
        gate = omni.syntheticdata.SyntheticData._get_node_path(
            rv + "IsaacSimulationGate", render_product
        )
        og.Controller.attribute(gate + ".inputs:step").set(step)
