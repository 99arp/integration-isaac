#!/usr/bin/env python3
"""
Camera ZMQ Publisher

This module provides ZMQ publishing functionality for Isaac Sim cameras.
Captures camera frames and publishes them via ZMQ at specified frequency.
"""

import json
import numpy as np
import cv2
import zmq
import time
from typing import Optional
from isaacsim.sensors.camera import Camera
import omni.kit.app


class CameraZMQPublisher:
    """Publishes camera frames via ZMQ at specified frequency."""
    
    def __init__(self, camera: Camera, camera_name: str, zmq_port: int, frequency: float = 30.0):
        self.camera = camera
        self.camera_name = camera_name
        self.frequency = frequency
        self.running = False
        self.thread = None
        self._update_sub = None
        self._last_publish_time = 0.0
        
        # Initialize ZMQ
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.PUB)
        self.socket.bind(f"tcp://*:{zmq_port}")
        
        print(f"ZMQ Publisher for camera '{camera_name}' bound to port {zmq_port}")
    
    def start(self):
        """Start the publishing thread."""
        if not self.running:
            self.running = True
            self._last_publish_time = 0.0
            # Use Kit update stream so GPU copies happen on the main thread; background threads can crash in 5.1
            update_stream = omni.kit.app.get_app().get_update_event_stream()
            self._update_sub = update_stream.create_subscription_to_pop(
                self._on_update,
                name=f"CameraZMQPublisher_{self.camera_name}"
            )
            print(f"Started ZMQ publisher for camera '{self.camera_name}'")
    
    def stop(self):
        """Stop the publishing thread."""
        self.running = False
        if self._update_sub:
            self._update_sub.unsubscribe()
            self._update_sub = None
        if self.thread:
            self.thread.join(timeout=1.0)
        self.socket.close()
        self.context.term()
        print(f"Stopped ZMQ publisher for camera '{self.camera_name}'")
    
    def _on_update(self, _event):
        """Publish on the main Kit thread to avoid GPU context issues from background threads."""
        if not self.running:
            return
        interval = 1.0 / self.frequency
        now = time.monotonic()
        if now - self._last_publish_time < interval:
            return
        self._last_publish_time = now
        try:
            self._publish_frame()
        except Exception as e:
            print(f"Error in camera '{self.camera_name}' ZMQ publisher: {e}")
            # Throttle in case of rapid failures
            self._last_publish_time = now + 0.1

    def _publish_frame(self):
        rgb_data = self.camera.get_rgba()

        if rgb_data is None:
            return

        if len(rgb_data.shape) != 3:
            return

        rgb_image = rgb_data[:, :, :3]

        if rgb_image.dtype != np.uint8:
            rgb_image = (rgb_image * 255).astype(np.uint8)

        _, encoded_img = cv2.imencode('.jpg', cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR))

        message = {
            'camera_name': self.camera_name,
            'timestamp': time.time(),
            'shape': rgb_image.shape,
            'encoding': 'jpg'
        }

        self.socket.send_string(json.dumps(message), zmq.SNDMORE)
        self.socket.send(encoded_img.tobytes())
