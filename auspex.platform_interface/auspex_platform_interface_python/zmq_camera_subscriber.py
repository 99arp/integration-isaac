#!/usr/bin/env python3
"""
ZMQ Camera Subscriber Example

This script demonstrates how to subscribe to camera frames published by the PlatformSpawner.
Usage:
    python zmq_camera_subscriber.py --port 5555 --camera_name "/World/Drone1_front_30"
"""

import zmq
import json
import numpy as np
import cv2
import argparse
import time


class CameraZMQSubscriber:
    """Subscribes to camera frames via ZMQ."""
    
    def __init__(self, zmq_port: int, server_address: str = "localhost"):
        self.zmq_port = zmq_port
        self.server_address = server_address
        
        # Initialize ZMQ
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.SUB)
        self.socket.connect(f"tcp://{server_address}:{zmq_port}")
        self.socket.setsockopt(zmq.SUBSCRIBE, b"")  # Subscribe to all messages
        
        print(f"Connected to ZMQ camera feed at {server_address}:{zmq_port}")
    
    def receive_frame(self, timeout_ms: int = 1000):
        """
        Receive a single frame from ZMQ.
        
        Args:
            timeout_ms: Timeout in milliseconds
            
        Returns:
            tuple: (metadata_dict, image_array) or (None, None) if timeout
        """
        try:
            # Set receive timeout
            self.socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
            
            # Receive metadata
            metadata_str = self.socket.recv_string(zmq.DONTWAIT)
            metadata = json.loads(metadata_str)
            
            # Receive image data
            image_data = self.socket.recv()
            
            # Decode image
            if metadata.get('encoding') == 'jpg':
                # Decode JPEG
                image_array = np.frombuffer(image_data, dtype=np.uint8)
                image = cv2.imdecode(image_array, cv2.IMREAD_COLOR)
                # Convert BGR to RGB
                image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            else:
                # Raw image data (fallback)
                image_array = np.frombuffer(image_data, dtype=np.uint8)
                image = image_array.reshape(metadata['shape'])
            
            return metadata, image
            
        except zmq.Again:
            # Timeout
            return None, None
        except Exception as e:
            print(f"Error receiving frame: {e}")
            return None, None
    
    def start_live_view(self, camera_name_filter: str = None):
        """
        Start a live view of the camera feed.
        
        Args:
            camera_name_filter: Only show frames from this camera (optional)
        """
        print(f"Starting live view... Press 'q' to quit")
        if camera_name_filter:
            print(f"Filtering for camera: {camera_name_filter}")
        
        frame_count = 0
        start_time = time.time()
        
        try:
            while True:
                metadata, image = self.receive_frame(timeout_ms=100)
                
                if metadata is not None and image is not None:
                    # Filter by camera name if specified
                    if camera_name_filter and metadata.get('camera_name') != camera_name_filter:
                        continue
                    
                    frame_count += 1
                    current_time = time.time()
                    elapsed = current_time - start_time
                    
                    # Calculate FPS every second
                    if elapsed >= 1.0:
                        fps = frame_count / elapsed
                        print(f"Camera: {metadata.get('camera_name', 'Unknown')} | "
                              f"FPS: {fps:.1f} | Shape: {image.shape}")
                        frame_count = 0
                        start_time = current_time
                    
                    # Display image
                    display_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                    cv2.imshow(f"Camera: {metadata.get('camera_name', 'Unknown')}", display_image)
                    
                    # Check for quit
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
                else:
                    # No frame received, continue
                    pass
                    
        except KeyboardInterrupt:
            print("\nStopping live view...")
        finally:
            cv2.destroyAllWindows()
    
    def save_frames(self, output_dir: str, num_frames: int = 10, camera_name_filter: str = None):
        """
        Save a specified number of frames to disk.
        
        Args:
            output_dir: Directory to save frames
            num_frames: Number of frames to save
            camera_name_filter: Only save frames from this camera (optional)
        """
        import os
        os.makedirs(output_dir, exist_ok=True)
        
        saved_count = 0
        print(f"Saving {num_frames} frames to {output_dir}...")
        
        while saved_count < num_frames:
            metadata, image = self.receive_frame()
            
            if metadata is not None and image is not None:
                # Filter by camera name if specified
                if camera_name_filter and metadata.get('camera_name') != camera_name_filter:
                    continue
                
                # Save frame
                camera_name = metadata.get('camera_name', 'unknown').replace('/', '_')
                timestamp = metadata.get('timestamp', time.time())
                filename = f"{camera_name}_{timestamp:.3f}_{saved_count:04d}.jpg"
                filepath = os.path.join(output_dir, filename)
                
                # Convert RGB to BGR for OpenCV
                bgr_image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                cv2.imwrite(filepath, bgr_image)
                
                saved_count += 1
                print(f"Saved frame {saved_count}/{num_frames}: {filename}")
        
        print(f"Completed saving {num_frames} frames to {output_dir}")
    
    def close(self):
        """Close the ZMQ connection."""
        self.socket.close()
        self.context.term()


def main():
    parser = argparse.ArgumentParser(description='ZMQ Camera Subscriber')
    parser.add_argument('--port', type=int, default=5555, help='ZMQ port to connect to')
    parser.add_argument('--server', type=str, default='localhost', help='Server address')
    parser.add_argument('--camera', type=str, help='Camera name filter (optional)')
    parser.add_argument('--save', type=str, help='Save frames to directory instead of live view')
    parser.add_argument('--num-frames', type=int, default=10, help='Number of frames to save')
    
    args = parser.parse_args()
    
    subscriber = CameraZMQSubscriber(args.port, args.server)
    
    try:
        if args.save:
            subscriber.save_frames(args.save, args.num_frames, args.camera)
        else:
            subscriber.start_live_view(args.camera)
    finally:
        subscriber.close()


if __name__ == "__main__":
    main()
