#!/usr/bin/env python3
"""Textual LogMux viewer that subscribes to multiple ZMQ log streams.

This is intended to be run as an external process. It connects to each
drone's LogPublisher ZMQ PUB endpoint and renders logs in a pane-based
Textual UI (one pane per drone).

Examples:
    # Connect to 5 drones on ports 6001-6005 (config.jsonnet default)
    python -m auspex_platform_interface_python.utils.logmux_zmq_viewer \
        --base-port 6001 --num-drones 5

    # Or specify individual ports
    python -m auspex_platform_interface_python.utils.logmux_zmq_viewer \
        --ports 6001 6002 6003

Message format expected: multipart [topic_bytes, json_payload_bytes]
Payload: {"stream": str, "text": str, "level": str, ...}
"""

from __future__ import annotations

import argparse
import json
import threading
from typing import Dict, List, Optional

import zmq

# Support both running as a module and as a standalone script
try:
    from .logmux import LogMux
except ImportError:
    from logmux import LogMux


class ZMQLogMuxViewer:
    """Bridge between multiple ZMQ log streams and Textual LogMux UI."""

    def __init__(
        self,
        *,
        address: str = "127.0.0.1",
        ports: List[int],
        stream_names: Optional[List[str]] = None,
        title: str = "PX4 Log Viewer",
    ) -> None:
        self._address = address
        self._ports = ports

        # Generate stream names if not provided (Drone_1, Drone_2, etc.)
        if stream_names and len(stream_names) == len(ports):
            self._stream_names = stream_names
        else:
            self._stream_names = [f"Drone_{i+1}" for i in range(len(ports))]

        # Map port -> stream name for routing
        self._port_to_stream: Dict[int, str] = dict(zip(ports, self._stream_names))

        self._app = LogMux(self._stream_names, title=title)

        # ZMQ context and sockets
        self._context = zmq.Context.instance()
        self._sockets: List[zmq.Socket] = []
        self._poller = zmq.Poller()

        for port in self._ports:
            endpoint = f"tcp://{address}:{port}"
            sock = self._context.socket(zmq.SUB)
            sock.setsockopt(zmq.SUBSCRIBE, b"")
            sock.setsockopt(zmq.RCVTIMEO, 100)  # 100ms timeout for clean shutdown
            try:
                sock.connect(endpoint)
                self._sockets.append(sock)
                self._poller.register(sock, zmq.POLLIN)
                print(f"[ZMQLogMuxViewer] Connected to {endpoint}")
            except Exception as e:
                print(f"[ZMQLogMuxViewer] Failed to connect to {endpoint}: {e}")

        self._running = False
        self._thread = threading.Thread(target=self._worker, name="ZMQLogMuxViewer", daemon=True)

    def _worker(self) -> None:
        while self._running:
            try:
                events = dict(self._poller.poll(timeout=100))
                for sock in self._sockets:
                    if sock in events:
                        try:
                            parts = sock.recv_multipart(zmq.NOBLOCK)
                            if len(parts) != 2:
                                continue
                            topic_bytes, payload_bytes = parts
                            try:
                                payload = json.loads(payload_bytes.decode("utf-8", "replace"))
                            except Exception:
                                continue

                            # Get stream name from payload or topic
                            stream = payload.get("stream") or topic_bytes.decode("utf-8", "replace")
                            text = payload.get("text", "")
                            level = payload.get("level", "INFO")
                            vehicle_id = payload.get("vehicle_id")

                            # Format the log line with optional metadata
                            if level and level != "INFO":
                                text = f"[{level}] {text}"

                            # Forward to Textual app
                            self._app.write(stream, text)
                        except zmq.Again:
                            continue
                        except Exception:
                            continue
            except Exception:
                continue

    def run(self) -> None:
        """Start background ZMQ thread and run the Textual app."""
        if not self._running:
            self._running = True
            if not self._thread.is_alive():
                self._thread.start()
        try:
            self._app.run()
        finally:
            self._running = False
            for sock in self._sockets:
                try:
                    sock.close(linger=0)
                except Exception:
                    pass


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="ZMQ -> Textual LogMux viewer for multiple drone PX4 logs",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Connect to 5 drones (ports 6001-6005)
  %(prog)s --base-port 6001 --num-drones 5

  # Or specify ports directly
  %(prog)s --ports 6001 6002 6003

  # Custom stream names
  %(prog)s --ports 6001 6002 --streams "Alpha" "Bravo"
""",
    )
    parser.add_argument("--address", type=str, default="127.0.0.1", help="ZMQ server address (default: 127.0.0.1)")

    port_group = parser.add_mutually_exclusive_group(required=True)
    port_group.add_argument("--ports", type=int, nargs="+", help="List of ZMQ ports to connect to")
    port_group.add_argument("--base-port", type=int, help="Base port (use with --num-drones)")

    parser.add_argument("--num-drones", type=int, default=5, help="Number of drones (use with --base-port)")
    parser.add_argument("--streams", nargs="*", help="Custom stream/pane names (one per port)")
    parser.add_argument("--title", type=str, default="PX4 Log Viewer", help="Window title")
    return parser.parse_args()


def main() -> None:
    args = _parse_args()

    if args.ports:
        ports = args.ports
    else:
        # Generate ports from base-port + num-drones
        ports = [args.base_port + i for i in range(args.num_drones)]

    viewer = ZMQLogMuxViewer(
        address=args.address,
        ports=ports,
        stream_names=args.streams,
        title=args.title,
    )
    viewer.run()


if __name__ == "__main__":  # pragma: no cover
    main()
