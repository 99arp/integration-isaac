from __future__ import annotations

import json
import time
from typing import Any, Dict, Optional

import carb

try:
    import zmq
    _HAS_ZMQ = True
except ImportError:
    _HAS_ZMQ = False


class LogPublisher:
    """ZMQ PUB socket log publisher for streaming logs to external viewers.

    Each drone gets its own LogPublisher bound to a unique port (configured
    in config.jsonnet via px4_log_zmq_port). The logmux_zmq_viewer connects
    to these ports and displays logs in a tabbed Textual UI.

    Message format: multipart [topic_bytes, json_payload_bytes]
    Payload: {"stream": str, "text": str, "level": str, "source": str|null,
              "vehicle_id": int|null, "timestamp": float, "extra": dict|null}
    """

    def __init__(
        self,
        *,
        port: int,
        bind_address: str = "*",
        hwm: int = 10000,
    ) -> None:
        self._port = port
        self._endpoint = f"tcp://{bind_address}:{port}"
        self._hwm = hwm
        self._socket: Optional["zmq.Socket"] = None
        self._context: Optional["zmq.Context"] = None
        self._started = False

        # Auto-start on init for convenience
        self.start()

    def start(self) -> None:
        """Bind ZMQ PUB socket. Safe to call multiple times."""
        if self._started:
            return
        if not _HAS_ZMQ:
            carb.log_warn(f"[LogPublisher] zmq not available, logs will only print locally (port {self._port})")
            return

        try:
            self._context = zmq.Context.instance()
            self._socket = self._context.socket(zmq.PUB)
            self._socket.setsockopt(zmq.SNDHWM, self._hwm)
            self._socket.setsockopt(zmq.LINGER, 0)  # Don't block on close
            self._socket.bind(self._endpoint)
            self._started = True
            carb.log_info(f"[LogPublisher] Bound to {self._endpoint}")
        except Exception as e:
            carb.log_error(f"[LogPublisher] Failed to bind to {self._endpoint}: {e}")
            self._socket = None

    def close(self) -> None:
        """Close the ZMQ socket."""
        if self._socket is not None:
            try:
                self._socket.close(linger=0)
            except Exception:
                pass
            finally:
                self._socket = None
        self._started = False

    def __del__(self) -> None:  # pragma: no cover - defensive cleanup
        try:
            self.close()
        except Exception:
            pass

    # Public API ---------------------------------------------------------

    def write(
        self,
        stream: str,
        text: str,
        *,
        level: str = "INFO",
        source: Optional[str] = None,
        vehicle_id: Optional[int] = None,
        extra: Optional[Dict[str, Any]] = None,
    ) -> None:
        """Publish a log message over ZMQ and also print locally."""
        # Always log locally for debugging
        try:
            prefix_parts = [f"stream={stream}"]
            if vehicle_id is not None:
                prefix_parts.append(f"vehicle_id={vehicle_id}")
            if source is not None:
                prefix_parts.append(f"source={source}")
            prefix = ", ".join(prefix_parts)
            carb.log_info(f"[LogPublisher] {prefix}: {text}")
        except Exception:
            print(f"[LogPublisher] stream={stream}, vehicle_id={vehicle_id}, source={source}: {text}")

        # Publish over ZMQ if available
        if self._socket is not None:
            try:
                payload = {
                    "stream": stream,
                    "text": text,
                    "level": level,
                    "source": source,
                    "vehicle_id": vehicle_id,
                    "timestamp": time.time(),
                    "extra": extra,
                }
                topic_bytes = stream.encode("utf-8")
                payload_bytes = json.dumps(payload).encode("utf-8")
                self._socket.send_multipart([topic_bytes, payload_bytes], zmq.NOBLOCK)
            except Exception as e:
                # Non-blocking send can fail if HWM reached; don't crash
                carb.log_warn(f"[LogPublisher] Failed to send: {e}")
