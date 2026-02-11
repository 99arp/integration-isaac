"""Auspex-extended PX4 MAVLink backend.

Subclasses :class:`PX4MavlinkBackend` to add light control via **two
complementary paths**:

1. **PX4-in-the-loop (primary)** - reads an AUX channel from the
   ``HIL_ACTUATOR_CONTROLS`` message that PX4 already sends every tick.
   This keeps PX4 SITL in the loop: the command flows through PX4's
   control allocator and comes out alongside the motor outputs.
   // TODO - implement, does not work now. 

2. **Direct UDP sideband (fallback)** - a separate UDP command port
   that external scripts can talk to directly, bypassing PX4.  Useful
   for testing or when PX4's allocator is not configured.

PX4-in-the-loop setup
~~~~~~~~~~~~~~~~~~~~~
// To DO

Direct sideband control (fallback)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
::

    from pymavlink import mavutil

    # vehicle 1 → command port 15541  (15540 + vehicle_id)
    conn = mavutil.mavlink_connection("udpout:localhost:15541")

    # Light ON   (servo ch 9, PWM ≥ 1500)
    conn.mav.command_long_send(0, 0, 183, 0,  9, 2000,  0,0,0,0,0)

    # Light OFF  (PWM < 1500)
    conn.mav.command_long_send(0, 0, 183, 0,  9, 1000,  0,0,0,0,0)

Port 15541 is our backend's listener
``udpout`` means pymavlink just sends packets; it never binds a port.
"""

from __future__ import annotations

import socket
from typing import Callable, Optional

from pymavlink import mavutil

from pegasus.simulator.logic.backends.px4_mavlink_backend import (
    PX4MavlinkBackend,
    PX4MavlinkBackendConfig,
)
from ..utils.terminal_logger import info, warn

LOG_PREFIX = "[Auspex][auspex_px4_backend]"


class AuspexPX4Backend(PX4MavlinkBackend):
    """PX4 MAVLink backend with PX4-in-the-loop light control.

    The light state is derived from **two sources** (first match wins):

    1. **HIL_ACTUATOR_CONTROLS** AUX channel (PX4 in the loop) –
       ``controls[light_actuator_index]`` > ``light_actuator_threshold``
       → light ON.
    2. **Direct UDP sideband** ``DO_SET_SERVO`` command on the
       per-vehicle command port (fallback, PX4 *not* in the loop).
    """

    COMMAND_BASEPORT = 15540

    def __init__(
        self,
        config: PX4MavlinkBackendConfig = PX4MavlinkBackendConfig(),
        *,
        light_actuator_index: int = 5,
        light_actuator_threshold: float = 0.5,
        light_servo_channel: int = 9,
        light_pwm_threshold: float = 1500.0,
    ) -> None:
        super().__init__(config)

        # --- PX4-in-the-loop (primary) ---
        # Index into the 16-element HIL_ACTUATOR_CONTROLS.controls[]
        # array.  Default 5 → PWM_MAIN_FUNC6 (indices 0-3 are motors).
        self._light_actuator_index = light_actuator_index
        self._light_actuator_threshold = light_actuator_threshold
        self._light_state_from_px4: Optional[bool] = None  # last PX4 state
        self._hil_aux_debug_count: int = 0  # for one-time diagnostics

        # --- Direct sideband (fallback) ---
        self._light_servo_channel = light_servo_channel
        self._light_pwm_threshold = light_pwm_threshold

        self._light_callback: Optional[Callable[[bool], None]] = None

        self._cmd_connection = None
        self._cmd_port = self.COMMAND_BASEPORT + self._vehicle_id

    # ------------------------------------------------------------------
    # Public
    # ------------------------------------------------------------------

    def set_light_callback(self, callback: Callable[[bool], None]) -> None:
        """Register a ``callback(on: bool)`` for light state changes."""
        self._light_callback = callback

    # ------------------------------------------------------------------
    # PX4-in-the-loop: read AUX channel from HIL_ACTUATOR_CONTROLS
    # ------------------------------------------------------------------

    def handle_control(self, time_usec, controls, mode, flags):
        """Extend the parent to also read an AUX channel for the light.

        PX4 sends ``HIL_ACTUATOR_CONTROLS`` every tick with 16 floats.
        The parent reads channels 0-3 for the rotors.  We additionally
        read ``controls[light_actuator_index]`` and fire the light
        callback when the value crosses the threshold.

        This keeps PX4 SITL fully in the loop — the command is
        processed by PX4's control allocator and arrives here as part
        of the normal HIL data stream.
        """
        # Let the parent handle motors first
        super().handle_control(time_usec, controls, mode, flags)

        # One-time dump of ALL 16 channels so we can see what PX4
        # is actually outputting on the AUX channels.
        if self._hil_aux_debug_count < 10:
            self._hil_aux_debug_count += 1
            vals = " ".join(f"{c:.3f}" for c in controls)
            warn(
                f"{LOG_PREFIX} HIL_ACTUATOR_CONTROLS dump "
                f"({self._hil_aux_debug_count}/3): [{vals}]"
            )

        # Read the AUX channel for the light
        idx = self._light_actuator_index
        if idx < len(controls):
            on = controls[idx] >= self._light_actuator_threshold

            # Only fire callback on state *change* to avoid spamming
            if on != self._light_state_from_px4:
                self._light_state_from_px4 = on
                warn(
                    f"{LOG_PREFIX} HIL AUX[{idx}]="
                    f"{controls[idx]:.3f} → {'ON' if on else 'OFF'}"
                )
                if self._light_callback is not None:
                    try:
                        self._light_callback(on)
                    except Exception as exc:
                        warn(f"{LOG_PREFIX} light callback error: {exc}")
                else:
                    warn(
                        f"{LOG_PREFIX} HIL AUX light state changed but "
                        "no light_callback is registered! Was DroneController.initialize() called?"
                    )

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self):
        """Start HIL link + open the external command UDP port."""
        super().start()
        warn(
            f"{LOG_PREFIX} Started for vehicle {self._vehicle_id} "
            f"| light actuator index={self._light_actuator_index} "
            f"| sideband port={self._cmd_port}"
        )
        try:
            addr = f"udpin:0.0.0.0:{self._cmd_port}"
            self._cmd_connection = mavutil.mavlink_connection(
                addr, input=True, source_system=1,
            )
            # Make recv_match non-blocking by default
            self._cmd_connection.target_system = 0
            info(f"{LOG_PREFIX} Command listener on UDP :{self._cmd_port}")
        except Exception as exc:
            warn(f"{LOG_PREFIX} Cannot open command port {self._cmd_port}: {exc}")
            self._cmd_connection = None

    def stop(self):
        """Close command port, then stop the HIL link."""
        if self._cmd_connection is not None:
            try:
                self._cmd_connection.close()
            except Exception:
                pass
            self._cmd_connection = None
        super().stop()

    # ------------------------------------------------------------------
    # Polling — replaces the parent's update cycle
    # ------------------------------------------------------------------

    def update(self, dt):
        """Override to always poll the sideband, even before PX4 heartbeat.

        The parent's ``update()`` returns early until PX4's first
        heartbeat arrives.  That would block ``_poll_command_port()``
        because our ``poll_mavlink_messages()`` is never called.  We
        drain the sideband here so it works regardless of PX4's state.
        """
        # Always drain the sideband — works even if PX4 isn't connected
        self._poll_command_port()

        # Then run the parent's full update (heartbeat wait, sensors, etc.)
        super().update(dt)

    def poll_mavlink_messages(self):
        """Poll HIL link, ACK PX4 commands, then drain the sideband.

        The parent's ``poll_mavlink_messages`` only looks for
        ``HIL_ACTUATOR_CONTROLS`` and silently drops every other
        message.  PX4 sends ``COMMAND_LONG`` requests on the HIL link
        during startup (``MAV_CMD_REQUEST_MESSAGE``,
        ``MAV_CMD_SET_MESSAGE_INTERVAL``, etc.) and expects an ACK.
        Without one it retries endlessly, flooding the log with::

            ERROR [mavlink] vehicle_command_ack lost, generation …

        This override replaces the parent loop entirely so we can:

        1. Handle ``HIL_ACTUATOR_CONTROLS`` (motors + AUX light)
        2. ACK any ``COMMAND_LONG`` PX4 sends → silences the errors
        3. Then drain the direct UDP sideband (fallback light path)
        """
        # ---- Gate: wait for first heartbeat (same as parent) ----
        if not self._received_first_hearbeat:
            return

        needs_to_wait = (
            self._received_first_actuator and self._enable_lockstep
        )
        self._received_actuator = False

        while True:
            msg = self._connection.recv_match(blocking=needs_to_wait)

            if msg is not None:
                msg_id = msg.id

                if msg_id == mavutil.mavlink.MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS:
                    self._received_first_actuator = True
                    self._received_actuator = True
                    self.handle_control(
                        msg.time_usec, msg.controls, msg.mode, msg.flags,
                    )

                elif msg_id == mavutil.mavlink.MAVLINK_MSG_ID_COMMAND_LONG:
                    # PX4 sent us a command on the HIL link — ACK it so
                    # it stops retrying and the log stays clean.
                    # Notes on PX4-in-the-loop light control:
                    # - In this PX4 build, MAV_CMD_DO_SET_SERVO is NOT supported,
                    #   so PX4 rejects it ("command not supported"). HIL outputs
                    #   will not change from that command.
                    # - HIL outputs stay all-zeros until the vehicle is ARMED.
                    # - To drive an AUX channel via PX4, set PWM_MAIN_FUNCn to a
                    #   function (e.g., 400 = Landing Gear). This maps to
                    #   HIL_ACTUATOR_CONTROLS.controls[n-1].
                    # - Example: PWM_MAIN_FUNC5 = 400 (Landing Gear) -> controls[4].
                    #   PX4 toggles landing gear on takeoff, so controls[4] flips,
                    #   which is why the light "worked" with channel 5/controls[4]. 
                    # This does nothing for now //Todo - See notes above
                    try:
                        self._connection.mav.command_ack_send(
                            msg.command,
                            mavutil.mavlink.MAV_RESULT_ACCEPTED,
                        )
                    except Exception:
                        pass

        

            if not needs_to_wait or self._received_actuator:
                break

    def _poll_command_port(self) -> None:
        if self._cmd_connection is None:
            return
        while True:
            msg = self._cmd_connection.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_type() == "COMMAND_LONG":
                self._handle_command_long(msg)

    # ------------------------------------------------------------------
    # Sideband command handling (fallback – PX4 NOT in the loop)
    # ------------------------------------------------------------------

    def _handle_command_long(self, msg) -> None:
        if msg.command == mavutil.mavlink.MAV_CMD_DO_SET_SERVO:
            self._handle_set_servo(msg)

    def _handle_set_servo(self, msg) -> None:
        """Handle a DO_SET_SERVO on the direct sideband port.

        This is the **fallback** path — PX4 is NOT in the loop here.
        Prefer sending the command to PX4's own MAVLink port instead
        so it flows through ``handle_control()`` via HIL.
        """
        channel = int(msg.param1)
        pwm = float(msg.param2)

        if channel != self._light_servo_channel:
            return

        on = pwm >= self._light_pwm_threshold
        warn(
            f"{LOG_PREFIX} Sideband DO_SET_SERVO ch{channel} "
            f"PWM={pwm:.0f} (threshold={self._light_pwm_threshold:.0f}) "
            f"→ light {'ON' if on else 'OFF'}"
        )
        if self._light_callback is not None:
            try:
                self._light_callback(on)
            except Exception as exc:
                warn(f"{LOG_PREFIX} light callback error: {exc}")
        else:
            warn(
                f"{LOG_PREFIX} Sideband light command received but "
                "no light_callback is registered! Was DroneController.initialize() called?"
            )

        # ACK so the sender knows we got it
        try:
            self._cmd_connection.mav.command_ack_send(
                msg.command, mavutil.mavlink.MAV_RESULT_ACCEPTED,
            )
        except Exception:
            pass
