"""Auspex-extended PX4 MAVLink backend.

The Pegasus parent backend handles rotor controls, but it silently drops
``COMMAND_LONG`` messages that PX4 sends during startup.  This subclass keeps
the parent motor behavior and ACKs those commands so PX4 does not retry them
indefinitely.
"""

from __future__ import annotations

from pymavlink import mavutil

from pegasus.simulator.logic.backends.px4_mavlink_backend import (
    PX4MavlinkBackend,
)


class AuspexPX4Backend(PX4MavlinkBackend):
    def poll_mavlink_messages(self):
        """Poll HIL link and ACK PX4 commands.

        The parent's ``poll_mavlink_messages`` only looks for
        ``HIL_ACTUATOR_CONTROLS`` and silently drops every other
        message.  PX4 sends ``COMMAND_LONG`` requests on the HIL link
        during startup (``MAV_CMD_REQUEST_MESSAGE``,
        ``MAV_CMD_SET_MESSAGE_INTERVAL``, etc.) and expects an ACK.
        Without one it retries endlessly, flooding the log with::

            ERROR [mavlink] vehicle_command_ack lost, generation ...

        This override replaces the parent loop entirely so we can handle
        ``HIL_ACTUATOR_CONTROLS`` and ACK any ``COMMAND_LONG`` PX4 sends.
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
                    # PX4 sent us a command on the HIL link; ACK it so
                    # it stops retrying and the log stays clean.
                    try:
                        self._connection.mav.command_ack_send(
                            msg.command,
                            mavutil.mavlink.MAV_RESULT_ACCEPTED,
                        )
                    except Exception:
                        pass
            if not needs_to_wait or self._received_actuator:
                break
