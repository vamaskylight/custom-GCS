"""
Background MAVLink reader for the GCS link layer.

Runs blocking pymavlink I/O off the GUI thread and emits decoded telemetry.
"""

from __future__ import annotations

import math
import os
import re
import threading
import time
from collections import deque
from typing import Optional

from PySide6.QtCore import QThread, Signal
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav_apm

from vgcs.mission import (
    DEFAULT_MISSION_END_ACTION,
    MissionPlan,
    build_mission_plan,
    normalize_end_action,
    plan_signature,
)
from vgcs.link.confirmations import CommandAck, ModeChange, ParamReads, ParamWrites, clean_name
from vgcs.link.fence_link import FenceLinkMixin
from vgcs.link.mission_speed import LegSpeed
from vgcs.link.proximity import ProximitySectors, mission_target
from vgcs.link.signing import (
    KeyTransfer,
    SigningMonitor,
    fingerprint,
    state_level,
    state_text,
    timestamp_now,
)
from vgcs.link.rtcm import MAVLINK_PIECE_LEN, to_mavlink_pieces
from vgcs.skydroid.adapter import GimbalStatus

# ArduPilot dialect IDs (default pymavlink dialect omits OBSTACLE_DISTANCE).
_MAV_MSG_ID_OBSTACLE_DISTANCE = int(mav_apm.MAVLINK_MSG_ID_OBSTACLE_DISTANCE)
_MAV_MSG_ID_DISTANCE_SENSOR = int(mav_apm.MAVLINK_MSG_ID_DISTANCE_SENSOR)
_MAV_MSG_ID_RANGEFINDER = int(mav_apm.MAVLINK_MSG_ID_RANGEFINDER)
# A MAVLink 2 message. pymavlink's MAVLink 1 dialect, which it keeps until the drone's first
# MAVLink 2 packet, has no name for it: asked by that name, a MAVLink 1 link skipped every
# stream request after it (found 2026-10-28).
_MAV_MSG_ID_MOUNT_ORIENTATION = int(mav_apm.MAVLINK_MSG_ID_MOUNT_ORIENTATION)
_PROX_STREAM_RESEND_S = 20.0
# A drone that restarts (a power cycle, or Restart the drone) forgets the
# telemetry VGCS asked for when it connected: ArduCopter 4.6.2 puts SR1_POSITION
# and the others back to 0 (simulator, 2026-12-21). Over a radio the link stays
# open, so nothing asked again, and the height, the place and the battery froze
# (client log 2026-12-21 13:34: DOOAF used a 0.9 m height for 8 minutes).
# Heartbeats for this long with no ATTITUDE or position: the drone sends nothing
# it was asked for, and VGCS asks again, at most once in _TELEMETRY_ASK_AGAIN_S.
_TELEMETRY_SILENT_S = 3.0
_TELEMETRY_ASK_AGAIN_S = 10.0
# About ten seconds of corrections from a base that sends five messages a second.
_RTCM_QUEUE_MAX = 50
# Follow Me's speed for Guided (vgcs/app/object_follow.py; the same numbers are in vgcs/app/follow_guide.py, from the
# app's FollowGuide.h): SET_POSITION_TARGET_LOCAL_NED with the speed and a yaw angle to keep, or with a yaw rate of 0
# when the heading is not known. After a speed the loop waits for messages briefly, so the next goes out at once.
_FOLLOW_TYPE_MASK = 0x09C7
_FOLLOW_TYPE_MASK_NO_HEADING = 0x05C7
_FOLLOW_FRAME = 1  # MAV_FRAME_LOCAL_NED
_FOLLOW_LIVELY_S = 1.0
# The drone's messages (STATUSTEXT) are not rate limited like telemetry: they
# come in bursts (two EKF lines, a list of PreArm reasons) a few milliseconds
# apart. Only a flood is cut, at this many a second.
_STATUSTEXT_PER_SECOND_MAX = 20

# Messages that describe the *vehicle* and must come from the autopilot alone.
# Anything else that shares the link — companion computer, gimbal, air unit,
# a second autopilot — also emits SYS_STATUS and STATUSTEXT, and letting those
# through made the battery header flip between two packs and the vehicle
# message alternate between two senders. Deliberately excludes RADIO_STATUS
# (the telemetry radio is its own node) and the proximity/gimbal/RemoteID
# messages, which legitimately originate off the flight controller.
_AUTOPILOT_ONLY_MESSAGES = frozenset(
    {
        "SYS_STATUS",
        "BATTERY_STATUS",
        "STATUSTEXT",
        "GLOBAL_POSITION_INT",
        "GPS_RAW_INT",
        "VFR_HUD",
        "ATTITUDE",
        "MISSION_CURRENT",
        "MISSION_ITEM_REACHED",
        # The wind estimate, and the readings of the onboard wind failsafe
        # script, both describe this aircraft and nothing else on the link.
        "WIND",
        "NAMED_VALUE_FLOAT",
        # RTK status of the aircraft's own GPS.
        "GPS_RTK",
        # GPS 2: the down camera's position on a drone with the GPS-denied navigation.
        "GPS2_RAW",
        # Where the drone flies now (its waypoint, or the path planner's point).
        "POSITION_TARGET_GLOBAL_INT",
    }
)

# NAMED_VALUE_FLOAT is a free-for-all: PID tuning, other scripts and companion
# computers all use it, some at high rate. Only these names reach the UI.
_NAMED_VALUE_PREFIXES = ("WFS_",)
_MAV_MSG_ID_WIND = int(mav_apm.MAVLINK_MSG_ID_WIND)


# A pre-flight motor test only has to prove each motor turns and turns the
# right way. Anything more is thrust, and thrust with props on a bench moves the
# airframe. These caps are enforced in the link thread so no caller can raise
# them by passing a larger number.
# ArduPilot's force-arm magic number. Sending it arms the vehicle with EVERY
# pre-arm check bypassed - compass, EKF, GPS, "Need Position Estimate", all of
# it. That is a reasonable thing to want in SITL and an appalling thing to do by
# accident on an aircraft: the checks it skips are the ones that stop a copter
# taking off with a yaw estimate it cannot trust. So it is opt-in, per session,
# and never a silent retry. Set VGCS_ALLOW_FORCE_ARM=1 for simulator work.
_ARM_FORCE_MAGIC = 21196.0
_FORCE_ARM_ENV = "VGCS_ALLOW_FORCE_ARM"

# pymavlink occasionally throws decoding a single message. One bad packet must
# never cost the link, but a stream where nothing decodes is not a link worth
# holding open, and retrying it flat out would peg a core. Any good message
# resets the count.
_MAX_CONSECUTIVE_DECODE_ERRORS = 20

# A PreArm line older than this is not quoted as the reason for a refusal that
# just happened: the condition may already have cleared, and blaming a stale
# message sends the operator after the wrong fault.
_PREARM_REASON_MAX_AGE_S = 30.0

# How long to wait for a heartbeat confirming a commanded mode change. set_mode
# is fire and forget, and arming in a mode the vehicle never entered is how a
# takeoff ends up sent into the wrong mode.
_MODE_CONFIRM_TIMEOUT_S = 3.0

# ArduPilot says "Flight plan received" when it has taken a new mission, on
# the link the mission came in on. The first one within this time after an
# upload from here is the answer to ours. (It was ten seconds and any number
# of them: a mission sent over the same link a few seconds later went
# unnoticed.)
_OWN_UPLOAD_ECHO_S = 5.0

# A drone flying in AUTO says "Auto mission changed, restarted command" on
# every link when the waypoints ahead of it are replaced, once for each item
# written (seven times for one upload in the simulator, 2026-10-08). After an
# upload from here they are about our own mission for this long. Texts wait in
# a queue on the drone, so this is longer than the wait above.
_OWN_UPLOAD_CHANGE_S = 10.0

# How the vehicle answers an arm request. "Denied" and "temporarily rejected"
# call for opposite responses from the operator, so they are never collapsed
# into one "failed".
_ARM_ACK_RESULTS = {
    0: "the vehicle accepted the arm command",
    1: "temporarily rejected, the vehicle is busy - try again in a moment",
    2: "denied, a pre-arm check is failing",
    3: "unsupported, this vehicle does not accept the arm command",
    4: "failed, the vehicle could not carry it out",
    5: "in progress",
    6: "cancelled",
}


def _mm_to_m_or_none(raw: object) -> float | None:
    """A MAVLink length in millimetres as metres. 0 and unreadable mean "not given"."""
    try:
        mm = float(raw or 0)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None
    return mm / 1000.0 if mm > 0.0 else None


def named_value_name(raw: object) -> str:
    """The name of a NAMED_VALUE_FLOAT as plain text.

    The field is 10 characters with no room for a terminator, and pymavlink
    hands it over as str or as bytes depending on the version and the dialect.
    """
    if isinstance(raw, (bytes, bytearray)):
        raw = bytes(raw).decode("ascii", errors="ignore")
    return str(raw or "").split("\x00", 1)[0].strip().upper()


def _force_arm_allowed() -> bool:
    return str(os.environ.get(_FORCE_ARM_ENV, "")).strip() in ("1", "true", "TRUE", "yes")


def connection_failure_hint(error: object, connection: str) -> str:
    """Turn a socket or serial error into something an operator can act on.

    Field report 2026-09-04: `udp:192.168.144.20:19856` failed with "[WinError
    10049] The requested address is not valid in its context", which says
    nothing about what to type instead. In pymavlink a bare ``udp:`` **binds**
    to that address, so it has to be an address on this PC - which is why
    127.0.0.1 worked and the aircraft's address did not.
    """
    txt = str(error or "").lower()
    conn = str(connection or "").strip()
    if not txt:
        return ""

    if "10049" in txt or "not valid in its context" in txt or "cannot assign requested" in txt:
        host = ""
        m = re.match(r"^udp(?:in)?:([^:]+):(\d+)$", conn, flags=re.IGNORECASE)
        if m:
            host, port = m.group(1), m.group(2)
            return (
                f" — 'udp:' listens on an address belonging to THIS computer, and "
                f"{host} is not one of them. To listen for the vehicle use "
                f"udp:0.0.0.0:{port}; to send to it use udpout:{host}:{port}."
            )
        return (
            " — that address does not belong to this computer. 'udp:' listens "
            "locally; use 'udpout:' to send to a remote device."
        )

    if "10065" in txt or "unreachable" in txt:
        return (
            " — this computer has no route to that network. Check it is on the "
            "same subnet as the vehicle, and that the datalink adapter is up."
        )

    if "10061" in txt or "refused" in txt:
        return " — nothing is listening on that port at the other end."

    if any(k in txt for k in ("access is denied", "permission", "busy", "in use")):
        return " (port may be busy; close Mission Planner/QGC and retry)"

    return ""


_MOTOR_TEST_MAX_THROTTLE_PCT = 15.0
_MOTOR_TEST_MAX_DURATION_S = 5.0
# ArduPilot arms the motor outputs for the duration of a motor test, and reports
# that in HEARTBEAT base_mode like any other armed state - over a 1 Hz link. So
# mid-sequence the vehicle looks ARMED to us, and stays looking armed for up to
# a second after each motor has stopped. Judging the next motor on that flag
# refused it on a disarmed aircraft: field report 2026-09-02, "1 and 2 motor
# number rotate 3 & 4 motor not rotating", with the refusal landing on a
# different motor each run as the heartbeat drifted against the sequence.
#
# So the armed check is made once, before the first motor turns, against the
# state the vehicle was actually in. It then holds for the rest of the
# sequence, and this is how long past the last accepted command that lasts.
_MOTOR_TEST_SEQUENCE_SLACK_S = 4.0


# Commands that talk the mission protocol with the drone. While a fence is sent
# or read they wait in the queue: two such exchanges on one link would answer
# each other's questions. Everything else (a mode change, the emergency stop)
# goes out at once, also then.
_USES_MISSION_PROTOCOL = frozenset(
    {"mission_upload", "mission_download", "mission_start", "geofence_upload", "geofence_download"}
)


class MavlinkThread(FenceLinkMixin, QThread):
    """Connect to a MAVLink stream and report link/heartbeat/telemetry state."""

    link_up = Signal()
    link_down = Signal()
    heartbeat = Signal(int, int, int)  # system_id, component_id, mavlink_version
    telemetry = Signal(str, object)  # msg_type, field dictionary
    link_timeout = Signal(float)  # seconds without messages
    mission_uploaded = Signal(int)  # waypoint count
    mission_downloaded = Signal(object)  # list of dict mission items (raw, incl. command/params)
    # {"seq", "wp_index" (0-based or None), "waypoint_count", "label", "reached"}
    mission_progress = Signal(object)
    mode_changed = Signal(str, bool)  # mode_name, success
    action_result = Signal(str, bool, str)  # action, success, detail
    geofence_result = Signal(bool, str)  # success, detail
    # What the drone's fence is, once the drone has confirmed it or it was read:
    # {"source", "enabled", "kinds", "alt_max_m", "action", "radius_m", "polygon", "other", "problem"}
    fence_state = Signal(object)
    # A fence that is not sent before the operator has said yes: {"kind", "cfg", "text"}
    fence_question = Signal(object)
    params_snapshot = Signal(object)  # dict[name] = value
    param_set_result = Signal(str, bool, str)  # name, success, detail
    error = Signal(str)
    log_line = Signal(str)

    def __init__(self, connection_string: str, timeout_s: float = 2.0, parent=None) -> None:
        super().__init__(parent)
        self._connection_string = connection_string
        self._timeout_s = timeout_s
        self._master: Optional[mavutil.mavlink_connection] = None
        self._running = False
        self._stop_asked = False   # stop() was called: the link closes because the operator let go
        self._target_sysid = 1
        self._target_compid = 1
        self._cmd_lock = threading.Lock()
        self._cmd_queue: deque[tuple[str, object]] = deque()
        self._last_gcs_heartbeat_mono = 0.0
        self._streams_requested = False
        # The drone's last streamed message (ATTITUDE, GLOBAL_POSITION_INT), the first
        # heartbeat of a stretch without one, and when the telemetry was last asked for
        # (_ask_again_if_telemetry_stopped).
        self._streamed_mono = 0.0
        self._silent_since_mono: float | None = None
        self._streams_asked_mono = 0.0
        self._telemetry_asked_again = False
        # High-rate MAVLink messages must not each queue a GUI slot; dozens/sec stalls the
        # main thread on Windows ("VGCS … Not Responding") while the vehicle streams pose data.
        self._telemetry_last_emit_mono: dict[str, float] = {}
        self._telemetry_emit_interval: dict[str, float] = {
            "HEARTBEAT": 0.25,
            "GLOBAL_POSITION_INT": 0.05,
            "ATTITUDE": 0.05,
            "VFR_HUD": 0.1,
            "SYS_STATUS": 0.12,
            "BATTERY_STATUS": 0.4,
            "GPS_RAW_INT": 0.2,
            "MISSION_CURRENT": 0.15,
            "RADIO_STATUS": 0.2,
            "OPEN_DRONE_ID": 0.25,
            "OBSTACLE_DISTANCE": 0.1,
            "DISTANCE_SENSOR": 0.15,
            "RANGEFINDER": 0.15,
            # The proximity sensor's 8 directions, together (vgcs/link/proximity.py).
            "PROXIMITY": 0.2,
            "MISSION_TARGET": 0.4,
            "WIND": 0.4,
            "GPS_RTK": 0.4,
            "GPS2_RAW": 0.2,
        }
        self._last_hb_log_mono = 0.0
        self._last_hb_emit_mono = 0.0
        # Last mission built/downloaded. MISSION_CURRENT / MISSION_ITEM_REACHED report a
        # raw MAVLink seq; only this plan can translate that into "WP 3 of 8".
        self._mission_plan: MissionPlan | None = None
        self._last_mission_seq_reported: int | None = None
        self._vehicle_armed = False
        self._prox_streams_last_request_mono = 0.0
        self._proximity_log_once: set[str] = set()
        self._proximity = ProximitySectors()
        # The mission item the drone flies to (MISSION_CURRENT), for its target beside the waypoint,
        # and the item whose waypoint the last target was away from (a detour is two in a row).
        self._mission_current_seq: int | None = None
        self._detour_seq: int | None = None
        self._gimbal_lock = threading.Lock()
        self._gimbal_status = GimbalStatus()
        # RTK corrections (RTCM 3) waiting to go to the vehicle. Kept apart from
        # the command queue, so a stream of corrections can never hold up an
        # arm, mode or mission command. Short on purpose: a correction that
        # waited seconds is of no use to the GPS, so the oldest is dropped.
        self._rtcm_queue: deque[bytes] = deque(maxlen=_RTCM_QUEUE_MAX)
        self._rtcm_sequence = 0
        self._rtcm_bytes_sent = 0
        # Follow Me's newest speed for Guided, also kept apart from the command queue. Only the newest counts.
        self._follow_speed: tuple[float, float, float] | None = None
        self._follow_speed_mono = 0.0
        # Settings and mode changes that are only done once the drone says so
        # (see vgcs/link/confirmations.py). Answered from the main loop, so
        # waiting for them never stops the telemetry.
        self._param_writes = ParamWrites()
        self._param_reads = ParamReads()
        self._mode_request: ModeChange | None = None
        # A restart asked for (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN), until the drone answers it.
        self._reboot_request: CommandAck | None = None
        # The planned speed of each leg, kept across jumps and returns to AUTO
        # (vgcs/link/mission_speed.py). Made on first use, see _legs().
        self._leg_speed: LegSpeed | None = None
        # The waypoints of the mission VGCS knows the drone holds: what it
        # uploaded or downloaded last (see mission_on_drone).
        self._mission_waypoints: tuple | None = None
        # What the drone's mission has and that plan cannot hold (see
        # mission_not_kept). Known after a download, empty after an upload.
        self._mission_not_kept: tuple = ()
        self._own_upload_echo_until = 0.0
        self._own_upload_done_mono = 0.0
        # While an upload from here runs, the drone's words about a new mission
        # are about it: the waits hand the drone's messages on as they come
        # (_read_while_waiting, 2026-10-14).
        self._own_upload_in_progress = False
        self._own_upload_echo_heard = False
        # True from the moment an upload starts to replace the drone's mission
        # until the drone has acknowledged all of it. An upload that fails
        # leaves it True: the drone then holds none of the mission, or the
        # first items of it. A later upload or download that works clears it.
        self._mission_in_doubt = False
        # MAVLink 2 command signing (M16, vgcs/link/signing.py). The key comes
        # from the window; pymavlink replaces its MAVLink object when the
        # drone's first MAVLink 2 packet arrives, so signing is (re)applied
        # to whichever object is current (_ensure_signing).
        self._signing_key: bytes | None = None
        self._signing_link_id = 1
        self._signing_applied_mav = None
        self._signing_monitor = SigningMonitor()
        self._key_transfer: KeyTransfer | None = None
        self._signing_last_report_mono = 0.0
        # The geofence request that is open, and the drone's last position
        # for its checks (vgcs/link/fence_link.py).
        self._fence_job = None
        self._fence_last_position = None

    def get_cached_gimbal_status(self) -> GimbalStatus | None:
        with self._gimbal_lock:
            st = self._gimbal_status
        if not bool(getattr(st, "supported", False)):
            return None
        if (time.monotonic() - float(getattr(st, "updated_mono", 0.0) or 0.0)) > 5.0:
            return None
        return st

    def _update_gimbal_cache(self, yaw_deg: float | None, pitch_deg: float | None) -> None:
        if yaw_deg is None and pitch_deg is None:
            return
        # Many stacks publish 0/0 when no gimbal is connected — do not treat as real attitude.
        if abs(float(yaw_deg or 0.0)) < 0.05 and abs(float(pitch_deg or 0.0)) < 0.05:
            return
        with self._gimbal_lock:
            self._gimbal_status = GimbalStatus(
                yaw_deg=yaw_deg,
                pitch_deg=pitch_deg,
                supported=True,
                updated_mono=time.monotonic(),
            )

    def _emit_home_position(self, msg) -> None:
        """The drone's home, for the window (the circle fence is drawn around it).

        Asked for once when the drone is first heard (_request_telemetry_streams);
        ArduPilot also sends it when the home moves, at arming.
        """
        if not self._is_primary_source(msg):
            return
        try:
            lat = float(getattr(msg, "latitude", 0) or 0) / 1e7
            lon = float(getattr(msg, "longitude", 0) or 0) / 1e7
            alt_m = float(getattr(msg, "altitude", 0) or 0) / 1000.0
        except (TypeError, ValueError):
            return
        if abs(lat) < 1e-9 and abs(lon) < 1e-9:
            return
        self._emit_telemetry_payload("HOME_POSITION", {"lat": lat, "lon": lon, "alt_m": alt_m})

    def _emit_telemetry_payload(self, msg_type: str, payload: dict) -> None:
        """Emit telemetry to the GUI at a capped rate for known high-frequency message types."""
        if msg_type == "STATUSTEXT":
            # Every message of a burst. A 50 ms limit used to pass only the
            # first: "EKF3 IMU1 is using GPS", sent in the same instant as the
            # IMU0 line, never reached the window (simulator test, 2026-10-07).
            now = time.monotonic()
            recent = getattr(self, "_statustext_times", None)
            if recent is None:
                recent = self._statustext_times = deque()
            while recent and now - recent[0] > 1.0:
                recent.popleft()
            if len(recent) >= _STATUSTEXT_PER_SECOND_MAX:
                return
            recent.append(now)
            self.telemetry.emit(msg_type, payload)
            return
        throttle_key = "OPEN_DRONE_ID" if str(msg_type).startswith("OPEN_DRONE_ID_") else str(msg_type)
        interval = self._telemetry_emit_interval.get(throttle_key)
        if interval is None:
            self.telemetry.emit(msg_type, payload)
            return
        now = time.monotonic()
        last = self._telemetry_last_emit_mono.get(throttle_key, 0.0)
        if now - last < float(interval):
            return
        self._telemetry_last_emit_mono[throttle_key] = now
        self.telemetry.emit(msg_type, payload)

    def queue_rtcm(self, data: bytes) -> None:
        """Hand over RTK correction data (whole RTCM 3 messages) for the vehicle's GPS."""
        if data:
            self._rtcm_queue.append(bytes(data))

    def rtcm_bytes_sent(self) -> int:
        """How many bytes of corrections have gone to the vehicle on this link."""
        return int(self._rtcm_bytes_sent)

    def queue_follow_speed(self, north_mps: float, east_mps: float, heading_deg: float) -> None:
        """Follow Me: a speed over the ground for Guided, north and east in m/s, and the heading to keep in degrees
        from north (NaN: a yaw rate of 0). It goes out at once, from the loop and from every wait, apart from the
        command queue; a newer speed replaces one not sent yet. A speed that is not a number goes out as 0."""
        self._follow_speed = (float(north_mps), float(east_mps), float(heading_deg))
        self._follow_speed_mono = time.monotonic()

    def _send_pending_follow_speed(self) -> None:
        # getattr: tests build links bare (__new__), with only the state of their own day.
        pending = getattr(self, "_follow_speed", None)
        if pending is None or self._master is None:
            return
        self._follow_speed = None
        if not self._streams_requested:
            return  # the drone has not been heard yet: there is no address to send to
        north, east, heading = pending
        sane = math.isfinite(north) and math.isfinite(east)
        vx, vy = (north, east) if sane else (0.0, 0.0)
        if math.isfinite(heading):
            mask, yaw = _FOLLOW_TYPE_MASK, math.radians(math.remainder(heading, 360.0))
        else:
            mask, yaw = _FOLLOW_TYPE_MASK_NO_HEADING, 0.0
        try:
            self._master.mav.set_position_target_local_ned_send(
                0, int(self._target_sysid), int(self._target_compid), _FOLLOW_FRAME, mask,
                0.0, 0.0, 0.0, vx, vy, 0.0, 0.0, 0.0, 0.0, yaw, 0.0)
        except Exception as e:
            # One failed send must not cost the link: the next speed comes 0.2 s later. Said once in a while.
            now = time.monotonic()
            if now - float(getattr(self, "_follow_error_log_mono", 0.0)) >= 10.0:
                self._follow_error_log_mono = now
                self.log_line.emit(f"Follow: a speed could not be sent ({e})")

    def _send_pending_rtcm(self) -> None:
        """Send the waiting corrections as GPS_RTCM_DATA (see vgcs.link.rtcm for the cutting rules).

        From the main loop, and from every wait (_read_while_waiting), so that
        a mission upload or an arm does not hold them back (2026-10-14).
        """
        if self._master is None or not getattr(self, "_rtcm_queue", None):
            return
        # Corrections are for the vehicle this link talks to, so not before it has
        # been heard (the first heartbeat is also what sets the reply address).
        if not self._streams_requested:
            self._rtcm_queue.clear()
            return
        for _ in range(_RTCM_QUEUE_MAX):
            try:
                data = self._rtcm_queue.popleft()
            except IndexError:
                return
            pieces, self._rtcm_sequence = to_mavlink_pieces(data, self._rtcm_sequence)
            try:
                for flags, piece in pieces:
                    self._master.mav.gps_rtcm_data_send(flags, len(piece), piece.ljust(MAVLINK_PIECE_LEN, b"\x00"))
            except Exception as e:
                # One failed send must not cost the link. Say it once in a while.
                now = time.monotonic()
                if now - float(getattr(self, "_rtcm_error_log_mono", 0.0)) >= 10.0:
                    self._rtcm_error_log_mono = now
                    self.log_line.emit(f"RTK corrections could not be sent: {e}")
                return
            self._rtcm_bytes_sent += len(data)

    def queue_mission_upload(
        self, waypoints: list[dict], end_action: str = DEFAULT_MISSION_END_ACTION
    ) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(
                ("mission_upload", {"waypoints": waypoints, "end_action": end_action})
            )

    def queue_mission_download(self) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("mission_download", None))

    def queue_mission_start(self, as_it_is: bool = False) -> None:
        """Arm if needed, AUTO, and start the mission the drone holds.

        ``as_it_is``: nothing was uploaded before, the operator starts the
        mission a Download showed. The link then reads the mission again and
        compares it first, and starts nothing when it is another one by now.
        """
        with self._cmd_lock:
            self._cmd_queue.append(("mission_start", bool(as_it_is)))

    def queue_mission_pause(self) -> None:
        """Hold position mid-mission (BRAKE, falling back to LOITER)."""
        with self._cmd_lock:
            self._cmd_queue.append(("mission_pause", None))

    def queue_mission_resume(self) -> None:
        """Return to AUTO and continue from the vehicle's current mission item."""
        with self._cmd_lock:
            self._cmd_queue.append(("mission_resume", None))

    def queue_mission_set_current_wp(self, wp_index: int) -> None:
        """Jump the running mission to a 0-based operator waypoint index."""
        with self._cmd_lock:
            self._cmd_queue.append(("mission_set_current_wp", int(wp_index)))

    def queue_arm(self, arm: bool = True) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("arm", bool(arm)))

    def queue_emergency_motor_stop(self) -> None:
        """Emergency: stop motors immediately (forced disarm)."""
        with self._cmd_lock:
            self._cmd_queue.append(("emergency_motor_stop", None))

    def queue_mode_change(self, mode_name: str) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("mode_change", mode_name.strip()))

    def queue_takeoff(self, altitude_m: float) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("takeoff", float(altitude_m)))

    def queue_land(self) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("land", None))

    def queue_auto_takeoff(self, altitude_m: float) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("auto_takeoff", float(altitude_m)))

    def queue_auto_land(self) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("auto_land", None))

    def queue_geofence_upload(self, cfg: dict) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("geofence_upload", cfg))

    def queue_geofence_download(self) -> None:
        """Read the fence the drone holds (fence_state, then geofence_result)."""
        with self._cmd_lock:
            self._cmd_queue.append(("geofence_download", None))

    def queue_params_fetch(self, names: list[str]) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("params_fetch", list(names)))

    def queue_param_set(self, name: str, value: float) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("param_set", {"name": name, "value": float(value)}))

    def queue_signing_key(self, key: bytes | None, link_id: int = 1) -> None:
        """Sign every packet with this 32-byte key from now on (None: stop signing)."""
        with self._cmd_lock:
            self._cmd_queue.append(
                ("signing_key", {"key": None if key is None else bytes(key), "link_id": int(link_id)})
            )

    def queue_signing_to_drone(self, enable: bool) -> None:
        """Give the drone this laptop's key (enable), or switch its signing off."""
        with self._cmd_lock:
            self._cmd_queue.append(("signing_to_drone", bool(enable)))

    def queue_reboot(self) -> None:
        """Restart the drone's flight controller (action_result "reboot"). Refused while it is armed."""
        with self._cmd_lock:
            self._cmd_queue.append(("reboot", None))

    def queue_motor_test(
        self,
        *,
        motor: int,
        throttle_pct: float,
        duration_s: float,
        sequence_start: bool = True,
    ) -> None:
        """Spin one motor. Requested 2026-09-02 for the pre-flight checklist.

        This turns a propeller, so it is queued only on an explicit operator
        action and is refused below when the vehicle is armed. The refusal lives
        in the link thread rather than the dialog because that is the one place
        that knows the live armed state — a UI guard alone can be bypassed by any
        future caller.
        """
        with self._cmd_lock:
            self._cmd_queue.append(
                (
                    "motor_test",
                    {
                        "motor": int(motor),
                        "throttle_pct": float(throttle_pct),
                        "duration_s": float(duration_s),
                        "sequence_start": bool(sequence_start),
                    },
                )
            )

    def queue_preflight_calibration(self, kind: str) -> None:
        """Queue a sensor calibration request (best-effort, autopilot-dependent)."""
        with self._cmd_lock:
            self._cmd_queue.append(("preflight_calibration", str(kind or "").strip().lower()))

    def queue_camera_zoom(self, level: float) -> None:
        """Queue camera zoom control (best-effort)."""
        with self._cmd_lock:
            self._cmd_queue.append(("camera_zoom", float(level)))

    def queue_camera_zoom_step(self, direction: int) -> None:
        """Discrete zoom step for +/- controls: -1 = wider, +1 = tighter (MAVLink ZOOM_TYPE_STEP)."""
        with self._cmd_lock:
            self._cmd_queue.append(("camera_zoom_step", -1 if int(direction) < 0 else 1))

    def queue_camera_focus(self, level: float) -> None:
        """Queue absolute focus as proportion of range (best-effort; see FOCUS_TYPE_RANGE)."""
        with self._cmd_lock:
            self._cmd_queue.append(("camera_focus", float(level)))

    def queue_camera_focus_step(self, direction: int) -> None:
        """Discrete focus step for rail +/-: -1 = near, +1 = toward infinity (MAVLink FOCUS_TYPE_STEP)."""
        with self._cmd_lock:
            self._cmd_queue.append(("camera_focus_step", -1 if int(direction) < 0 else 1))

    def queue_gimbal_nudge(self, *, pitch_deg: float = 0.0, yaw_deg: float = 0.0) -> None:
        """Queue a small gimbal nudge (best-effort)."""
        with self._cmd_lock:
            self._cmd_queue.append(("gimbal_nudge", {"pitch": float(pitch_deg), "yaw": float(yaw_deg)}))

    def queue_camera_trigger_photo(self) -> None:
        """Queue a single still capture on the camera payload (best-effort)."""
        with self._cmd_lock:
            self._cmd_queue.append(("camera_photo", None))

    def queue_camera_video_start(self) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("camera_video_start", None))

    def queue_camera_video_stop(self) -> None:
        with self._cmd_lock:
            self._cmd_queue.append(("camera_video_stop", None))

    def stop_requested(self) -> bool:
        """True once stop() was called. A link that ends without it closed by itself (link alarm)."""
        return bool(self._stop_asked)

    def set_link_loss_time(self, seconds: float) -> None:
        """The watchdog time (1 to 10 s), also for a link that runs: the loop reads it on each pass."""
        self._timeout_s = max(1.0, min(10.0, float(seconds)))

    def stop(self) -> None:
        self._stop_asked = True
        self._running = False
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
            self._master = None

    def run(self) -> None:
        self._running = True
        self._proximity_log_once.clear()
        self._proximity.reset()
        self._mission_current_seq = None
        self._detour_seq = None
        self._prox_streams_last_request_mono = 0.0
        self._streamed_mono = 0.0
        self._silent_since_mono = None
        self._streams_asked_mono = 0.0
        self._telemetry_asked_again = False
        raw = self._connection_string.strip()

        # PyMAVLink often expects Windows serial as:
        #   mavutil.mavlink_connection("COM58", baud=115200)
        # Using "serial:COM58:115200" may behave differently across versions and can
        # lead to confusing parsing errors. We try the correct COM+baud form first.
        attempts: list[tuple[str, int | None]] = []

        # Normalize optional "serial:" prefix.
        trimmed = raw
        if raw.lower().startswith("serial:"):
            trimmed = raw[len("serial:") :]
        trimmed = trimmed.strip()
        # Accept friendly inputs like "COM58, 115200" / "COM58 : 115200".
        trimmed = re.sub(r"\s+", "", trimmed)

        m = re.match(r"^(COM\d+)[,:](\d+)$", trimmed, flags=re.IGNORECASE)
        if m:
            com = m.group(1).upper()
            baud = int(m.group(2))
            attempts = [
                (com, baud),
                (f"serial:{com}:{baud}", None),
                (f"serial:{com},{baud}", None),
            ]
        else:
            attempts = [(raw, None)]

        last_error: Exception | None = None
        first_error: Exception | None = None
        used_connection: str = raw

        for conn, baud in attempts:
            if baud is not None:
                self.log_line.emit(f"Using: {conn} baud={baud}")
            else:
                self.log_line.emit(f"Using: {conn}")

            try:
                kwargs = {"autoreconnect": True, "dialect": "ardupilotmega"}
                if baud is not None:
                    kwargs["baud"] = baud
                self._master = mavutil.mavlink_connection(conn, **kwargs)
                used_connection = conn if baud is None else f"{conn}:{baud}"
                break
            except Exception as e:
                if first_error is None:
                    first_error = e
                last_error = e
                self.error.emit(str(e))
                self._master = None

        if self._master is None:
            preferred_error = first_error if first_error is not None else last_error
            hint = connection_failure_hint(preferred_error, raw)
            self.error.emit(
                f"Failed to open MAVLink connection. First error: {preferred_error}{hint}"
            )
            self.link_down.emit()
            return

        self.log_line.emit(f"Opened: {used_connection}")

        self.link_up.emit()
        self.log_line.emit("Socket open; waiting for MAVLink telemetry...")
        try:
            self._send_gcs_heartbeat()
        except Exception:
            pass

        self._last_hb_emit_mono = 0.0
        last_msg = time.monotonic()
        timeout_notified = False
        # Consecutive messages pymavlink failed to decode. Reset by any good
        # one, so a single bad packet never counts toward the give-up limit.
        decode_errors = 0
        while self._running and self._master is not None:
            self._process_pending_commands()
            self._maybe_send_gcs_heartbeat()
            self._send_pending_rtcm()
            self._send_pending_follow_speed()
            self._ensure_signing()
            self._tick_confirmations()
            try:
                # Short wait while corrections flow, a request waits for its
                # answer or Follow sends speeds, so none is held back for up to
                # a second on a link where the vehicle is quiet.
                lively = time.monotonic() - getattr(self, "_follow_speed_mono", -1e9) < _FOLLOW_LIVELY_S
                msg = self._master.recv_match(
                    blocking=True,
                    timeout=0.2 if (self._rtcm_bytes_sent or self._confirmations_open() or lively) else 1.0,
                )
            except Exception as e:
                if not self._running:
                    break
                detail = str(e)
                low = detail.lower()
                # Windows: UDP recv can raise WSAECONNRESET (10054) when ICMP "port unreachable"
                # is returned — typically nothing is listening / sending MAVLink on that host:port.
                if "10054" in detail or "forcibly closed" in low:
                    self.error.emit(
                        detail
                        + " — No MAVLink peer on that endpoint yet (start SITL or the vehicle stack; "
                        "confirm serial vs UDP; for listen-first links try udpin:0.0.0.0:14550)."
                    )
                    break
                if isinstance(e, OSError):
                    self.error.emit(detail)
                    break

                # Not the link — pymavlink threw while decoding one message.
                # Skipping it costs one packet; closing the link costs the
                # aircraft. Field logs 2026-08-19 and 2026-09-04 both dropped a
                # live link on "'NoneType' object does not support item
                # assignment" raised inside pymavlink's own post_message, the
                # second time while telemetry was actually flowing.
                decode_errors += 1
                if decode_errors == 1:
                    import traceback

                    try:
                        print(
                            "[VGCS:link] skipping a message pymavlink could not "
                            "handle — the link stays up\n"
                            + "".join(
                                traceback.format_exception(type(e), e, e.__traceback__)
                            )
                        )
                    except Exception:
                        pass
                    self.log_line.emit(f"Skipped an undecodable message: {detail}")
                if decode_errors >= _MAX_CONSECUTIVE_DECODE_ERRORS:
                    # Every message failing is a broken stream, not one bad
                    # packet, and spinning on it would peg a core.
                    self.error.emit(
                        f"{detail} — {decode_errors} unreadable messages in a row, closing the link"
                    )
                    break
                continue

            if not self._running:
                break
            decode_errors = 0

            if msg is None:
                elapsed = time.monotonic() - last_msg
                if elapsed >= self._timeout_s and not timeout_notified:
                    timeout_notified = True
                    self.link_timeout.emit(elapsed)
                    self.log_line.emit(
                        f"Warning: no MAVLink messages for {elapsed:.1f}s"
                    )
                continue

            last_msg = time.monotonic()
            timeout_notified = False

            self._handle_message(msg)

        try:
            if self._master is not None:
                self._master.close()
        except Exception:
            pass
        self._master = None
        self._cancel_confirmations("the link closed before the drone answered")
        self.link_down.emit()
        self.log_line.emit("Link closed.")

    def _handle_message(self, msg) -> None:
        """What the link does with one message from the drone.

        The main loop hands every message here. The waits hand on what is not
        theirs (_read_while_waiting, 2026-10-14).
        """
        msg_type = msg.get_type()
        if msg_type in _AUTOPILOT_ONLY_MESSAGES and not self._is_primary_source(msg):
            return
        if msg_type == "HEARTBEAT":
            src_sys = int(msg.get_srcSystem())
            src_comp = int(msg.get_srcComponent())
            if self._heartbeat_updates_link_target(msg):
                self._target_sysid = src_sys
                # Prefer autopilot component (1) over generic component (0) so
                # mode/status come from a stable source and do not flicker/swap.
                if int(self._target_compid) <= 0:
                    self._target_compid = src_comp
                elif src_comp == 1:
                    self._target_compid = 1
                elif int(self._target_compid) != 1:
                    self._target_compid = src_comp
            now = time.monotonic()
            # Avoid flooding UI if vehicle sends HB fast
            if now - self._last_hb_emit_mono >= 0.5:
                self._last_hb_emit_mono = now
                self.heartbeat.emit(
                    int(msg.get_srcSystem()),
                    int(msg.get_srcComponent()),
                    int(getattr(msg, "mavlink_version", 0) or 0),
                )
            hb_now = time.monotonic()
            primary = (
                (int(self._target_sysid) <= 0 or src_sys == int(self._target_sysid))
                and (int(self._target_compid) <= 0 or src_comp == int(self._target_compid))
            )
            if primary and hb_now - self._last_hb_log_mono >= 5.0:
                self._last_hb_log_mono = hb_now
                self.log_line.emit(
                    f"HEARTBEAT sys={msg.get_srcSystem()} comp={msg.get_srcComponent()}"
                )
            armed = bool(getattr(msg, "base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if primary:
                # Mission start must never force a flying vehicle into STABILIZE.
                self._vehicle_armed = armed
            mode_text = ""
            try:
                # Uses pymavlink's autopilot-aware decoder (PX4/ArduPilot/etc.) instead of
                # relying only on raw custom_mode integer mappings.
                mode_text = str(mavutil.mode_string_v10(msg) or "").strip()
            except Exception:
                mode_text = ""
            if primary:
                self._remember_vehicle_mode(mode_text)
                self._hear_mode(msg)
                self._hear_signature(msg)
            if primary:
                self._emit_telemetry_payload(
                    "HEARTBEAT",
                    {
                        "armed": armed,
                        "system_status": int(getattr(msg, "system_status", 0) or 0),
                        "custom_mode": int(getattr(msg, "custom_mode", 0) or 0),
                        "base_mode": int(getattr(msg, "base_mode", 0) or 0),
                        "vehicle_type": int(getattr(msg, "type", 0) or 0),
                        "autopilot": int(getattr(msg, "autopilot", 0) or 0),
                        "mode_text": mode_text,
                    },
                )
            if int(self._target_sysid) > 0:
                now_req = time.monotonic()
                if not self._streams_requested:
                    self._streams_requested = True
                    self._ask_for_telemetry(now_req)
                    self._prox_streams_last_request_mono = now_req
                elif primary and self._ask_again_if_telemetry_stopped(now_req):
                    self._prox_streams_last_request_mono = now_req
                elif now_req - float(self._prox_streams_last_request_mono) >= _PROX_STREAM_RESEND_S:
                    try:
                        self._request_proximity_streams()
                    except Exception:
                        pass
                    self._prox_streams_last_request_mono = now_req
        elif msg_type == "MISSION_CURRENT":
            cur_seq = int(getattr(msg, "seq", 0) or 0)
            state = getattr(msg, "mission_state", None)
            self._emit_telemetry_payload("MISSION_CURRENT", {"seq": cur_seq})
            if self._is_primary_source(msg):
                self._mission_current_seq = cur_seq
                # First, so a mission that is no longer the one VGCS knows
                # is dropped before its progress is named.
                self._legs().heard_current(cur_seq, time.monotonic(), getattr(msg, "total", None), state)
            self._emit_mission_progress(cur_seq, reached=False, state=state)
        elif msg_type == "MISSION_ITEM_REACHED":
            # Fires once per completed item: the only reliable "WP N done" event.
            self._emit_mission_progress(int(getattr(msg, "seq", 0) or 0), reached=True)
        elif msg_type in ("MISSION_ITEM_INT", "MISSION_ITEM"):
            if not self._hear_fence_item(msg):
                self._hear_mission_item(msg)
        elif msg_type == "MISSION_ACK":
            if not self._hear_fence_ack(msg):
                self._hear_mission_ack(msg)
        elif msg_type in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
            self._hear_fence_request(msg)
        elif msg_type == "MISSION_COUNT":
            self._hear_fence_count(msg)
        elif msg_type == "HOME_POSITION":
            self._hear_home_position(msg)
            self._emit_home_position(msg)
        elif msg_type == "STATUSTEXT":
            self._handle_statustext(msg)
        elif msg_type == "COMMAND_ACK":
            self._remember_arm_ack(msg)
            self._hear_mode_ack(msg)
            self._hear_command_ack(msg)
        elif msg_type == "PARAM_VALUE":
            self._hear_param_value(msg)
        elif msg_type == "VFR_HUD":
            self._emit_telemetry_payload(
                "VFR_HUD",
                {
                    "airspeed": float(getattr(msg, "airspeed", 0.0) or 0.0),
                    "groundspeed": float(getattr(msg, "groundspeed", 0.0) or 0.0),
                    "heading": int(getattr(msg, "heading", 0) or 0),
                    "throttle": int(getattr(msg, "throttle", 0) or 0),
                    "climb": float(getattr(msg, "climb", 0.0) or 0.0),
                },
            )
        elif msg_type == "GPS_RTK":
            # Only the Septentrio, Swift and Emlid drivers send this. A
            # u-blox sends nothing here: its fix type is all there is.
            baseline_mm = math.sqrt(
                float(getattr(msg, "baseline_a_mm", 0) or 0) ** 2
                + float(getattr(msg, "baseline_b_mm", 0) or 0) ** 2
                + float(getattr(msg, "baseline_c_mm", 0) or 0) ** 2
            )
            self._emit_telemetry_payload(
                "GPS_RTK",
                {
                    "satellites": int(getattr(msg, "nsats", 0) or 0),
                    "baseline_m": baseline_mm / 1000.0,
                    "hypotheses": int(getattr(msg, "iar_num_hypotheses", 0) or 0),
                },
            )
        elif msg_type == "WIND":
            # ArduCopter sends this only with the EKF drag parameters set.
            # direction is where the wind comes FROM, -180 to 180 degrees.
            self._emit_telemetry_payload(
                "WIND",
                {
                    "direction_deg": float(getattr(msg, "direction", 0.0) or 0.0),
                    "speed_mps": float(getattr(msg, "speed", 0.0) or 0.0),
                    "speed_z_mps": float(getattr(msg, "speed_z", 0.0) or 0.0),
                },
            )
        elif msg_type == "NAMED_VALUE_FLOAT":
            name = named_value_name(getattr(msg, "name", ""))
            if name.startswith(_NAMED_VALUE_PREFIXES):
                self._emit_telemetry_payload(
                    "NAMED_VALUE_FLOAT",
                    {"name": name, "value": float(getattr(msg, "value", 0.0) or 0.0)},
                )
        elif msg_type == "ATTITUDE":
            self._note_streamed(msg)
            self._emit_telemetry_payload(
                "ATTITUDE",
                {
                    "roll_deg": float(getattr(msg, "roll", 0.0) or 0.0) * 57.2958,
                    "pitch_deg": float(getattr(msg, "pitch", 0.0) or 0.0) * 57.2958,
                    "yaw_deg": float(getattr(msg, "yaw", 0.0) or 0.0) * 57.2958,
                },
            )
        elif msg_type == "GLOBAL_POSITION_INT":
            self._note_streamed(msg)
            vx = float(getattr(msg, "vx", 0) or 0)
            vy = float(getattr(msg, "vy", 0) or 0)
            spd_cm = math.hypot(vx, vy)
            gt_deg: float | None = None
            if spd_cm > 50.0:
                gt_deg = (math.degrees(math.atan2(vy, vx)) + 360.0) % 360.0
            raw_hdg = int(getattr(msg, "hdg", 0) or 0)
            hdg_deg: float | None = None
            if raw_hdg != 65535:
                hdg_deg = (raw_hdg / 100.0) % 360.0
            gpi: dict[str, object] = {
                "lat": float(getattr(msg, "lat", 0) or 0) / 1e7,
                "lon": float(getattr(msg, "lon", 0) or 0) / 1e7,
                "relative_alt_m": float(getattr(msg, "relative_alt", 0) or 0) / 1000.0,
                "alt_msl_m": float(getattr(msg, "alt", 0) or 0) / 1000.0,
                "groundspeed_mps": spd_cm / 100.0,
                "vn_mps": vx / 100.0,  # north and east over the ground (Follow Me)
                "ve_mps": vy / 100.0,
            }
            if hdg_deg is not None:
                gpi["hdg_deg"] = hdg_deg
            if gt_deg is not None:
                gpi["ground_track_deg"] = gt_deg
            if self._is_primary_source(msg):
                self._legs().heard_position(float(gpi["lat"]), float(gpi["lon"]))
                self._note_position(float(gpi["lat"]), float(gpi["lon"]), float(gpi["relative_alt_m"]))
            self._emit_telemetry_payload("GLOBAL_POSITION_INT", gpi)
        elif msg_type == "MOUNT_ORIENTATION":
            yaw = float(getattr(msg, "yaw", float("nan")) or float("nan"))
            pitch = float(getattr(msg, "pitch", float("nan")) or float("nan"))
            yaw_v = None if math.isnan(yaw) else yaw
            pitch_v = None if math.isnan(pitch) else pitch
            self._update_gimbal_cache(yaw_v, pitch_v)
        elif msg_type == "GIMBAL_DEVICE_ATTITUDE_STATUS":
            q = getattr(msg, "q", None) or []
            if len(q) >= 4:
                try:
                    w, x, y, z = (
                        float(q[0]),
                        float(q[1]),
                        float(q[2]),
                        float(q[3]),
                    )
                    sinr_cosp = 2.0 * (w * x + y * z)
                    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
                    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))
                    sinp = 2.0 * (w * y - z * x)
                    pitch = (
                        math.copysign(90.0, sinp)
                        if abs(sinp) >= 1.0
                        else math.degrees(math.asin(sinp))
                    )
                    siny_cosp = 2.0 * (w * z + x * y)
                    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
                    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
                    self._update_gimbal_cache(yaw, pitch)
                except Exception:
                    pass
        elif msg_type == "GPS_RAW_INT":
            eph_raw = int(getattr(msg, "eph", 0xFFFF) or 0xFFFF)
            hdop = None if eph_raw >= 0xFFFF else float(eph_raw) / 100.0
            fix_type = int(getattr(msg, "fix_type", 0) or 0)
            raw_lat = float(getattr(msg, "lat", 0) or 0) / 1e7
            raw_lon = float(getattr(msg, "lon", 0) or 0) / 1e7
            raw_alt_mm = int(getattr(msg, "alt", 0) or 0)
            gps_payload: dict[str, object] = {
                "satellites_visible": int(getattr(msg, "satellites_visible", 0) or 0),
                "fix_type": fix_type,
                "hdop": hdop,
                # The receiver's own accuracy estimate (MAVLink 2 fields, in
                # mm). 0 means it gives none, which is not "0 m accurate".
                "h_acc_m": _mm_to_m_or_none(getattr(msg, "h_acc", 0)),
                "v_acc_m": _mm_to_m_or_none(getattr(msg, "v_acc", 0)),
            }
            # 2=2D fix, 3=3D fix, 4=DGPS, 5=RTK, etc. Used when the EKF position is not ready yet.
            if fix_type >= 2 and (abs(raw_lat) > 1e-9 or abs(raw_lon) > 1e-9):
                gps_payload["lat"] = raw_lat
                gps_payload["lon"] = raw_lon
                gps_payload["alt_msl_m"] = float(raw_alt_mm) / 1000.0
            self._emit_telemetry_payload("GPS_RAW_INT", gps_payload)
        elif msg_type == "GPS2_RAW":
            # GPS 2 (vgcs/app/position_source.py): its fix and accuracy, nothing else is shown.
            self._emit_telemetry_payload(
                "GPS2_RAW",
                {
                    "fix_type": int(getattr(msg, "fix_type", 0) or 0),
                    "satellites_visible": int(getattr(msg, "satellites_visible", 0) or 0),
                    "h_acc_m": _mm_to_m_or_none(getattr(msg, "h_acc", 0)),
                },
            )
        elif msg_type == "SYS_STATUS":
            self._emit_telemetry_payload(
                "SYS_STATUS",
                {
                    # Raw mV as well: UINT16_MAX means "unknown", and that
                    # sentinel is lost once it has been divided by 1000.
                    "voltage_mv": int(getattr(msg, "voltage_battery", 0) or 0),
                    "voltage_v": float(getattr(msg, "voltage_battery", 0) or 0) / 1000.0,
                    "current_a": float(getattr(msg, "current_battery", -1) or -1) / 100.0,
                    "battery_remaining": int(getattr(msg, "battery_remaining", -1) or -1),
                    "sensors_present": int(
                        getattr(msg, "onboard_control_sensors_present", 0) or 0
                    ),
                    "sensors_enabled": int(
                        getattr(msg, "onboard_control_sensors_enabled", 0) or 0
                    ),
                    "sensors_health": int(
                        getattr(msg, "onboard_control_sensors_health", 0) or 0
                    ),
                },
            )
        elif msg_type == "BATTERY_STATUS":
            # Never reached the UI before: the handler in telemetry_mixin
            # had no producer, so a vehicle whose SYS_STATUS carries no
            # battery data showed nothing at all.
            batt_id = int(getattr(msg, "id", 0) or 0)
            if batt_id != 0:
                # ArduPilot round-robins every configured instance. Only the
                # primary pack drives the header; a payload or backup
                # battery must not overwrite it.
                return
            cells: list[int] = []
            for attr in ("voltages", "voltages_ext"):
                raw_cells = getattr(msg, attr, None) or []
                for cell in raw_cells:
                    try:
                        cells.append(int(cell))
                    except (TypeError, ValueError):
                        continue
            self._emit_telemetry_payload(
                "BATTERY_STATUS",
                {
                    "id": batt_id,
                    # Per MAVLink, the pack voltage is the sum of the cells
                    # that are neither 0 (absent) nor UINT16_MAX (unknown).
                    "voltages_mv": cells,
                    "current_a": float(getattr(msg, "current_battery", -1) or -1) / 100.0,
                    "battery_remaining": int(getattr(msg, "battery_remaining", -1) or -1),
                },
            )
        elif msg_type == "RADIO_STATUS":
            self._emit_telemetry_payload(
                "RADIO_STATUS",
                {
                    "rssi": int(getattr(msg, "rssi", 0) or 0),
                    "remrssi": int(getattr(msg, "remrssi", 0) or 0),
                    "noise": int(getattr(msg, "noise", 0) or 0),
                    "remnoise": int(getattr(msg, "remnoise", 0) or 0),
                },
            )
        elif msg_type == "OBSTACLE_DISTANCE":
            raw_dists = getattr(msg, "distances", None) or []
            distances_cm: list[int] = []
            for i in range(72):
                try:
                    distances_cm.append(int(raw_dists[i]))
                except (IndexError, TypeError, ValueError):
                    distances_cm.append(0xFFFF)
            increment = float(getattr(msg, "increment", 0) or 0)
            increment_f = float(getattr(msg, "increment_f", 0) or 0)
            increment_deg = increment_f if increment_f > 0 else (increment if increment > 0 else 5.0)
            angle_raw = float(getattr(msg, "angle_offset", 0) or 0)
            # ArduPilot v2: degrees; legacy builds used centidegrees.
            angle_off = angle_raw / 100.0 if abs(angle_raw) > 360.0 else angle_raw
            sensor_type = int(getattr(msg, "sensor_type", getattr(msg, "type", 0)) or 0)
            payload = {
                "sensor_type": sensor_type,
                "distances_cm": distances_cm,
                "increment_deg": increment_deg,
                "angle_offset_deg": angle_off,
                "min_distance_m": float(getattr(msg, "min_distance", 0) or 0) / 100.0,
                "max_distance_m": float(getattr(msg, "max_distance", 0) or 0) / 100.0,
                "frame": int(getattr(msg, "frame", 0) or 0),
            }
            self._log_proximity_once(msg_type, payload)
            self._emit_telemetry_payload("OBSTACLE_DISTANCE", payload)
        elif msg_type == "DISTANCE_SENSOR" and self._proximity.hear(
            getattr(msg, "id", 0), getattr(msg, "orientation", 0), getattr(msg, "current_distance", 0),
            getattr(msg, "min_distance", 0), getattr(msg, "max_distance", 0), time.monotonic()
        ):
            # A direction of the proximity sensor (ids 10 to 17, upward 19): all of them together.
            snapshot = self._proximity.snapshot(time.monotonic())
            self._log_proximity_once("PROXIMITY", snapshot)
            self._emit_telemetry_payload("PROXIMITY", snapshot)
        elif msg_type == "POSITION_TARGET_GLOBAL_INT":
            self._hear_position_target(msg)
        elif msg_type == "DISTANCE_SENSOR":
            cur_cm = int(getattr(msg, "current_distance", 0xFFFF) or 0xFFFF)
            cur_m: float | None = None
            if 0 < cur_cm < 0xFFFF:
                cur_m = float(cur_cm) / 100.0
            payload = {
                "sensor_type": int(getattr(msg, "type", 0) or 0),
                "orientation": int(getattr(msg, "orientation", 0) or 0),
                "current_distance_m": cur_m,
                "min_distance_m": float(getattr(msg, "min_distance", 0) or 0) / 100.0,
                "max_distance_m": float(getattr(msg, "max_distance", 0) or 0) / 100.0,
                "id": int(getattr(msg, "id", 0) or 0),
            }
            self._log_proximity_once(msg_type, payload)
            self._emit_telemetry_payload("DISTANCE_SENSOR", payload)
        elif msg_type == "RANGEFINDER":
            dist_raw = float(getattr(msg, "distance", 0.0) or 0.0)
            cur_m = dist_raw if dist_raw > 0 else None
            payload = {
                "sensor_type": int(mav_apm.MAV_DISTANCE_SENSOR_LASER),
                "orientation": int(mav_apm.MAV_SENSOR_ROTATION_PITCH_270),
                "current_distance_m": cur_m,
                "min_distance_m": 0.0,
                "max_distance_m": 30.0,
                "id": 0,
                "legacy_rangefinder": True,
            }
            self._log_proximity_once(msg_type, payload)
            self._emit_telemetry_payload("DISTANCE_SENSOR", payload)
        elif msg_type.startswith("OPEN_DRONE_ID_"):
            payload: dict[str, object] = {}
            try:
                raw = msg.to_dict()
                if isinstance(raw, dict):
                    payload = raw
            except Exception:
                payload = {}
            # Best-effort normalize of common byte-array identifier fields.
            for key in ("id_or_mac", "uas_id", "operator_id", "self_id"):
                if key not in payload:
                    continue
                value = payload.get(key)
                if isinstance(value, (bytes, bytearray)):
                    payload[key] = value.decode("ascii", errors="ignore").strip("\x00 ").strip()
                elif isinstance(value, list):
                    try:
                        payload[key] = bytes(int(v) & 0xFF for v in value).decode(
                            "ascii", errors="ignore"
                        ).strip("\x00 ").strip()
                    except Exception:
                        pass
            self._emit_telemetry_payload(msg_type, payload)

    def _process_pending_commands(self) -> None:
        if self._master is None:
            return
        with self._cmd_lock:
            if not self._cmd_queue:
                return
            if getattr(self, "_fence_job", None) is None:
                cmd, payload = self._cmd_queue.popleft()
            else:
                index = next(
                    (i for i, (name, _p) in enumerate(self._cmd_queue) if name not in _USES_MISSION_PROTOCOL),
                    None,
                )
                if index is None:
                    return
                cmd, payload = self._cmd_queue[index]
                del self._cmd_queue[index]
        try:
            if cmd == "mission_upload":
                if isinstance(payload, dict):
                    self._mission_upload(
                        payload.get("waypoints") if isinstance(payload.get("waypoints"), list) else [],
                        str(payload.get("end_action", DEFAULT_MISSION_END_ACTION)),
                    )
                else:
                    # Legacy call shape: a bare waypoint list.
                    self._mission_upload(payload if isinstance(payload, list) else [])
            elif cmd == "mission_download":
                self._mission_download()
            elif cmd == "mission_start":
                self._mission_start(as_it_is=bool(payload))
            elif cmd == "mission_pause":
                self._mission_pause()
            elif cmd == "mission_resume":
                self._mission_resume()
            elif cmd == "mission_set_current_wp":
                self._mission_set_current_wp(int(payload or 0))
            elif cmd == "arm":
                self._arm_disarm(bool(payload))
            elif cmd == "emergency_motor_stop":
                self._emergency_motor_stop()
            elif cmd == "mode_change":
                self._mode_change(str(payload or ""))
            elif cmd == "takeoff":
                self._takeoff(float(payload or 0.0))
            elif cmd == "land":
                self._land()
            elif cmd == "auto_takeoff":
                self._auto_takeoff(float(payload or 0.0))
            elif cmd == "auto_land":
                self._auto_land()
            elif cmd == "geofence_upload":
                self._geofence_upload(payload if isinstance(payload, dict) else {})
            elif cmd == "geofence_download":
                self._geofence_download()
            elif cmd == "params_fetch":
                self._params_fetch(payload if isinstance(payload, list) else [])
            elif cmd == "param_set":
                data = payload if isinstance(payload, dict) else {}
                self._param_set(str(data.get("name", "")), float(data.get("value", 0.0)))
            elif cmd == "signing_key":
                data = payload if isinstance(payload, dict) else {}
                self._set_signing_key(data.get("key"), int(data.get("link_id", 1) or 1))
            elif cmd == "signing_to_drone":
                self._signing_to_drone(bool(payload))
            elif cmd == "reboot":
                self._reboot()
            elif cmd == "motor_test":
                self._motor_test(payload if isinstance(payload, dict) else {})
            elif cmd == "preflight_calibration":
                self._preflight_calibration(str(payload or ""))
            elif cmd == "camera_zoom":
                self._camera_zoom(float(payload or 1.0))
            elif cmd == "camera_zoom_step":
                self._camera_zoom_step(int(payload or 0))
            elif cmd == "camera_focus":
                self._camera_focus(float(payload or 0.0))
            elif cmd == "camera_focus_step":
                self._camera_focus_step(int(payload or 0))
            elif cmd == "gimbal_nudge":
                data = payload if isinstance(payload, dict) else {}
                self._gimbal_nudge(float(data.get("pitch", 0.0)), float(data.get("yaw", 0.0)))
            elif cmd == "camera_photo":
                self._camera_trigger_photo()
            elif cmd == "camera_video_start":
                self._camera_video_start()
            elif cmd == "camera_video_stop":
                self._camera_video_stop()
        except Exception as e:
            self.error.emit(f"Link command failed ({cmd}): {e}")

    def _camera_zoom(self, level: float) -> None:
        if self._master is None:
            self.action_result.emit("camera_zoom", False, "Link not ready")
            return
        self._sync_link_targets()
        # MAV_CMD_SET_CAMERA_ZOOM: param1=ZOOM_TYPE, param2=zoom value (meaning depends on type).
        # We previously used ZOOM_TYPE_CONTINUOUS (1) with UI levels 1..4 — on real cameras that
        # param is a zoom *rate*, so positive values drive zoom-in until tele max (emulators often ignore).
        # Map absolute UI level 1.0..4.0 → 0..100% for ZOOM_TYPE_RANGE.
        try:
            m = mavutil.mavlink
            lvl = max(1.0, float(level))
            if lvl > 4.0:
                pct = (lvl - 1.0) / 29.0 * 100.0
            else:
                pct = (lvl - 1.0) / 3.0 * 100.0
            pct = max(0.0, min(100.0, float(pct)))
            self._send_command_long(
                m.MAV_CMD_SET_CAMERA_ZOOM,
                p1=float(m.ZOOM_TYPE_RANGE),
                p2=float(pct),
            )
            self.action_result.emit("camera_zoom", True, f"zoom_range={pct:.1f}%")
        except Exception as e:
            self.action_result.emit("camera_zoom", False, str(e))

    def _camera_zoom_step(self, direction: int) -> None:
        """One discrete zoom step (rail +/-): -1 wide, +1 tele."""
        if self._master is None:
            self.action_result.emit("camera_zoom", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            step = -1.0 if int(direction) < 0 else 1.0
            self._send_command_long(
                m.MAV_CMD_SET_CAMERA_ZOOM,
                p1=float(m.ZOOM_TYPE_STEP),
                p2=step,
            )
            self.action_result.emit("camera_zoom", True, f"zoom_step={int(step):+d}")
        except Exception as e:
            self.action_result.emit("camera_zoom", False, str(e))

    def _camera_focus(self, level: float) -> None:
        """Absolute UI focus level (e.g. -5..5) mapped to FOCUS_TYPE_RANGE 0..100%."""
        if self._master is None:
            self.action_result.emit("camera_focus", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            lvl = max(-5.0, min(5.0, float(level)))
            pct = (lvl + 5.0) / 10.0 * 100.0
            self._send_command_long(
                m.MAV_CMD_SET_CAMERA_FOCUS,
                p1=float(m.FOCUS_TYPE_RANGE),
                p2=float(pct),
            )
            self.action_result.emit("camera_focus", True, f"focus_range={pct:.1f}%")
        except Exception as e:
            self.action_result.emit("camera_focus", False, str(e))

    def _camera_focus_step(self, direction: int) -> None:
        """One discrete focus step (rail +/-): -1 near, +1 toward infinity (MAVLink FOCUS_TYPE_STEP)."""
        if self._master is None:
            self.action_result.emit("camera_focus", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            step = -1.0 if int(direction) < 0 else 1.0
            self._send_command_long(
                m.MAV_CMD_SET_CAMERA_FOCUS,
                p1=float(m.FOCUS_TYPE_STEP),
                p2=step,
            )
            self.action_result.emit("camera_focus", True, f"focus_step={int(step):+d}")
        except Exception as e:
            self.action_result.emit("camera_focus", False, str(e))

    def _camera_trigger_photo(self) -> None:
        if self._master is None:
            self.action_result.emit("camera_photo", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            self._send_command_long(
                m.MAV_CMD_IMAGE_START_CAPTURE,
                p1=0.0,
                p2=1.0,
                p3=0.0,
            )
            self.action_result.emit("camera_photo", True, "image_capture")
        except Exception as e:
            self.action_result.emit("camera_photo", False, str(e))

    def _camera_video_start(self) -> None:
        if self._master is None:
            self.action_result.emit("camera_video", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            self._send_command_long(m.MAV_CMD_VIDEO_START_CAPTURE)
            self.action_result.emit("camera_video", True, "video_start")
        except Exception as e:
            self.action_result.emit("camera_video", False, str(e))

    def _camera_video_stop(self) -> None:
        if self._master is None:
            self.action_result.emit("camera_video", False, "Link not ready")
            return
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            self._send_command_long(m.MAV_CMD_VIDEO_STOP_CAPTURE)
            self.action_result.emit("camera_video", True, "video_stop")
        except Exception as e:
            self.action_result.emit("camera_video", False, str(e))

    def _gimbal_nudge(self, pitch_deg: float, yaw_deg: float) -> None:
        if self._master is None:
            self.action_result.emit("gimbal", False, "Link not ready")
            return
        self._sync_link_targets()
        # MAV_CMD_DO_MOUNT_CONTROL: p1=pitch, p2=roll, p3=yaw, p7=mount mode
        try:
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
                p1=float(pitch_deg),
                p2=0.0,
                p3=float(yaw_deg),
                p7=float(getattr(mavutil.mavlink, "MAV_MOUNT_MODE_MAVLINK_TARGETING", 2)),
            )
            self.action_result.emit("gimbal", True, f"pitch={pitch_deg:.1f} yaw={yaw_deg:.1f}")
        except Exception as e:
            self.action_result.emit("gimbal", False, str(e))

    def _preflight_calibration(self, kind: str) -> None:
        """
        Trigger MAV_CMD_PREFLIGHT_CALIBRATION with a single sensor bit set.

        Common ArduPilot mapping:
        - p1 gyro, p2 mag/compass, p3 baro, p4 rc, p5 accel
        """
        if self._master is None:
            self.action_result.emit("calibration", False, "Link not ready")
            self.error.emit("Calibration: link not ready")
            return
        k = (kind or "").strip().lower()
        p1 = p2 = p3 = p4 = p5 = 0.0
        label = "calibration"
        if k in ("gyro", "gyroscope"):
            p1 = 1.0
            label = "calibration_gyro"
        elif k in ("compass", "mag", "magnetometer"):
            p2 = 1.0
            label = "calibration_compass"
        elif k in ("baro", "barometer", "pressure"):
            p3 = 1.0
            label = "calibration_baro"
        elif k in ("rc", "radio"):
            p4 = 1.0
            label = "calibration_rc"
        elif k in ("accel", "accelerometer", "level"):
            p5 = 1.0
            label = "calibration_accel"
        else:
            self.action_result.emit("calibration", False, f"Unknown calibration: {kind}")
            self.error.emit(f"Calibration: unknown kind '{kind}'")
            return

        self._sync_link_targets()
        try:
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
                p1=p1,
                p2=p2,
                p3=p3,
                p4=p4,
                p5=p5,
            )
            self.action_result.emit(label, True, "Command sent")
            self.log_line.emit(f"Calibration command sent: {label}")
        except Exception as e:
            self.action_result.emit(label, False, str(e))
            self.error.emit(f"Calibration failed ({label}): {e}")

    def _heartbeat_updates_link_target(self, msg) -> bool:
        """Ignore camera/peripheral heartbeats (e.g. sys=250) so commands stay on the FC."""
        src_sys = int(msg.get_srcSystem())
        src_comp = int(msg.get_srcComponent())
        if src_sys <= 0 or src_sys >= 240:
            return False
        autopilot = int(getattr(msg, "autopilot", 0) or 0)
        if autopilot in (
            0,
            int(getattr(mavutil.mavlink, "MAV_AUTOPILOT_INVALID", 8)),
        ):
            return src_comp in (0, 1)
        return True

    def _is_primary_source(self, msg) -> bool:
        """Whether a message came from the autopilot this link is bound to.

        Falls open while the target is still unknown, so nothing is dropped
        before the first HEARTBEAT has identified the flight controller.
        """
        target_sys = int(self._target_sysid)
        if target_sys <= 0:
            return True
        if int(msg.get_srcSystem()) != target_sys:
            return False
        target_comp = int(self._target_compid)
        if target_comp <= 0:
            return True
        src_comp = int(msg.get_srcComponent())
        if src_comp == target_comp:
            return True
        # MAV_COMP_ID_ALL (0) and MAV_COMP_ID_AUTOPILOT1 (1) are both the flight
        # controller on every stack this talks to, and _target_compid pins
        # itself to 1 once seen — so accept either rather than risk blanking a
        # vehicle that announces itself as component 0. The peripherals this
        # exists to exclude (companion 191, gimbal 154, radio 68) never do.
        return src_comp in (0, 1)

    def _sync_link_targets(self) -> None:
        """Align pymavlink routing with the last vehicle HEARTBEAT (sys/comp)."""
        if self._master is None:
            return
        if self._target_sysid > 0:
            self._master.target_system = self._target_sysid
        self._master.target_component = self._target_compid

    def _send_gcs_heartbeat(self) -> None:
        if self._master is None:
            return
        self._master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        )
        self._last_gcs_heartbeat_mono = time.monotonic()

    def _maybe_send_gcs_heartbeat(self, interval_s: float = 1.0) -> None:
        """ArduPilot/MAVProxy expect a GCS HEARTBEAT; mission handshakes can stall without it."""
        if self._master is None:
            return
        now = time.monotonic()
        if now - self._last_gcs_heartbeat_mono < interval_s:
            return
        try:
            self._send_gcs_heartbeat()
        except Exception:
            pass

    def _log_proximity_once(self, msg_type: str, payload: dict) -> None:
        key = str(msg_type)
        if key in self._proximity_log_once:
            return
        self._proximity_log_once.add(key)
        if key == "OBSTACLE_DISTANCE":
            bins = sum(
                1
                for d in payload.get("distances_cm") or []
                if isinstance(d, int) and 0 < d < 0xFFFF
            )
            self.log_line.emit(f"Proximity: {key} ({bins} active bins)")
        elif key in ("DISTANCE_SENSOR", "RANGEFINDER"):
            cur = payload.get("current_distance_m")
            self.log_line.emit(
                f"Proximity: {key} range={cur if cur is not None else '—'} m"
            )
        elif key == "PROXIMITY":
            seen = sum(1 for d in payload.get("directions_m") or [] if d is not None)
            self.log_line.emit(f"Proximity sensor: its directions arrive ({seen} of 8 with an object), "
                               f"range {payload.get('min_m', 0.0):g} to {payload.get('max_m', 0.0):g} m")
        else:
            self.log_line.emit(f"Proximity: {key} active")

    def _hear_position_target(self, msg) -> None:
        """Where the drone flies now. In a mission, beside the waypoint it flies to: a detour shows (A7, 2026-10-27).

        Only for a mission VGCS knows (its plan gives the waypoint's place).
        """
        try:
            target = (int(msg.lat_int) / 1e7, int(msg.lon_int) / 1e7)
        except (AttributeError, TypeError, ValueError):
            return
        if abs(target[0]) < 1e-9 and abs(target[1]) < 1e-9:
            return
        mode = str(self._current_mode_name() or "")
        plan = self._mission_plan
        seq = self._mission_current_seq
        waypoint = None
        after = None
        wp_index = None
        if mode.upper() == "AUTO" and plan is not None and seq is not None:
            waypoint = plan.position_for_seq(seq)
            wp_index = plan.waypoint_index_for_seq(seq)
            after = next((plan.position_for_seq(item.seq) for item in sorted(plan.items, key=lambda i: i.seq)
                          if item.seq > seq and item.wp_index is not None), None)
        payload = mission_target(target, waypoint, after)
        # A detour once two targets in a row, under the same mission item, are away from its waypoint.
        # The first may be the next item's target before its MISSION_CURRENT (an RTL, a landing).
        if payload["detour"]:
            if self._detour_seq != seq:
                self._detour_seq = seq
                payload["detour"] = None
        else:
            self._detour_seq = None
        payload["mode"] = mode
        payload["wp_index"] = wp_index
        self._emit_telemetry_payload("MISSION_TARGET", payload)

    def _request_proximity_streams(self) -> None:
        """Re-request LiDAR / rangefinder MAVLink (safe to call periodically)."""
        if self._master is None:
            return
        self._sync_link_targets()
        ts = int(self._target_sysid)
        tc = int(self._target_compid)
        hz = 5
        prox_interval_us = int(1_000_000 / max(1, hz))
        for msg_id in (
            _MAV_MSG_ID_OBSTACLE_DISTANCE,
            _MAV_MSG_ID_DISTANCE_SENSOR,
            _MAV_MSG_ID_RANGEFINDER,
        ):
            try:
                self._master.mav.command_long_send(
                    ts,
                    tc,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    float(msg_id),
                    float(prox_interval_us),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                )
            except Exception:
                pass

    def _ask_for_telemetry(self, now: float) -> None:
        """The telemetry VGCS shows, and the home the drone holds now (the circle fence is centred on it)."""
        self._streams_asked_mono = float(now)
        try:
            self._request_telemetry_streams()
        except Exception:
            pass
        try:
            self._send_home_request()
        except Exception:
            pass

    def _note_streamed(self, msg) -> None:
        """A message the drone streams because VGCS asked for it (ATTITUDE, GLOBAL_POSITION_INT)."""
        try:
            if not self._is_primary_source(msg):
                return
        except AttributeError:
            pass  # tests build links bare (__new__), without a target
        self._streamed_mono = time.monotonic()
        self._silent_since_mono = None
        if getattr(self, "_telemetry_asked_again", False):
            self._telemetry_asked_again = False
            self.log_line.emit("The drone's telemetry is back.")

    def _ask_again_if_telemetry_stopped(self, now: float) -> bool:
        """On a heartbeat of the drone: when none of the telemetry VGCS asked for has come for a while, ask again.

        A drone that restarted forgets what it was asked for (_TELEMETRY_SILENT_S). The
        first heartbeat of a stretch without telemetry only starts the count: a link
        that was out brings heartbeats and telemetry back together. True when asked.
        """
        if now - float(getattr(self, "_streamed_mono", 0.0) or 0.0) < _TELEMETRY_SILENT_S:
            self._silent_since_mono = None
            return False
        since = getattr(self, "_silent_since_mono", None)
        if since is None:
            self._silent_since_mono = now
            return False
        if now - float(since) < _TELEMETRY_SILENT_S:
            return False
        if now - float(getattr(self, "_streams_asked_mono", 0.0) or 0.0) < _TELEMETRY_ASK_AGAIN_S:
            return False
        if not getattr(self, "_telemetry_asked_again", False):
            self._telemetry_asked_again = True
            self.log_line.emit(
                f"The drone sends heartbeats but no telemetry for {now - float(since):.0f} s, "
                "as after a restart: VGCS asks for its telemetry again."
            )
        self._ask_for_telemetry(now)
        return True

    def _request_telemetry_streams(self) -> None:
        """Ask the vehicle for telemetry needed by VGCS UI.

        Note: real vehicles often require MAV_CMD_SET_MESSAGE_INTERVAL to reliably stream
        SYS_STATUS / GPS_RAW_INT / BATTERY_STATUS; relying only on request_data_stream_send
        can yield HEARTBEAT/STATUSTEXT only on some firmwares/configs.
        """
        if self._master is None:
            return
        self._sync_link_targets()
        ts = int(self._target_sysid)
        tc = int(self._target_compid)
        hz = 5
        try:
            self._master.mav.request_data_stream_send(
                ts,
                tc,
                mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                hz,
                1,
            )
            self._master.mav.request_data_stream_send(
                ts,
                tc,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
                hz,
                1,
            )
            # Extended status includes SYS_STATUS on many stacks (battery remaining, etc.)
            self._master.mav.request_data_stream_send(
                ts,
                tc,
                mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
                max(1, min(2, hz)),
                1,
            )
            # EXTRA2 commonly includes GPS_RAW_INT on ArduPilot/PX4.
            self._master.mav.request_data_stream_send(
                ts,
                tc,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
                max(1, min(2, hz)),
                1,
            )
            # Rangefinder / raw sensors (DISTANCE_SENSOR, legacy RANGEFINDER on ArduPilot).
            try:
                self._master.mav.request_data_stream_send(
                    ts,
                    tc,
                    mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                    hz,
                    1,
                )
            except Exception:
                pass
            self.log_line.emit(
                f"Requested MAV_DATA_STREAM_POSITION/EXTRA1 @ {hz} Hz (+EXT_STATUS/EXTRA2/RAW_SENSORS @ {max(1, min(2, hz))} Hz)"
            )
        except Exception as e:
            self.log_line.emit(f"request_data_stream_send failed: {e}")
        try:
            interval_us = int(1_000_000 / max(1, hz))
            # Battery voltage feels "laggy" at 1 Hz on real vehicles; use 2 Hz.
            slow_interval_us = int(1_000_000 / 2)  # 2 Hz for status messages
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT),
                float(interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_MISSION_CURRENT),
                float(interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            # MISSION_ITEM_REACHED is deliberately NOT requested here. It is an
            # event, and ArduPilot sends it unprompted when an item completes.
            # Asking for it with SET_MESSAGE_INTERVAL adds it to the streaming
            # set instead, so the vehicle re-sends the LAST event at that rate
            # forever: field log 2026-09-04 carried several hundred identical
            # "Mission: completed Speed 5.0 m/s" lines, still repeating minutes
            # after the mission had finished and the aircraft was in RTL.
            # Battery/GPS UI depends on these; request explicitly for real vehicles.
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS),
                float(slow_interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT),
                float(slow_interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(mavutil.mavlink.MAVLINK_MSG_ID_BATTERY_STATUS),
                float(slow_interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            # ArduCopter keeps WIND in the EXTRA3 stream, which is not requested
            # above, so it has to be asked for by name. It stays silent anyway
            # on an aircraft without the EKF drag parameters. Once a second is
            # plenty for a wind estimate.
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(_MAV_MSG_ID_WIND),
                1_000_000.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            mount_interval_us = int(1_000_000 / max(1, hz))
            self._master.mav.command_long_send(
                ts,
                tc,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                float(_MAV_MSG_ID_MOUNT_ORIENTATION),
                float(mount_interval_us),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            gimbal_att_id = getattr(
                mavutil.mavlink,
                "MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS",
                None,
            )
            if gimbal_att_id is not None:
                self._master.mav.command_long_send(
                    ts,
                    tc,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    float(gimbal_att_id),
                    float(mount_interval_us),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                )
            # Skydroid / companion camera (sys=250 comp=190) may publish mount attitude separately.
            for cam_sys, cam_comp in ((250, 190),):
                if (cam_sys, cam_comp) == (ts, tc):
                    continue
                try:
                    self._master.mav.command_long_send(
                        cam_sys,
                        cam_comp,
                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                        0,
                        float(_MAV_MSG_ID_MOUNT_ORIENTATION),
                        float(mount_interval_us),
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                    )
                except Exception:
                    pass
            self._request_proximity_streams()
            self.log_line.emit(
                "Requested proximity streams: OBSTACLE_DISTANCE, DISTANCE_SENSOR, RANGEFINDER @ 5 Hz"
            )
        except Exception:
            pass

    def _mission_clear_for_upload_best_effort(self) -> None:
        """Clear mission on vehicle before upload; avoids half-open mission sessions."""
        if self._master is None:
            return
        self._sync_link_targets()
        try:
            self._master.mav.mission_clear_all_send(
                self._target_sysid,
                self._target_compid,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        except TypeError:
            self._master.mav.mission_clear_all_send(
                self._target_sysid,
                self._target_compid,
            )
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and self._running and self._master is not None:
            self._maybe_send_gcs_heartbeat()
            ack = self._read_while_waiting(("MISSION_ACK",), 0.35)
            if ack is None:
                continue
            mt = int(getattr(ack, "mission_type", 0) or 0)
            if mt != int(mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
                continue
            break

    def _payload_servo_config(self):
        """How the payload release is wired, from settings.

        Which output the servo is on, and the pulse widths that open and close
        it, are properties of the airframe and cannot be inferred from a plan.
        They are read here so a mission built on a machine that has never been
        told gets the documented defaults rather than silence.
        """
        from vgcs.link.payload_servo_settings import payload_servo_from_settings

        return payload_servo_from_settings()

    def _mission_upload(
        self, waypoints: list[dict], end_action: str = DEFAULT_MISSION_END_ACTION
    ) -> None:
        """Send the plan to the drone. A failure is said out loud, and nothing is started on what is left.

        The drone's mission is cleared when the upload starts, and the items
        are taken one by one. After an upload that broke off the drone may
        hold no mission, or the first items of the new one: not the plan, and
        maybe not the mission it had before. Until 2026-10-08 a failed upload was
        written to the log only, and the Start Mission queued behind it armed
        the drone and started whatever was left.
        """
        if self._master is None:
            self.error.emit("Mission upload: link not ready")
            return
        if not waypoints:
            self.error.emit("Mission upload: no waypoints")
            return
        self._own_upload_in_progress = True
        self._own_upload_echo_heard = False
        try:
            self._send_mission(waypoints, end_action)
        except Exception as e:
            if getattr(self, "_mission_in_doubt", False):
                self._mission_plan_lost(
                    f"Mission upload failed ({e}). The drone may hold no mission now, or only a part of it. "
                    "Upload it again"
                )
            else:
                self.action_result.emit(
                    "mission", False, f"Mission upload failed ({e}). Nothing was sent to the drone"
                )
            raise
        finally:
            self._own_upload_in_progress = False

    def _send_mission(
        self, waypoints: list[dict], end_action: str = DEFAULT_MISSION_END_ACTION
    ) -> None:
        # Item layout (home slot / takeoff at seq 1 / speed changes / terminal action)
        # is decided by vgcs.mission.build_mission_plan — see that module for the
        # ArduPilot AP_Mission rules it encodes.
        first = waypoints[0]
        # Callers pass dicts over the queue, but tolerate Waypoint-like objects too.
        takeoff_alt_m = (
            first.get("takeoff_alt_m", None)
            if isinstance(first, dict)
            else getattr(first, "takeoff_alt_m", None)
        )
        plan = build_mission_plan(
            waypoints,
            takeoff_alt_m=None if takeoff_alt_m is None else float(takeoff_alt_m),
            end_action=end_action,
            servo=self._payload_servo_config(),
        )
        mission_items = plan.items
        count = len(mission_items)
        drops = (
            f", {plan.drop_count} payload drop{'' if plan.drop_count == 1 else 's'}"
            if plan.drop_count
            else ""
        )
        # Hover is flight time that the plan's distance does not account for,
        # so it is said out loud before the mission is uploaded rather than
        # discovered as an aircraft sitting still over a waypoint.
        hover = f", {plan.hover_total_s} s hovering" if plan.hover_total_s else ""
        self.log_line.emit(
            f"Mission upload start: {len(waypoints)} WPs -> {count} mission items "
            f"(home slot + takeoff {plan.takeoff_alt_m:.0f} m, "
            f"end={plan.end_action}{drops}{hover})"
        )
        self._sync_link_targets()
        # From here on the drone's mission is being replaced.
        self._mission_in_doubt = True
        self._mission_clear_for_upload_best_effort()

        def send_mission_count() -> None:
            try:
                self._master.mav.mission_count_send(
                    self._target_sysid,
                    self._target_compid,
                    count,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
            except TypeError:
                self._master.mav.mission_count_send(
                    self._target_sysid,
                    self._target_compid,
                    count,
                )

        send_mission_count()

        sent = 0
        started = time.monotonic()
        last_count_tx = time.monotonic()
        while sent < count and self._running and self._master is not None:
            self._maybe_send_gcs_heartbeat()
            now = time.monotonic()
            if sent == 0 and (now - last_count_tx) >= 2.0:
                send_mission_count()
                last_count_tx = now
                self.log_line.emit("Mission upload: resend MISSION_COUNT (waiting vehicle request)")

            req = self._read_while_waiting(("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"), 1.0)
            if req is None:
                if time.monotonic() - started > 25.0:
                    raise TimeoutError("mission upload timeout waiting request")
                continue

            if req.get_type() == "MISSION_ACK":
                mt = int(getattr(req, "mission_type", 0) or 0)
                if mt != int(mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
                    continue
                ack_type = int(getattr(req, "type", mavutil.mavlink.MAV_MISSION_ERROR))
                if ack_type != int(mavutil.mavlink.MAV_MISSION_ACCEPTED):
                    raise RuntimeError(
                        f"mission upload rejected (MAV_MISSION_RESULT={ack_type})"
                    )
                # Stray ACCEPTED (e.g. late clear ACK) — keep waiting for MISSION_REQUEST.
                continue

            seq = int(getattr(req, "seq", sent) or sent)
            if seq < 0 or seq >= count:
                continue
            item = mission_items[seq]
            try:
                self._master.mav.mission_item_int_send(
                    self._target_sysid,
                    self._target_compid,
                    seq,
                    item.frame,
                    item.command,
                    0,
                    1,
                    item.p1,
                    item.p2,
                    item.p3,
                    item.p4,
                    int(item.lat * 1e7),
                    int(item.lon * 1e7),
                    item.alt_m,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
            except TypeError:
                self._master.mav.mission_item_int_send(
                    self._target_sysid,
                    self._target_compid,
                    seq,
                    item.frame,
                    item.command,
                    0,
                    1,
                    item.p1,
                    item.p2,
                    item.p3,
                    item.p4,
                    int(item.lat * 1e7),
                    int(item.lon * 1e7),
                    item.alt_m,
                )
            sent = max(sent, seq + 1)

        # The vehicle may re-request items right up to the ACK; only a MISSION-type
        # ACK ends the transfer (a fence/rally ACK on the same link must not).
        ack = None
        ack_deadline = time.monotonic() + 5.0
        while time.monotonic() < ack_deadline and self._running and self._master is not None:
            self._maybe_send_gcs_heartbeat()
            msg = self._read_while_waiting(("MISSION_ACK",), 0.5)
            if msg is None:
                continue
            mt = int(getattr(msg, "mission_type", 0) or 0)
            if mt != int(mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
                continue
            ack = msg
            break
        if ack is None:
            raise TimeoutError("mission upload timeout waiting ACK")
        ack_type = int(getattr(ack, "type", mavutil.mavlink.MAV_MISSION_ERROR))
        if ack_type != int(mavutil.mavlink.MAV_MISSION_ACCEPTED):
            raise RuntimeError(f"mission upload ACK type={ack_type}")
        # Remember the layout so mission progress can name the right waypoint.
        self._mission_plan = plan
        self._mission_waypoints = plan_signature(waypoints)
        self._mission_not_kept = ()
        self._mission_in_doubt = False
        self._own_upload_done_mono = time.monotonic()
        # The drone's "Flight plan received" for this upload may have come
        # already, while the upload ran. Then the next one is another station's.
        self._own_upload_echo_until = (
            0.0 if getattr(self, "_own_upload_echo_heard", False) else self._own_upload_done_mono + _OWN_UPLOAD_ECHO_S
        )
        self._last_mission_seq_reported = None
        self._legs().mission_changed()
        self.log_line.emit(f"Mission upload complete: {count} mission items")
        self.mission_uploaded.emit(len(waypoints))

    @staticmethod
    def _mission_item_row(itm, seq: int = 0) -> dict:
        """A MISSION_ITEM_INT or MISSION_ITEM as the row the mission reader works with."""
        if itm.get_type() == "MISSION_ITEM_INT":
            lat = float(getattr(itm, "x", 0)) / 1e7
            lon = float(getattr(itm, "y", 0)) / 1e7
        else:
            lat = float(getattr(itm, "x", 0.0))
            lon = float(getattr(itm, "y", 0.0))
        # command and params must survive: without them the home slot, the takeoff
        # item and every DO_CHANGE_SPEED (all at lat/lon 0,0) look like waypoints.
        return {
            "seq": int(getattr(itm, "seq", seq) or 0),
            "command": int(getattr(itm, "command", mavutil.mavlink.MAV_CMD_NAV_WAYPOINT) or 0),
            "frame": int(getattr(itm, "frame", 0) or 0),
            "lat": lat,
            "lon": lon,
            "alt_m": float(getattr(itm, "z", 20.0)),
            "p1": float(getattr(itm, "param1", 0.0) or 0.0),
            "p2": float(getattr(itm, "param2", 0.0) or 0.0),
            "p3": float(getattr(itm, "param3", 0.0) or 0.0),
            "p4": float(getattr(itm, "param4", 0.0) or 0.0),
        }

    def _read_mission_rows(self) -> list[dict]:
        """Read the whole mission from the drone, item by item.

        Raises TimeoutError when the drone stops answering.
        """
        try:
            self._master.mav.mission_request_list_send(
                self._target_sysid,
                self._target_compid,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        except TypeError:
            self._master.mav.mission_request_list_send(
                self._target_sysid,
                self._target_compid,
            )
        cnt_msg = self._read_while_waiting(("MISSION_COUNT",), 5.0)
        if cnt_msg is None:
            raise TimeoutError("mission download timeout waiting count")
        count = int(getattr(cnt_msg, "count", 0) or 0)
        items: list[dict] = []
        for seq in range(count):
            try:
                self._master.mav.mission_request_int_send(
                    self._target_sysid,
                    self._target_compid,
                    seq,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
            except TypeError:
                self._master.mav.mission_request_send(
                    self._target_sysid,
                    self._target_compid,
                    seq,
                )
            # Only the item asked for counts. VGCS also asks for single items
            # (the check of its plan against the drone), and a late answer to
            # one of those must not be taken for this one: the mission would
            # be read with an item twice and another one missing.
            itm = None
            for _attempt in range(4):
                got = self._read_while_waiting(("MISSION_ITEM_INT", "MISSION_ITEM"), 3.0)
                if got is None:
                    break
                if int(getattr(got, "mission_type", 0) or 0) != int(mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
                    continue
                if int(getattr(got, "seq", seq) or 0) != seq:
                    continue
                itm = got
                break
            if itm is None:
                raise TimeoutError(f"mission download timeout seq={seq}")
            items.append(self._mission_item_row(itm, seq))
        try:
            self._master.mav.mission_ack_send(
                self._target_sysid,
                self._target_compid,
                mavutil.mavlink.MAV_MISSION_ACCEPTED,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        except TypeError:
            self._master.mav.mission_ack_send(
                self._target_sysid,
                self._target_compid,
                mavutil.mavlink.MAV_MISSION_ACCEPTED,
            )
        return items

    def _mission_download(self) -> None:
        if self._master is None:
            self.error.emit("Mission download: link not ready")
            return
        self.log_line.emit("Mission download start")
        items = self._read_mission_rows()
        # Rebuild the seq -> waypoint mapping from what the vehicle actually holds, so
        # progress stays correct for a mission this GCS did not upload.
        self._mission_plan = self._plan_from_downloaded_items(items)
        # Which plan this mission is on the map, the window says once it has
        # read the items (set_mission_on_drone): it knows the drone's own
        # speed, which a mission without a speed item is flown at.
        self._mission_waypoints = None
        self._mission_not_kept = ()
        self._mission_in_doubt = False
        self._last_mission_seq_reported = None
        self._legs().mission_changed()
        self.log_line.emit(f"Mission download complete: {len(items)} mission items")
        self.mission_downloaded.emit(items)

    @staticmethod
    def _plan_from_downloaded_items(items: list[dict]) -> MissionPlan:
        """Map downloaded mission items onto operator waypoint numbers."""
        from vgcs.mission.mission_plan import MissionItem, parse_downloaded_mission

        plan = MissionPlan(items=[], waypoint_count=0)
        wps, end_action = parse_downloaded_mission(items)
        plan.waypoint_count = len(wps)
        plan.end_action = end_action
        wp_index = 0
        for row in items:
            if not isinstance(row, dict):
                continue
            seq = int(row.get("seq", 0) or 0)
            cmd = int(row.get("command", 0) or 0)
            lat = float(row.get("lat", 0.0) or 0.0)
            lon = float(row.get("lon", 0.0) or 0.0)
            positioned = abs(lat) > 1e-9 or abs(lon) > 1e-9
            is_wp = (
                seq != 0
                and positioned
                and cmd
                in (
                    int(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT),
                    int(mavutil.mavlink.MAV_CMD_NAV_SPLINE_WAYPOINT),
                    int(mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM),
                    int(mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS),
                    int(mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME),
                )
            )
            idx = wp_index if is_wp else None
            if is_wp:
                label = f"WP {wp_index + 1}"
                wp_index += 1
            elif seq == 0:
                label = "Home"
            elif cmd == int(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF):
                label = "Takeoff"
            elif cmd == int(mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED):
                label = "Speed change"
            elif cmd == int(mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH):
                label = "Return to launch"
            elif cmd == int(mavutil.mavlink.MAV_CMD_NAV_LAND):
                label = "Land"
            else:
                label = f"CMD {cmd}"
            # What the height is measured from. It is compared when an item is
            # read from the drone again (MissionPlan.same_item).
            try:
                frame = int(row.get("frame", mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT))
            except (TypeError, ValueError):
                frame = int(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
            plan.items.append(
                MissionItem(
                    seq=seq,
                    command=cmd,
                    lat=lat,
                    lon=lon,
                    alt_m=float(row.get("alt_m", 0.0) or 0.0),
                    # The values too: the speed of a DO_CHANGE_SPEED is what
                    # speed_for_seq reads.
                    p1=float(row.get("p1", 0.0) or 0.0),
                    p2=float(row.get("p2", 0.0) or 0.0),
                    p3=float(row.get("p3", 0.0) or 0.0),
                    p4=float(row.get("p4", 0.0) or 0.0),
                    frame=frame,
                    wp_index=idx,
                    label=label,
                )
            )
        return plan

    def _emit_mission_progress(self, seq: int, *, reached: bool, state: object = None) -> None:
        """Translate a raw MAVLink mission seq into an operator-facing waypoint."""
        plan = self._mission_plan
        try:
            s = int(seq)
        except (TypeError, ValueError):
            return
        # A mission VGCS does not know (sent from another ground station, or
        # flying before VGCS started) still runs. Saying so keeps Pause and
        # Resume on screen. 3 and 4: the drone reports it active or paused.
        unknown_but_running = plan is None and s > 0 and state in (3, 4)
        if not reached:
            # MISSION_CURRENT streams continuously; only report real changes.
            key = (s, unknown_but_running)
            if self._last_mission_seq_reported == key:
                return
            self._last_mission_seq_reported = key
        label = plan.label_for_seq(s) if plan is not None else ""
        if unknown_but_running and not reached:
            label = f"Mission item {s}"
        payload = {
            "seq": s,
            "wp_index": plan.waypoint_index_for_seq(s) if plan is not None else None,
            "waypoint_count": int(plan.waypoint_count) if plan is not None else 0,
            "label": label,
            "end_action": plan.end_action if plan is not None else "",
            "reached": bool(reached),
        }
        self.mission_progress.emit(payload)

    def _mode_change(self, mode_name: str) -> None:
        if self._master is None:
            self.mode_changed.emit(mode_name, False)
            self.error.emit("Mode change: link not ready")
            return
        if not mode_name:
            self.mode_changed.emit(mode_name, False)
            self.error.emit("Mode change: empty mode")
            return
        def done(ok: bool, detail: str) -> None:
            # The reason first, so whoever reacts to the result finds it already said.
            if ok:
                self.log_line.emit(f"Mode change confirmed: {detail}")
            else:
                self.error.emit(f"Mode change failed: {detail}")
            self.mode_changed.emit(mode_name, ok)

        self._request_mode(mode_name, done)

    # --- requests answered by the drone (vgcs/link/confirmations.py) -------

    def _request_mode(self, mode_name: str, on_done) -> None:
        """Ask for a mode. on_done(ok, detail) runs when the drone shows it, refuses it, or never answers.

        set_mode alone is fire and forget, and it is silent even for a mode
        name this firmware does not have (pymavlink prints "Unknown mode" and
        sends nothing). Both used to read as done.
        """
        try:
            mapping = self._master.mode_mapping() or {}
        except Exception:
            mapping = {}
        want = mapping.get(str(mode_name))
        if want is None:
            on_done(
                False,
                f"this drone has no mode {mode_name}" if mapping else "no heartbeat from the drone yet",
            )
            return
        old = getattr(self, "_mode_request", None)
        if old is not None and not old.done:
            # A newer request wins. The old one is not reported as failed,
            # since the operator moved on, not the drone.
            old.done = True
            self.log_line.emit(f"Mode change to {old.mode} replaced by {mode_name}")
        self._mode_request = ModeChange(mode_name, int(want), time.monotonic(), on_done)
        try:
            self._master.set_mode(mode_name)
        except Exception as e:
            self._mode_request.done = True
            self._mode_request = None
            on_done(False, f"could not send it: {e}")
            return
        self.log_line.emit(f"Mode change requested: {mode_name}")

    def _hear_mode(self, msg) -> None:
        """A heartbeat from the flight controller: does it show the mode asked for?"""
        request = getattr(self, "_mode_request", None)
        if request is None or msg.get_type() != "HEARTBEAT":
            return
        try:
            request.heard_mode(int(getattr(msg, "custom_mode", -1)))
        except (TypeError, ValueError):
            return
        self._drop_finished_mode_request()

    def _hear_mode_ack(self, msg) -> None:
        request = getattr(self, "_mode_request", None)
        if request is None:
            return
        try:
            command = int(getattr(msg, "command", -1))
            result = int(getattr(msg, "result", -1))
        except (TypeError, ValueError):
            return
        # pymavlink sends the mode change as DO_SET_MODE, and ArduPilot
        # answers that with an ack at once. The SET_MODE message id is
        # accepted too, for an autopilot that acks that message instead.
        if command in (int(mavutil.mavlink.MAVLINK_MSG_ID_SET_MODE), int(mavutil.mavlink.MAV_CMD_DO_SET_MODE)):
            request.heard_ack(result, time.monotonic())
            self._drop_finished_mode_request()

    def _drop_finished_mode_request(self) -> None:
        request = getattr(self, "_mode_request", None)
        if request is not None and request.done:
            self._mode_request = None

    def _hear_param_value(self, msg) -> None:
        if not self._is_primary_source(msg):
            return
        name = clean_name(getattr(msg, "param_id", ""))
        try:
            value = float(getattr(msg, "param_value", 0.0))
        except (TypeError, ValueError):
            return
        if not name:
            return
        self._param_writes.heard(name, value)
        self._param_reads.heard(name, value)

    def _write_params(self, values: dict[str, float], on_done) -> None:
        """Send settings. on_done({name: (ok, detail)}) runs once the drone echoed or refused each."""
        for name, value in self._param_writes.start(values, time.monotonic(), on_done):
            self._send_param_set(name, value)

    def _send_param_set(self, name: str, value: float) -> None:
        try:
            self._param_set_value(name, value)
        except Exception as e:
            # Not settled here: the next try goes out from _tick_confirmations,
            # and after the last one the write is reported as not confirmed.
            self.log_line.emit(f"Param set {name}: send failed ({e}), will try again")

    def _send_param_request(self, name: str) -> None:
        try:
            self._master.mav.param_request_read_send(
                self._target_sysid,
                self._target_compid,
                name.encode("ascii", "ignore"),
                -1,
            )
        except Exception as e:
            self.log_line.emit(f"Param read {name}: send failed ({e})")

    def _confirmations_open(self) -> bool:
        return bool(
            self._param_writes.pending()
            or self._param_reads.pending()
            or self._mode_request is not None
            or getattr(self, "_key_transfer", None) is not None
            or self._legs().open()
            or self._fence_job_open()
        )

    def _tick_confirmations(self) -> None:
        """Send again what got no answer, and settle what ran out of time."""
        if self._master is None:
            return
        now = time.monotonic()
        for name, value in self._param_writes.tick(now):
            self._send_param_set(name, value)
        for name in self._param_reads.tick(now):
            self._send_param_request(name)
        request = self._mode_request
        if request is not None:
            if request.tick(now):
                try:
                    self._master.set_mode(request.mode)
                    self.log_line.emit(f"Mode change to {request.mode}: no answer yet, asked again")
                except Exception:
                    pass
            self._drop_finished_mode_request()
        transfer = getattr(self, "_key_transfer", None)
        if transfer is not None:
            if transfer.tick(now):
                self._send_setup_signing(transfer.enable)
                self.log_line.emit("Signing: no sign from the drone yet, key sent again")
            if transfer.done:
                self._key_transfer = None
        reboot = getattr(self, "_reboot_request", None)
        if reboot is not None:
            reboot.tick(now)
            if reboot.done:
                self._reboot_request = None
        self._legs().tick(now)
        self._tick_fence(now)

    def _cancel_confirmations(self, reason: str) -> None:
        self._param_writes.cancel_all(reason)
        self._param_reads.cancel_all()
        request = self._mode_request
        self._mode_request = None
        if request is not None and not request.done:
            request.done = True
            request.on_done(False, reason)
        self._legs().cancel(reason)
        reboot = getattr(self, "_reboot_request", None)
        self._reboot_request = None
        if reboot is not None:
            reboot.give_up(reason)
        transfer = getattr(self, "_key_transfer", None)
        self._key_transfer = None
        if transfer is not None and not transfer.done:
            transfer.done = True
            transfer.on_done(False, reason)
        # After the settings above: a fence that was at its settings step has
        # reported through them.
        self._cancel_fence(reason)

    # --- MAVLink 2 command signing (M16, vgcs/link/signing.py) -------------

    def _set_signing_key(self, key: bytes | None, link_id: int = 1) -> None:
        self._signing_key = bytes(key) if key else None
        self._signing_link_id = max(1, min(255, int(link_id or 1)))
        self._signing_applied_mav = None
        self._signing_monitor.set_key(self._signing_key is not None)
        if self._signing_key is None and self._master is not None:
            try:
                self._master.disable_signing()
            except Exception:
                pass
            self.log_line.emit("Signing: off, VGCS no longer signs its commands")
        self._ensure_signing()
        self._report_signing(force=True)

    def _ensure_signing(self) -> None:
        """Sign with the key on the MAVLink object pymavlink uses right now."""
        key = getattr(self, "_signing_key", None)
        if key is None or self._master is None:
            return
        mav = getattr(self._master, "mav", None)
        if mav is None or mav is self._signing_applied_mav:
            return
        # Signing needs MAVLink 2. pymavlink switches to it on the drone's
        # first MAVLink 2 packet, and replaces its MAVLink object then.
        if str(getattr(self._master, "WIRE_PROTOCOL_VERSION", "")) != "2.0":
            return
        self._master.setup_signing(
            key,
            sign_outgoing=True,
            # Unsigned packets still come in (a gimbal, a radio, a drone without
            # the key): the monitor says what the drone does, nothing is hidden.
            allow_unsigned_callback=lambda _mav, _msg_id: True,
            link_id=self._signing_link_id,
        )
        self._signing_applied_mav = mav
        self.log_line.emit(f"Signing: VGCS signs its commands (key {fingerprint(key)})")

    def _hear_signature(self, msg) -> None:
        """A heartbeat from the flight controller: did it sign it, and with our key?

        Without a key too: a drone that signs ignores this laptop's commands, and that is
        said (client test 2026-10-22, laptop 2 without the key showed only "Off").
        """
        key_set = getattr(self, "_signing_key", None) is not None
        if str(getattr(self._master, "WIRE_PROTOCOL_VERSION", "2.0")) != "2.0":
            if key_set:
                self._signing_monitor.mavlink1()
                self._report_signing()
            return
        try:
            buf = msg.get_msgbuf()
            present = len(buf) > 2 and buf[0] == 0xFD and bool(buf[2] & 0x01)
        except Exception:
            present = False
        valid = bool(getattr(msg, "_signed", False))     # without a key the monitor goes by present alone
        changed = self._signing_monitor.note(present, valid)
        transfer = getattr(self, "_key_transfer", None)
        if transfer is not None:
            transfer.heard(self._signing_monitor.state)
            if transfer.done:
                self._key_transfer = None
        self._report_signing(force=changed)

    def _report_signing(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self._signing_last_report_mono < 2.0:
            return
        self._signing_last_report_mono = now
        state = self._signing_monitor.state
        key = getattr(self, "_signing_key", None)
        fp = fingerprint(key) if key else ""
        self._emit_telemetry_payload(
            "SIGNING",
            {"state": state, "text": state_text(state, fp), "level": state_level(state), "fingerprint": fp},
        )

    def _signing_to_drone(self, enable: bool) -> None:
        def done(ok: bool, detail: str) -> None:
            if ok:
                self.log_line.emit(f"Signing: {detail}")
            else:
                self.error.emit(f"Signing: {detail}")
            self.action_result.emit("signing", ok, detail)

        if self._master is None:
            done(False, "the link is not ready")
            return
        if getattr(self, "_signing_key", None) is None:
            done(False, "there is no key on this laptop: set a passphrase first")
            return
        if self._vehicle_armed:
            done(False, "the drone is armed. ArduPilot takes or removes a key only while disarmed")
            return
        self._ensure_signing()
        if self._signing_applied_mav is None:
            done(False, "no MAVLink 2 heartbeat from the drone yet (signing needs MAVLink 2)")
            return
        old = getattr(self, "_key_transfer", None)
        if old is not None:
            old.done = True
        self._key_transfer = KeyTransfer(enable, time.monotonic(), done)
        self._send_setup_signing(enable)
        # Already there (the drone signs with this key, or no longer signs).
        self._key_transfer.heard(self._signing_monitor.state)
        if self._key_transfer.done:
            self._key_transfer = None

    def _send_setup_signing(self, enable: bool) -> None:
        """SETUP_SIGNING: this laptop's key, or a zero key that switches the drone's signing off."""
        try:
            if enable:
                key = self._signing_key or bytes(32)
                stamp = max(timestamp_now(), int(getattr(self._master.mav.signing, "timestamp", 0) or 0))
            else:
                key, stamp = bytes(32), 0
            self._master.mav.setup_signing_send(self._target_sysid, self._target_compid, key, stamp)
        except Exception as e:
            self.log_line.emit(f"Signing: could not send the key ({e})")

    def _ensure_armable_mode_before_arm(self, prefer: tuple[str, ...] = ()) -> str | None:
        """Switch to a mode that can arm. Returns the mode that took, or None.

        ArduCopter rejects arming in AUTO, so a mode change is needed first.
        ``prefer`` goes in front of the usual list: a GCS takeoff wants GUIDED,
        which is not just about the takeoff working. ArduCopter skips the
        throttle-stick check when a GCS arms in GUIDED or AUTO, and applies it
        everywhere else. Arming in STABILIZE is why the crew had to hold the
        throttle down on the RC to take off from the ground station
        (2026-09-11), which rather defeats the point of a ground station.
        """
        if self._master is None:
            return None
        if self._vehicle_armed:
            # Already armed means it may be airborne. STABILIZE hands throttle back to the
            # (possibly absent) RC stick — never do that to a flying aircraft.
            self.log_line.emit("Pre-arm mode switch skipped: vehicle already armed")
            return None
        for mode in tuple(prefer) + ("STABILIZE", "ALT_HOLD", "LOITER"):
            try:
                self._master.set_mode(mode)
            except Exception:
                continue
            if self._wait_mode(mode):
                self.log_line.emit(f"Pre-arm: switched to {mode} (required to arm)")
                return mode
            self.log_line.emit(f"Pre-arm: {mode} did not take — trying the next mode")
        return None

    def _remember_prearm_reason(self, text: str) -> None:
        """Keep the vehicle's own PreArm line so a refusal can quote it.

        Reported 2026-09-11: the crew pressed Takeoff, got "the vehicle refused
        to arm - fix the pre-arm message it reported", and concluded the
        problem was that no propellers were fitted. The actual reason, "PreArm:
        GPS positions differ by 56.1m", had gone past in the console minutes
        earlier. Telling someone to go and read a message is not the same as
        showing it to them.
        """
        line = str(text or "").strip()
        # ArduPilot says "PreArm: ..." for the pre-arm checks and "Arm: ..."
        # for the ones run at the moment of arming, and it was the second kind
        # the crew actually hit: "Arm: Throttle too high", "Arm: Yaw (RC4) is
        # not neutral". Matching only the first left those unreported.
        low = line.lower()
        if not (low.startswith("prearm") or low.startswith("arm:")):
            return
        self._last_prearm_reason = line
        self._last_prearm_reason_mono = time.monotonic()

    def _arm_refusal_message(self) -> str:
        """Why the vehicle would not arm, in its own words where we have them."""
        reason = str(getattr(self, "_last_prearm_reason", "") or "").strip()
        seen_mono = float(getattr(self, "_last_prearm_reason_mono", 0.0) or 0.0)
        # A pre-arm line from ten minutes ago may already have been cleared, so
        # an old one is not presented as the cause of this refusal.
        fresh = reason and (time.monotonic() - seen_mono) <= _PREARM_REASON_MAX_AGE_S
        ack = self._arm_ack_text()
        if fresh:
            return (
                f"the vehicle refused to arm - {reason}. Fix that rather than "
                "forcing it into the air"
            )
        if ack:
            # No PreArm line, but the vehicle still answered the command, and
            # "denied" versus "temporarily rejected" is the whole difference
            # between a fault to fix and a moment to wait.
            return (
                f"the vehicle refused to arm - {ack}. Check the vehicle "
                "messages rather than forcing it into the air"
            )
        return (
            "the vehicle refused to arm and said nothing at all - check the link "
            "and the vehicle's pre-arm messages rather than forcing it into the air"
        )

    def _wait_vehicle_armed(self, timeout_s: float = 8.0) -> bool:
        """Wait for SAFETY_ARMED, listening to what the vehicle says meanwhile.

        This used to filter on HEARTBEAT alone. For the whole eight seconds of
        the wait, every STATUSTEXT and COMMAND_ACK the vehicle sent was
        consumed by the parser and dropped, and that is precisely the window in
        which ArduPilot explains why it will not arm.

        So the refusal reason was being destroyed by the code trying to report
        it (2026-09-11: "the vehicle refused to arm, and reported no pre-arm
        reason", on a vehicle that had certainly said one). The messages are
        handled here now, and forwarded on so the rest of the app still sees
        them.
        """
        return self._pump_link_until(
            lambda m: bool(
                getattr(m, "base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            ),
            timeout_s,
        )

    def _wait_vehicle_disarmed(self, timeout_s: float = 5.0) -> bool:
        """Wait for the vehicle to actually report the motors off."""
        return self._pump_link_until(
            lambda m: not bool(
                getattr(m, "base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            ),
            timeout_s,
        )

    def _disarm_refusal_message(self, since_mono: float | None = None) -> str:
        """Why the vehicle would not disarm, in its own words where we have them.

        The usual answer is that it still thinks it is flying: ArduPilot
        refuses a GCS disarm unless land_complete is set. That is a good
        refusal, and the operator needs to know it is why, not be told the
        command was sent and left to wonder.
        """
        reason = str(getattr(self, "_last_prearm_reason", "") or "").strip()
        seen = float(getattr(self, "_last_prearm_reason_mono", 0.0) or 0.0)
        if reason and (time.monotonic() - seen) <= _PREARM_REASON_MAX_AGE_S:
            return f"the vehicle refused to disarm - {reason}"
        # AP_Arming_Copter::disarm refuses a GCS disarm with a bare `return
        # false` when land_complete is not set: no STATUSTEXT, nothing but the
        # COMMAND_ACK. That ack is the only thing the vehicle actually said, so
        # it is worth repeating rather than guessing on its behalf.
        ack = self._arm_ack_text(since_mono)
        advice = (
            "ArduPilot refuses a disarm from the ground while it does not "
            "believe it has landed. Land first, then disarm"
        )
        if ack:
            return f"the vehicle refused to disarm - {ack}. {advice}"
        return (
            f"the vehicle would not disarm and said nothing at all - {advice}"
        )

    def _read_while_waiting(self, wanted: tuple[str, ...], timeout_s: float):
        """The next message of a type in ``wanted``, or None when ``timeout_s`` has passed.

        Everything else the drone sends meanwhile is handled as the main loop
        handles it (_handle_message): the position, the battery, the
        heartbeat, the drone's messages, settings answers. The waits used to
        read only their own answers, and pymavlink threw the rest away: during
        a mission upload or download the map and the battery stood still, and
        a settings read open at the same time lost its answers (2026-10-14).
        Messages of the mission protocol that a wait does not want are left
        alone, as before: they belong to a transfer the wait is not part of,
        or come late. VGCS's own heartbeat and the RTK corrections go out
        meanwhile, as from the main loop.
        """
        deadline = time.monotonic() + float(timeout_s)
        while self._running and self._master is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            self._maybe_send_gcs_heartbeat()
            self._send_pending_rtcm()
            self._send_pending_follow_speed()
            msg = self._master.recv_match(blocking=True, timeout=min(remaining, 0.35))
            if msg is None:
                continue
            msg_type = msg.get_type()
            if msg_type in wanted:
                return msg
            if not msg_type.startswith("MISSION_"):
                self._handle_message(msg)
        return None

    def _pump_link_until(self, predicate, timeout_s: float) -> bool:
        """Read from the link until ``predicate`` accepts a heartbeat, or time runs out.

        The waits for the arm, the disarm and a mode go through here, so that
        STATUSTEXT and COMMAND_ACK are handled rather than silently consumed. A
        wait with a narrower filter destroys exactly the messages that explain
        why the wait is failing, which is the bug this replaced.

        Everything else goes on as in the main loop (_read_while_waiting,
        2026-10-14). A take-off pressed right after connect waited up to eight
        seconds here for the arm, and the answers to the settings read at
        connect that came in that time were thrown away: in the window test
        on the simulator, FRAME_CLASS and SERVO9_FUNCTION were reported "not
        on this drone".
        """
        if self._master is None:
            return False
        deadline = time.monotonic() + float(timeout_s)
        while self._running and self._master is not None and time.monotonic() < deadline:
            self._maybe_send_gcs_heartbeat()
            msg = self._read_while_waiting(("HEARTBEAT", "STATUSTEXT", "COMMAND_ACK"), 0.35)
            if msg is None:
                continue
            # The flight controller, not merely its system id. A gimbal (154),
            # a companion (191) and a telemetry radio (68) all heartbeat on the
            # vehicle's own system with base_mode 0, which reads as "disarmed"
            # — so filtering on the system alone made _wait_vehicle_disarmed
            # return true off a peripheral's heartbeat within milliseconds and
            # report a flying, armed aircraft as disarmed (2026-09-14: "using
            # DisArm Button i'm not able to DisArm Drone", three times, each
            # answered "Disarmed" while the header still read ARMED).
            if not self._is_primary_source(msg):
                continue
            msg_type = msg.get_type()
            if msg_type == "STATUSTEXT":
                self._handle_statustext(msg)
                continue
            if msg_type == "COMMAND_ACK":
                self._remember_arm_ack(msg)
                self._hear_mode_ack(msg)
                self._hear_command_ack(msg)
                continue
            self._hear_mode(msg)
            self._remember_heartbeat_state(msg)
            if predicate(msg):
                return True
        return False

    def _remember_heartbeat_state(self, msg) -> None:
        """Keep the mode and armed state current while a wait reads the heartbeats.

        Only the main loop used to record them. A refused take-off switches to
        GUIDED inside such a wait, so the remembered mode stayed the one before,
        the "put the mode back" step compared that with itself, did nothing,
        and left the drone in GUIDED (simulator test, 2026-10-07).
        """
        if msg.get_type() != "HEARTBEAT":
            return
        try:
            self._remember_vehicle_mode(str(mavutil.mode_string_v10(msg) or ""))
        except Exception:
            pass
        try:
            self._vehicle_armed = bool(
                int(getattr(msg, "base_mode", 0) or 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
        except (TypeError, ValueError):
            pass

    def _remember_vehicle_mode(self, mode_text: str) -> None:
        """Keep the mode the vehicle reports, so a failed takeoff can restore it.

        A blank is ignored rather than stored: pymavlink returns one when it
        cannot decode the mode, and forgetting where the aircraft was is worse
        than keeping a slightly old answer.
        """
        name = str(mode_text or "").strip()
        if name:
            self._vehicle_mode_name = name
            # A return to AUTO is where ArduCopter forgets the mission's speed.
            self._legs().heard_mode(name)

    def _current_mode_name(self) -> str | None:
        """The mode the vehicle last reported, by name."""
        name = str(getattr(self, "_vehicle_mode_name", "") or "").strip()
        return name or None

    def _restore_mode_after_failed_takeoff(self, mode: str | None) -> None:
        """Put the aircraft back in the mode it was in before a takeoff that did not happen.

        Leaving it in GUIDED after a refusal is a trap. GUIDED declines arming
        from the transmitter unless its AllowArmingFromTX option is set, so the
        crew's habit of arming on the sticks silently stopped working the
        moment a takeoff failed (2026-09-11: "Arm: Guided mode not armable",
        which was their RC, not us).

        Never done while armed. The vehicle may be airborne, and a mode change
        under it is not something to do on the way out of an error path.
        """
        if not mode or bool(getattr(self, "_vehicle_armed", False)):
            return
        if self._current_mode_name() == mode:
            return
        try:
            self._master.set_mode(mode)
        except Exception:
            return
        self.log_line.emit(f"Takeoff did not happen — mode put back to {mode}")

    def _wait_mode(self, mode: str, timeout_s: float = _MODE_CONFIRM_TIMEOUT_S) -> bool:
        """Confirm the vehicle really entered a mode.

        set_mode is fire and forget. Believing it means arming in a mode the
        vehicle never took, and the takeoff that follows is then sent into
        whatever mode it is actually in.
        """
        try:
            mapping = self._master.mode_mapping() or {}
            want = mapping.get(str(mode))
        except Exception:
            want = None
        if want is None:
            # Nothing to compare against on this firmware; give it a moment and
            # take the mode change on trust rather than refusing to fly at all.
            time.sleep(0.15)
            return True
        return self._pump_link_until(
            lambda m: int(getattr(m, "custom_mode", -1)) == int(want), timeout_s
        )

    def _handle_statustext(self, msg) -> None:
        """Keep a pre-arm line and pass the text on to the rest of the app."""
        text = str(getattr(msg, "text", "") or "").strip()
        self._remember_prearm_reason(text)
        low = text.lower()
        if low.startswith("flight plan received"):
            self._hear_flight_plan_received()
        elif low.startswith("auto mission changed"):
            self._hear_mission_changed_in_flight()
        request = getattr(self, "_mode_request", None)
        if request is not None:
            request.heard_text(text)
            self._drop_finished_mode_request()
        transfer = getattr(self, "_key_transfer", None)
        if transfer is not None:
            transfer.heard_text(text)
            if transfer.done:
                self._key_transfer = None
        self._hear_fence_text(text)
        self._emit_telemetry_payload(
            "STATUSTEXT",
            {
                "severity": int(getattr(msg, "severity", 0) or 0),
                "text": text,
            },
        )

    def _remember_arm_ack(self, msg) -> None:
        """Record how the vehicle answered the arm command.

        Nothing in this class read a COMMAND_ACK before. The vehicle answers
        every arm request with a result code, and that code is the difference
        between "the checks failed" and "it is busy, try again", which the
        operator otherwise has to guess at.
        """
        try:
            command = int(getattr(msg, "command", -1))
        except (TypeError, ValueError):
            return
        if command != int(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM):
            return
        try:
            result = int(getattr(msg, "result", -1))
        except (TypeError, ValueError):
            return
        self._last_arm_ack_result = result
        self._last_arm_ack_mono = time.monotonic()

    def _arm_ack_text(self, since_mono: float | None = None) -> str:
        """The vehicle's answer to the arm command, in words, or empty.

        ``since_mono`` is when the command being reported on was sent. Arm and
        disarm share one MAVLink command, so they share one stored ack, and a
        refusal explained with the ack from the *previous* request reads as
        "refused to disarm - the command was accepted". Anything older than the
        request is therefore not an answer to it.
        """
        result = getattr(self, "_last_arm_ack_result", None)
        seen = float(getattr(self, "_last_arm_ack_mono", 0.0) or 0.0)
        if result is None:
            return ""
        if (time.monotonic() - seen) > _PREARM_REASON_MAX_AGE_S:
            return ""
        if since_mono is not None and seen < float(since_mono):
            return ""
        return _ARM_ACK_RESULTS.get(int(result), f"vehicle answered result {int(result)}")

    def _drone_still_holds_the_downloaded_mission(self) -> bool:
        """Before "start it as it is on the drone": read the mission again and compare.

        The operator starts what the map shows since the Download. Another
        ground station can have replaced the mission in the meantime, and the
        drone tells only the sender (simulator, 2026-10-08). So nothing is
        started unless every item is still the one VGCS read.
        """
        plan = self._mission_plan
        if plan is None:
            self.action_result.emit("mission_start", False, "the mission on this drone is not known")
            self.action_result.emit(
                "mission", False,
                "Not started: VGCS does not know the mission on this drone any more. Press Download in Plan Flight",
            )
            return False
        try:
            rows = self._read_mission_rows()
        except Exception as e:
            self.action_result.emit("mission_start", False, f"the mission could not be read again ({e})")
            self.action_result.emit(
                "mission", False,
                f"Not started: VGCS could not read the mission from the drone to check it ({e}). Try again",
            )
            return False
        different = plan.what_differs(rows)
        if different:
            self.action_result.emit("mission_start", False, "the mission on the drone changed since the Download")
            self._mission_plan_lost(
                f"Not started: the mission on the drone changed since the Download ({different}). "
                "Press Download in Plan Flight"
            )
            return False
        self.log_line.emit(
            f"Mission start: the drone still holds the downloaded mission ({len(rows)} items read and compared)"
        )
        return True

    def _mission_start(self, as_it_is: bool = False) -> None:
        if self._master is None:
            self.action_result.emit("mission_start", False, "Link not ready")
            self.error.emit("Mission start: link not ready")
            return
        try:
            self._sync_link_targets()
            if as_it_is and not self._drone_still_holds_the_downloaded_mission():
                self.error.emit("Mission start: not started, the mission on the drone could not be confirmed")
                return
            if not as_it_is and getattr(self, "_mission_in_doubt", False):
                # Start Mission queues the upload and this start behind it.
                self.action_result.emit("mission_start", False, "the mission upload before it failed")
                self.action_result.emit(
                    "mission", False,
                    "Not started: the mission upload failed. The drone may hold no mission, or only a part of it. "
                    "Upload it again",
                )
                self.error.emit("Mission start: not started, the mission upload before it failed")
                return
            if self._vehicle_armed:
                self.log_line.emit("Mission start: vehicle already armed — skipping arm step")
            else:
                self._ensure_armable_mode_before_arm()
                self._send_command_long(
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    p1=1.0,
                )
                if not self._wait_vehicle_armed():
                    if not _force_arm_allowed():
                        raise RuntimeError(self._arm_refusal_message())
                    self.log_line.emit(
                        f"Mission start: FORCE ARM ({_FORCE_ARM_ENV} is set) - "
                        "every pre-arm check is being bypassed"
                    )
                    self._send_command_long(
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        p1=1.0,
                        p2=_ARM_FORCE_MAGIC,
                    )
                    if not self._wait_vehicle_armed(6.0):
                        raise TimeoutError("arm timeout (still disarmed after arm command)")
            # Start at first *stored* nav command (seq 1); seq 0 is home-only in ArduPilot.
            self._master.mav.mission_set_current_send(
                self._target_sysid,
                self._target_compid,
                1,
            )
            def done(ok: bool, detail: str) -> None:
                if ok:
                    self.action_result.emit("mission_start", True, "AUTO mission started")
                    self.log_line.emit("Mission start: the drone is in AUTO")
                else:
                    self.action_result.emit("mission_start", False, detail)
                    self.error.emit(f"Mission start failed: {detail}")

            self._request_mode("AUTO", done)
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_MISSION_START,
                p1=0.0,
                p2=0.0,
            )
            self.log_line.emit("Mission start command sent (AUTO)")
        except Exception as e:
            self.action_result.emit("mission_start", False, str(e))
            self.error.emit(f"Mission start failed: {e}")

    def _mission_pause(self) -> None:
        """Stop and hold mid-mission. BRAKE stops fastest; LOITER is the fallback.

        ArduCopter remembers the mission item it was on, so switching back to AUTO
        (see :meth:`_mission_resume`) continues from where it paused.
        """
        if self._master is None:
            self.action_result.emit("mission_pause", False, "Link not ready")
            return
        self._sync_link_targets()
        # The next hold mode is tried only when the drone has refused the one
        # before. set_mode never raises for a refusal, so the old loop always
        # stopped at BRAKE and reported it, taken or not.
        holds = ["BRAKE", "LOITER", "POSHOLD"]
        refusals: list[str] = []

        def try_next() -> None:
            mode = holds.pop(0)

            def done(ok: bool, detail: str) -> None:
                if ok:
                    self.action_result.emit("mission_pause", True, f"{mode}, holding position")
                    self.log_line.emit(f"Mission paused: the drone is in {mode}")
                    return
                refusals.append(detail)
                if holds:
                    try_next()
                    return
                self.action_result.emit("mission_pause", False, "No hold mode taken: " + "; ".join(refusals))
                self.error.emit("Mission pause failed: " + "; ".join(refusals))

            self._request_mode(mode, done)

        try_next()

    def _mission_resume(self) -> None:
        """Back to AUTO, continuing from the vehicle's current mission item."""
        if self._master is None:
            self.action_result.emit("mission_resume", False, "Link not ready")
            return
        self._sync_link_targets()

        def done(ok: bool, detail: str) -> None:
            if ok:
                self.action_result.emit("mission_resume", True, "AUTO resumed")
                self.log_line.emit("Mission resumed: the drone is in AUTO")
            else:
                self.action_result.emit("mission_resume", False, detail)
                self.error.emit(f"Mission resume failed: {detail}")

        # No mission_set_current here: that would restart the mission. AUTO alone
        # resumes at the item the vehicle was on when it was paused.
        self._request_mode("AUTO", done)
        try:
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_MISSION_START,
                p1=0.0,
                p2=0.0,
            )
        except Exception as e:
            self.log_line.emit(f"Mission resume: MISSION_START not sent ({e})")

    def _mission_set_current_wp(self, wp_index: int) -> None:
        """Fly to a 0-based operator waypoint now, translating through the plan layout.

        Reported once the drone's MISSION_CURRENT shows that item. It used to
        be reported as "Jumped" the moment the message was sent, and the drone
        kept the speed of the leg before (see vgcs/link/mission_speed.py).
        """
        if self._master is None:
            self.action_result.emit("mission_set_current_wp", False, "Link not ready")
            return
        self._sync_link_targets()

        def done(ok: bool, text: str) -> None:
            if not ok:
                self.error.emit(f"Mission jump failed: {text}")
            self.action_result.emit("mission_set_current_wp", bool(ok), text)

        self._legs().jump(int(wp_index), time.monotonic(), done)

    # --- the planned speed of each leg (vgcs/link/mission_speed.py) ---------

    def _legs(self) -> LegSpeed:
        legs = getattr(self, "_leg_speed", None)
        if legs is None:
            legs = self._leg_speed = LegSpeed(
                send_speed=self._send_speed_command,
                send_jump=self._send_mission_set_current,
                ask_item=self._send_mission_item_request,
                say=lambda text: self.log_line.emit(text),
                tell=lambda ok, text: self.action_result.emit("mission_speed", bool(ok), text),
                get_plan=lambda: self._mission_plan,
                is_armed=lambda: bool(getattr(self, "_vehicle_armed", False)),
                plan_lost=self._mission_plan_lost,
            )
            # The mode may be known already (this is made on first use).
            legs.heard_mode(str(getattr(self, "_vehicle_mode_name", "") or ""))
        return legs

    def _send_mission_set_current(self, seq: int) -> None:
        self._master.mav.mission_set_current_send(
            self._target_sysid,
            self._target_compid,
            int(seq),
        )

    def _send_speed_command(self, speed_mps: float) -> None:
        # The same values as the mission's own speed item: 1 = ground speed,
        # -1 = leave the throttle alone.
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=1.0,
            p2=float(speed_mps),
            p3=-1.0,
        )

    def _send_mission_item_request(self, seq: int) -> None:
        """Ask the drone for one mission item. It answers at once, with no list request before."""
        try:
            self._master.mav.mission_request_int_send(
                self._target_sysid,
                self._target_compid,
                int(seq),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        except TypeError:
            self._master.mav.mission_request_int_send(
                self._target_sysid,
                self._target_compid,
                int(seq),
            )

    def _is_mission_answer_for_us(self, msg) -> bool:
        """From the flight controller, about the mission (not the fence or the rally points), and sent to this station."""
        if not self._is_primary_source(msg):
            return False
        if int(getattr(msg, "mission_type", 0) or 0) != int(mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
            return False
        # Where several stations share one link, the answers to the others are heard too.
        target = int(getattr(msg, "target_system", 0) or 0)
        mine = getattr(getattr(self._master, "mav", None), "srcSystem", None)
        return target == 0 or mine is None or int(mine) == target

    def _hear_mission_item(self, msg) -> None:
        """One mission item outside a download: an answer to the check of the plan against the drone."""
        legs = getattr(self, "_leg_speed", None)
        if legs is None or not legs.reading() or not self._is_mission_answer_for_us(msg):
            return
        row = self._mission_item_row(msg)
        legs.heard_item(row["seq"], row, time.monotonic())

    def _hear_mission_ack(self, msg) -> None:
        """A MISSION_ACK outside an upload or a download.

        While items are asked for, an error means the drone does not give one:
        it has no such item, or a ground station is sending it a mission.
        """
        legs = getattr(self, "_leg_speed", None)
        if legs is None or not legs.reading() or not self._is_mission_answer_for_us(msg):
            return
        result = int(getattr(msg, "type", 0) or 0)
        if result != int(mavutil.mavlink.MAV_MISSION_ACCEPTED):
            legs.heard_item_refused(result, time.monotonic())

    def _hear_command_ack(self, msg) -> None:
        """The flight controller's answer to a command sent from here."""
        if not self._is_primary_source(msg):
            return
        try:
            command = int(getattr(msg, "command", -1))
            result = int(getattr(msg, "result", -1))
        except (TypeError, ValueError):
            return
        self._legs().heard_ack(command, result, time.monotonic())
        reboot = getattr(self, "_reboot_request", None)
        if reboot is not None:
            reboot.heard_ack(command, result)

    def _hear_flight_plan_received(self) -> None:
        """ "Flight plan received": the drone has taken a new mission.

        Right after an upload from here, that is ours. At any other time
        another ground station sent it, and the plan VGCS holds is no longer
        the drone's: its speeds and waypoint numbers must not be used.

        The drone says this only on the link the mission came in on
        (simulator, 2026-10-08). So it is heard here for another station's
        mission only where both stations share one link. For every other case
        the plan is checked against the drone before it is used
        (vgcs/link/mission_speed.py).
        """
        if getattr(self, "_own_upload_in_progress", False):
            # Said while the upload from here runs: the answer to it.
            self._own_upload_echo_heard = True
            return
        until = float(getattr(self, "_own_upload_echo_until", 0.0) or 0.0)
        if until and time.monotonic() < until:
            # The answer to our own upload. Only one: the next is someone else's.
            self._own_upload_echo_until = 0.0
            return
        if self._mission_plan is None:
            return
        self._mission_plan_lost("Another ground station sent the drone a new mission. Press Download in Plan Flight")

    def _hear_mission_changed_in_flight(self) -> None:
        """ "Auto mission changed, restarted command": the waypoints ahead of a flying drone were replaced.

        The drone says this on every link (simulator, 2026-10-08), unlike
        "Flight plan received". For some seconds after an upload from here it
        is about our own mission. At any other time another ground station
        changed what the drone flies, and the plan VGCS holds is no longer the
        drone's.

        Only a drone in AUTO says it. A mission replaced while it holds or
        stands on the ground gives no word at all, so the plan is also checked
        against the drone before it is used (vgcs/link/mission_speed.py).
        """
        if getattr(self, "_own_upload_in_progress", False):
            return            # said for each item of the upload from here
        done = float(getattr(self, "_own_upload_done_mono", 0.0) or 0.0)
        if done and time.monotonic() - done < _OWN_UPLOAD_CHANGE_S:
            return
        if self._mission_plan is None:
            return
        self._mission_plan_lost(
            "Another ground station changed the mission while the drone was flying it. "
            "Press Download in Plan Flight"
        )

    def _mission_plan_lost(self, text: str) -> None:
        """The mission on the drone is no longer the one VGCS knows."""
        self._mission_plan = None
        self._mission_waypoints = None
        self._mission_not_kept = ()
        self._last_mission_seq_reported = None
        self._legs().mission_changed()
        self.log_line.emit(f"Mission: {text}")
        self.action_result.emit("mission", False, text)

    def mission_on_drone(self) -> tuple | None:
        """The waypoints of the mission VGCS knows this drone holds (plan_signature), or None.

        Read from the window's thread: the value is replaced whole, never changed in place.
        """
        return getattr(self, "_mission_waypoints", None)

    def mission_not_kept(self) -> tuple:
        """What the mission on the drone has and the plan on the map cannot hold, one line each.

        Empty after an upload from here: then the drone holds exactly the plan.
        """
        return tuple(getattr(self, "_mission_not_kept", ()) or ())

    def set_mission_on_drone(self, signature, not_kept=()) -> None:
        """After a download: the plan the window made of it, and what that plan could not hold.

        Called from the window's thread. Both values are replaced whole.
        """
        self._mission_waypoints = None if signature is None else tuple(signature)
        self._mission_not_kept = tuple(str(line) for line in (not_kept or ()))

    def _arm_disarm(self, arm: bool) -> None:
        if self._master is None:
            self.action_result.emit("arm", False, "Link not ready")
            self.error.emit("Arm: link not ready")
            return
        self._sync_link_targets()
        try:
            if arm:
                self._ensure_armable_mode_before_arm()
            sent_at = time.monotonic()
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1.0 if arm else 0.0,
            )
            if arm:
                self.action_result.emit("arm", True, "ARM sent")
                self.log_line.emit("Arm command sent")
                return
            # Checked rather than assumed. ArduPilot refuses a GCS disarm while
            # it believes it is flying, and says so; reporting "DISARM sent" as
            # a success would leave the operator thinking the motors are off.
            if self._wait_vehicle_disarmed():
                self.action_result.emit("arm", True, "Disarmed")
                self.log_line.emit("Disarmed")
                return
            why = self._disarm_refusal_message(sent_at)
            self.action_result.emit("arm", False, why)
            self.error.emit(f"Disarm failed: {why}")
        except Exception as e:
            self.action_result.emit("arm", False, str(e))
            self.error.emit(f"Arm failed: {e}")

    def _emergency_motor_stop(self) -> None:
        """
        Emergency motor stop for runaway situations.

        Uses MAV_CMD_COMPONENT_ARM_DISARM with ArduPilot's force override (param2=21196)
        to disarm immediately even in-air.
        """
        if self._master is None:
            self.action_result.emit("emergency_stop", False, "Link not ready")
            self.error.emit("Emergency stop: link not ready")
            return
        self._sync_link_targets()
        try:
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=0.0,
                p2=21196.0,
            )
            self.action_result.emit("emergency_stop", True, "FORCED DISARM sent (motor stop)")
            self.log_line.emit("Emergency motor stop: forced DISARM sent (param2=21196)")
        except Exception as e:
            self.action_result.emit("emergency_stop", False, str(e))
            self.error.emit(f"Emergency stop failed: {e}")

    def _motor_test(self, cfg: dict) -> None:
        """Send MAV_CMD_DO_MOTOR_TEST for a single motor.

        Refuses on an aircraft that was armed before the run started. A motor
        test on an armed vehicle either does nothing or fights the flight
        controller for the output, and neither is something to find out about
        with a propeller turning.

        That check is deliberately made once per run and not per motor: during a
        test ArduPilot arms the outputs itself, so from the second motor onward
        the armed flag is reporting our own command back to us.
        """
        if self._master is None:
            self.action_result.emit("motor_test", False, "Link not ready")
            return
        now = time.monotonic()
        # Only the first motor of a run is judged on the armed flag. After that
        # the flag is describing our own test, not the operator's aircraft.
        in_sequence = (
            not bool(cfg.get("sequence_start", True))
            and now <= float(getattr(self, "_motor_test_window_until", 0.0) or 0.0)
        )
        if not in_sequence and bool(getattr(self, "_vehicle_armed", False)):
            self._motor_test_window_until = 0.0
            self.action_result.emit(
                "motor_test", False, "Refused: vehicle is armed — disarm before testing motors"
            )
            return
        motor = max(1, int(cfg.get("motor", 1) or 1))
        throttle = max(0.0, min(_MOTOR_TEST_MAX_THROTTLE_PCT, float(cfg.get("throttle_pct", 5.0))))
        duration = max(0.5, min(_MOTOR_TEST_MAX_DURATION_S, float(cfg.get("duration_s", 2.0))))
        self._sync_link_targets()
        try:
            m = mavutil.mavlink
            self._send_command_long(
                m.MAV_CMD_DO_MOTOR_TEST,
                p1=float(motor),          # motor instance, 1-based
                p2=0.0,                   # throttle type: 0 = percent
                p3=float(throttle),
                p4=float(duration),
                p5=0.0,                   # motor count: 0 = this motor only
                p6=2.0,                   # test order: 2 = board/output order
            )
            # Hold the sequence open past this motor, so the next one is not
            # refused on the armed state this command is about to cause.
            self._motor_test_window_until = now + duration + _MOTOR_TEST_SEQUENCE_SLACK_S
            self.action_result.emit(
                "motor_test", True, f"motor {motor} at {throttle:.0f}% for {duration:.0f}s"
            )
        except Exception as e:
            self.action_result.emit("motor_test", False, str(e))

    def _reboot(self) -> None:
        """Restart the flight controller (obstacle settings page, A7, 2026-10-27).

        Sent once, never again on no answer: ArduPilot answers before it
        restarts, and a second command could restart the drone again once it is
        back. Refused here while armed, and ArduPilot refuses it then too
        (GCS_Common.cpp ``handle_preflight_reboot``).
        """
        if self._master is None:
            self.action_result.emit("reboot", False, "Link not ready")
            return
        if bool(getattr(self, "_vehicle_armed", False)):
            self.action_result.emit("reboot", False, "Refused: the drone is armed. It restarts on the ground only")
            return
        if getattr(self, "_reboot_request", None) is not None:
            self.action_result.emit("reboot", False, "A restart is already asked for, the drone has not answered yet")
            return

        def done(ok: bool, detail: str) -> None:
            if ok:
                self.action_result.emit("reboot", True, "The drone restarts now")
                self.log_line.emit("Restart: the drone accepted it")
            else:
                self.action_result.emit("reboot", False, detail)
                self.error.emit(f"Restart failed: {detail}")

        command = int(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN)
        self._sync_link_targets()
        try:
            self._send_command_long(command, p1=1.0)     # 1: restart the autopilot
        except Exception as e:
            self.action_result.emit("reboot", False, str(e))
            return
        self._reboot_request = CommandAck(command, time.monotonic(), done, resend_s=3.0, tries=1)

    def _send_command_long(
        self,
        command: int,
        *,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
    ) -> None:
        if self._master is None:
            raise RuntimeError("Link not ready")
        self._master.mav.command_long_send(
            self._target_sysid,
            self._target_compid,
            command,
            0,
            p1,
            p2,
            p3,
            p4,
            p5,
            p6,
            p7,
        )

    def _send_nav_takeoff(self, altitude_m: float) -> None:
        alt = max(1.0, float(altitude_m))
        self._sync_link_targets()
        self._send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=alt,
        )

    def _takeoff(self, altitude_m: float) -> None:
        """Bare NAV_TAKEOFF. The vehicle must already be armed and in GUIDED.

        No command result is read back anywhere in this class, so this cannot
        report whether the aircraft accepted it. It used to say "Target alt
        20.0 m" as a success, which reads as "it is climbing" when the usual
        outcome from a disarmed vehicle in LOITER is a silent rejection.
        Operator-facing takeoff goes through _auto_takeoff, which arms and then
        confirms the vehicle really is armed before committing.
        """
        alt = max(1.0, float(altitude_m))
        try:
            self._send_nav_takeoff(alt)
            self.action_result.emit(
                "takeoff",
                True,
                f"NAV_TAKEOFF {alt:.1f} m sent (needs the vehicle armed and in GUIDED)",
            )
            self.log_line.emit(
                f"NAV_TAKEOFF sent: alt={alt:.1f}m - not confirmed by the vehicle"
            )
        except Exception as e:
            self.action_result.emit("takeoff", False, str(e))
            self.error.emit(f"Takeoff failed: {e}")

    def _send_nav_land(self) -> None:
        self._sync_link_targets()
        self._send_command_long(mavutil.mavlink.MAV_CMD_NAV_LAND)

    def _land(self) -> None:
        try:
            self._send_nav_land()
            self.action_result.emit("land", True, "Landing command sent")
            self.log_line.emit("Land command sent")
        except Exception as e:
            self.action_result.emit("land", False, str(e))
            self.error.emit(f"Land failed: {e}")

    def _auto_takeoff(self, altitude_m: float) -> None:
        if self._master is None:
            self.action_result.emit("auto_takeoff", False, "Link not ready")
            self.error.emit("Auto takeoff: link not ready")
            return
        # Noted before anything is changed, so a refusal can undo the mode
        # switch instead of leaving the aircraft somewhere the operator did not
        # put it.
        mode_before = self._current_mode_name()
        try:
            self._sync_link_targets()
            # GUIDED, for two reasons. NAV_TAKEOFF is only accepted in GUIDED
            # or AUTO, so arming anywhere else gives an aircraft that arms and
            # then sits there. And ArduCopter skips the throttle-stick check
            # when a GCS arms in GUIDED, which is what let the crew take off
            # without holding the throttle down on the RC.
            mode = self._ensure_armable_mode_before_arm(prefer=("GUIDED",))
            if mode != "GUIDED":
                raise RuntimeError(
                    "could not enter GUIDED, which takeoff needs (it usually "
                    f"means no GPS position yet){'' if mode is None else f'; stayed in {mode}'}"
                )
            self._send_command_long(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1.0,
            )
            if not self._wait_vehicle_armed():
                if not _force_arm_allowed():
                    raise RuntimeError(self._arm_refusal_message())
                self.log_line.emit(
                    f"Auto takeoff: FORCE ARM ({_FORCE_ARM_ENV} is set) - "
                    "every pre-arm check is being bypassed"
                )
                self._send_command_long(
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    p1=1.0,
                    p2=_ARM_FORCE_MAGIC,
                )
                if not self._wait_vehicle_armed(6.0):
                    raise TimeoutError("arm timeout (still disarmed after arm command)")
            alt = max(1.0, float(altitude_m))
            self._send_nav_takeoff(alt)
            self.action_result.emit("auto_takeoff", True, f"Armed + takeoff {alt:.1f} m")
            self.log_line.emit(f"Auto takeoff: armed + NAV_TAKEOFF {alt:.1f} m")
        except Exception as e:
            self._restore_mode_after_failed_takeoff(mode_before)
            self.action_result.emit("auto_takeoff", False, str(e))
            self.error.emit(f"Auto takeoff failed: {e}")

    def _auto_land(self) -> None:
        if self._master is None:
            self.action_result.emit("auto_land", False, "Link not ready")
            self.error.emit("Auto land: link not ready")
            return
        self._sync_link_targets()

        def done(ok: bool, detail: str) -> None:
            if ok:
                self.action_result.emit("auto_land", True, "LAND mode engaged")
                self.log_line.emit("Auto land: the drone is in LAND")
                return
            self.log_line.emit(f"Auto land: {detail}; sending NAV_LAND")
            try:
                self._send_nav_land()
            except Exception as e2:
                self.action_result.emit("auto_land", False, f"{detail}. NAV_LAND failed too: {e2}")
                self.error.emit(f"Auto land failed: {detail}; NAV_LAND: {e2}")
                return
            # Not reported as landing: nothing has shown that it is. The mode
            # display tells the operator whether NAV_LAND did what LAND did not.
            self.action_result.emit("auto_land", False, f"{detail}. NAV_LAND sent instead, watch the mode")

        self._request_mode("LAND", done)

    def _param_set_value(self, name: str, value: float) -> None:
        if self._master is None:
            raise RuntimeError("Link not ready")
        self._master.mav.param_set_send(
            self._target_sysid,
            self._target_compid,
            name.encode("ascii", "ignore")[:16],
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )

    def _params_fetch(self, names: list[str]) -> None:
        if self._master is None:
            self.error.emit("Params fetch: link not ready")
            return
        # Answered from the main loop. This used to wait up to a second per
        # name with a PARAM_VALUE filter, and everything else the drone sent
        # meanwhile (position, heartbeat, its messages) was thrown away.

        def done(values: dict, missing: list) -> None:
            self.params_snapshot.emit(values)
            self.log_line.emit(
                f"Param fetch complete: {len(values)} values"
                + (f"; not on this drone: {', '.join(missing)}" if missing else "")
            )

        for name in self._param_reads.start(list(names), time.monotonic(), done):
            self._send_param_request(name)

    def _param_set(self, name: str, value: float) -> None:
        param = clean_name(name)
        if not param:
            self.param_set_result.emit(name, False, "Empty param name")
            return
        if self._master is None:
            self.param_set_result.emit(param, False, "Link not ready")
            return

        def done(results: dict) -> None:
            ok, detail = results.get(param, (False, "no answer"))
            # detail is the value the drone echoed when ok: the window reads it
            # back as a number.
            self.param_set_result.emit(param, ok, detail)
            if ok:
                self.log_line.emit(f"Param set: {param}={detail} (the drone confirmed it)")
            else:
                self.error.emit(f"Param set failed: {param}: {detail}")

        self._write_params({param: float(value)}, done)
