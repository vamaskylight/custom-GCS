from __future__ import annotations

import os
import queue
import re
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

from vgcs.skydroid import c20_camera
from vgcs.skydroid.command_map import (
    ZOOM_MODEL_C20_PORT,
    ZOOM_MODEL_DZM_STEP,
    ZOOM_MODEL_LENS_PULSE,
    SkydroidCommandProfile,
    get_profile,
)
from vgcs.skydroid.protocol import (
    build_c13_zoom_step_frames,
    build_dzm_home_frames,
    build_dzm_lens_select,
    build_dzm_query,
    build_dzm_step_frames,
    build_gac_query,
    build_gimbal_speed,
    build_got_target,
    build_lens_zoom,
    build_slr_query,
    build_slr_trigger,
    build_sum_track,
    build_top_frame,
    build_zoom_command_burst,
    decode_slr_distance_m,
    extract_attitude_deg,
    parse_slr_distance_from_payload,
    slr_raw_hex,
    parse_top_frame,
    set_g_class_upper_header,
    set_slr_max_range_m,
    _LRF_FRAME_H,
    _LRF_FRAME_W,
)
from vgcs.skydroid.transport import TopTcpTransport, TopUdpTransport, append_top_log

# PROTOCAL.doc: TOP UDP port 5000; lens/system also on 9003 on some C13 builds.
_C13_PROBE_PORTS = (5000, 9003, 19856)
_ZOOM_EXTRA_PORTS = (9003, 19853)

# LRF lock: SLR reads along laser boresight — wait for tracker slew before accepting range.
_LRF_LOCK_MIN_WAIT_S = 0.1
_LRF_LOCK_MAX_WAIT_S = 8.0
_LRF_LOCK_POLL_S = 0.1
_LRF_BASELINE_EPS_M = 1.5
_LRF_STABLE_EPS_M = 0.35
_LRF_MOVED_MIN_M = 2.0
_LRF_GIMBAL_SLR_MIN_M = 0.5
_LRF_GIMBAL_ACCEPT_MIN_DEG = 1.5
_LRF_GIMBAL_SLR_SETTLE_S = 0.5
_LRF_GIMBAL_SLR_SETTLE_ALIGN_OK_S = 0.35
_LRF_CONVERGE_SAMPLES = 2
_LRF_CONVERGE_SAMPLES_ALIGNED = 1
_LRF_FAST_LOCK_OFFSET_DEG = 1.5
_LRF_REFINE_SAMPLES = 3
_LRF_REFINE_HOLD_S = 0.75
_LRF_REFINE_EXTEND_S = 1.0
_LRF_CLIMB_EPS_M = 0.35
_LRF_SETTLE_WINDOW = 8
_LRF_SETTLE_MIN_DRIFT_M = 2.0
_LRF_POST_MOVE_MIN_WAIT_S = 0.1
_LRF_POST_MOVE_SETTLE_S = 0.2
_LRF_POST_ALIGN_SLR_SETTLE_S = 0.45
_LRF_GOT_RESEND_INTERVAL_S = 2.0
_LRF_BASELINE_RETRIES = 8
_LRF_BASELINE_GAP_S = 0.2
_LRF_POST_GOT_WAIT_S = 0.1
_LRF_SLR_SHOT_SETTLE_S = 0.12
_LRF_GAM_APPROACH_DPS = 20.0
_LRF_GAM_SETTLE_S = 2.0
_LRF_GAM_AIM_TOL_DEG = 2.5
_LRF_GAM_WAIT_S = 4.5
_LRF_GIMBAL_MOVE_MIN_DEG = 0.35
# C13 companion visible-light HFOV/VFOV. Skydroid's datasheet lists 77.4/48.8
# deg at 1x, but these values are load-bearing for real field-log regression
# tests (tests/test_skydroid_protocol.py — verified click-on-boresight checks
# against actual hardware sessions, e.g. 2026-06-27) that fail by hairline
# margins (~0.01-0.03 normalized) if switched to the datasheet number. That
# means 83.4/46.9 is very likely an empirical/as-built calibration already
# validated against real hardware, not an arbitrary guess — do NOT change this
# to the nominal datasheet value without re-validating the whole DOOAF/LRF
# alignment pipeline against fresh field data first.
_C13_AIM_FOV_H_DEG = 83.4
_C13_AIM_FOV_V_DEG = 46.9
# The FOV the aim math below actually uses. These two names are read directly
# at ~25 call sites here (many of them @staticmethods with no camera instance)
# and imported by lrf_mixin / facade_plane / _dooaf_correction, so a camera with
# a different lens is supported by REBINDING them when its adapter is created
# (apply_profile_optics) rather than by threading a parameter through trusted,
# field-validated LRF/DOOAF code. One camera is connected at a time, and
# C12/C13 profiles always rebind to the C13 values above - i.e. no change.
_LRF_FOV_H_DEG = _C13_AIM_FOV_H_DEG
_LRF_FOV_V_DEG = _C13_AIM_FOV_V_DEG


def thermal_lens_of(profile: SkydroidCommandProfile | None) -> tuple[float, float] | None:
    """The thermal camera's lens (hfov, vfov) of ``profile``, or None when it has none that makes sense."""
    try:
        h = float(getattr(profile, "thermal_fov_h_deg", None))
        v = float(getattr(profile, "thermal_fov_v_deg", None))
    except (TypeError, ValueError):
        return None
    if 1.0 < h < 179.0 and 1.0 < v < 179.0:
        return h, v
    return None


def apply_profile_optics(profile: SkydroidCommandProfile | None, *, thermal: bool = False) -> tuple[float, float]:
    """Point the aim math at ``profile``'s lens; returns the (hfov, vfov) applied.

    Only profiles that opt in with ``aim_fov_from_profile`` move the numbers.
    Anything else - including None or a nonsense FOV - restores C13's, so a
    C14 Pro session can never leave its lens behind for the next C13 one.

    ``thermal``: the picture on the screen is the thermal camera's, so its lens
    counts, when the profile has one (thermal_lens_of).
    """
    global _LRF_FOV_H_DEG, _LRF_FOV_V_DEG
    hfov, vfov = _C13_AIM_FOV_H_DEG, _C13_AIM_FOV_V_DEG
    if profile is not None and bool(getattr(profile, "aim_fov_from_profile", False)):
        try:
            ph = float(profile.fov_h_deg)
            pv = float(profile.fov_v_deg)
        except (TypeError, ValueError, AttributeError):
            ph = pv = 0.0
        if 1.0 < ph < 179.0 and 1.0 < pv < 179.0:
            hfov, vfov = ph, pv
    lens = thermal_lens_of(profile) if thermal else None
    if lens is not None:
        hfov, vfov = lens
    _LRF_FOV_H_DEG, _LRF_FOV_V_DEG = hfov, vfov
    # The other two pieces of per-camera module state ride along, so one call
    # fully (re)configures the protocol layer for whichever camera is connected.
    set_slr_max_range_m(getattr(profile, "laser_max_m", None) if profile is not None else None)
    set_g_class_upper_header(bool(getattr(profile, "g_frames_upper_header", False)))
    return hfov, vfov


# DZM-step cameras (C14 Pro): how the zoom-step readback is paced. The read
# shares one UDP socket with the 5 Hz attitude push and every gimbal command,
# so it is short, infrequent, and backs off hard if the camera never answers.
_DZM_POLL_INTERVAL_S = 2.0
_DZM_POLL_BACKOFF_S = 15.0
_DZM_POLL_BACKOFF_AFTER = 5
_DZM_POLL_TIMEOUT_S = 0.25
_DZM_POLL_AFTER_CMD_S = 0.35
# A reported step older than this no longer vouches for where the zoom is.
_DZM_STEP_FRESH_S = 10.0
# A TCP camera (the V20) that takes the connection but has not answered for this long gets a
# notice on the screen (row B35): it serves one controller at a time. A camera that answers
# does so within half a second (its own poll pace), so this leaves no doubt.
_HELD_NOTICE_S = 6.0
# Lens-pulse cameras (the C20, task AN): the lens stops this long after the last zoom click (as a
# tap in the app; VGCS's zoom buttons do not repeat while held), and "1x" zooms out this long before
# the lens counts as wide open (it does not say).
_LENS_ZOOM_PULSE_S = 0.55
_LENS_HOME_S = 8.0
# The C20's camera port (row B10): "1x" zooms out until it says 1x, at most this long (its 22x
# lens's travel is not measured); its zoom is asked this long after a stop, this often during
# "1x", and this often otherwise (it can be zoomed by Skydroid's own app too).
_C20_HOME_S = 30.0
_C20_ASK_AFTER_STOP_S = 0.35
_C20_HOME_ASK_S = 0.25
_C20_ASK_EVERY_S = 2.0
# A photo or record command on its camera port (row B26): the log says its answer after this long.
_C20_CAPTURE_WAIT_S = 3.0
_LRF_REPOINT_AFTER_S = 4.0
_LRF_GIMBAL_SLEW_SPEED_DPS = 2.0
_LRF_GIMBAL_HOLD_REFRESH_S = 0.08
_LRF_GIMBAL_AXIS_MAX_S = 1.15
_LRF_GIMBAL_SLEW_SCALE = 0.90
_LRF_C13_INVERT_GSY = True
_LRF_C13_INVERT_GSP = False
_LRF_C13_NEGATE_IMAGE_YAW = True
_LRF_ALIGN_MIN_OFFSET_DEG = 0.35
_LRF_ALIGN_SPEED_DPS = 3.5
_LRF_ALIGN_BULK_MIN_DEG = 4.0
_LRF_ALIGN_BULK_SPEED_DPS = 4.5
_LRF_ALIGN_MAX_ITERS = 16
_LRF_ALIGN_TOL_DEG = 2.5
_LRF_ALIGN_YAW_TOL_DEG = 0.75
_LRF_ALIGN_PITCH_TOL_DEG = 0.75
_LRF_ALIGN_SNAP_MIN_DEG = 0.35
_LRF_ALIGN_GAP_PITCH_MIN_DEG = 3.0
_LRF_ALIGN_GAP_YAW_MIN_DEG = 3.0
_LRF_ALIGN_MAX_TOTAL_DEG = 45.0
_LRF_ALIGN_MAX_TOTAL_CAP_DEG = 55.0
_LRF_HOLD_MAX_CLICK_OFFSET_DEG = 4.0
_LRF_HOLD_MIN_PIXEL_MOVE_PX = 48
_LRF_LOCK_GIMBAL_DRIFT_MAX_DEG = 10.0
_LRF_LOCK_GIMBAL_DRIFT_ALIGN_OK_EXTRA_DEG = 6.0
_LRF_LOCK_GIMBAL_DRIFT_ALIGN_OK_PITCH_STABLE_DEG = 1.5
_LRF_LOCK_GIMBAL_DRIFT_HARD_CAP_DEG = 25.0
_LRF_PRELOCK_SAMPLES = 1
_LRF_LIVE_POLL_SAMPLES = 3
_LRF_SLR_QUERY_RETRIES = 3
_LRF_SLR_DEST_LASER = "E"
_LRF_SLR_DEST_SYSTEM = "D"
_LRF_SLR_DIVERGE_WARN_M = 2.0
_LRF_SLR_JUMP_RATIO_MAX = 2.5
_LRF_SLR_JUMP_MIN_M = 12.0
# Two shots fired at one aim count as the same range within this part of it.
_LRF_SHOTS_AGREE_FRACTION = 0.05
_LRF_NEAR_FIELD_SUSPICIOUS_MAX_M = 12.0
_LRF_BORESIGHT_TOL_U = 0.016
_LRF_BORESIGHT_TOL_V = 0.018
# Final LRF lock / DOOAF pick — click world point must be this close to frame centre.
_LRF_BORESIGHT_LOCK_TOL_U = 0.016
_LRF_BORESIGHT_LOCK_TOL_V = 0.018
_LRF_BORESIGHT_NEAR_LOCK_U = 0.055
# C13 LRF uses GOT mark-only (no SUM) so gimbal does not slew on observation picks.
_LRF_GOT_MARK_ONLY = True
_LRF_ALIGN_STEEP_PITCH_DEG = 12.0
_LRF_ALIGN_BORESIGHT_YAW_DEG = 4.5
_LRF_ALIGN_BORESIGHT_COMBINED_DEG = 5.0
_LRF_ALIGN_MAX_GAY_RETRIES = 2
_LRF_GIMBAL_OVERSHOOT_FACTOR = 1.45
_LRF_GIMBAL_SLEW_SETTLE_S = 0.32
_LRF_MAX_REPOINTS = 0
_PROBE_TIMEOUT_S = 0.12

# Motion commands: no UDP reply wait (C13 often has no timely ACK for GSY/GSP/GSM).
_MOTION_COMMANDS = frozenset(
    {
        "GSY",
        "GSP",
        "GSM",
        "GAY",
        "GAP",
        "GAM",
        "PTZ",
        "PT_UP",
        "PT_DOWN",
        "PT_LEFT",
        "PT_RIGHT",
        "PT_CENTER",
        "PT_STOP",
        "PTZ_UP",
        "PTZ_DOWN",
        "PTZ_LEFT",
        "PTZ_RIGHT",
        "PTZ_CENTER",
        "PTZ_STOP",
        "ZMC",
        "FCC",
        "GSY_GSP_SPLIT",
    }
)


def _m14_split_axis_speed_enabled() -> bool:
    """On by default — field-CONFIRMED on 2026-07-17 (see m13-track-state
    memory / project history): GSM (combined yaw+pitch speed) reliably
    dropped/ignored the yaw component on the client's C12 unit while pitch
    responded normally, in the same session, same command cadence — yaw
    telemetry stayed frozen at ~0° through 20+ ticks pinned at the 40dps
    ceiling in both directions under GSM, then moved 50+ real degrees and
    converged/held a stable centered lock under split GSY+GSP. Manual
    gimbal control only ever moves one axis at a time anyway (separate
    mouse buttons), so GSY/GSP individually were always the field-proven
    path — GSM combined was the one that was never validated, and turned
    out to be the bug. Set VGCS_M14_SPLIT_AXIS_SPEED=0 to force the old
    combined-GSM behavior back on, if ever needed for comparison/rollback.
    """
    raw = str(os.environ.get("VGCS_M14_SPLIT_AXIS_SPEED", "1") or "1").strip().lower()
    return raw in ("1", "true", "yes", "on")


@dataclass(frozen=True)
class GimbalStatus:
    yaw_deg: float | None = None
    pitch_deg: float | None = None
    supported: bool = False
    updated_mono: float = 0.0
    # Which way yaw_deg counts. False: a turn to the RIGHT of the vehicle's
    # nose is positive (clockwise seen from above). True: a turn to the LEFT is
    # positive, which is how the Skydroid C12 and C13 report it (GAC).
    #
    # yaw_deg itself stays the camera's own number: the aiming and the mark
    # overlay work with that. Whoever turns it into a direction on the map has
    # to look here (vgcs/observe/geo_reference.py). Until 2026-10-08 the lat
    # long math took the C13's number as right-positive, and every point
    # measured with the camera turned to a side was mirrored about the nose line.
    yaw_left_positive: bool = False


class SkydroidTopUdpAdapter:
    def __init__(
        self,
        *,
        host: str = "",
        hosts: list[str] | None = None,
        port: int = 5000,
        timeout_s: float = 0.25,
        retries: int = 1,
        rate_limit_hz: float = 25.0,
        log_path: str = "",
        profile_id: str = "c13_default",
    ) -> None:
        merged: list[str] = []
        for h in [str(host or "").strip(), *(hosts or [])]:
            if h and h not in merged:
                merged.append(h)
        if not merged:
            merged.append("192.168.144.108")
        self._hosts = merged
        self._active_host = merged[0]
        self._profile: SkydroidCommandProfile = get_profile(profile_id)
        # TOP over TCP for a camera that takes it on TCP only (the C20), else UDP.
        transport_cls = TopTcpTransport if self._profile.transport == "tcp" else TopUdpTransport
        self._transport = transport_cls(
            self._active_host,
            port,
            timeout_s=timeout_s,
            retries=retries,
            log_path=log_path,
        )
        self._queue: queue.Queue[tuple[list[str], dict[str, object], bool]] = queue.Queue(maxsize=128)
        self._status = GimbalStatus()
        self._status_lock = threading.Lock()
        self._profile_id = str(profile_id or "c13_default")
        fov_h, fov_v = apply_profile_optics(self._profile)
        # The picture on the screen is the day camera's until the window says
        # otherwise (set_picture_thermal).
        self._picture_thermal = False
        if self._profile.aim_fov_from_profile:
            try:
                print(
                    f"[VGCS:skydroid] profile={self._profile.profile_id} aim optics "
                    f"hfov={fov_h:.1f} vfov={fov_v:.1f} "
                    f"laser_max={float(self._profile.laser_max_m):.0f} m "
                    f"zoom_model={self._profile.zoom_model}"
                )
            except Exception:
                pass
        # DZM-step zoom state (C14 Pro); inert for C12/C13.
        self._zoom_lock = threading.Lock()
        self._zoom_step_reported: int | None = None
        self._zoom_step_reported_mono: float = 0.0
        self._zoom_cmd_net_steps: int = 0
        self._zoom_poll_due_mono: float = 0.0
        self._zoom_poll_failures: int = 0
        self._zoom_block_logged: str = ""
        # Lens-pulse zoom (the C20, task AN): the stop after the last click, the end of a "1x" run,
        # and whether the lens is known to be at 1x (only after such a run: it does not say).
        self._lens_stop_timer: threading.Timer | None = None
        self._lens_at_one = False
        self._lens_homing = False  # a "1x" run is under way
        # Zoom-in clicks not zoomed out again since the last "1x" run: the zoom rail's count. Without
        # it the rail kept a level of its own and dropped a "-" at its floor, the lens still zoomed in.
        self._lens_clicks = 0
        # The C20's camera port (row B10, vgcs/skydroid/c20_camera.py), opened by start(). A zoom it
        # said before its last click or "1x" no longer says where it is.
        self._c20_port: c20_camera.C20CameraPort | None = None
        self._c20_moved_mono = 0.0
        self._c20_ask_due_mono = 0.0
        # The V20's torch (row B27): as it was last told, off at the start (it says nothing back).
        self._torch_on = False
        port_i = int(port)
        if port_i != 5000 and self._one_address():
            # A TCP camera (the V20) is asked at this one port, and no other port is tried. The line
            # below said the probe used 5000 while every command went to 4977 (row B31, 2026-11-06).
            print(
                f"[VGCS:skydroid] configured TOP TCP port {port_i} is not 5000, the V20's gimbal port: "
                f"every gimbal command goes to {self._active_host}:{port_i}, and no other port is tried"
            )
        elif port_i not in _C13_PROBE_PORTS:
            try:
                print(
                    f"[VGCS:skydroid] configured TOP UDP port {port_i} is not PROTOCAL "
                    f"default 5000 — background probe will use 192.168.144.108:5000"
                )
            except Exception:
                pass
        self._running = False
        self._worker: threading.Thread | None = None
        self._status_poller: threading.Thread | None = None
        self._probe_thread: threading.Thread | None = None
        self._probe_finished = threading.Event()
        self._probe_finished.set()
        self._gaa_enabled = False
        self._gaa_connection = 0  # the TCP connection GAA was asked on (a new one forgets it)
        self._held_since_mono = 0.0  # when the log said "does not answer this PC" (row B35), else 0
        self._min_dt = 1.0 / max(1.0, float(rate_limit_hz))
        self._last_send_mono = 0.0
        self._laser_range_m: float | None = None
        self._laser_range_mono: float = 0.0
        self._last_slr_poll_mono: float = 0.0
        # Where the laser last answered (host, port, class), and when a shot
        # fired by VGCS last gave a range. A lock confirms its range with a
        # shot fired at its own aim (_lock_range_from_a_fired_shot).
        self._slr_answered_on: tuple[str, int, str] | None = None
        self._slr_fired_ok_mono: float = 0.0
        self._lrf_locked = False
        self._lrf_armed = False
        self._lrf_lock_x = 0
        self._lrf_lock_y = 0
        self._lrf_locked_distance_m: float | None = None
        self._visual_track_active = False
        self._visual_track_lock_att: tuple[float, float] | None = None
        self._visual_track_start_mono: float = 0.0
        self._m13_track_start_lock = threading.Lock()
        self._active_port = int(port)
        self._transport.set_datagram_handler(self._maybe_update_status)

    def active_endpoint(self) -> tuple[str, int, str]:
        return (str(self._active_host), int(self._active_port), str(self._profile_id))

    def get_laser_range_m(self, *, max_age_s: float = 4.0) -> float | None:
        """C13 SLR metres — locked value, or latest live read while LRF is armed."""
        with self._status_lock:
            if self._lrf_locked:
                dist = self._lrf_locked_distance_m
            elif self._lrf_armed:
                dist = self._laser_range_m
            else:
                return None
            ts = float(self._laser_range_mono or 0.0)
        if dist is None or ts <= 0.0:
            return None
        if time.monotonic() - ts > max(0.5, float(max_age_s)):
            return None
        return float(dist)

    def set_lrf_armed(self, armed: bool) -> None:
        with self._status_lock:
            self._lrf_armed = bool(armed)
            if not self._lrf_armed and not self._lrf_locked:
                self._laser_range_m = None
                self._laser_range_mono = 0.0

    def is_lrf_armed(self) -> bool:
        with self._status_lock:
            return bool(self._lrf_armed)

    def poll_live_slr(self, *, log: bool = False) -> float | None:
        """Fresh multi-shot SLR while armed (no lock); updates cached live readout."""
        if not self.gimbal_telemetry_ok():
            return None
        with self._status_lock:
            if self._lrf_locked:
                return self._lrf_locked_distance_m
            if not self._lrf_armed:
                return None
        samples: list[float] = []
        for i in range(int(_LRF_LIVE_POLL_SAMPLES)):
            reading = self._query_slr_distance_m(log=log and i == 0, fresh=True)
            if reading is not None:
                samples.append(float(reading))
            if i + 1 < int(_LRF_LIVE_POLL_SAMPLES):
                time.sleep(0.1)
        if not samples:
            return None
        value = float(self._slr_median(samples))
        with self._status_lock:
            if not self._lrf_locked:
                self._laser_range_m = value
                self._laser_range_mono = time.monotonic()
        return value

    def _read_slr_prelock_median(self) -> float | None:
        """Several fresh SLR shots before lock — reduces single-shot error."""
        with self._status_lock:
            cached = self._laser_range_m
            age = (
                time.monotonic() - float(self._laser_range_mono)
                if float(self._laser_range_mono or 0.0) > 0.0
                else 999.0
            )
        if cached is not None and age < 0.45:
            return float(cached)

        samples: list[float] = []
        n = int(_LRF_PRELOCK_SAMPLES)
        for i in range(n):
            reading = self._query_slr_distance_m(log=i == 0, fresh=True)
            if reading is not None:
                samples.append(float(reading))
            if i + 1 < n:
                time.sleep(0.08)
        if not samples:
            return None
        if len(samples) >= 5:
            med = float(self._slr_trimmed_median(samples, trim=1))
        else:
            med = float(self._slr_median(samples))
        spread = max(samples) - min(samples)
        if len(samples) >= 2 and spread > 0.5:
            print(
                f"[VGCS:lrf] pre-lock spread {spread:.1f} m "
                f"samples={[round(s, 1) for s in samples]} median={med:.1f} m"
            )
        return med

    def is_lrf_locked(self) -> bool:
        with self._status_lock:
            return bool(self._lrf_locked)

    def is_visual_track_active(self) -> bool:
        with self._status_lock:
            return bool(self._visual_track_active)

    def m13_track_start_in_progress(self) -> bool:
        return bool(self._m13_track_start_lock.locked())

    def _m13_pre_slew_enabled(self) -> bool:
        return str(os.environ.get("VGCS_M13_PRE_SLEW", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        )

    def _m13_should_center_before_track(self, dyaw: float, dpitch: float) -> bool:
        """Center gimbal on click before GOT+SUM (C13 follow needs target near boresight)."""
        if str(os.environ.get("VGCS_M13_NO_CENTER", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return False
        if self._m13_pre_slew_enabled():
            return True
        return self._expected_offset_deg(dyaw, dpitch) >= 1.5

    def _m13_sum_confirm_only(self, *, log: bool = False) -> None:
        confirm = build_sum_track(confirm=True)
        self._transport.send_and_receive(
            confirm, expect_reply=False, log=bool(log), timeout_s=0.06
        )

    def refresh_visual_track_keepalive(self) -> None:
        """Re-send SUM confirm so C13 firmware keeps visual follow alive."""
        if not self.is_visual_track_active():
            return
        try:
            self._ensure_active_transport()
            self._m13_sum_confirm_only(log=False)
        except Exception:
            pass

    def _m13_arm_visual_track_at_pixel(
        self,
        x_px: int,
        y_px: int,
        att_now: tuple[float, float] | None,
        *,
        fw: int,
        fh: int,
        got_x: int | None = None,
        got_y: int | None = None,
    ) -> bool:
        """GOT + SUM confirm — C13 firmware tracks and follows."""
        gx = int(got_x if got_x is not None else x_px)
        gy = int(got_y if got_y is not None else y_px)
        try:
            if self.is_visual_track_active():
                stop = build_sum_track(confirm=False)
                self._transport.send_and_receive(
                    stop, expect_reply=False, log=False, timeout_s=0.06
                )
                time.sleep(0.05)
            got = build_got_target(gx, gy, frame_w=fw, frame_h=fh)
            self._transport.send_and_receive(
                got, expect_reply=False, log=True, timeout_s=0.06
            )
            time.sleep(0.08)
            self._m13_sum_confirm_only(log=True)
            with self._status_lock:
                self._visual_track_active = True
                self._visual_track_lock_att = att_now
                self._visual_track_start_mono = time.monotonic()
            print(
                f"[VGCS:m13] visual track armed GOT=({gx},{gy}) "
                f"click=({x_px},{y_px}) att={att_now}"
            )
            return True
        except Exception as exc:
            print(f"[VGCS:m13] visual track arm failed: {exc}")
            with self._status_lock:
                self._visual_track_active = False
                self._visual_track_lock_att = None
            return False

    def _m13_slew_gimbal_to_click(
        self,
        x_px: int,
        y_px: int,
        att_now: tuple[float, float] | None,
    ) -> tuple[tuple[float, float] | None, bool]:
        """Fast slew for M13 — bulk GAY/GAP + GSY/GSP bursts (not full LRF align loop)."""
        if att_now is None:
            att_now = self._read_gimbal_attitude_deg()
        if att_now is None:
            print("[VGCS:m13] slew skipped — no GAC attitude")
            return None, False
        att_start = att_now
        dyaw, dpitch = self._pixel_boresight_offset_deg(x_px, y_px)
        need = self._expected_offset_deg(dyaw, dpitch)
        if need < 0.25:
            return att_start, True
        yaw_tgt = self._gimbal_yaw_target_deg(float(att_start[0]), float(dyaw))
        pitch_tgt = self._gimbal_pitch_target_deg(float(att_start[1]), float(dpitch))
        print(
            f"[VGCS:m13] fast slew px=({x_px},{y_px}) att={att_start} "
            f"-> ({yaw_tgt:.1f},{pitch_tgt:.1f}) offset=({dyaw:.1f}°,{dpitch:.1f}°)"
        )
        att_work: tuple[float, float] = att_start
        if need >= float(_LRF_ALIGN_BULK_MIN_DEG):
            att_work = self._align_bulk_goto(
                float(yaw_tgt), float(pitch_tgt), att_work, spd=8.0
            )
        self._drop_pending_motion_commands()
        att_after = self._slew_gimbal_open_loop_offset(
            float(dyaw), float(dpitch), att_work, speed_dps=5.0
        )
        self._m13_gimbal_stop_light()
        att_final = att_after or att_work
        click_u, click_v = self._click_uv_from_px(x_px, y_px)
        bore_ok, u_chk, v_chk = self._verify_click_on_boresight(
            click_u,
            click_v,
            att_start,
            att_final,
            dpitch_image=float(dpitch),
            dyaw_image=float(dyaw),
        )
        u_tol, v_tol = self._boresight_tol_for_click(
            float(dpitch), dyaw_image=float(dyaw)
        )
        ok = bool(bore_ok) or (
            abs(float(u_chk) - 0.5) <= float(u_tol) * 2.5
            and abs(float(v_chk) - 0.5) <= float(v_tol) * 2.5
        )
        move = self._gimbal_total_move_deg(att_start, att_final)
        print(
            f"[VGCS:m13] fast slew done att={att_start}->{att_final} "
            f"move={move:.1f}° verify=({u_chk:.3f},{v_chk:.3f}) ok={ok}"
        )
        return att_final, bool(ok)

    def _m13_gimbal_stop_light(self) -> None:
        """Brief GSM stop after M13 slew — avoid long stop bursts that stall C13 RTSP."""
        self._ensure_active_transport()
        stop = build_gimbal_speed(0.0, 0.0)
        for _ in range(2):
            try:
                self._transport.send_and_receive(
                    stop, expect_reply=False, log=False, timeout_s=0.04
                )
            except Exception:
                pass
            time.sleep(0.04)

    def start_visual_track_at_norm(
        self,
        u: float,
        v: float,
        *,
        frame_w: int = _LRF_FRAME_W,
        frame_h: int = _LRF_FRAME_H,
    ) -> bool:
        """M13 — slew gimbal to click, then GOT + SUM confirm for firmware follow."""
        if not self._m13_track_start_lock.acquire(blocking=False):
            print("[VGCS:m13] track start skipped — another track lock in progress")
            return False
        try:
            return self._start_visual_track_at_norm_locked(
                u, v, frame_w=frame_w, frame_h=frame_h
            )
        finally:
            self._m13_track_start_lock.release()

    def _start_visual_track_at_norm_locked(
        self,
        u: float,
        v: float,
        *,
        frame_w: int = _LRF_FRAME_W,
        frame_h: int = _LRF_FRAME_H,
    ) -> bool:
        """M13 track body — caller must hold ``_m13_track_start_lock``."""
        if not self.gimbal_telemetry_ok():
            print("[VGCS:m13] track skipped — no gimbal telemetry (GAC)")
            return False
        fw = max(1, int(frame_w))
        fh = max(1, int(frame_h))
        u_in, v_in = float(u), float(v)
        if self._lrf_flip_x():
            u, v = self.normalize_lrf_click_uv(u_in, v_in)
        else:
            u, v = u_in, v_in
        x_px = max(0, min(fw, int(round(max(0.0, min(1.0, float(u))) * fw))))
        y_px = max(0, min(fh, int(round(max(0.0, min(1.0, float(v))) * fh))))
        self._ensure_active_transport()
        att_now = self._read_gimbal_attitude_deg()
        dyaw, dpitch = self._pixel_boresight_offset_deg(x_px, y_px, fw=fw, fh=fh)
        center_first = self._m13_should_center_before_track(dyaw, dpitch)
        print(
            f"[VGCS:m13] track start px=({x_px},{y_px}) "
            f"click=({u_in:.3f},{v_in:.3f}) frame=({u:.3f},{v:.3f}) "
            f"att={att_now} offset=({dyaw:.1f}°,{dpitch:.1f}°) "
            f"center_first={center_first}"
        )
        got_x = x_px
        got_y = y_px
        if center_first and (abs(dyaw) >= 0.2 or abs(dpitch) >= 0.2):
            yaw_tgt = self._gimbal_yaw_target_deg(float(att_now[0]), float(dyaw))
            pitch_tgt = self._gimbal_pitch_target_deg(float(att_now[1]), float(dpitch))
            att_after, aim_ok = self._m13_slew_gimbal_to_click(x_px, y_px, att_now)
            if aim_ok:
                att_now = att_after or att_now
                got_x = fw // 2
                got_y = fh // 2
                print(
                    f"[VGCS:m13] centered on target — GOT will use boresight "
                    f"({got_x},{got_y})"
                )
            else:
                att_now = att_after or att_now
                got_x, got_y = self._m13_residual_pixel(
                    yaw_tgt, pitch_tgt, att_now, fw=fw, fh=fh
                )
                print(
                    "[VGCS:m13] center slew incomplete — re-aiming GOT at "
                    f"estimated pixel ({got_x},{got_y}) after partial slew "
                    f"(was click pixel ({x_px},{y_px}))"
                )
            time.sleep(0.06)
        return self._m13_arm_visual_track_at_pixel(
            x_px,
            y_px,
            att_now,
            fw=fw,
            fh=fh,
            got_x=got_x,
            got_y=got_y,
        )

    def stop_visual_track(self) -> None:
        """M13 — SUM stop (does not clear LRF lock state)."""
        active_port = int(self._transport._port)
        try:
            stop = build_sum_track(confirm=False)
            self._transport.send_and_receive(
                stop, expect_reply=False, log=True, timeout_s=0.08
            )
        except Exception:
            pass
        finally:
            self._transport._port = active_port
        with self._status_lock:
            self._visual_track_active = False
            self._visual_track_lock_att = None

    def query_slr_distance_m(self, *, log: bool = False, fresh: bool = True) -> float | None:
        """Fresh SLR read for M13 coordinate updates (independent of LRF arm/lock)."""
        if not self.gimbal_telemetry_ok():
            return None
        self._ensure_active_transport()
        try:
            return self._query_slr_distance_m(log=log, fresh=bool(fresh))
        except Exception:
            return None

    def _send_got_mark_only(self, x_px: int, y_px: int, *, frame_w: int, frame_h: int) -> None:
        """Mark click on video for overlay — stop track, no SUM confirm (avoids gimbal slew)."""
        with self._status_lock:
            self._visual_track_active = False
        stop = build_sum_track(confirm=False)
        self._transport.send_and_receive(
            stop, expect_reply=False, log=False, timeout_s=0.08
        )
        time.sleep(0.08)
        got = build_got_target(x_px, y_px, frame_w=frame_w, frame_h=frame_h)
        self._transport.send_and_receive(
            got, expect_reply=False, log=True, timeout_s=0.08
        )

    def _send_got_track(self, x_px: int, y_px: int, *, frame_w: int, frame_h: int) -> None:
        """Legacy C12 visual track (GOT + SUM confirm) — not used for C13 LRF lock."""
        if _LRF_GOT_MARK_ONLY:
            self._send_got_mark_only(x_px, y_px, frame_w=frame_w, frame_h=frame_h)
            return
        got = build_got_target(x_px, y_px, frame_w=frame_w, frame_h=frame_h)
        self._transport.send_and_receive(
            got, expect_reply=False, log=True, timeout_s=0.08
        )
        time.sleep(0.12)
        confirm = build_sum_track(confirm=True)
        self._transport.send_and_receive(
            confirm, expect_reply=False, log=True, timeout_s=0.08
        )

    @staticmethod
    def _pixel_boresight_offset_deg(
        x_px: int, y_px: int, *, fw: int = _LRF_FRAME_W, fh: int = _LRF_FRAME_H
    ) -> tuple[float, float]:
        """Yaw/pitch delta (degrees) from frame centre to pixel (companion 83.4° HFOV)."""
        ox = (float(x_px) - fw / 2.0) / max(1.0, fw / 2.0)
        oy = (float(y_px) - fh / 2.0) / max(1.0, fh / 2.0)
        dyaw = ox * (_LRF_FOV_H_DEG / 2.0)
        dpitch = oy * (_LRF_FOV_V_DEG / 2.0)
        return float(dyaw), float(dpitch)

    @staticmethod
    def _m13_residual_pixel(
        yaw_tgt: float,
        pitch_tgt: float,
        att_final: tuple[float, float],
        *,
        fw: int,
        fh: int,
    ) -> tuple[int, int]:
        """Where the clicked target likely sits in the CURRENT frame after a
        center-slew that did not fully converge (C13 has no track-box feedback,
        so we cannot ask the firmware). Re-derives the pixel geometrically from
        how far short of (yaw_tgt, pitch_tgt) the gimbal actually landed, rather
        than reusing the pre-slew click pixel — which is wrong as soon as the
        camera has moved at all, since the video frame has shifted under it.

        Inverse of ``_pixel_boresight_offset_deg`` / ``_gimbal_*_target_deg``:
        if the gimbal fully converged, the residual is 0 and this returns frame
        centre; if it did not move at all, this returns the original click pixel.
        """
        dyaw_residual = float(att_final[0]) - float(yaw_tgt)
        dpitch_residual = float(att_final[1]) - float(pitch_tgt)
        ox = dyaw_residual / (_LRF_FOV_H_DEG / 2.0)
        oy = dpitch_residual / (_LRF_FOV_V_DEG / 2.0)
        rx = (float(fw) / 2.0) + ox * (float(fw) / 2.0)
        ry = (float(fh) / 2.0) + oy * (float(fh) / 2.0)
        x_px = max(0, min(int(fw), int(round(rx))))
        y_px = max(0, min(int(fh), int(round(ry))))
        return x_px, y_px

    def _one_address(self) -> bool:
        """A TCP camera (the C20) has one connection, to its own address. The other hosts and
        ports a UDP camera is tried on would each drop it, so they are left out."""
        return isinstance(self._transport, TopTcpTransport)

    def _ensure_active_transport(self) -> None:
        host = str(self._active_host or self._hosts[0] or "").strip()
        port = int(self._active_port or self._transport._port or 5000)
        if host:
            self._transport.set_route_host(host)
            self._transport._host = host
        self._transport._port = port

    @staticmethod
    def _angle_err_deg(target: float, current: float) -> float:
        """Signed shortest delta on a gimbal axis (approx ±90°)."""
        d = float(target) - float(current)
        if d > 90.0:
            d -= 180.0
        elif d < -90.0:
            d += 180.0
        return float(d)

    @staticmethod
    def _expected_offset_deg(dyaw: float, dpitch: float) -> float:
        return float((float(dyaw) ** 2 + float(dpitch) ** 2) ** 0.5)

    def _gimbal_aim_ok(
        self,
        att_start: tuple[float, float],
        att_end: tuple[float, float] | None,
        *,
        yaw_tgt: float,
        pitch_tgt: float,
        dyaw: float,
        dpitch: float,
    ) -> bool:
        if att_end is None:
            return False
        expected = self._expected_offset_deg(dyaw, dpitch)
        if expected < 0.25:
            return True
        move = self._gimbal_total_move_deg(att_start, att_end)
        if move > expected * _LRF_GIMBAL_OVERSHOOT_FACTOR + 2.0:
            print(
                f"[VGCS:lrf] gimbal overshoot move={move:.1f}° "
                f"expected≈{expected:.1f}° att={att_start}->{att_end}"
            )
            return False
        if move < 0.25 and expected > 2.0:
            print(
                f"[VGCS:lrf] gimbal did not move ({move:.1f}°) "
                f"expected≈{expected:.1f}° att={att_start}->{att_end}"
            )
            return False
        yaw_err = abs(self._angle_err_deg(yaw_tgt, att_end[0]))
        yaw_delta = abs(float(att_end[0]) - float(att_start[0]))
        yaw_tol = self._align_yaw_tol_deg()
        pitch_tol = self._align_pitch_tol_deg(float(dpitch))
        pitch_trusted = self._gac_pitch_trusted(float(att_end[1]), float(dpitch))
        if pitch_trusted:
            pitch_err = abs(self._angle_err_deg(pitch_tgt, att_end[1]))
        else:
            pitch_err = 0.0
        if yaw_err > float(yaw_tol) and yaw_delta < abs(float(dyaw)) * 0.35:
            print(
                f"[VGCS:lrf] gimbal missed aim yaw_err={yaw_err:.1f}° "
                f"target={yaw_tgt:.1f} att={att_end}"
            )
            return False
        if pitch_trusted and pitch_err > float(pitch_tol):
            print(
                f"[VGCS:lrf] gimbal missed aim pitch_err={pitch_err:.1f}° "
                f"target={pitch_tgt:.1f} att={att_end}"
            )
            return False
        return True

    def _gimbal_stop_hard(self) -> None:
        """Multiple GSM stops — C13 can coast after a single stop packet."""
        self._ensure_active_transport()
        self._drop_pending_motion_commands()
        tick = max(0.05, float(_LRF_GIMBAL_HOLD_REFRESH_S))
        stop = build_gimbal_speed(0.0, 0.0)
        for _ in range(12):
            try:
                self._transport.send_and_receive(
                    stop, expect_reply=False, log=False, timeout_s=0.04
                )
            except Exception:
                pass
            try:
                self.set_speed(0.0, 0.0)
            except Exception:
                pass
            time.sleep(tick)

    @staticmethod
    def _axis_burst_duration_s(angle_deg: float, speed_dps: float) -> float:
        spd = max(2.0, float(speed_dps))
        return min(
            float(_LRF_GIMBAL_AXIS_MAX_S),
            abs(float(angle_deg)) / spd * float(_LRF_GIMBAL_SLEW_SCALE) + 0.12,
        )

    @staticmethod
    def _c13_negate_image_yaw() -> bool:
        """C13 GAC yaw axis is opposite companion-video horizontal (field firmware)."""
        if str(os.environ.get("VGCS_LRF_NEGATE_YAW_DELTA", "") or "").strip().lower() in (
            "0",
            "false",
            "no",
            "off",
        ):
            return False
        if str(os.environ.get("VGCS_LRF_NEGATE_YAW_DELTA", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return True
        return bool(_LRF_C13_NEGATE_IMAGE_YAW)

    @staticmethod
    def _image_yaw_to_gac_delta(dyaw_image: float) -> float:
        """Map video-frame yaw offset (right = +) to GAC yaw delta."""
        d = float(dyaw_image)
        if SkydroidTopUdpAdapter._c13_negate_image_yaw():
            d = -d
        return d

    @staticmethod
    def _gimbal_yaw_target_deg(att_yaw: float, dyaw_image: float) -> float:
        return float(att_yaw) + SkydroidTopUdpAdapter._image_yaw_to_gac_delta(dyaw_image)

    @staticmethod
    def _gac_to_image_yaw_delta(dyaw_gac: float) -> float:
        d = float(dyaw_gac)
        if SkydroidTopUdpAdapter._c13_negate_image_yaw():
            d = -d
        return d

    @staticmethod
    def _gac_to_image_pitch_delta(dpitch_gac: float) -> float:
        return -float(dpitch_gac)

    @staticmethod
    def lrf_track_uv_from_attitude(
        ref_uv: tuple[float, float],
        ref_att: tuple[float, float],
        cur_att: tuple[float, float],
        *,
        gac_h_scale: float = 1.0,
        gac_v_scale: float = 1.0,
        clamp: bool = True,
    ) -> tuple[float, float]:
        """Screen UV of a world-fixed point marked at ref_uv when gimbal was at ref_att."""
        u0, v0 = float(ref_uv[0]), float(ref_uv[1])
        yaw0, pitch0 = float(ref_att[0]), float(ref_att[1])
        yaw, pitch = float(cur_att[0]), float(cur_att[1])
        dyaw_img0 = (u0 - 0.5) * _LRF_FOV_H_DEG
        dpitch_img0 = (v0 - 0.5) * _LRF_FOV_V_DEG
        gac_dy = yaw - yaw0
        gac_dp = pitch - pitch0
        hs = max(0.75, min(1.25, float(gac_h_scale)))
        vs = max(0.75, min(1.25, float(gac_v_scale)))
        img_dy_delta = (
            SkydroidTopUdpAdapter._gac_to_image_yaw_delta(gac_dy) * hs
        )
        img_dp_delta = (
            SkydroidTopUdpAdapter._gac_to_image_pitch_delta(gac_dp) * vs
        )
        u = 0.5 + (dyaw_img0 - img_dy_delta) / _LRF_FOV_H_DEG
        v = 0.5 + (dpitch_img0 - img_dp_delta) / _LRF_FOV_V_DEG
        if not clamp:
            return (float(u), float(v))
        return (
            max(0.0, min(1.0, float(u))),
            max(0.0, min(1.0, float(v))),
        )

    @staticmethod
    def calibrate_track_gac_scales(
        ref_uv: tuple[float, float],
        ref_att: tuple[float, float],
        lock_att: tuple[float, float],
        *,
        h_scale: float = 1.0,
        v_scale: float = 1.0,
        live: bool = False,
    ) -> tuple[float, float]:
        """Learn GAC→image scale from click-to-aim slew (reduces pan tracking error)."""
        u0, v0 = float(ref_uv[0]), float(ref_uv[1])
        dyaw_img0 = (u0 - 0.5) * _LRF_FOV_H_DEG
        dpitch_img0 = (v0 - 0.5) * _LRF_FOV_V_DEG
        gac_dy = float(lock_att[0]) - float(ref_att[0])
        gac_dp = float(lock_att[1]) - float(ref_att[1])
        img_dy = SkydroidTopUdpAdapter._gac_to_image_yaw_delta(gac_dy)
        img_dp = SkydroidTopUdpAdapter._gac_to_image_pitch_delta(gac_dp)
        h_new = float(h_scale)
        v_new = float(v_scale)
        min_gac = 0.12 if live else 0.4
        min_img = 0.35 if live else 1.0
        w_meas = 0.65 if live else 0.4
        w_old = 1.0 - w_meas
        if abs(float(img_dy)) > min_gac and abs(float(dyaw_img0)) > min_img:
            measured = abs(float(dyaw_img0)) / abs(float(img_dy))
            h_new = measured * w_meas + float(h_scale) * w_old
        if abs(float(img_dp)) > min_gac and abs(float(dpitch_img0)) > min_img:
            measured = abs(float(dpitch_img0)) / abs(float(img_dp))
            v_new = measured * w_meas + float(v_scale) * w_old
        return (
            max(0.75, min(1.25, float(h_new))),
            max(0.75, min(1.25, float(v_new))),
        )

    @staticmethod
    def _c13_invert_gsy() -> bool:
        if str(os.environ.get("VGCS_LRF_INVERT_GSY", "") or "").strip().lower() in (
            "0",
            "false",
            "no",
            "off",
        ):
            return False
        if str(os.environ.get("VGCS_LRF_INVERT_GSY", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return True
        return bool(_LRF_C13_INVERT_GSY)

    @staticmethod
    def _gsy_yaw_rate_for_offset(dyaw: float, spd: float) -> float:
        """C13 field firmware: GSY sign is opposite PROTOCAL §3.2.1 (yaw right = positive)."""
        rate = float(spd) if float(dyaw) > 0.0 else -float(spd)
        if SkydroidTopUdpAdapter._c13_invert_gsy():
            rate = -rate
        return rate

    @staticmethod
    def _c13_invert_gsp() -> bool:
        if str(os.environ.get("VGCS_LRF_INVERT_GSP", "") or "").strip().lower() in (
            "0",
            "false",
            "no",
            "off",
        ):
            return False
        if str(os.environ.get("VGCS_LRF_INVERT_GSP", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return True
        return bool(_LRF_C13_INVERT_GSP)

    @staticmethod
    def _gsp_pitch_rate_for_image_offset(dpitch_image: float, spd: float) -> float:
        """Image offset (+ = below centre) → GSP rate to centre laser on click."""
        rate = -float(spd) if float(dpitch_image) > 0.0 else float(spd)
        if SkydroidTopUdpAdapter._c13_invert_gsp():
            rate = -rate
        return rate

    @staticmethod
    def _gsp_pitch_rate_for_error(pitch_err: float, spd: float) -> float:
        rate = float(spd) if float(pitch_err) > 0.0 else -float(spd)
        if SkydroidTopUdpAdapter._c13_invert_gsp():
            rate = -rate
        return rate

    @staticmethod
    def _gac_pitch_trusted(att_pitch: float, dpitch_image: float) -> bool:
        """C13 GAC pitch often reads 0.0° even while the gimbal tilts (yaw is reliable)."""
        if abs(float(dpitch_image)) < 2.5:
            return True
        return abs(float(att_pitch)) > 0.15

    @staticmethod
    def _gimbal_pitch_target_deg(att_pitch: float, dpitch_image: float) -> float:
        return max(-90.0, min(90.0, float(att_pitch) - float(dpitch_image)))

    @staticmethod
    def _align_yaw_tol_deg() -> float:
        try:
            return float(
                os.environ.get(
                    "VGCS_LRF_ALIGN_YAW_TOL",
                    str(_LRF_ALIGN_YAW_TOL_DEG),
                )
                or _LRF_ALIGN_YAW_TOL_DEG
            )
        except ValueError:
            return float(_LRF_ALIGN_YAW_TOL_DEG)

    @staticmethod
    def _align_yaw_tol_for_click(
        dpitch_image: float, *, dyaw_image: float = 0.0
    ) -> float:
        """Yaw gate for click-to-aim; relax after large pitch or horizontal slews."""
        base = SkydroidTopUdpAdapter._align_yaw_tol_deg()
        need_p = abs(float(dpitch_image))
        need_y = abs(float(dyaw_image))
        if need_p < 8.0 and need_y < 8.0:
            return base
        extra = 0.0
        if need_p >= 15.0:
            extra = max(extra, min(1.25, need_p * 0.045))
        elif need_p >= 8.0:
            extra = max(extra, min(0.55, need_p * 0.028))
        if need_y >= 8.0:
            extra = max(extra, min(1.0, need_y * 0.035))
        return max(base, min(2.0, base + extra))

    @staticmethod
    def _boresight_tol_for_click(
        dpitch_image: float, *, dyaw_image: float = 0.0, for_lock: bool = False
    ) -> tuple[float, float]:
        """Screen-space verify tolerance (strict — loose tolerances caused false 'align ok')."""
        if for_lock:
            return (
                float(_LRF_BORESIGHT_LOCK_TOL_U),
                float(_LRF_BORESIGHT_LOCK_TOL_V),
            )
        return (float(_LRF_BORESIGHT_TOL_U), float(_LRF_BORESIGHT_TOL_V))

    @staticmethod
    def _boresight_near_lock_u_tol(
        dpitch_image: float, *, dyaw_image: float = 0.0
    ) -> float:
        """Extra yaw slack when pitch is on boresight but C13 GAC yaw lags screen space."""
        _ = dpitch_image, dyaw_image
        return float(_LRF_BORESIGHT_NEAR_LOCK_U)

    @staticmethod
    def _boresight_near_lock_ok(
        u_chk: float,
        v_chk: float,
        *,
        dpitch_image: float,
        dyaw_image: float = 0.0,
    ) -> bool:
        lock_u, lock_v = SkydroidTopUdpAdapter._boresight_tol_for_click(
            float(dpitch_image), dyaw_image=float(dyaw_image), for_lock=True
        )
        u_off = abs(float(u_chk) - 0.5)
        v_off = abs(float(v_chk) - 0.5)
        if u_off <= float(lock_u) and v_off <= float(lock_v):
            return True
        if v_off > float(lock_v):
            return False
        near_u = SkydroidTopUdpAdapter._boresight_near_lock_u_tol(
            float(dpitch_image), dyaw_image=float(dyaw_image)
        )
        return u_off <= float(near_u)

    @staticmethod
    def _align_steep_pitch_click(dpitch_image: float) -> bool:
        """Ground/near-nadir picks where GAC pitch diverges from image geometry."""
        return abs(float(dpitch_image)) >= float(_LRF_ALIGN_STEEP_PITCH_DEG)

    @staticmethod
    def _align_large_offset_click(dyaw_image: float, dpitch_image: float) -> bool:
        """Clicks where GAC yaw coupling dominates (not only steep pitch)."""
        return (
            abs(float(dyaw_image)) >= float(_LRF_ALIGN_BORESIGHT_YAW_DEG)
            or abs(float(dpitch_image)) >= float(_LRF_ALIGN_BORESIGHT_YAW_DEG)
        )

    @staticmethod
    def _align_boresight_authoritative(
        dyaw_image: float, dpitch_image: float
    ) -> bool:
        """Prefer screen-space verify over GAC axis residuals."""
        need = SkydroidTopUdpAdapter._expected_offset_deg(
            float(dyaw_image), float(dpitch_image)
        )
        if need >= float(_LRF_ALIGN_BORESIGHT_COMBINED_DEG):
            return True
        return SkydroidTopUdpAdapter._align_steep_pitch_click(
            float(dpitch_image)
        ) or SkydroidTopUdpAdapter._align_large_offset_click(
            float(dyaw_image), float(dpitch_image)
        )

    @staticmethod
    def _click_image_yaw_offset_deg(u: float) -> float:
        """Signed image-yaw offset (deg) of u from frame centre (matches pixel boresight)."""
        return (float(u) - 0.5) * float(_LRF_FOV_H_DEG)

    def _yaw_target_for_boresight_u(
        self, att_yaw: float, u_chk: float
    ) -> float:
        """GAC yaw target that centres click u on boresight (same sign as initial click-to-aim)."""
        return self._gimbal_yaw_target_deg(
            float(att_yaw), self._click_image_yaw_offset_deg(float(u_chk))
        )

    @staticmethod
    def _gsp_pitch_rate_for_boresight_v(v_chk: float, spd: float) -> float:
        """Screen v offset from centre → GSP rate to move click toward boresight."""
        dpitch_img = (float(v_chk) - 0.5) * float(_LRF_FOV_V_DEG)
        return SkydroidTopUdpAdapter._gsp_pitch_rate_for_image_offset(
            float(dpitch_img), float(spd)
        )

    def _pitch_ok_for_align(
        self,
        *,
        dpitch0: float,
        pitch_err: float,
        pitch_tol: float,
        pitch_trusted: bool,
        pitch_open_sent: float,
        pitch_need_deg: float,
        v_chk: float | None = None,
        v_tol: float | None = None,
    ) -> bool:
        steep = self._align_steep_pitch_click(float(dpitch0))
        near_steep = abs(float(dpitch0)) >= 10.0
        screen_pitch = steep or near_steep or self._align_large_offset_click(
            0.0, float(dpitch0)
        )
        if screen_pitch and v_chk is not None and v_tol is not None:
            # C13 GAC pitch often lies — trust screen v for ground picks.
            if abs(float(v_chk) - 0.5) <= float(v_tol):
                return True
            if pitch_trusted and not near_steep and not steep:
                return abs(float(pitch_err)) <= float(pitch_tol)
            return False
        if abs(float(dpitch0)) >= 10.0:
            if v_chk is not None and v_tol is not None:
                return abs(float(v_chk) - 0.5) <= float(v_tol)
            return False
        if pitch_trusted:
            return abs(float(pitch_err)) <= float(pitch_tol)
        return float(pitch_open_sent) >= float(pitch_need_deg) * 0.88

    def _align_ok_from_boresight_and_axes(
        self,
        att_end: tuple[float, float] | None,
        *,
        yaw_tgt: float,
        pitch_tgt: float,
        dpitch0: float,
        pitch_open_sent: float,
        dyaw0: float,
        click_u: float,
        click_v: float,
        att_start: tuple[float, float],
    ) -> tuple[bool, float, float]:
        """Combine GAC axis check with screen-space verify (boresight wins on steep pitch)."""
        bore_ok, u_chk, v_chk = self._verify_click_on_boresight(
            float(click_u),
            float(click_v),
            att_start,
            att_end or att_start,
            dpitch_image=float(dpitch0),
            dyaw_image=float(dyaw0),
            for_lock=True,
        )
        axis_ok = self._align_aim_satisfied(
            att_end,
            float(yaw_tgt),
            float(pitch_tgt),
            float(dpitch0),
            pitch_open_sent_deg=float(pitch_open_sent),
            dyaw=float(dyaw0),
        )
        if bore_ok and self._align_boresight_authoritative(
            float(dyaw0), float(dpitch0)
        ):
            if not axis_ok:
                print(
                    f"[VGCS:lrf] align ok via boresight ({u_chk:.3f},{v_chk:.3f}) "
                    f"— GAC axis residual ignored (boresight-primary)"
                )
            return True, float(u_chk), float(v_chk)
        if (
            not bore_ok
            and self._align_boresight_authoritative(float(dyaw0), float(dpitch0))
            and self._boresight_near_lock_ok(
                float(u_chk),
                float(v_chk),
                dpitch_image=float(dpitch0),
                dyaw_image=float(dyaw0),
            )
        ):
            print(
                f"[VGCS:lrf] align ok near-lock ({u_chk:.3f},{v_chk:.3f}) "
                f"— pitch on boresight, yaw within "
                f"{self._boresight_near_lock_u_tol(float(dpitch0), dyaw_image=float(dyaw0)):.3f}"
            )
            return True, float(u_chk), float(v_chk)
        if not bore_ok:
            print(
                f"[VGCS:lrf] align verify fail — click at ({u_chk:.3f},{v_chk:.3f}) "
                f"not boresight after slew "
                f"(need 0.500±{self._boresight_tol_for_click(float(dpitch0), dyaw_image=float(dyaw0), for_lock=True)[0]:.3f})"
            )
        return bool(axis_ok and bore_ok), float(u_chk), float(v_chk)

    @staticmethod
    def _align_pitch_tol_deg(dpitch_image: float) -> float:
        try:
            base = float(
                os.environ.get(
                    "VGCS_LRF_ALIGN_PITCH_TOL",
                    str(_LRF_ALIGN_PITCH_TOL_DEG),
                )
                or _LRF_ALIGN_PITCH_TOL_DEG
            )
        except ValueError:
            base = float(_LRF_ALIGN_PITCH_TOL_DEG)
        # Large vertical clicks need tighter aim than the global yaw tolerance.
        need = abs(float(dpitch_image))
        if need >= 12.0:
            return min(base, 0.55)
        if need >= 6.0:
            return min(base, 0.65)
        return base

    @staticmethod
    def _align_speed_for_need(need_deg: float) -> float:
        try:
            base = float(
                os.environ.get(
                    "VGCS_LRF_ALIGN_SPEED_DPS",
                    str(_LRF_ALIGN_SPEED_DPS),
                )
                or _LRF_ALIGN_SPEED_DPS
            )
        except ValueError:
            base = float(_LRF_ALIGN_SPEED_DPS)
        need = abs(float(need_deg))
        if need >= 15.0:
            return max(base, float(_LRF_ALIGN_BULK_SPEED_DPS))
        if need >= 8.0:
            return max(base, 6.5)
        if need >= float(_LRF_ALIGN_BULK_MIN_DEG):
            return max(base, 5.5)
        return base

    def _align_bulk_goto(
        self,
        yaw_tgt: float,
        pitch_tgt: float,
        att: tuple[float, float],
        *,
        spd: float,
    ) -> tuple[float, float]:
        """Large click: one GAP + one GAY at moderate speed, single stop at end."""
        att_now = att
        bulk_spd = max(float(spd), float(_LRF_ALIGN_BULK_SPEED_DPS))
        pitch_delta = abs(self._angle_err_deg(float(pitch_tgt), float(att_now[1])))
        yaw_delta = abs(self._angle_err_deg(float(yaw_tgt), float(att_now[0])))
        moved = False
        if pitch_delta >= 2.5:
            print(
                f"[VGCS:lrf] align bulk pitch GAP -> {float(pitch_tgt):.1f}° "
                f"(Δ={pitch_delta:.1f}° spd={bulk_spd:.0f})"
            )
            self._send_gap_pitch_direct(
                float(pitch_tgt),
                bulk_spd,
                att_pitch=float(att_now[1]),
                finalize=False,
            )
            att_now = self._read_gimbal_attitude_deg() or att_now
            moved = True
        if yaw_delta >= 2.0:
            print(
                f"[VGCS:lrf] align bulk yaw GAY -> {float(yaw_tgt):.1f}° "
                f"(Δ={yaw_delta:.1f}° spd={bulk_spd:.0f})"
            )
            self._send_gay_yaw_direct(
                float(yaw_tgt),
                bulk_spd,
                att_yaw=float(att_now[0]),
                finalize=False,
            )
            att_now = self._read_gimbal_attitude_deg() or att_now
            moved = True
        if moved:
            time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
            self._gimbal_stop_hard()
        return att_now

    def _send_gay_yaw_direct(
        self,
        yaw_tgt: float,
        spd: float,
        *,
        att_yaw: float = 0.0,
        finalize: bool = True,
    ) -> None:
        """Absolute yaw (GAY) — large horizontal clicks."""
        self._ensure_active_transport()
        self._drop_pending_motion_commands()
        try:
            self._transport.send_and_receive(
                build_top_frame(
                    "GAY",
                    {"yaw": float(yaw_tgt), "speed": float(spd)},
                ),
                expect_reply=False,
                log=True,
                timeout_s=0.12,
            )
        except Exception:
            pass
        delta = abs(self._angle_err_deg(float(yaw_tgt), float(att_yaw)))
        settle = min(2.5, delta / max(3.0, float(spd)) + 0.30)
        time.sleep(float(settle))
        if finalize:
            self._gimbal_stop_hard()

    def _send_gap_pitch_direct(
        self,
        pitch_tgt: float,
        spd: float,
        *,
        att_pitch: float = 0.0,
        finalize: bool = True,
    ) -> None:
        """Absolute pitch (GAP) — precise vertical aim on C13."""
        self._ensure_active_transport()
        self._drop_pending_motion_commands()
        try:
            self._transport.send_and_receive(
                build_top_frame(
                    "GAP",
                    {"pitch": float(pitch_tgt), "speed": float(spd)},
                ),
                expect_reply=False,
                log=True,
                timeout_s=0.12,
            )
        except Exception:
            pass
        delta = abs(self._angle_err_deg(float(pitch_tgt), float(att_pitch)))
        settle = min(2.5, delta / max(3.0, float(spd)) + 0.30)
        time.sleep(float(settle))
        if finalize:
            self._gimbal_stop_hard()

    def _refine_boresight_pitch_gsy(
        self,
        att: tuple[float, float],
        click_u: float,
        click_v: float,
        att_start: tuple[float, float],
        dpitch0: float,
        dyaw0: float,
        *,
        spd: float = _LRF_ALIGN_SPEED_DPS,
        max_passes: int = 2,
    ) -> tuple[float, float]:
        """Final screen-space pitch nudge when GAC pitch stops short of boresight."""
        att_now = att
        snap = float(_LRF_ALIGN_SNAP_MIN_DEG)
        for _ in range(max(0, int(max_passes))):
            _, u_bf, v_bf = self._verify_click_on_boresight(
                float(click_u),
                float(click_v),
                att_start,
                att_now,
                dpitch_image=float(dpitch0),
                dyaw_image=float(dyaw0),
            )
            _, v_tol = self._boresight_tol_for_click(
                float(dpitch0), dyaw_image=float(dyaw0)
            )
            if abs(float(v_bf) - 0.5) <= float(v_tol):
                break
            spur = float(spd)
            v_err_img = abs((float(v_bf) - 0.5) * float(_LRF_FOV_V_DEG))
            if v_err_img < 6.0:
                spur = min(spur, max(1.5, v_err_img * 1.15))
            dur = min(
                float(_LRF_GIMBAL_AXIS_MAX_S),
                v_err_img / max(1.5, spur) * 0.95 + 0.10,
            )
            if v_err_img <= snap:
                break
            rate = self._gsp_pitch_rate_for_boresight_v(float(v_bf), spur)
            print(
                f"[VGCS:lrf] refine pitch boresight GSP at ({u_bf:.3f},{v_bf:.3f}) "
                f"burst {rate:+.1f}°/s dur={dur:.2f}s"
            )
            self._hold_speed_direct_burst(0.0, rate, dur)
            self._gimbal_stop_hard()
            time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
            att_now = self._read_gimbal_attitude_deg() or att_now
        return att_now

    def _refine_boresight_yaw_gsy(
        self,
        att: tuple[float, float],
        click_u: float,
        click_v: float,
        att_start: tuple[float, float],
        dpitch0: float,
        dyaw0: float,
        *,
        spd: float = _LRF_ALIGN_SPEED_DPS,
        max_passes: int = 2,
    ) -> tuple[float, float]:
        """Final screen-space yaw nudge — C13 often ignores repeated GAY during LRF align."""
        att_now = att
        for _ in range(max(0, int(max_passes))):
            _, u_bf, v_bf = self._verify_click_on_boresight(
                float(click_u),
                float(click_v),
                att_start,
                att_now,
                dpitch_image=float(dpitch0),
                dyaw_image=float(dyaw0),
            )
            lock_u, lock_v = self._boresight_tol_for_click(
                float(dpitch0), dyaw_image=float(dyaw0), for_lock=True
            )
            if (
                abs(float(u_bf) - 0.5) <= float(lock_u)
                and abs(float(v_bf) - 0.5) <= float(lock_v)
            ):
                break
            if self._boresight_near_lock_ok(
                float(u_bf),
                float(v_bf),
                dpitch_image=float(dpitch0),
                dyaw_image=float(dyaw0),
            ):
                break
            u_off = float(u_bf) - 0.5
            dyaw_img = u_off * float(_LRF_FOV_H_DEG)
            yaw_err_bf = float(dyaw_img)
            spur = float(spd)
            if abs(float(yaw_err_bf)) < 6.0:
                spur = min(spur, max(1.5, abs(float(yaw_err_bf)) * 1.15))
            dur = min(
                float(_LRF_GIMBAL_AXIS_MAX_S),
                abs(float(yaw_err_bf)) / max(1.5, spur) * 0.95 + 0.10,
            )
            rate = self._gsy_yaw_rate_for_offset(float(yaw_err_bf), spur)
            print(
                f"[VGCS:lrf] refine yaw boresight GSY err={float(yaw_err_bf):+.1f}° "
                f"at ({u_bf:.3f},{v_bf:.3f}) burst {rate:+.1f}°/s dur={dur:.2f}s"
            )
            self._hold_speed_direct_burst(rate, 0.0, dur)
            self._gimbal_stop_hard()
            time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
            att_now = self._read_gimbal_attitude_deg() or att_now
        return att_now

    def _refine_align_axes(
        self,
        att: tuple[float, float],
        yaw_tgt: float,
        pitch_tgt: float,
        dyaw_image: float,
        dpitch_image: float,
        *,
        spd: float = _LRF_ALIGN_SPEED_DPS,
        skip_yaw_gay: bool = False,
        click_u: float | None = None,
        click_v: float | None = None,
        att_start: tuple[float, float] | None = None,
    ) -> tuple[float, float]:
        """Final GAP / boresight GSY nudge when iterative bursts stop short of click."""
        att_now = self._read_gimbal_attitude_deg() or att
        snap = float(_LRF_ALIGN_SNAP_MIN_DEG)
        yaw_err = self._angle_err_deg(float(yaw_tgt), float(att_now[0]))
        pitch_err = self._angle_err_deg(float(pitch_tgt), float(att_now[1]))
        if abs(float(pitch_err)) > snap:
            print(
                f"[VGCS:lrf] refine pitch GAP {float(att_now[1]):.1f}° "
                f"-> {float(pitch_tgt):.1f}° (err={float(pitch_err):+.1f}°)"
            )
            self._send_gap_pitch_direct(
                float(pitch_tgt), float(spd), att_pitch=float(att_now[1])
            )
            att_now = self._read_gimbal_attitude_deg() or att_now
            pitch_err = self._angle_err_deg(float(pitch_tgt), float(att_now[1]))
        yaw_err = self._angle_err_deg(float(yaw_tgt), float(att_now[0]))
        use_bore_yaw = (
            click_u is not None
            and click_v is not None
            and att_start is not None
            and (skip_yaw_gay or abs(float(yaw_err)) > snap)
        )
        if use_bore_yaw:
            att_now = self._refine_boresight_yaw_gsy(
                att_now,
                float(click_u),
                float(click_v),
                att_start,
                float(dpitch_image),
                float(dyaw_image),
                spd=float(spd),
                max_passes=3,
            )
        elif not skip_yaw_gay and abs(float(yaw_err)) > snap:
            print(
                f"[VGCS:lrf] refine yaw GAY {float(att_now[0]):.1f}° "
                f"-> {float(yaw_tgt):.1f}° (err={float(yaw_err):+.1f}°)"
            )
            self._send_gay_yaw_direct(
                float(yaw_tgt), float(spd), att_yaw=float(att_now[0])
            )
            att_now = self._read_gimbal_attitude_deg() or att_now
        return att_now

    @staticmethod
    def _click_uv_from_px(
        x_px: int, y_px: int, *, fw: int = _LRF_FRAME_W, fh: int = _LRF_FRAME_H
    ) -> tuple[float, float]:
        u = max(0.0, min(1.0, float(x_px) / max(1.0, float(fw))))
        v = max(0.0, min(1.0, float(y_px) / max(1.0, float(fh))))
        return (float(u), float(v))

    def _verify_click_on_boresight(
        self,
        u: float,
        v: float,
        att_at_click: tuple[float, float],
        att_now: tuple[float, float],
        *,
        dpitch_image: float = 0.0,
        dyaw_image: float = 0.0,
        gac_h_scale: float = 1.0,
        gac_v_scale: float = 1.0,
        for_lock: bool = False,
    ) -> tuple[bool, float, float]:
        """True when the clicked world point reprojects to frame centre at att_now."""
        u_chk, v_chk = SkydroidTopUdpAdapter.lrf_track_uv_from_attitude(
            (float(u), float(v)),
            (float(att_at_click[0]), float(att_at_click[1])),
            (float(att_now[0]), float(att_now[1])),
            gac_h_scale=float(gac_h_scale),
            gac_v_scale=float(gac_v_scale),
            clamp=False,
        )
        u_tol, v_tol = self._boresight_tol_for_click(
            float(dpitch_image),
            dyaw_image=float(dyaw_image),
            for_lock=bool(for_lock),
        )
        ok = (
            abs(float(u_chk) - 0.5) <= float(u_tol)
            and abs(float(v_chk) - 0.5) <= float(v_tol)
        )
        return bool(ok), float(u_chk), float(v_chk)

    @staticmethod
    def _slr_plausible_after_slew(
        pre_slr: float | None,
        post_slr: float,
        click_offset_deg: float,
    ) -> bool:
        """Reject locks only when SLR jumps farther (background), not when it moves nearer."""
        if pre_slr is None or float(click_offset_deg) < 3.0:
            return True
        pre = max(0.5, float(pre_slr))
        post = float(post_slr)
        # Pre-lock range is often along the OLD boresight (background). After click-to-aim
        # the laser correctly reads a nearer surface — field log 92 m -> 8 m must accept.
        if post < pre - 2.0:
            if pre >= 25.0 and post <= 30.0 and float(click_offset_deg) >= 5.0:
                print(
                    f"[VGCS:lrf] SLR nearer after aim {pre:.1f} m -> {post:.1f} m "
                    f"(background pre-lock → click target)"
                )
            return True
        jump = post - pre
        if jump < float(_LRF_SLR_JUMP_MIN_M):
            return True
        ratio = post / pre
        # Foreground pre-lock jumping to distant background (12 m -> 94 m).
        if pre < 14.0 and post > max(35.0, pre * 2.8):
            print(
                f"[VGCS:lrf] lock rejected — SLR {pre:.1f} m -> {post:.1f} m "
                f"(Δ={jump:.1f} m) after {float(click_offset_deg):.1f}° click-to-aim — "
                f"near target was {pre:.0f} m but laser locked background; "
                f"pick a feature with clear range or move closer"
            )
            return False
        if jump >= 25.0 and ratio > 3.5:
            print(
                f"[VGCS:lrf] lock rejected — SLR {pre:.1f} m -> {post:.1f} m "
                f"(Δ={jump:.1f} m) after {float(click_offset_deg):.1f}° click-to-aim — "
                f"laser likely hit background; pick a nearer feature or re-aim"
            )
            return False
        return True

    @staticmethod
    def _slr_suspicious_near_field_lock(
        pre_slr: float | None,
        post_slr: float,
        click_offset_deg: float,
    ) -> bool:
        """Reject locks on ground a few metres away when pre-lock ranged distant background."""
        if pre_slr is None or float(click_offset_deg) < 5.0:
            return False
        pre = max(0.5, float(pre_slr))
        post = float(post_slr)
        return pre >= 35.0 and post <= float(_LRF_NEAR_FIELD_SUSPICIOUS_MAX_M)

    def _align_axes_ok(
        self,
        att: tuple[float, float],
        yaw_tgt: float,
        pitch_tgt: float,
        dpitch_image: float,
        *,
        dyaw_image: float = 0.0,
        pitch_open_sent: float = 0.0,
        pitch_trusted: bool = True,
    ) -> bool:
        yaw_tol = self._align_yaw_tol_for_click(
            float(dpitch_image), dyaw_image=float(dyaw_image)
        )
        pitch_tol = self._align_pitch_tol_deg(float(dpitch_image))
        yaw_err = abs(self._angle_err_deg(float(yaw_tgt), float(att[0])))
        if pitch_trusted:
            pitch_err = abs(self._angle_err_deg(float(pitch_tgt), float(att[1])))
            pitch_ok = pitch_err <= float(pitch_tol)
        else:
            # Open-loop pitch counters are not proof of aim — large clicks need GAC or verify.
            pitch_ok = (
                abs(float(dpitch_image)) < 3.0
                and float(pitch_open_sent) >= abs(float(dpitch_image)) * 0.88
            )
        return yaw_err <= float(yaw_tol) and pitch_ok

    def _align_aim_satisfied(
        self,
        att: tuple[float, float] | None,
        yaw_tgt: float,
        pitch_tgt: float,
        dpitch: float,
        *,
        pitch_open_sent_deg: float = 0.0,
        dyaw: float = 0.0,
    ) -> bool:
        """Strict post-align check — must be on target, not merely 'moved a bit'."""
        if att is None:
            return False
        yaw_tol = self._align_yaw_tol_for_click(float(dpitch), dyaw_image=float(dyaw))
        pitch_tol = self._align_pitch_tol_deg(float(dpitch))
        yaw_err = abs(self._angle_err_deg(float(yaw_tgt), float(att[0])))
        pitch_err = abs(self._angle_err_deg(float(pitch_tgt), float(att[1])))
        pitch_trusted = self._gac_pitch_trusted(float(att[1]), float(dpitch))
        if yaw_err > float(yaw_tol):
            print(
                f"[VGCS:lrf] align miss yaw_err={yaw_err:.1f}° "
                f"(target={float(yaw_tgt):.1f} att={float(att[0]):.1f})"
            )
            return False
        if pitch_trusted:
            if pitch_err > float(pitch_tol):
                print(
                    f"[VGCS:lrf] align miss pitch_err={pitch_err:.1f}° "
                    f"(target={float(pitch_tgt):.1f} att={float(att[1]):.1f})"
                )
                return False
        elif float(pitch_open_sent_deg) < abs(float(dpitch)) * 0.82:
            print(
                f"[VGCS:lrf] align miss pitch open-loop "
                f"{pitch_open_sent_deg:.1f}° of {abs(float(dpitch)):.1f}°"
            )
            return False
        return True

    @staticmethod
    def _align_move_cap_deg(
        need_deg: float, *, dyaw: float = 0.0, dpitch: float = 0.0
    ) -> float:
        try:
            base = float(
                os.environ.get(
                    "VGCS_LRF_ALIGN_MAX_DEG",
                    str(_LRF_ALIGN_MAX_TOTAL_DEG),
                )
                or _LRF_ALIGN_MAX_TOTAL_DEG
            )
        except ValueError:
            base = float(_LRF_ALIGN_MAX_TOTAL_DEG)
        need = abs(float(need_deg))
        scaled = float(need) * 1.15 + 4.0
        if need >= 15.0:
            scaled = max(scaled, float(need) * 2.4 + 6.0)
        elif need >= 10.0:
            scaled = max(scaled, float(need) * 1.8 + 6.0)
        scaled = max(
            scaled,
            abs(float(dyaw)) * 2.5 + abs(float(dpitch)) * 1.8 + 10.0,
        )
        return min(
            float(_LRF_ALIGN_MAX_TOTAL_CAP_DEG),
            max(base, scaled),
        )

    def _hold_speed_direct_burst(
        self,
        yaw_rate: float,
        pitch_rate: float,
        duration_s: float,
    ) -> None:
        """GSY/GSP refresh without GAC reads (GAC polling blocks the transport lock)."""
        self._ensure_active_transport()
        deadline = time.monotonic() + max(0.12, min(_LRF_GIMBAL_AXIS_MAX_S, float(duration_s)))
        tick = max(0.05, float(_LRF_GIMBAL_HOLD_REFRESH_S))
        while time.monotonic() < deadline:
            y = float(yaw_rate)
            p = float(pitch_rate)
            if abs(y) >= 0.05:
                self._transport.send_and_receive(
                    build_top_frame("GSY", {"yaw": y}),
                    expect_reply=False,
                    log=False,
                    timeout_s=0.05,
                )
            if abs(p) >= 0.05:
                self._transport.send_and_receive(
                    build_top_frame("GSP", {"pitch": p}),
                    expect_reply=False,
                    log=False,
                    timeout_s=0.05,
                )
            time.sleep(tick)
        stop = build_gimbal_speed(0.0, 0.0)
        for _ in range(6):
            self._transport.send_and_receive(
                stop, expect_reply=False, log=False, timeout_s=0.05
            )
            time.sleep(tick)

    def _slew_gimbal_open_loop_offset(
        self,
        dyaw: float,
        dpitch: float,
        att_start: tuple[float, float],
        *,
        speed_dps: float = _LRF_GIMBAL_SLEW_SPEED_DPS,
    ) -> tuple[float, float] | None:
        """Short undershoot bursts: yaw first, optional brief pitch (no GAC correction chase)."""
        spd = max(2.0, float(speed_dps))
        expected = self._expected_offset_deg(dyaw, dpitch)
        att: tuple[float, float] | None = att_start
        gac_dyaw = self._image_yaw_to_gac_delta(dyaw)
        if abs(float(gac_dyaw)) >= 0.3:
            yaw_r = self._gsy_yaw_rate_for_offset(gac_dyaw, spd)
            dur_y = self._axis_burst_duration_s(gac_dyaw, spd)
            print(f"[VGCS:lrf] yaw burst {yaw_r:+.1f}°/s dur={dur_y:.2f}s")
            self._hold_speed_direct_burst(yaw_r, 0.0, dur_y)
            self._gimbal_stop_hard()
            time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
            att = self._read_gimbal_attitude_deg() or att
            move = self._gimbal_total_move_deg(att_start, att)
            if move > expected * _LRF_GIMBAL_OVERSHOOT_FACTOR + 1.5:
                print(
                    f"[VGCS:lrf] yaw burst overshoot {move:.1f}° "
                    f"(expected≈{expected:.1f}°) — continuing pitch"
                )
        if att is not None and abs(float(dpitch)) >= 0.5:
            pitch_r = self._gsp_pitch_rate_for_image_offset(float(dpitch), spd)
            dur_p = min(1.0, self._axis_burst_duration_s(dpitch, spd))
            print(f"[VGCS:lrf] pitch burst {pitch_r:+.1f}°/s dur={dur_p:.2f}s")
            self._hold_speed_direct_burst(0.0, pitch_r, dur_p)
        self._gimbal_stop_hard()
        time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
        return self._read_gimbal_attitude_deg() or att

    def _align_laser_boresight_to_pixel(
        self,
        x_px: int,
        y_px: int,
        att_start: tuple[float, float],
        *,
        on_tick: Callable[[], None] | None = None,
    ) -> tuple[tuple[float, float] | None, bool, float, float]:
        """Iterative GSY/GSP bursts until laser boresight matches click (C13, no GAM)."""
        dyaw0, dpitch0 = self._pixel_boresight_offset_deg(x_px, y_px)
        need = self._expected_offset_deg(dyaw0, dpitch0)
        if need < _LRF_ALIGN_MIN_OFFSET_DEG:
            return att_start, True, float(dyaw0), float(dpitch0)

        yaw_tgt = self._gimbal_yaw_target_deg(float(att_start[0]), float(dyaw0))
        pitch_tgt = self._gimbal_pitch_target_deg(float(att_start[1]), float(dpitch0))
        click_u, click_v = self._click_uv_from_px(x_px, y_px)
        spd = self._align_speed_for_need(float(need))
        att: tuple[float, float] = att_start
        total_move = 0.0
        pitch_open_sent = 0.0
        pitch_need_deg = abs(float(dpitch0))
        gap_pitch_sent = False
        gap_yaw_sent = False
        gay_attempts = 0
        if float(need) >= float(_LRF_ALIGN_BULK_MIN_DEG):
            att = self._align_bulk_goto(
                float(yaw_tgt),
                float(pitch_tgt),
                att_start,
                spd=float(spd),
            )
            gap_pitch_sent = True
            gap_yaw_sent = abs(float(dyaw0)) >= 2.5
            pitch_open_sent = pitch_need_deg * 0.85
        yaw_tol = self._align_yaw_tol_for_click(
            float(dpitch0), dyaw_image=float(dyaw0)
        )
        pitch_tol = self._align_pitch_tol_deg(float(dpitch0))
        move_cap = self._align_move_cap_deg(
            float(need), dyaw=float(dyaw0), dpitch=float(dpitch0)
        )
        print(
            f"[VGCS:lrf] align laser px=({x_px},{y_px}) "
            f"-> ({yaw_tgt:.1f},{pitch_tgt:.1f}) "
            f"offset=({dyaw0:.1f}°,{dpitch0:.1f}°) "
            f"gac_yaw=({self._image_yaw_to_gac_delta(dyaw0):+.1f}°) "
            f"tol=(yaw={yaw_tol:.2f}°,pitch={pitch_tol:.2f}°) "
            f"cap={move_cap:.0f}°"
        )
        for n in range(int(_LRF_ALIGN_MAX_ITERS)):
            att_read = self._read_gimbal_attitude_deg() or att
            att = att_read
            yaw_err = self._angle_err_deg(yaw_tgt, att[0])
            pitch_err = self._angle_err_deg(pitch_tgt, att[1])
            pitch_trusted = self._gac_pitch_trusted(float(att[1]), float(dpitch0))
            if self._align_boresight_authoritative(float(dyaw0), float(dpitch0)) and (
                pitch_trusted or gap_pitch_sent
            ):
                bore_ok, u_chk, v_chk = self._verify_click_on_boresight(
                    click_u, click_v, att_start, att,
                    dpitch_image=float(dpitch0),
                    dyaw_image=float(dyaw0),
                )
                u_tol, v_tol = self._boresight_tol_for_click(
                    float(dpitch0), dyaw_image=float(dyaw0)
                )
                pitch_near = self._pitch_ok_for_align(
                    dpitch0=float(dpitch0),
                    pitch_err=float(pitch_err),
                    pitch_tol=float(pitch_tol),
                    pitch_trusted=bool(pitch_trusted),
                    pitch_open_sent=float(pitch_open_sent),
                    pitch_need_deg=float(pitch_need_deg),
                    v_chk=float(v_chk),
                    v_tol=float(v_tol),
                )
                if bore_ok and pitch_near:
                    print(
                        f"[VGCS:lrf] align ok via boresight iter={n + 1} "
                        f"att={att} verify=({u_chk:.3f},{v_chk:.3f})"
                    )
                    return att, True, float(dyaw0), float(dpitch0)
            if self._align_axes_ok(
                att,
                float(yaw_tgt),
                float(pitch_tgt),
                float(dpitch0),
                dyaw_image=float(dyaw0),
                pitch_open_sent=float(pitch_open_sent),
                pitch_trusted=bool(pitch_trusted),
            ):
                att = self._refine_align_axes(
                    att,
                    float(yaw_tgt),
                    float(pitch_tgt),
                    float(dyaw0),
                    float(dpitch0),
                    spd=float(spd),
                    skip_yaw_gay=bool(gap_yaw_sent),
                    click_u=float(click_u),
                    click_v=float(click_v),
                    att_start=att_start,
                )
                att = self._read_gimbal_attitude_deg() or att
                pitch_trusted = self._gac_pitch_trusted(float(att[1]), float(dpitch0))
                if self._align_axes_ok(
                    att,
                    float(yaw_tgt),
                    float(pitch_tgt),
                    float(dpitch0),
                    dyaw_image=float(dyaw0),
                    pitch_open_sent=float(pitch_open_sent),
                    pitch_trusted=bool(pitch_trusted),
                ):
                    bore_ok, u_chk, v_chk = self._verify_click_on_boresight(
                        click_u, click_v, att_start, att,
                        dpitch_image=float(dpitch0),
                        dyaw_image=float(dyaw0),
                    )
                    if bore_ok:
                        yaw_e = self._angle_err_deg(float(yaw_tgt), float(att[0]))
                        pitch_e = self._angle_err_deg(float(pitch_tgt), float(att[1]))
                        print(
                            f"[VGCS:lrf] align ok iter={n + 1} att={att} "
                            f"residual=({float(yaw_e):+.2f}°,{float(pitch_e):+.2f}°) "
                            f"verify=({u_chk:.3f},{v_chk:.3f})"
                        )
                        return att, True, float(dyaw0), float(dpitch0)
                    print(
                        f"[VGCS:lrf] align iter={n + 1} — click still at "
                        f"({u_chk:.3f},{v_chk:.3f}), need boresight (0.500,0.500)"
                    )
                    gap_pitch_sent = False
                    pitch_open_sent = min(
                        float(pitch_open_sent), pitch_need_deg * 0.55
                    )
            yaw_err = self._angle_err_deg(yaw_tgt, att[0])
            pitch_err = self._angle_err_deg(pitch_tgt, att[1])
            pitch_trusted = self._gac_pitch_trusted(float(att[1]), float(dpitch0))
            _, u_pre, v_pre = self._verify_click_on_boresight(
                click_u, click_v, att_start, att,
                dpitch_image=float(dpitch0),
                dyaw_image=float(dyaw0),
            )
            u_tol_pre, v_tol_pre = self._boresight_tol_for_click(
                float(dpitch0), dyaw_image=float(dyaw0)
            )
            pitch_ok = self._pitch_ok_for_align(
                dpitch0=float(dpitch0),
                pitch_err=float(pitch_err),
                pitch_tol=float(pitch_tol),
                pitch_trusted=bool(pitch_trusted),
                pitch_open_sent=float(pitch_open_sent),
                pitch_need_deg=float(pitch_need_deg),
                v_chk=float(v_pre),
                v_tol=float(v_tol_pre),
            )
            yaw_ok = abs(float(yaw_err)) <= float(yaw_tol)
            if self._align_boresight_authoritative(float(dyaw0), float(dpitch0)) and pitch_ok:
                yaw_ok = abs(float(u_pre) - 0.5) <= float(u_tol_pre)
            net_move = self._gimbal_total_move_deg(att_start, att)
            u_off = abs(float(u_pre) - 0.5)
            v_off = abs(float(v_pre) - 0.5)
            lock_u_tol, lock_v_tol = self._boresight_tol_for_click(
                float(dpitch0), dyaw_image=float(dyaw0), for_lock=True
            )
            still_off_boresight = (
                u_off > float(lock_u_tol) or v_off > float(lock_v_tol)
            )
            if net_move >= float(move_cap):
                if still_off_boresight and net_move < float(move_cap) * 1.25:
                    pass  # keep correcting — do not stop while click is still off-centre
                else:
                    print(
                        f"[VGCS:lrf] align stopped — net move {net_move:.1f}° "
                        f"(cap={move_cap:.0f}°) verify=({u_pre:.3f},{v_pre:.3f})"
                    )
                    break

            if not pitch_ok:
                spur = float(spd)
                v_off = abs(float(v_pre) - 0.5)
                use_bore_pitch = (
                    self._align_boresight_authoritative(float(dyaw0), float(dpitch0))
                    and v_off >= 0.010
                )
                if use_bore_pitch:
                    if v_off < 6.0 * float(v_tol_pre) / max(0.032, float(v_tol_pre)):
                        spur = min(spur, max(1.5, v_off * float(_LRF_FOV_V_DEG) * 0.5))
                    v_err_img = abs((float(v_pre) - 0.5) * float(_LRF_FOV_V_DEG))
                    dur = min(
                        float(_LRF_GIMBAL_AXIS_MAX_S),
                        v_err_img / max(1.5, spur) * 0.95 + 0.10,
                    )
                    rate = self._gsp_pitch_rate_for_boresight_v(float(v_pre), spur)
                    print(
                        f"[VGCS:lrf] align pitch boresight GSP "
                        f"at ({u_pre:.3f},{v_pre:.3f}) "
                        f"burst {rate:+.1f}°/s dur={dur:.2f}s"
                    )
                    self._hold_speed_direct_burst(0.0, rate, dur)
                    pitch_open_sent += spur * dur
                else:
                    if pitch_trusted and abs(float(pitch_err)) < 6.0:
                        spur = min(spur, max(1.5, abs(float(pitch_err)) * 1.2))
                    use_gap = (
                        pitch_need_deg >= float(_LRF_ALIGN_GAP_PITCH_MIN_DEG)
                        and not gap_pitch_sent
                    )
                    if use_gap or (
                        not pitch_trusted
                        and pitch_need_deg >= 1.0
                        and not gap_pitch_sent
                        and not self._align_steep_pitch_click(float(dpitch0))
                    ):
                        print(
                            f"[VGCS:lrf] align pitch GAP -> {pitch_tgt:.1f}° "
                            f"(need={pitch_need_deg:.1f}°)"
                        )
                        self._send_gap_pitch_direct(
                            float(pitch_tgt),
                            spur,
                            att_pitch=float(att[1]),
                        )
                        gap_pitch_sent = True
                        pitch_open_sent = max(
                            pitch_open_sent, pitch_need_deg * 0.95
                        )
                    else:
                        if pitch_trusted:
                            rate = self._gsp_pitch_rate_for_error(
                                float(pitch_err), spur
                            )
                            need_d = abs(float(pitch_err))
                        else:
                            rate = self._gsp_pitch_rate_for_image_offset(
                                float(dpitch0), spur
                            )
                            need_d = max(0.0, pitch_need_deg - pitch_open_sent)
                        dur = min(
                            float(_LRF_GIMBAL_AXIS_MAX_S),
                            need_d / max(1.5, spur) * 0.95 + 0.10,
                        )
                        print(
                            f"[VGCS:lrf] align pitch "
                            f"{'err' if pitch_trusted else 'open'}="
                            f"{pitch_err if pitch_trusted else pitch_need_deg - pitch_open_sent:+.1f}° "
                            f"burst {rate:+.1f}°/s dur={dur:.2f}s"
                        )
                        self._hold_speed_direct_burst(0.0, rate, dur)
                        pitch_open_sent += spur * dur
            elif not yaw_ok:
                spur = float(spd)
                if abs(float(yaw_err)) < 6.0:
                    spur = min(spur, max(1.5, abs(float(yaw_err)) * 1.15))
                _, u_bore, v_bore = self._verify_click_on_boresight(
                    click_u, click_v, att_start, att,
                    dpitch_image=float(dpitch0),
                    dyaw_image=float(dyaw0),
                )
                yaw_tgt_bore = self._yaw_target_for_boresight_u(float(att[0]), float(u_bore))
                yaw_err_bore = self._angle_err_deg(float(yaw_tgt_bore), float(att[0]))
                u_off = abs(float(u_bore) - 0.5)
                large_off = self._align_large_offset_click(float(dyaw0), float(dpitch0))
                use_boresight_gay = pitch_ok and u_off >= 0.010
                use_gay = (
                    not use_boresight_gay
                    and gay_attempts < _LRF_ALIGN_MAX_GAY_RETRIES
                    and not gap_yaw_sent
                    and abs(float(dyaw0)) >= 1.5
                    and not large_off
                )
                if use_boresight_gay:
                    spur = float(spd)
                    if abs(float(yaw_err_bore)) < 6.0:
                        spur = min(
                            spur, max(1.5, abs(float(yaw_err_bore)) * 1.15)
                        )
                    dur = min(
                        float(_LRF_GIMBAL_AXIS_MAX_S),
                        abs(float(yaw_err_bore)) / max(1.5, spur) * 0.95 + 0.10,
                    )
                    rate = self._gsy_yaw_rate_for_offset(
                        float(yaw_err_bore), spur
                    )
                    print(
                        f"[VGCS:lrf] align yaw boresight GSY err={float(yaw_err_bore):+.1f}° "
                        f"at ({u_bore:.3f},{v_bore:.3f}) "
                        f"burst {rate:+.1f}°/s dur={dur:.2f}s"
                    )
                    self._hold_speed_direct_burst(rate, 0.0, dur)
                elif use_gay:
                    if not gap_yaw_sent:
                        print(
                            f"[VGCS:lrf] align yaw GAY -> {yaw_tgt:.1f}° "
                            f"(need={abs(float(dyaw0)):.1f}°)"
                        )
                    else:
                        print(
                            f"[VGCS:lrf] align yaw GAY retry -> {yaw_tgt:.1f}° "
                            f"(err={float(yaw_err):+.1f}°)"
                        )
                    self._send_gay_yaw_direct(
                        float(yaw_tgt), spur, att_yaw=float(att[0])
                    )
                    gap_yaw_sent = True
                    gay_attempts += 1
                else:
                    dur = min(
                        float(_LRF_GIMBAL_AXIS_MAX_S),
                        abs(float(yaw_err)) / max(1.5, spur) * 0.95 + 0.10,
                    )
                    rate = self._gsy_yaw_rate_for_offset(float(yaw_err), spur)
                    print(
                        f"[VGCS:lrf] align yaw err={yaw_err:+.1f}° "
                        f"burst {rate:+.1f}°/s dur={dur:.2f}s"
                    )
                    self._hold_speed_direct_burst(rate, 0.0, dur)
            else:
                bore_ok, u_chk, v_chk = self._verify_click_on_boresight(
                    click_u, click_v, att_start, att,
                    dpitch_image=float(dpitch0),
                    dyaw_image=float(dyaw0),
                )
                if bore_ok:
                    print(
                        f"[VGCS:lrf] align ok iter={n + 1} att={att} "
                        f"verify=({u_chk:.3f},{v_chk:.3f})"
                    )
                    return att, True, float(dyaw0), float(dpitch0)
                pitch_open_sent = min(
                    float(pitch_open_sent), float(pitch_need_deg) * 0.45
                )
                gap_pitch_sent = False

            self._gimbal_stop_hard()
            time.sleep(_LRF_GIMBAL_SLEW_SETTLE_S)
            att_new = self._read_gimbal_attitude_deg()
            if att_new is not None:
                total_move += self._gimbal_total_move_deg(att, att_new)
                att = att_new
            if on_tick is not None:
                try:
                    on_tick()
                except Exception:
                    pass

        att_end = self._refine_align_axes(
            att,
            float(yaw_tgt),
            float(pitch_tgt),
            float(dyaw0),
            float(dpitch0),
            spd=float(spd),
            skip_yaw_gay=bool(gap_yaw_sent),
            click_u=float(click_u),
            click_v=float(click_v),
            att_start=att_start,
        )
        att_end = self._refine_boresight_pitch_gsy(
            att_end,
            float(click_u),
            float(click_v),
            att_start,
            float(dpitch0),
            float(dyaw0),
            spd=float(spd),
            max_passes=2,
        )
        att_end = self._refine_boresight_yaw_gsy(
            att_end,
            float(click_u),
            float(click_v),
            att_start,
            float(dpitch0),
            float(dyaw0),
            spd=float(spd),
            max_passes=5,
        )
        aim_ok, u_chk, v_chk = self._align_ok_from_boresight_and_axes(
            att_end,
            yaw_tgt=float(yaw_tgt),
            pitch_tgt=float(pitch_tgt),
            dpitch0=float(dpitch0),
            pitch_open_sent=float(pitch_open_sent),
            dyaw0=float(dyaw0),
            click_u=float(click_u),
            click_v=float(click_v),
            att_start=att_start,
        )
        move = self._gimbal_total_move_deg(att_start, att_end)
        print(
            f"[VGCS:lrf] align done att={att_start}->{att_end} "
            f"move={move:.1f}° ok={aim_ok}"
        )
        return att_end, aim_ok, float(dyaw0), float(dpitch0)

    def _wait_gimbal_at_angles(
        self,
        yaw_tgt: float,
        pitch_tgt: float,
        *,
        timeout_s: float = _LRF_GAM_WAIT_S,
    ) -> tuple[float, float] | None:
        deadline = time.monotonic() + max(0.5, float(timeout_s))
        last: tuple[float, float] | None = None
        while time.monotonic() < deadline:
            time.sleep(0.2)
            att = self._read_gimbal_attitude_deg()
            if att is None:
                continue
            last = att
            yaw_err = abs(self._angle_err_deg(float(yaw_tgt), att[0]))
            pitch_err = abs(self._angle_err_deg(float(pitch_tgt), att[1]))
            if (
                yaw_err <= _LRF_GAM_AIM_TOL_DEG
                and pitch_err <= _LRF_GAM_AIM_TOL_DEG
            ):
                return att
        return last

    def _point_gimbal_at_pixel_gam(
        self,
        x_px: int,
        y_px: int,
        att_now: tuple[float, float] | None,
    ) -> tuple[tuple[float, float] | None, bool]:
        """Point gimbal at click via GAM absolute angles (PROTOCAL §3.3.1)."""
        self._ensure_active_transport()
        if att_now is None:
            att_now = self._read_gimbal_attitude_deg()
        if att_now is None:
            print("[VGCS:lrf] GAM point skipped — no GAC attitude")
            return None, False
        dyaw, dpitch_img = self._pixel_boresight_offset_deg(x_px, y_px)
        yaw_tgt = self._gimbal_yaw_target_deg(float(att_now[0]), dyaw)
        pitch_tgt = self._gimbal_pitch_target_deg(float(att_now[1]), dpitch_img)
        if abs(dyaw) < 0.2 and abs(dpitch_img) < 0.2:
            return att_now, True
        print(
            f"[VGCS:lrf] GAM point px=({x_px},{y_px}) "
            f"att={att_now} -> target=({yaw_tgt:.2f},{pitch_tgt:.2f}) "
            f"offset=({dyaw:.1f}°,{dpitch_img:.1f}°)"
        )
        self._drop_pending_motion_commands()
        spd = float(_LRF_GAM_APPROACH_DPS)
        try:
            frame = build_top_frame(
                "GAM",
                {
                    "yaw": yaw_tgt,
                    "pitch": pitch_tgt,
                    "speed": spd,
                    "yaw_speed": spd,
                    "pitch_speed": spd,
                },
            )
            self._transport.send_and_receive(
                frame, expect_reply=False, log=True, timeout_s=0.12
            )
        except Exception as exc:
            print(f"[VGCS:lrf] GAM point failed: {exc}")
            return att_now, False
        time.sleep(_LRF_GAM_SETTLE_S)
        att_after = self._wait_gimbal_at_angles(yaw_tgt, pitch_tgt)
        aim_ok = self._gimbal_aim_ok(
            att_now,
            att_after,
            yaw_tgt=yaw_tgt,
            pitch_tgt=pitch_tgt,
            dyaw=dyaw,
            dpitch=dpitch_img,
        )
        move_deg = (
            self._gimbal_total_move_deg(att_now, att_after)
            if att_after is not None
            else 0.0
        )
        print(
            f"[VGCS:lrf] GAM point done att={att_now}->{att_after} "
            f"move={move_deg:.1f}° ok={aim_ok}"
        )
        return att_after, aim_ok

    def _send_gimbal_point_at_pixel(
        self,
        x_px: int,
        y_px: int,
        att_now: tuple[float, float] | None,
    ) -> tuple[tuple[float, float] | None, bool]:
        """Closed-loop point at click; returns (attitude, aim_ok)."""
        if not self._lrf_lock_move_gimbal():
            if att_now is None:
                att_now = self._read_gimbal_attitude_deg()
            return att_now, True
        self._ensure_active_transport()
        if att_now is None:
            att_now = self._read_gimbal_attitude_deg()
        if att_now is None:
            print("[VGCS:lrf] gimbal slew skipped — no GAC attitude")
            return None, False
        dyaw, dpitch_img = self._pixel_boresight_offset_deg(x_px, y_px)
        yaw_tgt = self._gimbal_yaw_target_deg(float(att_now[0]), dyaw)
        pitch_tgt = self._gimbal_pitch_target_deg(float(att_now[1]), dpitch_img)
        if abs(dyaw) < 0.2 and abs(dpitch_img) < 0.2:
            return att_now, True
        print(
            f"[VGCS:lrf] gimbal slew px=({x_px},{y_px}) "
            f"att={att_now} -> target=({yaw_tgt:.2f},{pitch_tgt:.2f}) "
            f"offset=({dyaw:.1f}°,{dpitch_img:.1f}°) "
            f"endpoint={self._active_host}:{self._active_port}"
        )
        self._drop_pending_motion_commands()
        att_after = self._slew_gimbal_open_loop_offset(
            dyaw, dpitch_img, att_now
        )
        self._gimbal_stop_hard()
        aim_ok = self._gimbal_aim_ok(
            att_now,
            att_after,
            yaw_tgt=yaw_tgt,
            pitch_tgt=pitch_tgt,
            dyaw=dyaw,
            dpitch=dpitch_img,
        )
        move_deg = (
            self._gimbal_total_move_deg(att_now, att_after)
            if att_after is not None
            else 0.0
        )
        print(
            f"[VGCS:lrf] gimbal slew done att={att_now}->{att_after} "
            f"move={move_deg:.1f}° ok={aim_ok}"
        )
        return att_after, aim_ok

    @staticmethod
    def _slr_median(values: list[float]) -> float:
        s = sorted(float(v) for v in values)
        n = len(s)
        if n <= 0:
            return 0.0
        mid = n // 2
        if n % 2:
            return float(s[mid])
        return (float(s[mid - 1]) + float(s[mid])) / 2.0

    @staticmethod
    def _slr_trimmed_median(values: list[float], *, trim: int = 1) -> float:
        s = sorted(float(v) for v in values)
        n = len(s)
        if n <= 0:
            return 0.0
        if n <= max(1, 2 * int(trim)):
            return SkydroidTopUdpAdapter._slr_median(s)
        core = s[int(trim) : n - int(trim)]
        return SkydroidTopUdpAdapter._slr_median(core)

    @staticmethod
    def _calibrate_slr_m(raw_m: float) -> float:
        """Optional field calibration: VGCS_LRF_OFFSET_M and VGCS_LRF_SCALE env vars."""
        try:
            scale = float(os.environ.get("VGCS_LRF_SCALE", "1") or "1")
            offset = float(os.environ.get("VGCS_LRF_OFFSET_M", "0") or "0")
        except ValueError:
            scale, offset = 1.0, 0.0
        return float(raw_m) * scale + offset

    @staticmethod
    def _slr_use_trigger() -> bool:
        """C13 field units usually need SLR write-01 before read; opt out with VGCS_LRF_TRIGGER=0."""
        env = str(os.environ.get("VGCS_LRF_TRIGGER", "") or "").strip().lower()
        if env in ("0", "false", "no", "off"):
            return False
        return True

    def _slr_probe_ports(self) -> tuple[int, ...]:
        active = int(self._active_port or self._transport._port or 5000)
        if self._one_address():
            return (active,)
        ordered: list[int] = [active]
        for port in _C13_PROBE_PORTS:
            p = int(port)
            if p not in ordered:
                ordered.append(p)
        return tuple(ordered)

    def _slr_probe_targets(self) -> tuple[tuple[str, int], ...]:
        """(host, port) pairs to try for SLR: active host first, then other known
        hosts. The RC-relay endpoint forwards GAC attitude but often NOT the laser
        rangefinder, so the direct camera IP must be tried even when GAC is on relay."""
        active_host = str(self._active_host or self._transport._host or "").strip()
        hosts: list[str] = []
        if active_host:
            hosts.append(active_host)
        for h in [] if self._one_address() else list(getattr(self, "_hosts", []) or []):
            hs = str(h or "").strip()
            if hs and hs not in hosts:
                hosts.append(hs)
        ports = self._slr_probe_ports()
        targets: list[tuple[str, int]] = []
        for h in hosts:
            for p in ports:
                targets.append((h, int(p)))
        return tuple(targets)

    def _fire_slr_trigger(self, *, dest: str = _LRF_SLR_DEST_LASER) -> None:
        try:
            self._transport.send_and_receive(
                build_slr_trigger(dest=str(dest)),
                expect_reply=False,
                log=False,
                timeout_s=0.25,
            )
        except Exception:
            pass
        time.sleep(0.15)

    @staticmethod
    def _pick_slr_readings(
        laser_m: float | None,
        system_m: float | None,
        *,
        log: bool = False,
    ) -> float | None:
        """Prefer E-class (laser module); D-class is system/image path (PROTOCAL §2.2.2)."""
        if laser_m is not None and system_m is not None:
            if abs(float(laser_m) - float(system_m)) > _LRF_SLR_DIVERGE_WARN_M and log:
                print(
                    f"[VGCS:lrf] SLR E(laser)={float(laser_m):.1f} m "
                    f"D(system)={float(system_m):.1f} m — using E"
                )
            return float(laser_m)
        if laser_m is not None:
            return float(laser_m)
        if system_m is not None:
            return float(system_m)
        return None

    @staticmethod
    def _payload_is_slr_reply(payload: bytes) -> bool:
        dec = parse_top_frame(payload)
        return dec is not None and str(dec.command or "").upper() == "SLR"

    def _transmit_slr_read(
        self,
        frame: bytes,
        *,
        log: bool,
        retries: int = _LRF_SLR_QUERY_RETRIES,
    ) -> bytes | None:
        """Send SLR read; drain stray GAC/GAA datagrams on the shared UDP socket."""
        for attempt in range(max(1, int(retries))):
            try:
                self._transport.send_and_receive(
                    frame,
                    expect_reply=False,
                    log=log and attempt == 0,
                    timeout_s=0.08,
                )
            except Exception:
                pass
            reply = self._transport.receive_matching(
                self._payload_is_slr_reply,
                timeout_s=1.15 if attempt == 0 else 0.75,
                log=False,
            )
            if reply is not None:
                return reply
            if log:
                print(
                    f"[VGCS:lrf] SLR no reply (retry {attempt + 1}/{max(1, int(retries))})"
                )
            time.sleep(0.06)
        return None

    def _attitude_from_cache(self) -> tuple[float, float] | None:
        st = self.get_status_cached()
        if not st.supported:
            return None
        if st.yaw_deg is None and st.pitch_deg is None:
            return None
        return float(st.yaw_deg or 0.0), float(st.pitch_deg or 0.0)

    @staticmethod
    def _slr_still_climbing(samples: list[float], eps: float = _LRF_CLIMB_EPS_M) -> bool:
        if len(samples) < 2:
            return False
        return float(samples[-1]) > float(samples[-2]) + float(eps)

    @staticmethod
    def _slr_converged(samples: list[float], n: int = _LRF_CONVERGE_SAMPLES) -> float | None:
        if len(samples) < n:
            return None
        tail = [float(v) for v in samples[-n:]]
        if max(tail) - min(tail) > _LRF_STABLE_EPS_M:
            return None
        if SkydroidTopUdpAdapter._slr_still_climbing(tail):
            return None
        if len(tail) >= 5:
            return SkydroidTopUdpAdapter._slr_trimmed_median(tail, trim=1)
        return SkydroidTopUdpAdapter._slr_median(tail)

    @staticmethod
    def _slr_still_settling(samples: list[float], elapsed: float) -> bool:
        """True while SLR drift after tracker slew suggests readings have not plateaued."""
        if len(samples) < 4:
            return elapsed < _LRF_POST_MOVE_MIN_WAIT_S
        if elapsed < _LRF_POST_MOVE_MIN_WAIT_S:
            return True
        n = min(len(samples), _LRF_SETTLE_WINDOW)
        window = [float(v) for v in samples[-n:]]
        drift = abs(window[-1] - window[0])
        if drift >= _LRF_SETTLE_MIN_DRIFT_M and elapsed < _LRF_POST_MOVE_SETTLE_S:
            return True
        if len(samples) >= 8 and elapsed < _LRF_POST_MOVE_SETTLE_S:
            mid = SkydroidTopUdpAdapter._slr_median(samples[-8:-4])
            recent = SkydroidTopUdpAdapter._slr_median(samples[-4:])
            if abs(recent - mid) > 0.8:
                return True
        if len(window) >= 6 and elapsed < _LRF_POST_MOVE_SETTLE_S:
            half = max(2, n // 2)
            first = SkydroidTopUdpAdapter._slr_median(window[:half])
            second = SkydroidTopUdpAdapter._slr_median(window[half:])
            if abs(second - first) > 1.0:
                return True
        return False

    @staticmethod
    def _slr_samples_moved_from_baseline(
        samples: list[float], baseline_m: float | None
    ) -> bool:
        if baseline_m is None:
            return False
        base = float(baseline_m)
        return any(abs(float(s) - base) >= _LRF_MOVED_MIN_M for s in samples)

    @staticmethod
    def _slr_post_move_samples(
        samples: list[float], baseline_m: float | None
    ) -> list[float]:
        if baseline_m is None:
            return []
        base = float(baseline_m)
        for i, s in enumerate(samples):
            if abs(float(s) - base) >= _LRF_MOVED_MIN_M:
                return [float(v) for v in samples[i:]]
        return []

    @staticmethod
    def _gimbal_attitude_moved(
        before: tuple[float, float] | None,
        after: tuple[float, float] | None,
        *,
        min_deg: float = _LRF_GIMBAL_MOVE_MIN_DEG,
    ) -> bool | None:
        if before is None or after is None:
            return None
        dy = abs(float(after[0]) - float(before[0]))
        dp = abs(float(after[1]) - float(before[1]))
        return dy >= float(min_deg) or dp >= float(min_deg)

    @staticmethod
    def _lrf_lock_drift_threshold_deg(
        att_lock_ref: tuple[float, float],
        att_before: tuple[float, float] | None,
        *,
        align_ok: bool,
    ) -> float:
        base = float(_LRF_LOCK_GIMBAL_DRIFT_MAX_DEG)
        if not align_ok:
            return base
        extra = float(_LRF_LOCK_GIMBAL_DRIFT_ALIGN_OK_EXTRA_DEG)
        if att_before is not None:
            align_move = SkydroidTopUdpAdapter._gimbal_total_move_deg(
                att_before, att_lock_ref
            )
            extra = max(extra, min(10.0, align_move * 0.35))
        return base + extra

    @staticmethod
    def _lrf_lock_gimbal_drift_abort(
        att_lock_ref: tuple[float, float],
        att_now: tuple[float, float],
        *,
        align_ok: bool,
        threshold_deg: float,
        slr_converged: bool,
        elapsed_s: float,
        min_wait_s: float,
    ) -> bool:
        """Abort lock on gimbal wander — but not on C13 GAC yaw lag when SLR already plateaus."""
        if slr_converged:
            return False
        move = SkydroidTopUdpAdapter._gimbal_total_move_deg(att_lock_ref, att_now)
        if float(elapsed_s) < float(min_wait_s):
            return move > float(_LRF_LOCK_GIMBAL_DRIFT_HARD_CAP_DEG)
        dpitch = abs(float(att_now[1]) - float(att_lock_ref[1]))
        if align_ok and dpitch < float(_LRF_LOCK_GIMBAL_DRIFT_ALIGN_OK_PITCH_STABLE_DEG):
            dyaw = abs(float(att_now[0]) - float(att_lock_ref[0]))
            return dyaw > float(threshold_deg)
        return move > float(threshold_deg)

    @staticmethod
    def _gimbal_total_move_deg(
        before: tuple[float, float] | None,
        after: tuple[float, float] | None,
    ) -> float:
        if before is None or after is None:
            return 0.0
        dy = float(after[0]) - float(before[0])
        dp = float(after[1]) - float(before[1])
        return float((dy * dy + dp * dp) ** 0.5)

    @staticmethod
    def _slr_moved_enough(
        value_m: float,
        baseline_m: float | None,
        *,
        min_m: float = _LRF_MOVED_MIN_M,
    ) -> bool:
        if baseline_m is None:
            return False
        return abs(float(value_m) - float(baseline_m)) >= float(min_m)

    def _try_accept_stable_slr(
        self,
        samples: list[float],
        *,
        elapsed: float,
        align_ok: bool = False,
    ) -> float | None:
        """Accept a stable post-GOT SLR median (no stale-baseline gate)."""
        need_n = int(
            _LRF_CONVERGE_SAMPLES_ALIGNED if align_ok else _LRF_CONVERGE_SAMPLES
        )
        min_wait = 0.0 if align_ok else float(_LRF_LOCK_MIN_WAIT_S)
        if len(samples) < need_n:
            return None
        if float(elapsed) < min_wait:
            return None
        tail = [float(v) for v in samples[-need_n:]]
        converged = self._slr_converged(tail, need_n)
        if converged is None:
            return None
        if len(tail) >= 3 and self._slr_still_climbing(tail[-3:]):
            return None
        return float(converged)

    def _accept_align_ok_prelock_slr(
        self,
        pre_slr: float,
        click_offset_deg: float,
    ) -> float | None:
        """Verified boresight slew but C13 gave no post-aim SLR — keep pre-lock at short range."""
        pre = float(pre_slr)
        if pre > 10.0:
            return None
        if not self._slr_plausible_after_slew(pre, pre, float(click_offset_deg)):
            return None
        print(
            f"[VGCS:lrf] lock ok from pre-lock SLR {float(pre_slr):.1f} m "
            f"(align ok, post-slew SLR had no reply)"
        )
        return float(pre_slr)

    def _accept_align_phase_slr(
        self,
        align_samples: list[float],
        pre_slr: float | None,
        click_offset_deg: float,
    ) -> float | None:
        """Use stable SLR readings collected while slewing (post-poll often fails on C13)."""
        if len(align_samples) < 2:
            return None
        vals = [float(v) for v in align_samples]
        if pre_slr is not None:
            pre = max(0.5, float(pre_slr))
            near = [v for v in vals if v < pre * 0.55]
            tail = near[-6:] if len(near) >= 2 else vals[-4:]
        else:
            tail = vals[-4:]
        if len(tail) < 2:
            return None
        spread = max(tail) - min(tail)
        if spread > max(4.0, float(_LRF_STABLE_EPS_M) * 8.0):
            return None
        med = float(self._slr_median(tail))
        if not self._slr_plausible_after_slew(pre_slr, med, float(click_offset_deg)):
            return None
        print(
            f"[VGCS:lrf] lock ok from align-phase SLR median={med:.1f} m "
            f"(samples={tail}, post-slew poll had no reply)"
        )
        return med

    def _try_accept_gimbal_slew_slr(
        self,
        samples: list[float],
        baseline_m: float | None,
        att_before: tuple[float, float] | None,
        att_now: tuple[float, float] | None,
        *,
        gimbal_slew_mono: float | None,
        yaw_tgt: float | None = None,
        pitch_tgt: float | None = None,
        dyaw: float = 0.0,
        dpitch: float = 0.0,
        align_ok: bool = False,
    ) -> float | None:
        """Accept stable SLR after click-to-aim slew (range may match baseline on same facade)."""
        need_n = int(
            _LRF_CONVERGE_SAMPLES_ALIGNED if align_ok else _LRF_CONVERGE_SAMPLES
        )
        if gimbal_slew_mono is None or len(samples) < need_n:
            return None
        settle_s = (
            float(_LRF_GIMBAL_SLR_SETTLE_ALIGN_OK_S)
            if align_ok
            else float(_LRF_GIMBAL_SLR_SETTLE_S)
        )
        if settle_s > 0.0 and time.monotonic() - float(gimbal_slew_mono) < settle_s:
            return None
        if att_before is None or att_now is None:
            return None
        if yaw_tgt is not None and pitch_tgt is not None and not align_ok:
            pitch_open = (
                abs(float(dpitch)) * 0.95
                if not self._gac_pitch_trusted(float(att_now[1]), float(dpitch))
                else 0.0
            )
            if not self._align_aim_satisfied(
                att_now,
                float(yaw_tgt),
                float(pitch_tgt),
                float(dpitch),
                pitch_open_sent_deg=float(pitch_open),
            ):
                return None
        tail = [float(v) for v in samples[-need_n:]]
        converged = self._slr_converged(tail, need_n)
        if converged is None:
            return None
        if len(tail) >= 3 and self._slr_still_climbing(tail[-3:]):
            return None
        if align_ok:
            click_off = self._expected_offset_deg(float(dyaw), float(dpitch))
            if not self._slr_plausible_after_slew(
                baseline_m, float(converged), float(click_off)
            ):
                return None
            if self._slr_suspicious_near_field_lock(
                baseline_m, float(converged), float(click_off)
            ):
                print(
                    f"[VGCS:lrf] lock rejected — SLR {float(baseline_m or 0):.1f} m "
                    f"-> {float(converged):.1f} m looks like near-field ground, not "
                    f"the {float(click_off):.0f}° click target; pick again on the feature"
                )
                return None
            return float(converged)
        gimbal_move = self._gimbal_total_move_deg(att_before, att_now)
        if (
            baseline_m is not None
            and not self._slr_moved_from_baseline(converged, baseline_m)
            and gimbal_move < _LRF_GIMBAL_MOVE_MIN_DEG
        ):
            return None
        return float(converged)

    def _try_accept_lrf_lock_slr(
        self,
        samples: list[float],
        *,
        elapsed: float,
        pre_slr: float | None,
        align_attempted: bool,
        align_ok: bool = True,
        click_offset_deg: float,
        hold_gimbal: bool = False,
        hold_slant_boresight: bool = False,
    ) -> float | None:
        """Stable SLR after lock; reject unchanged range when click is off laser boresight."""
        stable = self._try_accept_stable_slr(samples, elapsed=elapsed, align_ok=align_ok)
        if stable is None:
            return None
        off_centre = float(click_offset_deg) >= 3.0
        unchanged = (
            pre_slr is not None
            and abs(float(stable) - float(pre_slr)) < _LRF_MOVED_MIN_M
            and not self._slr_still_climbing(samples[-3:])
        )
        if align_attempted and align_ok:
            if not self._slr_plausible_after_slew(
                pre_slr, float(stable), float(click_offset_deg)
            ):
                return None
            return float(stable)
        if hold_slant_boresight and hold_gimbal and unchanged:
            # DOOAF facade: the laser hit at the crosshair is ground truth — trust it.
            # (Do not reject on heuristics; that fights the operator and ping-pongs.)
            print(
                f"[VGCS:lrf] hold-slant lock ok — stable SLR {float(stable):.1f} m "
                f"at crosshair (click {float(click_offset_deg):.1f}° off marks facade UV)"
            )
            return float(stable)
        if align_attempted and off_centre and unchanged:
            print(
                f"[VGCS:lrf] lock rejected — range {float(stable):.1f} m "
                f"unchanged from pre-lock {float(pre_slr):.1f} m "
                f"(gimbal slew did not reach target?)"
            )
            return None
        if hold_gimbal and off_centre and unchanged:
            print(
                f"[VGCS:lrf] lock rejected — range {float(stable):.1f} m unchanged "
                f"with click {float(click_offset_deg):.1f}° off laser aim — "
                f"aim gimbal at the new target first"
            )
            return None
        return float(stable)

    @staticmethod
    def _slr_tail_stable(samples: list[float], n: int = 3) -> tuple[float, float] | None:
        if len(samples) < n:
            return None
        tail = samples[-n:]
        spread = max(tail) - min(tail)
        if spread > _LRF_STABLE_EPS_M:
            return None
        return SkydroidTopUdpAdapter._slr_median(tail), spread

    def _note_slr_sample(self, value_m: float) -> None:
        # Distance is frozen after lock — ignore live SLR datagrams while locked.
        with self._status_lock:
            if self._lrf_locked:
                return
            self._laser_range_m = float(value_m)
            self._laser_range_mono = time.monotonic()

    def _refine_slr_estimate(
        self,
        on_sample: Callable[[float], None] | None,
        *,
        coarse_m: float | None = None,
    ) -> float | None:
        """Extra SLR polls after coarse converge — median filters jitter / late slew."""
        if coarse_m is not None:
            buf = [float(coarse_m)]
            for _ in range(2):
                time.sleep(max(0.08, float(_LRF_LOCK_POLL_S)))
                reading = self._query_slr_distance_m(log=False, fresh=True)
                if reading is None:
                    continue
                buf.append(float(reading))
            if len(buf) >= 3 and max(buf) - min(buf) <= _LRF_STABLE_EPS_M:
                refined = float(self._slr_median(buf))
                print(f"[VGCS:lrf] refine quick median={refined:.1f} m from {buf}")
                if on_sample is not None:
                    try:
                        on_sample(refined)
                    except Exception:
                        pass
                return refined

        buf: list[float] = []
        start_mono = time.monotonic()
        deadline = start_mono + _LRF_REFINE_HOLD_S
        max_deadline = start_mono + _LRF_REFINE_HOLD_S + _LRF_REFINE_EXTEND_S

        def _emit(value_m: float) -> None:
            if on_sample is None:
                return
            try:
                on_sample(float(value_m))
            except Exception:
                pass

        while time.monotonic() < deadline and len(buf) < _LRF_REFINE_SAMPLES:
            time.sleep(_LRF_LOCK_POLL_S)
            reading = self._query_slr_distance_m(log=False, fresh=True)
            if reading is None:
                continue
            buf.append(float(reading))
            _emit(float(reading))
            if (
                len(buf) >= 3
                and self._slr_still_climbing(buf[-3:])
                and deadline < max_deadline
            ):
                deadline = min(deadline + 0.45, max_deadline)
        if not buf:
            return None
        tail_n = min(_LRF_REFINE_SAMPLES, len(buf))
        tail = [float(v) for v in buf[-tail_n:]]
        refined = self._slr_trimmed_median(tail, trim=1) if len(tail) >= 5 else self._slr_median(tail)
        if len(buf) >= 5 and buf[-1] > buf[0] + 2.0:
            upper = sorted(tail)[max(0, len(tail) - max(3, len(tail) // 2)) :]
            if upper:
                refined = self._slr_median(upper)
        print(f"[VGCS:lrf] refine median={refined:.1f} m from {buf}")
        return float(refined)

    @staticmethod
    def _slr_moved_from_baseline(value_m: float, baseline_m: float | None) -> bool:
        if baseline_m is None:
            return False
        return abs(float(value_m) - float(baseline_m)) >= _LRF_MOVED_MIN_M

    def _read_gimbal_attitude_deg_median(
        self, *, n: int = 3, gap_s: float = 0.06
    ) -> tuple[float, float] | None:
        """Median GAC yaw/pitch over several reads (C13 yaw often lags one sample after slew)."""
        yaws: list[float] = []
        pitches: list[float] = []
        for i in range(max(1, int(n))):
            if i:
                time.sleep(float(gap_s))
            att = self._read_gimbal_attitude_deg(use_cache=False)
            if att is None:
                continue
            yaws.append(float(att[0]))
            pitches.append(float(att[1]))
        if not yaws:
            return self._read_gimbal_attitude_deg(use_cache=True)
        yaws.sort()
        pitches.sort()
        mid = len(yaws) // 2
        return yaws[mid], pitches[mid]

    def _read_gimbal_attitude_deg(self, *, use_cache: bool = True) -> tuple[float, float] | None:
        """Blocking GAC read on the active probe endpoint (retries + recent cache fallback)."""
        self._ensure_active_transport()
        active_port = int(self._transport._port)
        try:
            for attempt in range(3):
                try:
                    reply = self._transport.send_and_receive(
                        build_gac_query(),
                        expect_reply=True,
                        log=False,
                        timeout_s=0.55 if attempt else 0.45,
                    )
                except Exception:
                    time.sleep(0.05)
                    continue
                if not reply:
                    time.sleep(0.04)
                    continue
                dec = parse_top_frame(reply)
                yaw, pitch = extract_attitude_deg(dec)
                if yaw is None and pitch is None:
                    time.sleep(0.04)
                    continue
                return float(yaw or 0.0), float(pitch or 0.0)
            if use_cache:
                st = self.get_status_cached()
                age = time.monotonic() - float(st.updated_mono or 0.0)
                if st.supported and age < 2.5:
                    cached = self._attitude_from_cache()
                    if cached is not None:
                        return cached
            return None
        finally:
            self._transport._port = active_port

    @staticmethod
    def _lrf_lock_move_gimbal(*, hold_gimbal: bool | None = None) -> bool:
        """Default: slew gimbal to click on LRF lock. Set VGCS_LRF_HOLD_GIMBAL=1 for manual aim."""
        if hold_gimbal is True:
            return False
        if hold_gimbal is False:
            return True
        if str(os.environ.get("VGCS_LRF_HOLD_GIMBAL", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return False
        if str(os.environ.get("VGCS_LRF_MOVE_GIMBAL", "") or "").strip().lower() in (
            "0",
            "false",
            "no",
            "off",
        ):
            return False
        return True

    @staticmethod
    def _lrf_flip_x() -> bool:
        """Companion RTSP X is mirrored vs PROTOCAL GOT 1280×720 (field C13)."""
        if str(os.environ.get("VGCS_LRF_FLIP_X", "") or "").strip().lower() in (
            "0",
            "false",
            "no",
            "off",
        ):
            return False
        if str(os.environ.get("VGCS_LRF_FLIP_X", "") or "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return True
        return False

    @staticmethod
    def normalize_lrf_click_uv(u: float, v: float) -> tuple[float, float]:
        """Optional extra X flip via VGCS_LRF_FLIP_X (screen mirror is in map click norm)."""
        uf = max(0.0, min(1.0, float(u)))
        vf = max(0.0, min(1.0, float(v)))
        if SkydroidTopUdpAdapter._lrf_flip_x():
            uf = 1.0 - uf
        return float(uf), float(vf)

    @staticmethod
    def _hold_max_click_offset_deg() -> float:
        try:
            return float(
                os.environ.get(
                    "VGCS_LRF_HOLD_MAX_OFFSET_DEG",
                    str(_LRF_HOLD_MAX_CLICK_OFFSET_DEG),
                )
                or _LRF_HOLD_MAX_CLICK_OFFSET_DEG
            )
        except ValueError:
            return float(_LRF_HOLD_MAX_CLICK_OFFSET_DEG)

    def lock_lrf_target_at_norm(
        self,
        u: float,
        v: float,
        *,
        frame_w: int = _LRF_FRAME_W,
        frame_h: int = _LRF_FRAME_H,
        on_sample: Callable[[float], None] | None = None,
        hold_gimbal: bool | None = None,
        hold_slant_boresight: bool = False,
    ) -> float | None:
        """C13 LRF lock: slew gimbal to click (default), then confirm stable E-class SLR."""
        if not self.gimbal_telemetry_ok():
            return None
        move_gimbal = self._lrf_lock_move_gimbal(hold_gimbal=hold_gimbal)
        fw = _LRF_FRAME_W
        fh = _LRF_FRAME_H
        u_in, v_in = float(u), float(v)
        if self._lrf_flip_x():
            u, v = self.normalize_lrf_click_uv(u_in, v_in)
        else:
            u, v = u_in, v_in
        x_px = max(0, min(fw, int(round(max(0.0, min(1.0, float(u))) * fw))))
        y_px = max(0, min(fh, int(round(max(0.0, min(1.0, float(v))) * fh))))
        self._ensure_active_transport()
        active_port = int(self._active_port)
        dist_m: float | None = None
        samples: list[float] = []
        lock_started_mono = time.monotonic()
        # When the camera last stopped turning for this lock. A range counts
        # as measured for the lock when a shot was fired after it.
        aim_final_mono = lock_started_mono

        def _emit_sample(value_m: float) -> None:
            if on_sample is None:
                return
            try:
                on_sample(float(value_m))
            except Exception:
                pass

        def _emit_slr_live(*, fresh: bool = False, log: bool = False) -> float | None:
            reading = self._query_slr_distance_m(log=log, fresh=fresh)
            if reading is not None:
                _emit_sample(float(reading))
            return reading

        try:
            with self._status_lock:
                prev_locked_m = (
                    float(self._lrf_locked_distance_m)
                    if self._lrf_locked and self._lrf_locked_distance_m is not None
                    else None
                )
                prev_lock_xy = (
                    (int(self._lrf_lock_x), int(self._lrf_lock_y))
                    if self._lrf_locked
                    else None
                )
                instant_slr = self._laser_range_m
                # DOOAF / observation may start a new pick while adapter still locked.
                self._lrf_locked = False
                self._lrf_locked_distance_m = None

            if instant_slr is not None:
                _emit_sample(float(instant_slr))

            att_before = self._read_gimbal_attitude_deg()
            dyaw, dpitch_img = self._pixel_boresight_offset_deg(x_px, y_px)
            click_offset_deg = self._expected_offset_deg(dyaw, dpitch_img)
            print(
                f"[VGCS:lrf] lock start px=({x_px},{y_px}) "
                f"att={att_before} offset=({dyaw:.1f}°,{dpitch_img:.1f}°) "
                f"mode={'click-to-aim' if move_gimbal else 'hold-gimbal'} "
                f"click=({u_in:.3f},{v_in:.3f}) frame=({u:.3f},{v:.3f})"
            )

            if not move_gimbal:
                max_off = self._hold_max_click_offset_deg()
                if float(click_offset_deg) > float(max_off):
                    if hold_slant_boresight:
                        print(
                            f"[VGCS:lrf] hold slant — click {click_offset_deg:.1f}° "
                            f"off laser boresight; reading SLR along crosshair "
                            f"(target aim stays at click UV)"
                        )
                    else:
                        print(
                            f"[VGCS:lrf] lock rejected — click {click_offset_deg:.1f}° "
                            f"off laser aim (max {max_off:.1f}°). "
                            f"Aim gimbal so the target is under the centre crosshair, then click."
                        )
                        return None

            pre_slr_available = self._query_slr_distance_m(log=False, fresh=False)
            if pre_slr_available is None:
                pre_slr_available = self._query_slr_distance_m(log=True, fresh=True)
            if pre_slr_available is None:
                if move_gimbal:
                    print(
                        "[VGCS:lrf] pre-lock SLR unavailable — slewing gimbal anyway "
                        "(range will be read after aim; DEM fallback if SLR stays offline)"
                    )
                else:
                    print(
                        "[VGCS:lrf] lock failed — cannot read SLR (check C13 TOP link)"
                    )
                    return None

            pre_slr = self._read_slr_prelock_median()
            if pre_slr is not None:
                print(f"[VGCS:lrf] pre-lock SLR={float(pre_slr):.1f} m (median)")
                _emit_sample(float(pre_slr))

            if (
                not move_gimbal
                and not hold_slant_boresight
                and prev_locked_m is not None
                and pre_slr is not None
                and prev_lock_xy is not None
            ):
                dx = float(x_px - prev_lock_xy[0])
                dy = float(y_px - prev_lock_xy[1])
                moved_px = (dx * dx + dy * dy) ** 0.5
                if (
                    moved_px >= float(_LRF_HOLD_MIN_PIXEL_MOVE_PX)
                    and abs(float(pre_slr) - float(prev_locked_m)) < _LRF_MOVED_MIN_M
                ):
                    print(
                        f"[VGCS:lrf] lock rejected — range still {float(pre_slr):.1f} m "
                        f"at new click ({moved_px:.0f}px away); "
                        f"re-aim gimbal until live SLR shows the new target range"
                    )
                    return None

            self._send_got_mark_only(x_px, y_px, frame_w=fw, frame_h=fh)

            if (
                move_gimbal
                and float(click_offset_deg) < float(_LRF_FAST_LOCK_OFFSET_DEG)
            ):
                reading = pre_slr or _emit_slr_live(fresh=True, log=True)
                if reading is not None:
                    elapsed = time.monotonic() - lock_started_mono
                    print(
                        f"[VGCS:lrf] fast lock ok range={float(reading):.1f} m "
                        f"(offset={float(click_offset_deg):.1f}°, t={elapsed:.1f}s)"
                    )
                    dist_m = self._lock_range_from_a_fired_shot(
                        float(reading), since_mono=lock_started_mono, on_sample=on_sample
                    )
                    if dist_m is None:
                        with self._status_lock:
                            self._laser_range_m = None
                            self._laser_range_mono = 0.0
                        return None
                    with self._status_lock:
                        self._lrf_locked = True
                        self._lrf_lock_x = x_px
                        self._lrf_lock_y = y_px
                        self._lrf_locked_distance_m = float(dist_m)
                        self._laser_range_m = float(dist_m)
                        self._laser_range_mono = time.monotonic()
                    return dist_m

            align_ok = True
            align_dyaw, align_dpitch = float(dyaw), float(dpitch_img)
            yaw_tgt: float | None = None
            pitch_tgt: float | None = None
            gimbal_slew_mono: float | None = None
            att_lock_ref = att_before
            got_sent = True
            align_slr_samples: list[float] = []

            if move_gimbal:
                if att_before is None:
                    print("[VGCS:lrf] lock failed — no GAC attitude for gimbal slew")
                    return None
                if float(click_offset_deg) >= _LRF_ALIGN_MIN_OFFSET_DEG:
                    print(
                        f"[VGCS:lrf] click-to-aim — slewing gimbal to px=({x_px},{y_px}) "
                        f"offset=({dyaw:.1f}°,{dpitch_img:.1f}°)"
                    )
                    gimbal_slew_mono = time.monotonic()

                    align_tick_n = 0

                    def _align_tick() -> None:
                        nonlocal align_tick_n
                        align_tick_n += 1
                        use_fresh = align_tick_n % 3 == 0 or not align_slr_samples
                        reading = self._query_slr_distance_m(
                            log=False, fresh=bool(use_fresh)
                        )
                        if reading is not None:
                            align_slr_samples.append(float(reading))
                            _emit_sample(float(reading))

                    att_after, align_ok, align_dyaw, align_dpitch = (
                        self._align_laser_boresight_to_pixel(
                            x_px,
                            y_px,
                            att_before,
                            on_tick=_align_tick,
                        )
                    )
                    att_lock_ref = att_after or att_before
                    yaw_tgt = self._gimbal_yaw_target_deg(
                        float(att_before[0]), float(align_dyaw)
                    )
                    pitch_tgt = self._gimbal_pitch_target_deg(
                        float(att_before[1]), float(align_dpitch)
                    )
                    if not align_ok:
                        print(
                            "[VGCS:lrf] lock failed — gimbal could not aim at click "
                            "(try a closer target or use gimbal sticks)"
                        )
                        return None
                    print(
                        f"[VGCS:lrf] slew done att={att_before}->{att_lock_ref} "
                        f"target=({yaw_tgt:.1f},{pitch_tgt:.1f})"
                    )
                else:
                    print("[VGCS:lrf] click near boresight — skipping slew")
                    gimbal_slew_mono = time.monotonic()
            else:
                print(
                    f"[VGCS:lrf] hold gimbal — lock SLR at current aim "
                    f"(offset=({dyaw:.1f}°,{dpitch_img:.1f}°), no camera move)"
                )
                if click_offset_deg >= 5.0:
                    print(
                        "[VGCS:lrf] hint: SLR measures along the laser, not the video click — "
                        "aim the building at frame centre with the gimbal first, then click to lock"
                    )
                gimbal_slew_mono = time.monotonic()

            if move_gimbal and align_ok and gimbal_slew_mono is not None:
                pitch_ch = abs(float(align_dpitch))
                settle_s = float(_LRF_POST_ALIGN_SLR_SETTLE_S) + (
                    0.35 if pitch_ch > 1.5 else 0.0
                )
                time.sleep(settle_s)
                self._gimbal_stop_hard()
                time.sleep(0.15)
                aim_final_mono = time.monotonic()
                att_refreshed = self._read_gimbal_attitude_deg_median(n=3, gap_s=0.06)
                if att_refreshed is not None:
                    att_lock_ref = att_refreshed
                if not align_slr_samples:
                    for burst_i in range(5):
                        time.sleep(0.14)
                        reading = self._query_slr_distance_m(
                            log=burst_i == 0, fresh=True
                        )
                        if reading is None:
                            continue
                        align_slr_samples.append(float(reading))
                        samples.append(float(reading))
                        _emit_sample(float(reading))
                elif align_slr_samples:
                    samples.extend(float(v) for v in align_slr_samples[-4:])

            post_got_wait = 0.0

            att_latest = att_lock_ref
            start_mono = time.monotonic()
            deadline = start_mono + (
                _LRF_LOCK_MAX_WAIT_S + (2.0 if move_gimbal and gimbal_slew_mono else 0.0)
            )

            min_wait = (
                float(_LRF_POST_ALIGN_SLR_SETTLE_S)
                if move_gimbal and gimbal_slew_mono is not None and align_ok
                else (
                    _LRF_POST_MOVE_MIN_WAIT_S
                    if move_gimbal and gimbal_slew_mono is not None
                    else _LRF_LOCK_MIN_WAIT_S
                )
            )

            post_polls = 0
            while time.monotonic() < deadline:
                elapsed = time.monotonic() - start_mono
                time.sleep(_LRF_LOCK_POLL_S)
                post_polls += 1
                use_fresh = post_polls > 4
                reading = self._query_slr_distance_m(
                    log=len(samples) == 0 and post_polls <= 2,
                    fresh=bool(use_fresh),
                )
                if reading is None:
                    continue
                samples.append(float(reading))
                att_now = self._attitude_from_cache() or self._read_gimbal_attitude_deg()
                if att_now is not None:
                    att_latest = att_now
                drift_thresh = self._lrf_lock_drift_threshold_deg(
                    att_lock_ref, att_before, align_ok=bool(align_ok)
                )
                slr_settled = (
                    self._slr_converged(samples[-3:], 2) is not None
                    if len(samples) >= 2
                    else False
                )
                if att_lock_ref and att_now and self._lrf_lock_gimbal_drift_abort(
                    att_lock_ref,
                    att_now,
                    align_ok=bool(align_ok),
                    threshold_deg=drift_thresh,
                    slr_converged=bool(slr_settled),
                    elapsed_s=elapsed,
                    min_wait_s=min_wait,
                ):
                    print(
                        f"[VGCS:lrf] lock aborted — gimbal drift during lock "
                        f"{att_lock_ref}->{att_now} (thresh={drift_thresh:.1f}°)"
                    )
                    return None
                _emit_sample(float(reading))
                print(
                    f"[VGCS:lrf] SLR sample {reading:.1f} m "
                    f"(n={len(samples)}, t={elapsed:.1f}s)"
                )

                if elapsed < min_wait:
                    continue

                if move_gimbal and gimbal_slew_mono is not None:
                    stable = self._try_accept_gimbal_slew_slr(
                        samples,
                        pre_slr,
                        att_before,
                        att_latest,
                        gimbal_slew_mono=gimbal_slew_mono,
                        yaw_tgt=yaw_tgt,
                        pitch_tgt=pitch_tgt,
                        dyaw=align_dyaw,
                        dpitch=align_dpitch,
                        align_ok=bool(align_ok),
                    )
                else:
                    stable = self._try_accept_lrf_lock_slr(
                        samples,
                        elapsed=elapsed,
                        pre_slr=pre_slr,
                        align_attempted=move_gimbal,
                        align_ok=align_ok,
                        click_offset_deg=click_offset_deg,
                        hold_gimbal=not move_gimbal,
                        hold_slant_boresight=hold_slant_boresight,
                    )
                if stable is not None:
                    print(
                        f"[VGCS:lrf] lock stable {stable:.1f} m "
                        f"(att={att_before}->{att_latest})"
                    )
                    if align_ok:
                        dist_m = float(stable)
                    else:
                        dist_m = self._refine_slr_estimate(
                            on_sample, coarse_m=float(stable)
                        ) or float(stable)
                    _emit_sample(float(dist_m))
                    break

            if dist_m is None and samples:
                if move_gimbal and gimbal_slew_mono is not None:
                    stable = self._try_accept_gimbal_slew_slr(
                        samples,
                        pre_slr,
                        att_before,
                        att_latest,
                        gimbal_slew_mono=gimbal_slew_mono,
                        yaw_tgt=yaw_tgt,
                        pitch_tgt=pitch_tgt,
                        dyaw=align_dyaw,
                        dpitch=align_dpitch,
                        align_ok=bool(align_ok),
                    )
                else:
                    stable = self._try_accept_lrf_lock_slr(
                        samples,
                        elapsed=time.monotonic() - start_mono,
                        pre_slr=pre_slr,
                        align_attempted=move_gimbal,
                        align_ok=align_ok,
                        click_offset_deg=click_offset_deg,
                        hold_gimbal=not move_gimbal,
                        hold_slant_boresight=hold_slant_boresight,
                    )
                if stable is not None:
                    if align_ok:
                        dist_m = float(stable)
                    else:
                        dist_m = self._refine_slr_estimate(
                            on_sample, coarse_m=float(stable)
                        ) or float(stable)
                else:
                    print(
                        f"[VGCS:lrf] lock rejected — SLR did not stabilize "
                        f"(samples={samples[-5:]})"
                    )

            if dist_m is None and align_ok and align_slr_samples:
                fallback = self._accept_align_phase_slr(
                    align_slr_samples,
                    pre_slr,
                    click_offset_deg,
                )
                if fallback is not None:
                    dist_m = float(fallback)
                    _emit_sample(dist_m)

            if (
                dist_m is None
                and align_ok
                and pre_slr is not None
                and not samples
            ):
                fallback = self._accept_align_ok_prelock_slr(
                    float(pre_slr),
                    click_offset_deg,
                )
                if fallback is not None:
                    dist_m = float(fallback)
                    _emit_sample(dist_m)

            if dist_m is not None:
                dist_m = self._lock_range_from_a_fired_shot(
                    float(dist_m), since_mono=aim_final_mono, on_sample=on_sample
                )

            with self._status_lock:
                if dist_m is not None:
                    self._lrf_locked = True
                    self._lrf_lock_x = x_px
                    self._lrf_lock_y = y_px
                    self._lrf_locked_distance_m = float(dist_m)
                    self._laser_range_m = float(dist_m)
                    self._laser_range_mono = time.monotonic()
                else:
                    self._lrf_locked = False
                    self._lrf_locked_distance_m = None
                    self._laser_range_m = None
                    self._laser_range_mono = 0.0
            if dist_m is not None:
                elapsed = time.monotonic() - lock_started_mono
                print(
                    f"[VGCS:lrf] lock ok range={dist_m:.1f} m "
                    f"(samples={len(samples)}, t={elapsed:.1f}s)"
                )
            else:
                print(
                    f"[VGCS:lrf] lock failed — no stable range "
                    f"(samples={len(samples)})"
                )
            return dist_m
        except Exception as exc:
            print(f"[VGCS:lrf] lock exception: {exc}")
            with self._status_lock:
                self._lrf_locked = False
            return None
        finally:
            self._transport._port = active_port

    def _query_slr_distance_m(self, *, log: bool = False, fresh: bool = False) -> float | None:
        """SLR read: E-class laser module first, D-class fallback (PROTOCAL §2.2.2 / §4.22)."""
        self._ensure_active_transport()
        active_port = int(self._transport._port)
        active_host = str(self._transport._host)
        laser_q = build_slr_query(dest=_LRF_SLR_DEST_LASER)
        system_q = build_slr_query(dest=_LRF_SLR_DEST_SYSTEM)
        trigger = bool(fresh and self._slr_use_trigger())
        dist_m: float | None = None
        laser_m: float | None = None
        system_m: float | None = None
        laser_reply: bytes | None = None
        system_reply: bytes | None = None
        try:
            for host, port in self._slr_probe_targets():
                self._transport._host = str(host)
                self._transport._port = int(port)
                if trigger:
                    self._fire_slr_trigger(dest=_LRF_SLR_DEST_LASER)
                    self._transmit_slr_read(laser_q, log=False)
                    time.sleep(_LRF_SLR_SHOT_SETTLE_S)
                laser_reply = self._transmit_slr_read(laser_q, log=log)
                system_reply = self._transmit_slr_read(system_q, log=False)
                laser_m = (
                    parse_slr_distance_from_payload(laser_reply)
                    if laser_reply is not None
                    else None
                )
                system_m = (
                    parse_slr_distance_from_payload(system_reply)
                    if system_reply is not None
                    else None
                )
                dist_m = self._pick_slr_readings(laser_m, system_m, log=log)
                if dist_m is not None:
                    if log and (int(port) != int(active_port) or str(host) != active_host):
                        print(
                            f"[VGCS:lrf] SLR ok on {host}:{int(port)} "
                            f"(active gimbal {active_host}:{int(active_port)})"
                        )
                    break
            if dist_m is None:
                if log:
                    print(
                        "[VGCS:lrf] SLR read failed — no valid E/D reply. "
                        "Laser not answering on this link (RC relay forwards gimbal "
                        "attitude but not the rangefinder). Connect the PC directly to "
                        "the camera (Ethernet to 192.168.144.108) for LRF."
                    )
                return None
            dist_m = self._calibrate_slr_m(float(dist_m))
            self._slr_answered_on = (
                str(host),
                int(port),
                _LRF_SLR_DEST_LASER if laser_m is not None else _LRF_SLR_DEST_SYSTEM,
            )
            if trigger:
                self._slr_fired_ok_mono = time.monotonic()
            if log:
                hx = slr_raw_hex(laser_reply or system_reply or b"")
                print(
                    f"[VGCS:lrf] SLR reply hex={hx} "
                    f"range={float(dist_m):.1f} m "
                    f"(E={laser_m}, D={system_m})"
                )
            if not self._lrf_locked:
                with self._status_lock:
                    self._laser_range_m = float(dist_m)
                    self._laser_range_mono = time.monotonic()
            return float(dist_m)
        except Exception:
            return None
        finally:
            self._transport._host = active_host
            self._transport._port = active_port

    def _fire_and_read_slr(self) -> float | None:
        """Fire the laser once, now, and return what that shot measured.

        The steps of a fresh _query_slr_distance_m (the shot, a read, a short
        wait, the read that counts), on the address that last answered and
        with fewer tries: a camera that gives nothing for the shot costs
        about three seconds here, and not the half minute of a full query
        over every address.
        """
        answered = getattr(self, "_slr_answered_on", None)
        active_host = str(self._transport._host)
        active_port = int(self._transport._port)
        host, port, dest = answered or (active_host, active_port, _LRF_SLR_DEST_LASER)
        query = build_slr_query(dest=str(dest))
        try:
            self._transport._host = str(host)
            self._transport._port = int(port)
            self._fire_slr_trigger(dest=_LRF_SLR_DEST_LASER)
            self._transmit_slr_read(query, log=False, retries=1)
            time.sleep(_LRF_SLR_SHOT_SETTLE_S)
            reply = self._transmit_slr_read(query, log=True, retries=2)
            dist = parse_slr_distance_from_payload(reply) if reply is not None else None
            if dist is None:
                return None
            self._slr_fired_ok_mono = time.monotonic()
            return float(self._calibrate_slr_m(float(dist)))
        except Exception:
            return None
        finally:
            self._transport._host = active_host
            self._transport._port = active_port

    @staticmethod
    def _slr_shots_agree(a_m: float, b_m: float) -> bool:
        """Two shots at one aim. At a long range and a flat angle the beam lies
        along the ground, and shots a moment apart differ by some metres."""
        return abs(float(a_m) - float(b_m)) <= max(
            float(_LRF_MOVED_MIN_M), _LRF_SHOTS_AGREE_FRACTION * 0.5 * (float(a_m) + float(b_m))
        )

    def _lock_range_from_a_fired_shot(
        self,
        accepted_m: float,
        *,
        since_mono: float,
        on_sample: Callable[[float], None] | None = None,
    ) -> float | None:
        """The range of a lock, backed by a laser shot fired at the lock's own aim.

        A lock is made from reads of the camera's SLR value. A read returns
        the value the camera holds, and the camera measures when it is told
        to (the shot, "write 01"). The lock tries reads first and fires only
        when the reads give nothing, so with a value left in the camera it
        could finish without one shot. On 2026-10-08 a lock made in flight,
        83 m up over open ground, gave 18.5 m.

        So when no shot fired since ``since_mono`` has given a range, one is
        fired now. A camera that gives nothing for the shot does not make the
        lock fail: the value read is kept, and the log says that it is not
        confirmed. None, no lock, only when the value held and two shots are
        three different ranges: then the laser is not on one thing, and a lock
        is a range that stands still. Not tried on a camera yet.
        """
        accepted = float(accepted_m)
        if not self._slr_use_trigger():
            return accepted
        if float(getattr(self, "_slr_fired_ok_mono", 0.0) or 0.0) >= float(since_mono):
            return accepted
        shot = self._fire_and_read_slr()
        if shot is None:
            print(
                f"[VGCS:lrf] lock range {accepted:.1f} m is the value the camera held: "
                "a shot fired now gave no range (NOT confirmed)"
            )
            return accepted
        if abs(shot - accepted) < _LRF_MOVED_MIN_M:
            print(
                f"[VGCS:lrf] lock range {accepted:.1f} m confirmed by a shot fired now "
                f"({shot:.1f} m)"
            )
            return accepted
        second = self._fire_and_read_slr()
        if second is not None and abs(second - accepted) < _LRF_MOVED_MIN_M:
            print(
                f"[VGCS:lrf] lock range {accepted:.1f} m confirmed by the second of two "
                f"shots fired now ({shot:.1f} m, {second:.1f} m)"
            )
            return accepted
        if second is None:
            # One shot measured now, at this aim, against a value of unknown age.
            fired, second_text = shot, "nothing"
        elif self._slr_shots_agree(shot, second):
            fired, second_text = 0.5 * (shot + second), f"{second:.1f} m"
        else:
            print(
                f"[VGCS:lrf] lock rejected: three ranges at one aim, the camera held "
                f"{accepted:.1f} m, shots fired now gave {shot:.1f} m and {second:.1f} m"
            )
            return None
        print(
            f"[VGCS:lrf] lock range CORRECTED to {fired:.1f} m: the camera held "
            f"{accepted:.1f} m, shots fired now gave {shot:.1f} m and {second_text}"
        )
        if on_sample is not None:
            try:
                on_sample(float(fired))
            except Exception:
                pass
        return float(fired)

    def unlock_lrf(self) -> None:
        """Stop visual track and clear locked LRF reading."""
        self.stop_visual_track()
        active_port = int(self._transport._port)
        try:
            stop = build_sum_track(confirm=False)
            self._transport.send_and_receive(
                stop, expect_reply=False, log=True, timeout_s=0.08
            )
        except Exception:
            pass
        finally:
            self._transport._port = active_port
        with self._status_lock:
            self._lrf_locked = False
            self._lrf_armed = False
            self._laser_range_m = None
            self._laser_range_mono = 0.0
            self._lrf_locked_distance_m = None
            self._lrf_lock_x = 0
            self._lrf_lock_y = 0

    def gimbal_telemetry_ok(self) -> bool:
        with self._status_lock:
            return bool(self._status.supported)

    def control_link_note(self) -> str:
        """Words for the screen while a TCP camera takes this PC's connection but does not answer
        it (row B35), else "".

        The client's V20, 2026-12-21: with the camera app on the RC connected first, the exe's
        connections were accepted and never answered (no angles, no torch, no zoom), and nothing
        on the screen said why. The V20 serves one controller at a time. The transport opens a
        new connection after a silence, and the camera serves one opened after it is free.
        """
        if not self._one_address():
            return ""
        try:
            state = self._transport.link_state()
            silent_s = float(state.get("silent_s") or 0.0)
            reopen_s = float(state.get("reopen_s") or 0.0)
        except Exception:
            return ""
        if not state.get("accepts") or silent_s < _HELD_NOTICE_S:
            return ""
        name = "The V20" if self._profile.zoom_model == "c20_port" else "The camera"
        return (
            f"{name} takes this PC's connection but has not answered for {int(silent_s)} s. "
            "It serves one controller at a time, so another device, such as the camera app on the RC, "
            f"may have it. Close that app. VGCS connects again every {int(round(reopen_s))} s."
        )

    def _watch_control_link(self) -> None:
        """Say in the log when the camera stops and starts answering this PC (row B35), once each."""
        note = self.control_link_note()
        held_since = float(getattr(self, "_held_since_mono", 0.0) or 0.0)
        host, port = self._transport._host, self._transport._port
        if note and held_since <= 0.0:
            try:
                silent_s = float(self._transport.link_state().get("silent_s") or 0.0)
            except Exception:
                silent_s = 0.0
            self._held_since_mono = time.monotonic() - silent_s
            print(f"[VGCS:skydroid] gimbal port {host}:{port}: {note}")
        elif not note and held_since > 0.0:
            self._held_since_mono = 0.0
            try:
                state = self._transport.link_state()
            except Exception:
                state = {}
            took_s = time.monotonic() - held_since
            if state.get("accepts"):
                print(f"[VGCS:skydroid] gimbal port {host}:{port}: answers this PC again, after {took_s:.0f} s "
                      f"({int(state.get('silent_reopens') or 0)} new connections so far)")
            else:
                print(f"[VGCS:skydroid] gimbal port {host}:{port}: no longer takes a connection "
                      f"(after {took_s:.0f} s without an answer)")

    def get_status_cached(self) -> GimbalStatus:
        with self._status_lock:
            return self._status

    def get_status(self) -> GimbalStatus:
        """Non-blocking: returns last background poll result (safe on UI thread)."""
        return self.get_status_cached()

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._probe_finished.clear()
        self._transport.start_listener()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()
        self._status_poller = threading.Thread(target=self._status_loop, daemon=True)
        self._status_poller.start()
        self._probe_thread = threading.Thread(target=self._probe_endpoints_bg, daemon=True)
        self._probe_thread.start()
        self._sync_c20_port()

    def stop(self) -> None:
        if self._cancel_lens_timer():
            # Never leave a C20's lens zooming: its stop goes out before the link closes.
            try:
                self._send_lens_frame("stop")
            except Exception:
                pass
        self._running = False
        try:
            self._queue.put_nowait(("NOOP", {}, False))
        except Exception:
            pass
        self._transport.close()
        port, self._c20_port = self._c20_port, None
        if port is not None:
            port.close()

    def ptz(self, action: str) -> None:
        action_l = str(action or "").strip().lower()
        if action_l == "stop":
            self.ptz_stop_burst(count=3)
            return
        commands = self._profile.ptz_commands.get(action_l, [])
        if not commands:
            return
        self._enqueue(commands, {}, False)

    def set_speed(self, yaw: float, pitch: float) -> None:
        y = float(yaw)
        p = float(pitch)
        if (
            _m14_split_axis_speed_enabled()
            and abs(y) >= 1e-6
            and abs(p) >= 1e-6
        ):
            # See _m14_split_axis_speed_enabled() / _send_split_axis_speed —
            # sends GSY+GSP (proven single-axis) instead of GSM (unproven
            # combined) as one atomic queue item, not two separate enqueue
            # calls (which the motion-command coalescing logic would drop
            # one half of — see _drop_pending_motion_commands).
            self._enqueue(["GSY_GSP_SPLIT"], {"yaw": y, "pitch": p}, False)
            return
        commands = self._speed_commands_for(y, p)
        if not commands:
            return
        self._enqueue(commands, {"yaw": y, "pitch": p}, False)

    def set_angle(self, yaw: float, pitch: float) -> None:
        self.set_angle_axes(yaw_deg=float(yaw), pitch_deg=float(pitch))

    def set_angle_axes(
        self,
        *,
        yaw_deg: float | None = None,
        pitch_deg: float | None = None,
        approach_speed_dps: float = 25.0,
    ) -> None:
        """Absolute angle on one or both axes (GAY/GAP/GAM)."""
        params: dict[str, object] = {"speed": float(approach_speed_dps)}
        if yaw_deg is not None and pitch_deg is not None:
            self._enqueue(
                ["GAM"],
                {**params, "yaw": float(yaw_deg), "pitch": float(pitch_deg)},
                False,
            )
        elif yaw_deg is not None:
            self._enqueue(["GAY"], {**params, "yaw": float(yaw_deg)}, False)
        elif pitch_deg is not None:
            self._enqueue(["GAP"], {**params, "pitch": float(pitch_deg)}, False)

    @staticmethod
    def _speed_commands_for(yaw: float, pitch: float) -> list[str]:
        """Pick GSY / GSP / GSM so a zero axis does not mask the other (TOP spec)."""
        ay = abs(float(yaw)) >= 1e-6
        ap = abs(float(pitch)) >= 1e-6
        if not ay and not ap:
            return ["GSM"]
        if ay and ap:
            return ["GSM"]
        if ay:
            return ["GSY"]
        if ap:
            return ["GSP"]
        return []

    def camera_record_set(self, on: bool) -> None:
        """Start (REC 01) or stop (REC 00) the camera's own recording to its SD card.

        Until 2026-10-26 every call sent REC 01, so a stop never stopped the camera (task AL).
        A C20 takes it on its camera port instead (row B26).
        """
        self._camera_record_on = bool(on)
        if self.zoom_is_c20_port():
            self._enqueue(["C20_CAPTURE"], {"what": "record start" if on else "record stop"}, False)
            return
        self._enqueue(self._profile.camera_commands.get("record_toggle", []), {"on": bool(on)}, True)

    def camera_record_toggle(self) -> None:
        """Stop when the last call started the recording, else start."""
        self.camera_record_set(not bool(getattr(self, "_camera_record_on", False)))

    def camera_photo(self) -> None:
        if self.zoom_is_c20_port():
            self._enqueue(["C20_CAPTURE"], {"what": "photo"}, False)  # its camera port (row B26)
            return
        self._enqueue(self._profile.camera_commands.get("photo", []), {}, True)

    def camera_torch_set(self, on: bool) -> None:
        """Switch the torch (the V20, row B27). Skydroid's SDK writes it as text on the gimbal
        connection (``C20Gimbal.toggleLED``) and reads nothing back."""
        self._torch_on = bool(on)
        self._enqueue(["TORCH"], {"on": bool(on)}, False)

    def torch_on(self) -> bool:
        """The torch as it was last told (off at the start)."""
        return bool(self._torch_on)

    def _send_torch(self, on: bool) -> None:
        self._ensure_active_transport()
        host, port = self._transport._host, self._transport._port
        word = "on" if on else "off"
        try:
            self._transport.send_and_receive(
                c20_camera.build_torch(on), expect_reply=False, log=True, timeout_s=0.05, host=host, port=port)
        except Exception as ex:
            print(f"[VGCS:skydroid] torch {word}: not sent ({ex!r}) host={host}:{port}", flush=True)
            return
        print(f"[VGCS:skydroid] torch {word} host={host}:{port}", flush=True)

    def camera_zoom(self, level: float) -> None:
        if self.zoom_is_lens_pulse() or self.zoom_is_c20_port():
            return  # no absolute zoom: the lens zooms while it is told to
        if self.zoom_is_dzm_step():
            # No absolute zoom on a DZM-step camera: a "level" is not a step
            # and the step->magnification formula is unknown. The one absolute
            # state we can command is the wide end.
            if float(level) <= 1.0 + 1e-6:
                self.camera_zoom_home()
            return
        self._enqueue(["ZOOM_BURST"], {"level": float(level)}, False)

    def camera_zoom_step(self, direction: int) -> None:
        if self.zoom_is_lens_pulse() or self.zoom_is_c20_port():
            self._lens_pulse(int(direction))
            return
        if self.zoom_is_dzm_step():
            d = 1 if int(direction) > 0 else (-1 if int(direction) < 0 else 0)
            if d == 0:
                return
            with self._zoom_lock:
                top = max(0, int(self._profile.zoom_step_max))
                self._zoom_cmd_net_steps = max(0, min(top, self._zoom_cmd_net_steps + d))
            self._enqueue(["DZM_STEP"], {"direction": d}, False)
            return
        self._enqueue(["C13_ZOOM_STEP"], {"direction": int(direction)}, False)

    # --- Lens-pulse zoom (the C20, task AN) ---------------------------------------
    # Client video 2026-10-27 (the app, test build 14): the C13's step (ZMC, DZM, ZMC stop at once)
    # did not zoom a C20. Its lens takes ZMC to M while it zooms, then a stop, and says nothing back.

    def zoom_is_lens_pulse(self) -> bool:
        return str(getattr(self._profile, "zoom_model", "") or "") == ZOOM_MODEL_LENS_PULSE

    def _lens_pulse(self, direction: int) -> None:
        d = 1 if int(direction) > 0 else (-1 if int(direction) < 0 else 0)
        if d == 0:
            return
        with self._zoom_lock:
            if d > 0:
                self._lens_at_one = False  # zoomed in: how far, it does not say
            self._lens_clicks = max(0, self._lens_clicks + d)
            self._c20_moved_mono = time.monotonic()
        self._enqueue(["LENS_ZOOM"], {"action": "in" if d > 0 else "out"}, False)
        self._arm_lens_timer(_LENS_ZOOM_PULSE_S, home=False)

    def _arm_lens_timer(self, seconds: float, *, home: bool) -> None:
        """The stop after a click, or the end of a "1x" run. A new one takes the place of the old one."""
        def due() -> None:
            with self._zoom_lock:
                if self._lens_stop_timer is not timer:
                    return  # replaced or cancelled meanwhile
                self._lens_stop_timer = None
                self._lens_homing = False
                if home:
                    self._lens_at_one = True  # zoomed out long enough: at 1x (it does not say)
            self._enqueue(["LENS_ZOOM"], {"action": "stop"}, False)

        timer = threading.Timer(float(seconds), due)
        timer.daemon = True
        with self._zoom_lock:
            old, self._lens_stop_timer = self._lens_stop_timer, timer
            self._lens_homing = bool(home)
        if old is not None:
            old.cancel()
        timer.start()

    def _cancel_lens_timer(self) -> bool:
        """Cancel a pending lens stop or "1x" run. True when one was pending (the lens was moving)."""
        with self._zoom_lock:
            timer, self._lens_stop_timer = self._lens_stop_timer, None
            self._lens_homing = False
        if timer is None:
            return False
        timer.cancel()
        return True

    def _send_lens_frame(self, action: str) -> None:
        if self.zoom_is_c20_port():
            # Its camera port (row B10): Skydroid's packets, and its zoom asked a moment after a stop.
            packet = {"in": c20_camera.build_zoom_in(), "out": c20_camera.build_zoom_out()}.get(
                action, c20_camera.build_zoom_stop())
            self._c20_send(packet, what=f"zoom {action}")
            if action not in ("in", "out"):
                timer = threading.Timer(_C20_ASK_AFTER_STOP_S, lambda: self._enqueue(["C20_ASK"], {}, False))
                timer.daemon = True
                timer.start()
            return
        self._ensure_active_transport()
        frame = build_lens_zoom(action)
        try:
            print(f"[VGCS:skydroid] lens zoom {action} host={self._transport._host}:{self._transport._port}")
        except Exception:
            pass
        self._transport.send_and_receive(frame, expect_reply=False, log=True, timeout_s=0.05)

    def lens_at_one(self) -> bool:
        with self._zoom_lock:
            return bool(self._lens_at_one)

    # --- The C20's camera port (row B10, Skydroid's RC SDK, 2026-11-03) -------------
    # Its zoom takes Skydroid's binary packets on TCP 8100, beside TOP on 5000 (c20_camera.py), with
    # the clicks, stops and "1x" run of a lens zoom above. It says its zoom there.

    def zoom_is_c20_port(self) -> bool:
        return str(getattr(self._profile, "zoom_model", "") or "") == ZOOM_MODEL_C20_PORT

    def _sync_c20_port(self) -> None:
        """Open the camera port of a C20 at the camera's address; close it for another camera."""
        want = self.zoom_is_c20_port()
        host = str(getattr(self._transport, "_host", "") or "")
        port = self._c20_port
        if port is not None and (not want or port.address[0] != host):
            self._c20_port = None
            port.close()
            port = None
        if want and port is None and host:
            port = c20_camera.C20CameraPort(
                host, c20_camera.PORT, log=lambda text: print(text, flush=True),
                trace=self._c20_trace_to_log(host),
            )
            port.start()
            self._c20_port = port

    def _c20_trace_to_log(self, host: str) -> Callable[[str, bytes], None] | None:
        """The camera port's packets, in hex, into the timed log of the camera's commands
        (logs/skydroid_top_udp.log) beside the gimbal's (row B33: the client's V20 stopped its
        video twice, and nothing said what reached its camera port just before)."""
        log_path = str(getattr(self._transport, "_log_path", "") or "")
        if not log_path:
            return None
        target = f"{host}:{c20_camera.PORT}"

        def trace(direction: str, packet: bytes) -> None:
            append_top_log(log_path, direction, packet.hex().upper().encode("ascii"), target)

        return trace

    def _c20_send(self, packet: bytes, *, what: str = "") -> bool:
        port = self._c20_port
        sent = port is not None and port.send(packet)
        if what:
            try:
                print(f"[VGCS:skydroid] C20 camera port: {what}{'' if sent else ' (not connected)'}", flush=True)
            except Exception:
                pass
        return sent

    def _c20_capture(self, what: str) -> None:
        """A photo, a record start or a record stop on its camera port (row B26). The log says
        its answer as Skydroid's SDK reads it: done, failed, or none."""
        packet = {
            "photo": c20_camera.build_photo(),
            "record start": c20_camera.build_record_start(),
        }.get(what, c20_camera.build_record_stop())
        port = self._c20_port
        before = port.capture_replies()[0] if port is not None else 0
        if not self._c20_send(packet, what=what) or port is None:
            return

        def answer() -> None:
            count, done, raw = port.capture_replies()
            if count == before:
                text = f"no answer in {_C20_CAPTURE_WAIT_S:g} s"
            elif done:
                text = f"done, the camera says ({raw})"
            else:
                text = f"the camera answered with less than Skydroid's SDK takes as done ({raw})"
            try:
                print(f"[VGCS:skydroid] C20 camera port: {what}: {text}", flush=True)
            except Exception:
                pass

        timer = threading.Timer(_C20_CAPTURE_WAIT_S, answer)
        timer.daemon = True
        timer.start()

    def _c20_ask_if_due(self) -> None:
        """Its zoom every _C20_ASK_EVERY_S from the status loop (Skydroid's own app can zoom it too)."""
        if self._c20_port is None or not self.zoom_is_c20_port():
            return
        now = time.monotonic()
        if now >= self._c20_ask_due_mono:
            self._c20_ask_due_mono = now + _C20_ASK_EVERY_S
            self._enqueue(["C20_ASK"], {}, False)

    def c20_zoom_x(self) -> int | None:
        """The zoom the C20 said since it last zoomed (1 to 22), or None."""
        port = self._c20_port
        if port is None:
            return None
        with self._zoom_lock:
            moved = self._c20_moved_mono
        if port.zoom_said_mono() <= moved:
            return None
        return port.zoom_x(max_age_s=_DZM_STEP_FRESH_S)

    def _c20_watch_home(self, run: threading.Timer | None) -> None:
        """While a C20's "1x" run lasts: ask its zoom, and stop the run as soon as it says 1x."""
        started = time.monotonic()
        while self._running:
            with self._zoom_lock:
                if run is None or self._lens_stop_timer is not run:
                    return  # the run ended, or a click ended it
            self._enqueue(["C20_ASK"], {}, False)
            port = self._c20_port
            if port is not None and port.zoom_said_mono() > started and port.zoom_x() == 1:
                if self._cancel_lens_timer():
                    with self._zoom_lock:
                        self._lens_at_one = True
                    self._enqueue(["LENS_ZOOM"], {"action": "stop"}, False)
                return
            time.sleep(_C20_HOME_ASK_S)

    def lens_homing(self) -> bool:
        """A "1x" run is under way: the lens zooms out to its wide end."""
        with self._zoom_lock:
            return bool(self._lens_homing)

    def lens_zoom_clicks(self) -> int:
        """Zoom-in clicks not zoomed out again since the last "1x" run (the zoom rail counts them)."""
        with self._zoom_lock:
            return int(self._lens_clicks)

    # --- DZM-step zoom (C14 Pro) ---------------------------------------------

    def zoom_is_dzm_step(self) -> bool:
        return str(getattr(self._profile, "zoom_model", "") or "") == ZOOM_MODEL_DZM_STEP

    def camera_zoom_home(self) -> None:
        """Short-focus lens at 1x - the one zoom state whose FOV is known."""
        if self.zoom_is_c20_port():
            # Out until it says 1x (_c20_watch_home stops it then), at most _C20_HOME_S.
            with self._zoom_lock:
                self._lens_clicks = 0
                self._c20_moved_mono = time.monotonic()
            self._enqueue(["LENS_ZOOM"], {"action": "out"}, False)
            self._arm_lens_timer(_C20_HOME_S, home=True)
            with self._zoom_lock:
                run = self._lens_stop_timer
            threading.Thread(target=self._c20_watch_home, args=(run,), daemon=True).start()
            return
        if self.zoom_is_lens_pulse():
            with self._zoom_lock:
                self._lens_clicks = 0
            self._enqueue(["LENS_ZOOM"], {"action": "out"}, False)
            self._arm_lens_timer(_LENS_HOME_S, home=True)
            return
        if not self.zoom_is_dzm_step():
            return
        with self._zoom_lock:
            self._zoom_cmd_net_steps = 0
        self._enqueue(["DZM_HOME"], {}, False)

    def camera_select_lens(self, lens: str) -> None:
        """Jump to the ``"short"`` or ``"long"`` visible lens (DZM 0D / 0C)."""
        if not self.zoom_is_dzm_step():
            return
        name = str(lens or "").strip().lower()
        target = next((ln for ln in self._profile.lenses if ln.name == name), None)
        if target is None:
            return
        with self._zoom_lock:
            self._zoom_cmd_net_steps = int(target.dzm_step_min)
        self._enqueue(["DZM_LENS"], {"lens": name}, False)

    def zoom_step_reported(self, *, max_age_s: float = _DZM_STEP_FRESH_S) -> int | None:
        """The DZM step the camera last reported, or None if never / too old."""
        with self._zoom_lock:
            step = self._zoom_step_reported
            ts = float(self._zoom_step_reported_mono or 0.0)
        if step is None or ts <= 0.0:
            return None
        if (time.monotonic() - ts) > max(0.5, float(max_age_s)):
            return None
        return int(step)

    def zoom_step_best(self) -> tuple[int, bool]:
        """``(step, reported)``: the camera's own figure when fresh, else our count.

        The fallback is the same trust model C13 runs on all the time (the level
        we commanded); it is blind to zooming done on the handset.
        """
        step = self.zoom_step_reported()
        if step is not None:
            return int(step), True
        with self._zoom_lock:
            return int(self._zoom_cmd_net_steps), False

    def zoom_label(self) -> str:
        """Rail label for a DZM-step camera.

        With the zoom formula known this is a real magnification ("W2.4x",
        "T12.5x"); without it, the raw step, because a made-up "x" on a camera
        whose zoom curve we do not have would be a lie. "?" means the figure is
        our own count, not the camera's report.

        A lens-pulse camera (C20): "1.0x" from the start of a "1x" run, else "Zoom ?":
        the rail's count of clicks is no magnification. The rail sets its label only
        when it is clicked, not when the run ends 8 s later, so the label shows where
        the run goes; a click on the video waits for its end (video_pick_block_reason).
        """
        if self.zoom_is_lens_pulse():
            return "1.0x" if (self.lens_at_one() or self.lens_homing()) else "Zoom ?"
        if self.zoom_is_c20_port():
            # As it says it (row B10); "1.0x" from the start of a "1x" run, as above.
            if self.lens_homing():
                return "1.0x"
            zoom = self.c20_zoom_x()
            if zoom is not None:
                return f"{float(zoom):.1f}x"
            return "1.0x" if self.lens_at_one() else "Zoom ?"
        if not self.zoom_is_dzm_step():
            return ""
        step, reported = self.zoom_step_best()
        lens = self._profile.lens_for_dzm_step(step)
        tag = {"short": "W", "long": "T"}.get(getattr(lens, "name", ""), "Z")
        zoom_x = self._profile.zoom_x_at_dzm_step(step) if self._profile.zoom_fov_confirmed else None
        body = f"{float(zoom_x):.1f}x" if zoom_x is not None else f"{int(step)}"
        return f"{tag}{body}" + ("" if reported else "?")

    def set_picture_thermal(self, on: bool) -> bool:
        """The picture on the screen is the thermal camera's (True), or the day camera's.

        A click is turned into an angle through the lens of the picture it was
        made on. Until 2026-10-14 that was the day lens on the thermal picture
        too: on the C13 a click near the edge of the thermal picture turned the
        camera about 1.7 times too far, and a follow turned it too fast. The APK
        has used the thermal lens since test build 8. Returns True when the
        lens changed.
        """
        on = bool(on)
        if on == self.picture_is_thermal():
            return False
        self._picture_thermal = on
        hfov, vfov = apply_profile_optics(self._profile, thermal=on)
        note = ""
        if on and thermal_lens_of(self._profile) is None:
            note = " (no thermal lens known for this camera: the day lens)"
        elif on and bool(getattr(self._profile, "thermal_fov_estimated", False)):
            note = " (from the data sheet)"
        print(
            f"[VGCS:skydroid] the picture is the {'thermal' if on else 'day'} camera's: "
            f"aim lens {hfov:.1f} x {vfov:.1f} deg{note}",
            flush=True,
        )
        return True

    def picture_is_thermal(self) -> bool:
        return bool(getattr(self, "_picture_thermal", False))

    def thermal_lens_deg(self) -> tuple[float, float] | None:
        """The thermal camera's lens (hfov, vfov) as VGCS knows it, or None."""
        return thermal_lens_of(self._profile)

    def picture_lens_is_estimate(self) -> bool:
        """True on the thermal picture of a camera whose thermal lens VGCS knows from a data sheet only, or not at all."""
        if not self.picture_is_thermal():
            return False
        if thermal_lens_of(self._profile) is None:
            return True
        return bool(getattr(self._profile, "thermal_fov_estimated", False))

    def current_fov_deg(self) -> tuple[float, float] | None:
        """(hfov, vfov) for the lens and zoom the camera is on now, or None.

        None for C12/C13 (single lens, no readback) and for any camera whose
        zoom optics are still unconfirmed - callers then fall back to the
        commanded-zoom estimate exactly as before. None on the thermal picture
        too: the zoom steps are the day lenses', and the thermal lens is the
        aim lens then (set_picture_thermal).
        """
        if self.picture_is_thermal():
            return None
        if not self.zoom_is_dzm_step():
            return None
        step, _reported = self.zoom_step_best()
        return self._profile.fov_at_dzm_step(step)

    def video_pick_block_reason(self) -> str:
        """Why a click on the video must NOT be turned into an angle right now.

        Empty string = go ahead. Non-empty only for a camera whose field of view
        away from the wide end is unknown (``zoom_fov_confirmed`` False): there a
        zoomed click would convert with the wrong angle and yield a DOOAF
        coordinate / fire correction that looks perfectly normal. Refusing is
        the only failure the operator can see.
        """
        prof = self._profile
        if self.zoom_is_c20_port():
            # It says its zoom in whole steps of 1x only: a click is turned into an angle at 1x only.
            name = str(getattr(prof, "display_name", "") or prof.profile_id)
            if self.lens_homing():
                return f"{name} is zooming out to 1x. Wait a moment, then click again."
            zoom = self.c20_zoom_x()
            if zoom == 1 or (zoom is None and self.lens_at_one()):
                return ""
            if zoom is not None:
                return (f"{name} says its zoom in whole steps only ({zoom}x now), so a click is turned into an "
                        "angle at 1x only. Zoom fully out: press - until the zoom shows 1.0x, then click again.")
            # Said in the DOOAF window since 2026-12-21 (row B35): "since it last zoomed" only
            # when it zoomed, else the client's V20 read as if someone had zoomed it.
            with self._zoom_lock:
                moved = self._c20_moved_mono > 0.0
            since = " since it last zoomed" if moved else ""
            return (f"{name} has not said its zoom{since}, so a click cannot be turned into an "
                    "angle. Zoom fully out: press - until the zoom shows 1.0x, then click again.")
        if self.zoom_is_lens_pulse():
            if self.lens_at_one():
                return ""
            name = str(getattr(prof, "display_name", "") or prof.profile_id)
            if self.lens_homing():
                return f"{name} is zooming out to 1x. Wait a few seconds, then click again."
            return (f"{name} does not say how far it zoomed, so a click cannot be turned into an angle. "
                    "Zoom fully out: press - until the zoom shows 1.0x, then click again.")
        if not self.zoom_is_dzm_step():
            return ""
        step, reported = self.zoom_step_best()
        if int(step) == 0:
            return ""
        confirmed = bool(getattr(prof, "zoom_fov_confirmed", True))
        if confirmed and reported:
            # The camera itself says where the zoom is and the optics for that
            # step are known: the pick converts with the real field of view.
            return ""
        lens = prof.lens_for_dzm_step(step)
        lens_txt = f"{lens.name}-focus lens, " if lens is not None else ""
        name = str(getattr(prof, "display_name", "") or prof.profile_id)
        if confirmed:
            # Zoomed, but the figure is our own command count - the operator may
            # have zoomed on the handset, and a wrong field of view here is a
            # wrong coordinate that looks right.
            reason = (
                f"{name} zoom position is not confirmed by the camera "
                f"({lens_txt}step {int(step)} by our count). Zoom fully out, or wait for "
                f"the camera to report its zoom, then pick again."
            )
        else:
            reason = (
                f"{name} is zoomed ({lens_txt}step {int(step)}"
                f"{'' if reported else ', by our count'}). Video picks need the widest "
                f"view until the zoom formula is confirmed - zoom fully out, then pick again."
            )
        sig = f"{int(step)}:{int(reported)}"
        if sig != self._zoom_block_logged:
            self._zoom_block_logged = sig
            try:
                print(f"[VGCS:skydroid] video pick refused: {reason}")
            except Exception:
                pass
        return reason

    def _note_zoom_command_sent(self) -> None:
        """A zoom frame just went out: the last reported step is now stale."""
        with self._zoom_lock:
            self._zoom_step_reported_mono = 0.0
            self._zoom_poll_due_mono = time.monotonic() + _DZM_POLL_AFTER_CMD_S

    def _send_dzm_frames(self, frames: list[bytes], *, what: str) -> None:
        """DZM-step zoom frames go to the active endpoint only.

        Unlike _send_zoom_burst there is no spray across 9003/19853: those are
        C13 field-firmware ports, and V1.2.0 documents only UDP 5000.
        """
        if not frames:
            return
        self._ensure_active_transport()
        send_host = self._active_host
        send_port = self._active_port
        try:
            print(f"[VGCS:skydroid] zoom DZM {what} frames={len(frames)} host={send_host}:{send_port}")
        except Exception:
            pass
        for frame in frames:
            try:
                self._transport.send_and_receive(
                    frame, expect_reply=False, log=True, timeout_s=0.05,
                    host=send_host, port=send_port,
                )
            except Exception:
                continue
        self._note_zoom_command_sent()

    @staticmethod
    def _payload_is_dzm_read_reply(payload: bytes) -> bool:
        dec = parse_top_frame(payload)
        return bool(dec is not None and dec.command == "DZM" and "dzm_step" in dec.params)

    def _zoom_poll_busy(self) -> bool:
        """True while a timing-critical sequence owns the shared UDP socket."""
        # Armed counts too: an LRF lock drains the socket for its SLR reply,
        # and a zoom read landing in that window would cost it a retry.
        if bool(self._visual_track_active) or bool(self._lrf_locked) or bool(self._lrf_armed):
            return True
        try:
            return bool(self._m13_track_start_lock.locked())
        except Exception:
            return False

    def _poll_zoom_step_if_due(self) -> None:
        """Ask the camera where its zoom is (DZM read). Status-loop thread only."""
        if not self.zoom_is_dzm_step() or not self.gimbal_telemetry_ok():
            return
        now = time.monotonic()
        with self._zoom_lock:
            if now < float(self._zoom_poll_due_mono or 0.0):
                return
        if self._zoom_poll_busy():
            return
        self._ensure_active_transport()
        reply: bytes | None = None
        try:
            self._transport.send_and_receive(
                build_dzm_query(), expect_reply=False, log=False, timeout_s=0.05,
                host=self._active_host, port=self._active_port,
            )

            def _match(payload: bytes) -> bool:
                if self._payload_is_dzm_read_reply(payload):
                    return True
                # receive_matching discards what it does not want; hand the
                # attitude pushes that arrive meanwhile to the normal handler
                # so the zoom poll never costs a gimbal sample.
                try:
                    self._maybe_update_status(payload)
                except Exception:
                    pass
                return False

            reply = self._transport.receive_matching(_match, timeout_s=_DZM_POLL_TIMEOUT_S, log=False)
        except Exception:
            reply = None
        now = time.monotonic()
        if reply is not None:
            self._maybe_update_status(reply)
            with self._zoom_lock:
                self._zoom_poll_failures = 0
                self._zoom_poll_due_mono = now + _DZM_POLL_INTERVAL_S
            return
        with self._zoom_lock:
            self._zoom_poll_failures += 1
            failures = int(self._zoom_poll_failures)
            backoff = failures >= _DZM_POLL_BACKOFF_AFTER
            self._zoom_poll_due_mono = now + (_DZM_POLL_BACKOFF_S if backoff else _DZM_POLL_INTERVAL_S)
        if failures == _DZM_POLL_BACKOFF_AFTER:
            try:
                print(
                    "[VGCS:skydroid] camera does not answer the DZM zoom-step read - "
                    "falling back to counting our own zoom commands (blind to handset zoom)"
                )
            except Exception:
                pass

    def _maybe_update_zoom_step(self, dec) -> bool:
        """Cache a DZM *read* reply. True if ``dec`` was a DZM frame at all."""
        if dec is None or dec.command != "DZM":
            return False
        raw = dec.params.get("dzm_step")
        if raw is None:
            return True  # a write echo: ours to swallow, nothing to learn
        try:
            step = int(raw)
        except (TypeError, ValueError):
            return True
        with self._zoom_lock:
            changed = step != self._zoom_step_reported
            self._zoom_step_reported = step
            self._zoom_step_reported_mono = time.monotonic()
            # Re-seat our own count on the truth, so a later fallback starts
            # from where the camera really was.
            self._zoom_cmd_net_steps = max(0, step)
        fov = self._profile.fov_at_dzm_step(step)
        if fov is not None:
            # The aim math reads module-level FOV; follow the zoom so a
            # click-to-aim slew, an LRF lock and a DOOAF pick all convert pixels
            # with the field of view the frame was actually taken at. Applied on
            # every read, not only on a change: an endpoint probe re-runs
            # apply_profile_optics and would otherwise leave the wide-open value
            # in place until the operator next touched the zoom.
            self._apply_zoom_optics(fov)
        if changed:
            lens = self._profile.lens_for_dzm_step(step)
            try:
                extra = f" hfov={fov[0]:.1f} vfov={fov[1]:.1f}" if fov is not None else ""
                print(
                    f"[VGCS:skydroid] zoom step reported={step} "
                    f"lens={getattr(lens, 'name', '?')}{extra}"
                )
            except Exception:
                pass
        return True

    def _apply_zoom_optics(self, fov: tuple[float, float]) -> None:
        """Point the aim math at the current zoom's field of view.

        On the thermal picture at the thermal lens instead: the zoom steps are
        the day lenses' (set_picture_thermal).
        """
        global _LRF_FOV_H_DEG, _LRF_FOV_V_DEG
        if self.picture_is_thermal():
            apply_profile_optics(self._profile, thermal=True)
            return
        try:
            h, v = float(fov[0]), float(fov[1])
        except (TypeError, ValueError, IndexError):
            return
        if 0.0 < h < 179.0 and 0.0 < v < 179.0:
            _LRF_FOV_H_DEG, _LRF_FOV_V_DEG = h, v

    def camera_focus_step(self, direction: int) -> None:
        key = "focus_in" if int(direction) < 0 else "focus_out"
        cmds = self._profile.camera_commands.get(key, [])
        self._enqueue(cmds, {}, False)
        self._enqueue(["FCC"], {"action": "stop"}, False)

    def poll_attitude_now(self) -> GimbalStatus | None:
        """Blocking poll — background threads only (never call from UI thread)."""
        for host in [self._active_host] if self._one_address() else self._hosts:
            self._transport._host = host
            if self._poll_host_once(host):
                with self._status_lock:
                    if self._status.supported:
                        self._active_host = host
                        return self._status
        return None

    def _tcp_connections(self) -> int:
        """How many connections a TCP camera's link has made (0 over UDP)."""
        transport = self._transport
        return int(transport.connections) if isinstance(transport, TopTcpTransport) else 0

    def _poll_host_once(self, host: str) -> bool:
        self._transport.set_route_host(host)
        self._transport._host = host
        if self._gaa_enabled and self._tcp_connections() != getattr(self, "_gaa_connection", 0):
            # A new TCP connection (the camera dropped the old one, or it got no answer, row B35):
            # ask the stream again, as the app does on every connection.
            self._gaa_enabled = False
        if not self._gaa_enabled:
            try:
                self._transport.send_and_receive(
                    build_top_frame("GAA", {"hz": 5}),
                    expect_reply=True,
                    log=False,
                    timeout_s=_PROBE_TIMEOUT_S,
                )
                self._gaa_enabled = True
                self._gaa_connection = self._tcp_connections()
            except Exception:
                pass
        for status_cmd in self._profile.status_commands:
            try:
                frame = build_top_frame(status_cmd, {})
                reply = self._transport.send_and_receive(
                    frame,
                    expect_reply=True,
                    log=False,
                    timeout_s=_PROBE_TIMEOUT_S,
                )
                self._maybe_update_status(reply)
                with self._status_lock:
                    if self._status.supported:
                        return True
            except Exception:
                continue
        with self._status_lock:
            return bool(self._status.supported)

    def _poll_active_endpoint_once(self) -> None:
        self._transport._host = self._active_host
        self._transport._port = self._active_port
        self._poll_host_once(self._active_host)

    def _probe_endpoints_bg(self) -> None:
        try:
            self._probe_endpoints()
        finally:
            self._probe_finished.set()

    def _probe_endpoints(self) -> None:
        """Find host/port/profile that returns GAA/GAC/GAY attitude (C13 + RC gateway paths)."""
        configured = int(self._transport._port)
        ports: list[int] = []
        for p in (configured, *(() if self._one_address() else _C13_PROBE_PORTS)):
            if int(p) not in ports:
                ports.append(int(p))
        profiles: list[SkydroidCommandProfile] = [self._profile]
        # Retrying under another profile swaps self._profile - and with it the
        # lens the aim math believes in - so a camera whose optics differ from
        # C13 opts out (probe_fallback_profile_id == "").
        fallback_id = str(getattr(self._profile, "probe_fallback_profile_id", "c13_alt") or "")
        if fallback_id and self._profile.profile_id != fallback_id:
            profiles.append(get_profile(fallback_id))
        tried: list[str] = []
        for profile in profiles:
            prev = self._profile
            self._profile = profile
            for host in [self._active_host] if self._one_address() else self._hosts:
                self._transport.set_route_host(host)
                self._transport._host = host
                for port in ports:
                    self._transport._port = int(port)
                    tried.append(f"{host}:{port}")
                    if self._poll_host_once(host):
                        self._active_host = host
                        self._active_port = int(port)
                        self._profile_id = profile.profile_id
                        apply_profile_optics(profile, thermal=self.picture_is_thermal())
                        print(
                            f"[VGCS:skydroid] gimbal OK via {host}:{port} profile={profile.profile_id}"
                        )
                        return
            self._profile = prev
        self._profile_id = self._profile.profile_id
        self._transport._host = self._active_host
        self._transport._port = configured
        print(
            f"[VGCS:skydroid] gimbal probe failed ({len(tried)} tries). "
            f"See logs/skydroid_top_udp.log — RTSP can work without TOP UDP from this PC."
        )

    @staticmethod
    def _is_motion_command(commands: list[str]) -> bool:
        return bool(commands) and str(commands[0]).upper() in _MOTION_COMMANDS

    @staticmethod
    def _is_motion_stop_command(commands: list[str], params: dict[str, object]) -> bool:
        """PT_STOP / GSM(0,0) must not be dropped when coalescing motion queue."""
        if not commands:
            return False
        c0 = str(commands[0]).upper()
        if c0 in ("PT_STOP", "PTZ_STOP"):
            return True
        if c0 == "PTZ" and str(params.get("action", "")).strip().lower() == "stop":
            return True
        if c0 == "GSM":
            try:
                y = float(params.get("yaw", 0) or 0)
                p = float(params.get("pitch", 0) or 0)
            except (TypeError, ValueError):
                return False
            return abs(y) < 1e-6 and abs(p) < 1e-6
        return False

    def _drop_pending_motion_commands(self) -> None:
        """Coalesce motion queue — keep the latest stop so release→press races still halt."""
        pending: list[tuple[list[str], dict[str, object], bool]] = []
        latest_stop: tuple[list[str], dict[str, object], bool] | None = None
        while True:
            try:
                pending.append(self._queue.get_nowait())
            except queue.Empty:
                break
        for item in pending:
            cmds, params, expect_reply = item
            if self._is_motion_stop_command(cmds, params):
                latest_stop = item
                continue
            if self._is_motion_command(cmds):
                continue
            try:
                self._queue.put_nowait(item)
            except queue.Full:
                pass
        if latest_stop is not None:
            try:
                self._queue.put_nowait(latest_stop)
            except queue.Full:
                pass

    def ptz_stop_burst(self, *, count: int = 3) -> None:
        """C13 can coast after a single PT_STOP — send a short burst on release."""
        commands = self._profile.ptz_commands.get("stop", [])
        if not commands:
            return
        n = max(1, min(6, int(count)))
        for i in range(n):
            self._enqueue(
                list(commands),
                {},
                False,
                coalesce_motion=(i == 0),
            )

    def _enqueue(
        self,
        commands: list[str],
        params: dict[str, object],
        expect_reply: bool,
        *,
        coalesce_motion: bool = True,
    ) -> None:
        if not commands:
            return
        if not self._running:
            self.start()
        if coalesce_motion and not expect_reply and self._is_motion_command(commands):
            self._drop_pending_motion_commands()
        try:
            self._queue.put_nowait((list(commands), params, expect_reply))
        except queue.Full:
            try:
                _ = self._queue.get_nowait()
            except Exception:
                pass
            try:
                self._queue.put_nowait((list(commands), params, expect_reply))
            except Exception:
                pass

    def _worker_loop(self) -> None:
        while self._running:
            try:
                commands, params, expect_reply = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if not self._running:
                break
            wait_s = self._min_dt - (time.monotonic() - self._last_send_mono)
            if not expect_reply:
                wait_s = min(wait_s, 0.03)
            if wait_s > 0:
                time.sleep(wait_s)
            self._last_send_mono = time.monotonic()
            if commands and commands[0] == "NOOP":
                continue
            if commands and commands[0] == "ZOOM_BURST":
                try:
                    level = float(params.get("level", 1.0) or 1.0)
                    self._send_zoom_burst(level)
                except Exception:
                    pass
                continue
            if commands and commands[0] == "C13_ZOOM_STEP":
                try:
                    self._send_zoom_step(int(params.get("direction", 0) or 0))
                except Exception:
                    pass
                continue
            if commands and commands[0] in ("DZM_STEP", "DZM_HOME", "DZM_LENS"):
                try:
                    if commands[0] == "DZM_STEP":
                        d = int(params.get("direction", 0) or 0)
                        self._send_dzm_frames(
                            build_dzm_step_frames(d), what=f"step {'+' if d > 0 else '-'}1"
                        )
                    elif commands[0] == "DZM_HOME":
                        self._send_dzm_frames(build_dzm_home_frames(), what="home (short lens, 1x)")
                    else:
                        lens = str(params.get("lens", "") or "")
                        self._send_dzm_frames([build_dzm_lens_select(lens)], what=f"lens {lens}")
                except Exception:
                    pass
                continue
            if commands and commands[0] == "LENS_ZOOM":
                try:
                    self._send_lens_frame(str(params.get("action", "stop") or "stop"))
                except Exception:
                    pass
                continue
            if commands and commands[0] == "C20_ASK":
                self._c20_send(c20_camera.build_zoom_query())
                continue
            if commands and commands[0] == "C20_CAPTURE":
                self._c20_capture(str(params.get("what", "") or ""))
                continue
            if commands and commands[0] == "TORCH":
                self._send_torch(bool(params.get("on", False)))
                continue
            if commands and commands[0] == "GSY_GSP_SPLIT":
                try:
                    self._send_split_axis_speed(
                        float(params.get("yaw", 0.0) or 0.0),
                        float(params.get("pitch", 0.0) or 0.0),
                    )
                except Exception:
                    pass
                continue
            self._ensure_active_transport()
            # Field-found: a background endpoint probe or zoom-burst on
            # another thread can repoint the shared self._transport._host/
            # _port between _ensure_active_transport() above and the actual
            # send below (a real motion command was field-observed going out
            # on port 9003 — a probe-only port — instead of 5000). Capture
            # the known-good endpoint locally and pass it explicitly so this
            # send is immune to that race regardless of what other threads
            # do to the transport's shared state in the meantime.
            send_host = self._active_host
            send_port = self._active_port
            for command in commands:
                frame = build_top_frame(command, params)
                try:
                    reply = self._transport.send_and_receive(
                        frame,
                        expect_reply=expect_reply,
                        log=True,
                        timeout_s=0.08 if not expect_reply else None,
                        host=send_host,
                        port=send_port,
                    )
                    if expect_reply and reply:
                        self._maybe_update_status(reply)
                    if command in ("GSY", "GSP", "GSM"):
                        tick = int(getattr(self, "_motion_send_log_tick", 0) or 0) + 1
                        self._motion_send_log_tick = tick
                        if tick % 10 == 1:  # ~once/second at M14's 100ms tick rate
                            print(
                                f"[VGCS:skydroid] motion command {command} sent OK "
                                f"params={params} host={send_host}:{send_port}"
                            )
                    break
                except Exception as ex:
                    # Field-reported: M14 follow computes correct nonzero
                    # yaw/pitch speeds and calls all the way down to here
                    # with no exception anywhere upstream, yet the physical
                    # gimbal never moves. This was the last unlogged link —
                    # a UDP send failure for a motion command (GSY/GSP/GSM)
                    # used to be silently swallowed right here.
                    try:
                        print(
                            f"[VGCS:skydroid] motion command {command} send failed: "
                            f"{ex!r} host={send_host}:{send_port}"
                        )
                    except Exception:
                        pass
                    if not expect_reply:
                        break
                    continue

    def _send_split_axis_speed(self, yaw: float, pitch: float) -> None:
        """Send GSY then GSP as two separate, already-field-confirmed single-
        axis commands, instead of one combined GSM — see
        _m14_split_axis_speed_enabled() for why. Handled as a single atomic
        worker-loop item specifically so the two sends can never be split
        apart by the motion-command coalescing logic (two separate
        `_enqueue()` calls would let the second call's coalescing drop the
        first, since both are motion commands — see
        `_drop_pending_motion_commands`).
        """
        self._ensure_active_transport()
        # Same explicit-endpoint fix as the main send loop — see the comment
        # there for why relying on self._transport's shared _host/_port at
        # send time is unsafe against a concurrent probe/zoom-burst.
        send_host = self._active_host
        send_port = self._active_port
        for command, params in (("GSY", {"yaw": float(yaw)}), ("GSP", {"pitch": float(pitch)})):
            frame = build_top_frame(command, params)
            try:
                self._transport.send_and_receive(
                    frame, expect_reply=False, log=True, timeout_s=0.08,
                    host=send_host, port=send_port,
                )
                tick = int(getattr(self, "_motion_send_log_tick", 0) or 0) + 1
                self._motion_send_log_tick = tick
                if tick % 10 == 1:
                    print(
                        f"[VGCS:skydroid] motion command {command} (split) sent OK "
                        f"params={params} host={send_host}:{send_port}"
                    )
            except Exception as ex:
                try:
                    print(
                        f"[VGCS:skydroid] motion command {command} (split) send failed: "
                        f"{ex!r} host={send_host}:{send_port}"
                    )
                except Exception:
                    pass

    def _send_zoom_burst(self, level: float) -> None:
        """C13 absolute zoom: DZM + MUL on active host and alternate UDP ports."""
        self._ensure_active_transport()
        frames = build_zoom_command_burst(level)
        if not frames:
            return
        try:
            print(
                f"[VGCS:skydroid] zoom TOP abs level={float(level):.1f}× "
                f"frames={len(frames)} host={self._transport._host}:{self._transport._port}"
            )
        except Exception:
            pass
        active_port = int(self._transport._port)
        ports: list[int] = []
        for p in (active_port, *(() if self._one_address() else _ZOOM_EXTRA_PORTS)):
            if int(p) not in ports:
                ports.append(int(p))
        for port in ports:
            self._transport._port = int(port)
            for frame in frames:
                try:
                    self._transport.send_and_receive(
                        frame,
                        expect_reply=False,
                        log=True,
                        timeout_s=0.05,
                    )
                except Exception:
                    continue
        self._transport._port = active_port

    def _send_zoom_step(self, direction: int) -> None:
        """C13 rail +/- : ZMC lens step + DZM §4.7 Zoom+/Zoom-."""
        if int(direction) == 0:
            return
        self._ensure_active_transport()
        frames = build_c13_zoom_step_frames(int(direction))
        if not frames:
            return
        sign = "+" if int(direction) > 0 else "-"
        try:
            print(
                f"[VGCS:skydroid] zoom TOP step dir={sign}1 "
                f"frames={len(frames)} host={self._transport._host}:{self._transport._port}"
            )
        except Exception:
            pass
        active_port = int(self._transport._port)
        ports: list[int] = []
        for p in (active_port, *(() if self._one_address() else _ZOOM_EXTRA_PORTS)):
            if int(p) not in ports:
                ports.append(int(p))
        for port in ports:
            self._transport._port = int(port)
            for frame in frames:
                try:
                    self._transport.send_and_receive(
                        frame,
                        expect_reply=False,
                        log=True,
                        timeout_s=0.05,
                    )
                except Exception:
                    continue
        self._transport._port = active_port

    def _status_loop(self) -> None:
        while self._running:
            if not self._probe_finished.wait(timeout=0.25):
                continue
            self._poll_active_endpoint_once()
            try:
                self._poll_zoom_step_if_due()
            except Exception:
                pass
            self._c20_ask_if_due()
            try:
                self._watch_control_link()
            except Exception:
                pass
            interval = 1.0 if not self.gimbal_telemetry_ok() else 0.5
            time.sleep(interval)

    def _poll_laser_range_once(self) -> None:
        """C13 single laser rangefinding (PROTOCAL §4.22 SLR read on D-class)."""
        if not self.gimbal_telemetry_ok():
            return
        self._query_slr_distance_m(log=False)

    def _maybe_update_slr(self, payload: bytes) -> None:
        dist_m = parse_slr_distance_from_payload(payload)
        if dist_m is None:
            return
        dist_m = self._calibrate_slr_m(float(dist_m))
        if self._lrf_locked:
            self._note_slr_sample(float(dist_m))
            return
        with self._status_lock:
            self._laser_range_m = float(dist_m)
            self._laser_range_mono = time.monotonic()

    def _maybe_update_status(self, payload: bytes) -> None:
        dec = parse_top_frame(payload)
        if dec is None:
            return
        if dec.command == "SLR":
            self._maybe_update_slr(payload)
            return
        if self._maybe_update_zoom_step(dec):
            return
        yaw, pitch = extract_attitude_deg(dec)
        if yaw is None and pitch is None:
            if dec.command not in self._profile.status_response_commands:
                return
        with self._status_lock:
            self._status = GimbalStatus(
                yaw_deg=yaw,
                pitch_deg=pitch,
                supported=(yaw is not None or pitch is not None),
                updated_mono=time.monotonic(),
                # The same switch as the aiming uses: one camera, one direction.
                yaw_left_positive=self._c13_negate_image_yaw(),
            )
