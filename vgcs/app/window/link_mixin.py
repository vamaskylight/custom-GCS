"""MainWindow mixin — see vgcs.app.window package."""

from __future__ import annotations

import math
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QEvent, QPoint, QSize, Qt, QSettings, QTimer
from PySide6.QtGui import (
    QColor,
    QGuiApplication,
    QIcon,
    QImage,
    QImageReader,
    QKeySequence,
    QPainter,
    QPixmap,
    QShortcut,
)
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QInputDialog,
    QMenu,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QScrollBar,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
    QListWidget,
    QListWidgetItem,
    QStackedWidget,
    QSpinBox,
    QStyle,
    QTextEdit,
    QTabWidget,
    QRadioButton,
    QButtonGroup,
    QFileDialog,
)
from pymavlink import mavutil

from vgcs.app.window.helpers import (
    _mavlink_autopilot_label,
    _mavlink_vehicle_type_label,
    _settings_truthy,
)
from vgcs.app.gcs_style import gcs_stylesheet
from vgcs.app.runtime_ui import build_base_font, select_font_profile
from vgcs.mode import AP_COPTER_MODE_MAP, human_mode_name, modes_for_vehicle_type
from vgcs.mission import Waypoint
from vgcs.map import MapWidget
from vgcs.map.map_web_3d import HAS_WEBENGINE as HAS_MAP_WEBENGINE
from vgcs.app.widgets import CompassWidget
from vgcs.link.mavlink_thread import MavlinkThread
from vgcs.video.pipeline import VideoPipeline
from vgcs.video.widgets import CameraControlPanel
from vgcs.video.camera_control import (
    CompositeGimbalCameraControl,
    MavlinkCameraControl,
    NoopCameraControl,
    read_companion_laser_range_m,
    poll_companion_laser_range_m,
    SiyiCameraControl,
    SkydroidCameraControl,
    ViewproCameraControl,
    resolve_siyi_host,
    resolve_skydroid_control_hosts,
    resolve_skydroid_host,
    resolve_viewpro_host,
)
from vgcs.skydroid.command_map import get_profile
from vgcs.skydroid.targets import resolve_skydroid_tcp_host


def skydroid_profile_over_tcp(profile_id: str) -> bool:
    """True for a camera that takes TOP over TCP at one address (the C20, or an added TCP camera)."""
    try:
        return get_profile(profile_id).transport == "tcp"
    except Exception:
        return False


def skydroid_no_angles_hint(over: str, host: str, port: int) -> str:
    """The log's hint when a Skydroid camera has given no gimbal angles 4 s after the start.

    A TCP camera (the V20) is asked at this one address and never probed, so the RC gateway is
    no help there: the gimbal's commands would go to the RC (row B10, 2026-11-05).
    """
    if over == "TCP":
        # A port the mouse wheel stepped in Application Settings looked like a dead gimbal (row B31).
        port_note = (
            ""
            if int(port) == 5000
            else f"A V20 takes TOP on TCP port 5000, not {port}: set TCP port 5000 in Application Settings, "
            "Video, then Apply. "
        )
        return (
            f"Skydroid gimbal: no angles from {host}:{port} over TCP yet. "
            + port_note
            + "A TCP camera (the V20) is asked "
            "at this one address only. Give the camera's own address as Host (192.168.144.108 on a V20), "
            "or leave Host empty for the RTSP URL's host (else 192.168.144.108), never the RC gateway. "
            f"Ping {host} from this PC first."
        )
    return (
        "Skydroid gimbal: no TOP attitude yet. If RTSP works on RC Wi-Fi hotspot, "
        "set Host to the RC gateway (e.g. 192.168.43.1) or connect PC Ethernet to the camera"
    )


def _setting_text(value: object) -> str:
    """A setting's value as text that reads the same however QSettings gave it back
    (5000, "5000", 5.0, "5", True, "true")."""
    text = str("" if value is None else value).strip()
    try:
        return repr(float(text))
    except ValueError:
        return text.lower() if text.lower() in ("true", "false") else text


# A Skydroid link whose gimbal gave its angles within this many seconds is kept by an Apply
# that changed none of its settings (row B35).
CAMERA_LINK_FRESH_S = 5.0


class MainWindowLinkMixin:
    """Extracted from MainWindow — uses host state via self."""

    def _on_connect(self) -> None:
        if self._thread is not None and self._thread.isRunning():
            QMessageBox.warning(self, "VGCS", "Already connected.")
            return

        cs = self._conn_edit.text().strip()
        if not cs:
            QMessageBox.warning(self, "VGCS", "Enter a connection string.")
            return

        self._timeout_s = float(self._timeout_spin.value())
        self._settings.setValue("watchdog_timeout_s", self._timeout_s)
        self._settings.setValue("last_connection_string", cs)
        # The drone on screen is one drone of the fleet (vgcs/link/fleet.py,
        # M15). More drones are added in the Fleet panel.
        try:
            vehicle = self._fleet.add(
                cs,
                name=getattr(self, "_pending_fleet_name", ""),
                timeout_s=self._timeout_s,
                start=False,
            )
        except ValueError as e:
            QMessageBox.warning(self, "VGCS", f"Not connected: {e}")
            return
        self._fleet.set_active(vehicle.vid)
        self._thread = vehicle.thread
        self._wire_link_signals(self._thread)
        sync_follow = getattr(self, "_sync_follow_drone", None)
        if callable(sync_follow):
            sync_follow()
        self._suppress_preflight_popup = False
        # Keep the click handler light: Skydroid / map camera wiring can touch sockets and QSettings.
        def _deferred_camera_after_connect() -> None:
            try:
                self._set_runtime_camera_control()
            except Exception:
                try:
                    self._map_widget.set_camera_control(NoopCameraControl())
                except Exception:
                    pass

        QTimer.singleShot(0, _deferred_camera_after_connect)

        self._btn_connect.setEnabled(False)
        self._disconnect_requested = False
        self._set_header_link_active(True)
        if hasattr(self, "_hdr_disconnect_btn"):
            self._hdr_disconnect_btn.setEnabled(False)
        self._conn_edit.setEnabled(False)
        self._timeout_spin.setEnabled(False)
        self._theme_combo.setEnabled(False)
        self._mode_combo.setEnabled(False)
        self._btn_set_mode.setEnabled(False)
        self._btn_takeoff.setEnabled(False)
        self._btn_land.setEnabled(False)
        self._btn_auto_takeoff.setEnabled(False)
        self._btn_auto_land.setEnabled(False)
        self._btn_emergency_stop.setEnabled(False)
        self._btn_apply_failsafe_preset.setEnabled(False)
        self._btn_apply_fence.setEnabled(False)
        self._btn_params_refresh.setEnabled(False)
        self._btn_param_set.setEnabled(False)
        self._btn_apply_acro.setEnabled(False)
        self._btn_apply_simple.setEnabled(False)
        self._btn_reset.setEnabled(False)
        self._heartbeat_seen = False
        # Settings read from the last drone are not this one's: a 4.6 and a
        # 4.7 drone do not even share the names.
        last_params = getattr(self, "_last_params", None)
        if last_params is not None:
            last_params.clear()
        self._connect_attempt_active = True
        self._arm_not_ready_alert_shown = False
        self._arm_not_ready_since_mono = None
        self._recent_statustext.clear()
        self._arm_ready_confirmed = False
        self._hb_connected_since_mono = None
        self._status.setText("Connecting…")
        self._apply_state_style(self._status, "warn")
        self._set_dashboard_flight_status("yellow", "Connecting to vehicle...")
        self._thread.start()

    def _on_disconnect_clicked(self) -> None:
        """The header's Disconnect. Asks first while the drone on screen is
        armed, as the Fleet panel does: it keeps flying without VGCS."""
        if bool(getattr(self, "_hb_armed", False)):
            answer = QMessageBox.question(
                self,
                "Disconnect",
                "The drone is armed.\n\nDisconnect anyway? It keeps flying, and its own "
                "failsafes decide what it does.",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Cancel,
            )
            if answer != QMessageBox.StandardButton.Yes:
                self._append_log("Disconnect cancelled: the drone is armed")
                return
        self._on_disconnect()

    def _set_header_link_active(self, active: bool, *, link_up: bool = False) -> None:
        """The header's banner page offers Connect while no link runs, and
        Disconnect while one does (the red states show that page). E-STOP works
        while a link is up."""
        connect = getattr(self, "_hdr_connect_btn", None)
        if connect is not None:
            connect.setVisible(not active)
            connect.setEnabled(not active)
        disconnect = getattr(self, "_hdr_banner_disconnect_btn", None)
        if disconnect is not None:
            disconnect.setVisible(active)
            disconnect.setEnabled(active and link_up)
        estop = getattr(self, "_hdr_estop_btn", None)
        if estop is not None:
            estop.setEnabled(active and link_up)

    def _on_disconnect(self) -> None:
        # The popup describes a vehicle the operator has just let go of, and it
        # can spin motors. Both reasons to close it rather than leave it
        # showing the last thing the aircraft said.
        self._close_preflight_dialog()
        # Every call is the operator letting go (the Disconnect buttons, the
        # Fleet panel, a new connection, closing VGCS). A link that dies by
        # itself never comes here, so the banner can tell the two apart.
        self._disconnect_requested = True
        if hasattr(self, "_hdr_disconnect_btn"):
            self._hdr_disconnect_btn.setEnabled(False)
        if hasattr(self, "_hdr_banner_disconnect_btn"):
            self._hdr_banner_disconnect_btn.setEnabled(False)
        self._stop_camera_control_backend()
        # A local reference: the thread's "finished" handler clears self._thread.
        thread = self._thread
        if thread is not None:
            thread.stop()
            if thread.isRunning():
                thread.wait(8000)
        try:
            self._map_widget.set_camera_control(NoopCameraControl())
        except Exception:
            pass

    def _stop_camera_control_backend(self) -> None:
        cc = self._camera_control_backend
        self._camera_control_backend = None
        if cc is None:
            return
        try:
            close = getattr(cc, "close", None)
            if callable(close):
                close()
        except Exception:
            return

    def _deferred_apply_saved_video_settings(self) -> None:
        """Apply saved video + camera settings after the settings dialog has closed.

        RTSP teardown and WebEngine updates can take noticeable time; running that work
        while a modal dialog is still in ``exec()`` makes Windows report the app as hung.
        """
        def _apply_body() -> None:
            try:
                self._map_widget.apply_video_settings_for_settings_dialog()
            except Exception:
                pass
            QTimer.singleShot(600, self._deferred_apply_saved_video_settings_camera)

        # Yield one event-loop turn so the dialog teardown / WM_PAINT can finish before heavy work.
        QTimer.singleShot(0, _apply_body)

    def _deferred_apply_saved_video_settings_camera(self) -> None:
        """Run after staged video pipeline work so camera hot-swap does not pile on the same burst."""

        def _do() -> None:
            try:
                self._append_log("Video settings applied.")
            except Exception:
                pass
            if self._camera_link_kept_on_apply():
                return
            # Skydroid probe / socket setup off the tail of RTSP teardown (still on GUI thread but
            # after the dialog and decode restart have yielded).
            QTimer.singleShot(80, self._set_runtime_camera_control)

        QTimer.singleShot(0, _do)

    def _camera_control_settings_key(self) -> tuple:
        """What ``_set_runtime_camera_control`` builds the camera's link from (row B35).

        The camera settings, the video addresses (a camera's host can come from them) and the
        Skydroid profile itself, as an added camera is a file that can change under the same
        name. Not the PC's gateway, which only a UDP camera's probe asks for.
        """
        s = self._settings
        try:
            names = sorted(str(k) for k in s.allKeys() if str(k).startswith("camera/"))
        except AttributeError:  # a settings stand-in that has no allKeys
            names = []
        values = tuple((k, _setting_text(s.value(k, ""))) for k in names)
        video = tuple(str(s.value(k, "") or "").strip() for k in ("video/rtsp_day", "video/rtsp_thermal"))
        profile = None
        if str(s.value("camera/provider", "mavlink") or "mavlink").strip().lower() == "skydroid":
            try:
                profile = get_profile(str(s.value("camera/skydroid_profile", "c13_default") or "c13_default"))
            except Exception:
                profile = None
        return (values, video, profile)

    def _camera_link_kept_on_apply(self) -> bool:
        """Keep a Skydroid link that works, when Apply changed none of its settings (row B35).

        Apply in Application Settings closed the camera's connections and opened new ones,
        whatever had changed. On the client's V20 (2026-12-20) the new ones were opened just
        after the video started again, and the camera did not answer them: no gimbal angles and
        no zoom after an Apply, until the next Connect. A link that gives no angles is still
        opened again, as before, since that is what an Apply is often pressed for.
        """
        cc = getattr(self, "_camera_control_backend", None)
        primary = getattr(cc, "_primary", cc)
        if not isinstance(primary, SkydroidCameraControl):
            return False
        try:
            if getattr(self, "_camera_control_key", None) != self._camera_control_settings_key():
                return False
            status = primary._adapter.get_status_cached()
            age_s = time.monotonic() - float(status.updated_mono or 0.0)
            if not status.supported or age_s > CAMERA_LINK_FRESH_S:
                return False
        except Exception:
            return False
        self._append_log("Camera control: settings unchanged and the gimbal answers, so its link is kept.")
        return True

    def _set_runtime_camera_control(self) -> None:
        self._stop_camera_control_backend()
        self._camera_control_key = self._camera_control_settings_key()
        provider = str(self._settings.value("camera/provider", "mavlink") or "mavlink").strip().lower()
        if provider == "siyi":
            host = resolve_siyi_host(self._settings)
            port = int(self._settings.value("camera/siyi_port", 37260) or 37260)
            timeout_ms = int(self._settings.value("camera/siyi_timeout_ms", 250) or 250)
            cc = SiyiCameraControl(
                host=host,
                port=port,
                timeout_s=max(0.05, float(timeout_ms) / 1000.0),
            )
            self._wire_camera_control(cc)
            self._append_log(f"Camera control: SIYI SDK UDP {host}:{port} (gimbal attitude 0x0D)")
            self._warn_camera_control_host_mismatch("siyi", host)
            return
        if provider == "skydroid":
            profile_id = str(self._settings.value("camera/skydroid_profile", "c13_default") or "c13_default")
            if skydroid_profile_over_tcp(profile_id):
                # A TCP camera (the V20) is asked at one address, never at the PC's gateway: on the RC's
                # hotspot that is the RC, and the gimbal's commands would go there (row B10, 2026-11-06).
                host = resolve_skydroid_tcp_host(self._settings)
                hosts = [host]
            else:
                hosts = resolve_skydroid_control_hosts(self._settings)
                host = hosts[0] if hosts else resolve_skydroid_host(self._settings)
            port = int(self._settings.value("camera/skydroid_port", 5000) or 5000)
            timeout_ms = int(self._settings.value("camera/skydroid_timeout_ms", 250) or 250)
            cc = SkydroidCameraControl(
                host=host,
                hosts=hosts,
                port=port,
                timeout_s=max(0.05, float(timeout_ms) / 1000.0),
                log_path=str(Path.cwd() / "logs" / "skydroid_top_udp.log"),
                profile_id=profile_id,
            )
            self._wire_camera_control(cc)
            ah, ap, pid = cc._adapter.active_endpoint()
            # A TCP camera (the C20) has one address and no probe: the client's log said UDP for it
            # (c20.txt, 2026-11-04).
            over = "TCP" if cc._adapter._one_address() else "UDP"
            if over == "TCP":
                where = "one address, no probe"
            else:
                where = "probe hosts: " + ", ".join(getattr(cc._adapter, "_hosts", [])[:5])
            self._append_log(
                f"Camera control: Skydroid TOP {over} {ah}:{ap} profile={pid} ({where}; MAVLink mount fallback)"
            )
            def _skydroid_gimbal_hint() -> None:
                try:
                    if cc._adapter.gimbal_telemetry_ok():
                        ah2, ap2, pid2 = cc._adapter.active_endpoint()
                        self._append_log(f"Skydroid gimbal OK: TOP {over} {ah2}:{ap2} profile={pid2}")
                        return
                except Exception:
                    pass
                self._append_log(skydroid_no_angles_hint(over, ah, ap))

            QTimer.singleShot(4000, _skydroid_gimbal_hint)
            return
        if provider == "viewpro":
            host = resolve_viewpro_host(self._settings)
            port = int(self._settings.value("camera/viewpro_port", 2000) or 2000)
            timeout_ms = int(self._settings.value("camera/viewpro_timeout_ms", 1000) or 1000)
            cc = ViewproCameraControl(
                host=host,
                port=port,
                timeout_s=max(0.05, float(timeout_ms) / 1000.0),
            )
            self._wire_camera_control(cc)
            self._append_log(f"Camera control: Viewpro TCP {host}:{port} (ViewLink protocol)")
            self._warn_camera_control_host_mismatch("viewpro", host)
            return
        cc = MavlinkCameraControl(self._thread)
        self._wire_camera_control(cc)
        self._append_log("Camera control: MAVLink mount / gimbal attitude")

    def _warn_camera_control_host_mismatch(self, provider: str, host: str) -> None:
        """Say so, loudly, when gimbal control targets a host the video does not come from."""
        try:
            from vgcs.video.camera_control import camera_control_host_mismatch_warning

            msg = camera_control_host_mismatch_warning(provider, host, self._settings)
        except Exception:
            msg = ""
        if not msg:
            return
        self._append_log(f"WARNING: {msg}")
        try:
            print(f"[VGCS:camera] WARNING: {msg}")
        except Exception:
            pass
        try:
            self._map_widget._set_status(msg)
        except Exception:
            pass

    def _on_link_up(self) -> None:
        self._map_widget.clear_flight_track()
        self._map_widget.set_mission_nav_seq(0)
        self._auto_center_pending = True
        self._status.setText("Port open, waiting for heartbeat…")
        self._apply_state_style(self._status, "warn")
        self._btn_disconnect.setEnabled(True)
        self._set_header_link_active(True, link_up=True)
        if hasattr(self, "_hdr_disconnect_btn"):
            self._hdr_disconnect_btn.setEnabled(True)
        self._watchdog.setText(f"OK · {self._timeout_s:.1f}s")
        self._apply_state_style(self._watchdog, "ok")
        self._set_dashboard_flight_status("yellow", "Link open - waiting for heartbeat")
        self._mode_combo.setEnabled(True)
        self._btn_set_mode.setEnabled(True)
        self._btn_takeoff.setEnabled(True)
        self._btn_land.setEnabled(True)
        self._btn_auto_takeoff.setEnabled(True)
        self._btn_auto_land.setEnabled(True)
        self._btn_emergency_stop.setEnabled(True)
        self._btn_apply_failsafe_preset.setEnabled(True)
        self._btn_apply_fence.setEnabled(True)
        self._btn_params_refresh.setEnabled(True)
        self._btn_param_set.setEnabled(True)
        self._btn_apply_acro.setEnabled(True)
        self._btn_apply_simple.setEnabled(True)
        # Do not mark connected in map UI until HEARTBEAT is actually received.
        self._map_widget.set_link_connected(False)
        self._set_preconnect_dashboard_mode(False)
        self._set_map_only_dashboard_mode(self._map_only_dashboard)
        self._sync_plan_flight_chrome()

    def _on_link_down(self) -> None:
        had_contact = bool(self._heartbeat_seen)
        # Before anything below resets _heartbeat_seen. Only a link that was up
        # can be lost; closing a port that never carried a heartbeat has lost
        # nothing, and the stored fix can be hours old.
        if self._heartbeat_seen:
            try:
                self._map_widget.announce_last_known_position(
                    armed=bool(getattr(self, "_hb_armed", False))
                )
            except Exception:
                pass
        self._map_widget.clear_flight_track()
        self._map_widget.set_mission_nav_seq(0)
        self._auto_center_pending = True
        self._connect_attempt_active = False
        self._arm_not_ready_alert_shown = False
        self._arm_not_ready_since_mono = None
        self._arm_ready_confirmed = False
        self._hb_connected_since_mono = None
        self._last_hb_ui_key = None
        self._last_synced_mode_text = None
        self._hb_armed = False
        self._hb_arm_ready = False
        self._hb_system_status = 0
        self._hb_mode_text = "—"
        self._rid_live_available = False
        self._mission_upload_pending = False
        # A stale "Flying to WP 4 of 8" after the link drops reads as live progress.
        try:
            self._map_widget.clear_mission_progress()
        except Exception:
            pass
        # And a fence shown as "on the drone" is only known for the drone that
        # was on screen (this also runs when another drone is put on screen).
        try:
            self._map_widget.forget_fence_on_drone()
        except Exception:
            pass
        self._status.setText("Disconnected")
        self._apply_state_style(self._status, "bad")
        self._hb.setText("—")
        self._heartbeat_seen = False
        self._apply_state_style(self._hb, "na")
        self._watchdog.setText(f"Idle · {self._timeout_s:.1f}s")
        self._apply_state_style(self._watchdog, "warn")
        self._watchdog_lost = False
        self._compass.clear()
        self._btn_connect.setEnabled(True)
        self._set_header_link_active(False)
        if hasattr(self, "_hdr_disconnect_btn"):
            self._hdr_disconnect_btn.setEnabled(False)
        self._conn_edit.setEnabled(True)
        self._timeout_spin.setEnabled(True)
        self._theme_combo.setEnabled(True)
        self._mode_combo.setEnabled(True)
        self._btn_reset.setEnabled(True)
        self._btn_disconnect.setEnabled(False)
        self._btn_set_mode.setEnabled(False)
        self._btn_takeoff.setEnabled(False)
        self._btn_land.setEnabled(False)
        self._btn_auto_takeoff.setEnabled(False)
        self._btn_auto_land.setEnabled(False)
        self._btn_emergency_stop.setEnabled(False)
        self._btn_apply_failsafe_preset.setEnabled(False)
        self._btn_apply_fence.setEnabled(False)
        self._btn_params_refresh.setEnabled(False)
        self._btn_param_set.setEnabled(False)
        self._btn_apply_acro.setEnabled(False)
        self._btn_apply_simple.setEnabled(False)
        self._reset_telemetry_fields()
        if getattr(self, "_disconnect_requested", False):
            # The operator let go of the link: nothing was lost.
            self._set_dashboard_flight_status("", "Disconnected - press Connect")
        else:
            self._set_dashboard_flight_status("red", self._link_lost_banner_text(had_contact))
        self._disconnect_requested = False
        self._map_widget.set_link_connected(False)
        self._set_preconnect_dashboard_mode(True)
        self._set_map_only_dashboard_mode(self._map_only_dashboard)
        self._sync_plan_flight_chrome()

    def _format_recent_vehicle_msgs_for_alert(self) -> str:
        """Summarize recent STATUSTEXT lines for the not-ready dialog."""
        if not self._recent_statustext:
            return ""
        keys = (
            "prearm",
            "pre-arm",
            "arm:",
            "disarm",
            "fence",
            "rangefinder",
            "gps",
            "ekf",
            "compass",
            "failsafe",
            "rc not",
            "throttle",
            "calib",
            "error",
            "fail",
        )
        picked: list[str] = []
        for line in self._recent_statustext:
            low = line.lower()
            if any(k in low for k in keys):
                picked.append(line)
        show = picked[-5:] if picked else list(self._recent_statustext)[-5:]
        if not show:
            return ""
        return "Recent vehicle messages:\n" + "\n".join(f"• {s}" for s in show)

    def _link_lost_banner_text(self, had_contact: bool) -> str:
        """The red banner while contact is lost, with the drone's last known
        position when contact existed. In a red state the header shows only
        this banner, and the map's own status line, where the position went,
        is hidden in the map-first layout (found 2026-10-07)."""
        text = "Communication lost - Not Ready to Arm"
        if not had_contact:
            return text
        try:
            fn = getattr(self._map_widget, "last_known_vehicle_position", None)
            pos = fn() if callable(fn) else None
            if pos is not None:
                return f"Communication lost - last known position {pos.describe()}"
        except Exception:
            pass
        return text

    def _on_link_timeout(self, elapsed_s: float) -> None:
        self._watchdog.setText(f"Lost · {elapsed_s:.1f}s no MAVLink")
        self._apply_state_style(self._watchdog, "bad")
        self._watchdog_lost = True   # cleared by the next heartbeat (_on_heartbeat)
        self._set_dashboard_flight_status(
            "red",
            self._link_lost_banner_text(bool(self._heartbeat_seen)),
        )
        self._append_log(
            f"GCS link watchdog triggered: no messages for {elapsed_s:.1f}s"
        )
        # A radio dropout in flight leaves the serial port wide open, so
        # _on_link_down never runs and nothing said where the aircraft was. The
        # watchdog is the ONLY thing that notices, and on 2026-09-03 all it
        # printed was two lines that then scrolled away under video retries -
        # during an AUTO mission whose telemetry never came back. Latched, so a
        # long outage does not repeat this every two seconds.
        # Only when contact existed and was lost. On a connection that never
        # came up there is nothing to have lost, and the stored fix can be
        # hours old: a 2026-09-04 log announced "LINK LOST - last known
        # position ... 3h 4m ago" while the operator was simply trying UDP
        # settings on a parked aircraft.
        if self._heartbeat_seen and not getattr(self, "_link_timeout_announced", False):
            self._link_timeout_announced = True
            try:
                self._map_widget.announce_last_known_position(
                    armed=bool(getattr(self, "_hb_armed", False))
                )
            except Exception:
                pass
        if self._connect_attempt_active and not self._heartbeat_seen:
            self._connect_attempt_active = False
            QMessageBox.warning(
                self,
                "Connection failed",
                f"No MAVLink heartbeat received within {elapsed_s:.1f}s.\n"
                f"Check connection string, port/protocol, and vehicle/SITL state.",
            )

    def _on_link_error(self, text: str) -> None:
        self._append_log(f"Error: {text}")
        t = str(text or "")
        if "mission_upload" in t or "Mission upload" in t or "mission upload" in t.lower():
            self._mission_upload_pending = False
        # No "Communication lost" banner here. Most errors are a command the
        # drone refused ("Auto takeoff failed: ... PreArm ..."), over a link
        # that is fine, and the banner said the link was lost (window test
        # against the simulator, 2026-10-07). A link that really fails ends in
        # link_down or the watchdog, and both of those set the banner.
        if self._connect_attempt_active and not self._heartbeat_seen:
            self._connect_attempt_active = False
            QMessageBox.warning(self, "Connection failed", f"{text}")
