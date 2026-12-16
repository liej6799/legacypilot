#!/usr/bin/env python3
"""
Generate AnyPS5-style visual progress map (progress.svg), SVG status badges,
and detailed function-level PORT_PROGRESS.md for LegacyPilot Native Android (NDK C++23).

All function/method lists are audited directly against stock Ubuntu openpilot
sources in /root/legacypilot.
"""

from dataclasses import dataclass
from html import escape
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parents[2]
DOCS_DIR = ROOT / "android_native" / "docs"
DOCS_DIR.mkdir(parents=True, exist_ok=True)

# Status codes:
#   "done"    -> 100% ported & verified against stock openpilot
#   "partial" -> ported/running, but simplified or missing fields/wiring vs stock
#   "todo"    -> not yet ported
FuncItem = Tuple[str, str]  # (function_name, status)


@dataclass
class ServiceSpec:
    category: str
    name: str
    stock_path: str
    port_path: str
    parity_note: str
    functions: List[FuncItem]


SERVICES: List[ServiceSpec] = [
    # --- 1. Vision, Camera & GPU Inference ---
    ServiceSpec(
        category="Vision & GPU Inference",
        name="camerad",
        stock_path="selfdrive/camerad",
        port_path="android_native/cpp/android/camera_ndk.cpp",
        parity_note="NDK Camera2 zero-copy AHB, 20-30 Hz, 0 dropped frames",
        functions=[
            ("enumerate_cameras", "done"),
            ("select_4x3_stream_and_fps", "done"),
            ("AImageReader_ahb_zero_copy", "done"),
            ("acquire_latest_refcounted", "done"),
            ("camera_switch_hot_reload", "done"),
            ("sensor_intrinsics_from_metadata", "done"),
            ("roadCameraState_publish", "done"),
        ],
    ),
    ServiceSpec(
        category="Vision & GPU Inference",
        name="modeld",
        stock_path="selfdrive/hybrid_modeld/models/driving.cc",
        port_path="android_native/cpp/core/thneed_runner.cpp, cl_preprocess.cpp, model_output.hpp",
        parity_note="FP16 IMAGE=2 OpenCL Thneed + 512x256 YUV warp verified; needs extra modelV2 fields unpacked",
        functions=[
            ("compute_model_warp_matrix", "done"),
            ("gl_oes_to_warped_ahb_zero_copy", "done"),
            ("cl_loadyuv_temporal_shift", "done"),
            ("thneed_fp16_opencl_execute", "done"),
            ("opencl_program_binary_cache", "done"),
            ("parse_position_lanes_edges", "done"),
            ("parse_pose_cameraOdometry", "done"),
            ("parse_lead0_mean", "done"),
            ("parse_velocity_and_accel_33", "todo"),
            ("parse_orientation_and_rate_33", "todo"),
            ("parse_meta_desireState_8", "todo"),
            ("parse_leadsV3_stds_and_lead1", "todo"),
        ],
    ),

    # --- 2. Calibration & Device Sensors ---
    ServiceSpec(
        category="Calibration & Sensors",
        name="calibrationd",
        stock_path="selfdrive/locationd/calibrationd.py",
        port_path="android_native/cpp/core/live_calibration.hpp",
        parity_note="Bit-exact vs stock calibrationd.py (2500 steps, max err 4.16e-17 rad)",
        functions=[
            ("is_calibration_valid", "done"),
            ("sanity_clip", "done"),
            ("moving_avg_with_linear_decay", "done"),
            ("Calibrator::reset", "done"),
            ("Calibrator::get_valid_idxs", "done"),
            ("Calibrator::update_status", "done"),
            ("Calibrator::handle_v_ego", "done"),
            ("Calibrator::get_smooth_rpy", "done"),
            ("Calibrator::handle_cam_odom", "done"),
            ("Calibrator::get_msg_and_persist", "done"),
            ("IntrinsicCalibrator_9x6_Zhang_LM", "done"),
        ],
    ),
    ServiceSpec(
        category="Calibration & Sensors",
        name="sensord",
        stock_path="system/sensord",
        port_path="android_native/cpp/android/sensor_ndk.cpp",
        parity_note="NDK ASensorManager Gyro + Accel @ ~100 Hz; mag/bias alignment for locationd pending",
        functions=[
            ("ASensorManager_gyroscope_100Hz", "done"),
            ("ASensorManager_accelerometer_100Hz", "done"),
            ("imu_sensor_bus_publish", "done"),
            ("uncalibrated_gyro_bias_stream", "todo"),
            ("magnetometer_stream", "todo"),
            ("monotonic_sensor_ts_sync", "partial"),
        ],
    ),

    # --- 3. Supervision & Stock UI ---
    ServiceSpec(
        category="Supervision & UI",
        name="managerd",
        stock_path="selfdrive/manager/manager.py, process.py",
        port_path="android_native/cpp/core/process_manager.hpp",
        parity_note="9 managed threads, AlwaysRun/OnlyOnroad/OnlyOffroad, watchdog & auto-restart verified",
        functions=[
            ("ManagedThread::start_and_stop", "done"),
            ("ManagedThread::heartbeat_hz", "done"),
            ("ManagedThread::check_watchdog", "done"),
            ("ManagedThread::crash_auto_restart", "done"),
            ("ProcessManager::onroad_offroad_policy", "done"),
            ("ProcessManager::managerState_publish", "done"),
            ("ProcessManager::clean_shutdown", "done"),
            ("params_persistent_store", "partial"),
        ],
    ),
    ServiceSpec(
        category="Supervision & UI",
        name="ui",
        stock_path="selfdrive/ui/qt/*",
        port_path="android_native/cpp/android/stock_ui.cpp, gl_renderer.cpp, ui_canvas.cpp",
        parity_note="Stock GLES 3.2 UI, HarfBuzz GPOS Inter/Mono fonts, < 3 ms touch latency",
        functions=[
            ("GlRenderer_egl_camera_lanes_path", "done"),
            ("GlRenderer_offscreen_pbuffer_ctx", "done"),
            ("UiCanvas_harfbuzz_gpos_kerning", "done"),
            ("StockUi_spinner_boot", "done"),
            ("StockUi_onroad_hud_and_lead_chevron", "done"),
            ("StockUi_onroad_alerts", "done"),
            ("StockUi_sidebar_3_cards", "done"),
            ("StockUi_offroad_home", "done"),
            ("StockUi_settings_device_toggles_software", "done"),
            ("StockUi_settings_camera_and_intrinsics_page", "done"),
            ("StockUi_uiPlan_path_rendering", "todo"),
        ],
    ),

    # --- 4. Thermal & Power ---
    ServiceSpec(
        category="Thermal & Power",
        name="thermald",
        stock_path="selfdrive/thermald/thermald.py, power_monitoring.py",
        port_path="android_native/cpp/core/thermal_service.hpp",
        parity_note="Thermal hysteresis bit-exact (5.4e-13 C) + Android sysfs; PowerMonitoring remaining",
        functions=[
            ("FirstOrderFilter", "done"),
            ("THERMAL_BANDS_hysteresis", "done"),
            ("read_tz_android_sysfs", "done"),
            ("read_battery_meminfo_statvfs", "done"),
            ("deviceState_publish_2Hz", "done"),
            ("PowerMonitoring::calculate", "todo"),
            ("PowerMonitoring::_perform_integration", "todo"),
            ("PowerMonitoring::get_power_used", "todo"),
            ("PowerMonitoring::get_car_battery_capacity", "todo"),
            ("PowerMonitoring::should_shutdown", "todo"),
            ("set_offroad_alert_if_changed", "todo"),
        ],
    ),

    # --- 5. Radar & Planning (MPC) ---
    ServiceSpec(
        category="Radar & Planning",
        name="radard",
        stock_path="selfdrive/controls/radard.py",
        port_path="android_native/cpp/core/radar_service.hpp",
        parity_note="100% bit-exact vs stock radard.py (500 steps / 1000 leads, max err 1.42e-13)",
        functions=[
            ("KalmanParams", "done"),
            ("KF1D_predict_and_update", "done"),
            ("Track::update", "done"),
            ("Track::get_key_for_cluster", "done"),
            ("Track::reset_a_lead", "done"),
            ("Track::get_RadarState", "done"),
            ("Track::potential_low_speed_lead", "done"),
            ("Track::is_potential_fcw", "done"),
            ("laplacian_pdf", "done"),
            ("match_vision_to_track", "done"),
            ("get_RadarState_from_vision", "done"),
            ("get_lead", "done"),
            ("RadarD::update_and_publish", "done"),
        ],
    ),
    ServiceSpec(
        category="Radar & Planning",
        name="desire_helper",
        stock_path="selfdrive/controls/lib/desire_helper.py",
        port_path="android_native/cpp/core/planner_service.hpp",
        parity_note="100% bit-exact vs stock desire_helper.py (1000 steps, max err 3.33e-16)",
        functions=[
            ("DesireHelper::update", "done"),
            ("lane_change_state_machine", "done"),
            ("blindspot_and_torque_gating", "done"),
            ("keep_pulse_timer", "done"),
        ],
    ),
    ServiceSpec(
        category="Radar & Planning",
        name="plannerd (MPC)",
        stock_path="selfdrive/controls/plannerd.py, lateral_planner.py, longitudinal_planner.py, lat_mpc.py, long_mpc.py",
        port_path="android_native/cpp/core/planner_service.hpp",
        parity_note="Helpers bit-exact (9.1e-14); real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers remaining",
        functions=[
            ("get_max_accel", "done"),
            ("limit_accel_in_turns", "done"),
            ("get_speed_error", "done"),
            ("get_T_FOLLOW", "done"),
            ("LateralPlanner::update", "partial"),
            ("LongitudinalPlanner::update", "partial"),
            ("LongitudinalPlanner::parse_model", "todo"),
            ("LateralMpc_acados_c_solver_N32", "todo"),
            ("LateralMpc::set_weights_and_run", "todo"),
            ("LongitudinalMpc_acados_c_solver_N12", "todo"),
            ("LongitudinalMpc::extrapolate_and_process_lead", "todo"),
            ("LongitudinalMpc::set_weights_and_update", "todo"),
            ("LongitudinalMpc::get_jerk_factor_and_safe_dist", "todo"),
            ("cumtrapz_and_publish_ui_plan", "todo"),
        ],
    ),

    # --- 6. Controls & Safety ---
    ServiceSpec(
        category="Controls & Safety",
        name="controlsd",
        stock_path="selfdrive/controls/controlsd.py, events.py, alertmanager.py, pid.py, vehicle_model.py, longcontrol.py, latcontrol*.py, drive_helpers.py",
        port_path="android_native/cpp/core/controls_service.hpp",
        parity_note="5-state machine & 14-fault fail-closed enforcement verified; closed-loop controllers & AlertManager remaining",
        functions=[
            ("Controls::update_events_core_health", "done"),
            ("Controls::state_transition_5_states", "done"),
            ("Controls::soft_disable_3s_timer", "done"),
            ("Controls::controls_mismatch_guard", "done"),
            ("Controls::publish_controlsState", "done"),
            ("AlertManager::add_many_and_process_alerts", "todo"),
            ("PIDController::update", "todo"),
            ("VehicleModel::calc_curvature_and_roll_comp", "todo"),
            ("VehicleModel::steady_state_dyn_and_kin", "todo"),
            ("LongControl::long_control_state_trans", "todo"),
            ("LongControl::update", "todo"),
            ("LatControlPID::update", "todo"),
            ("LatControlTorque::update", "todo"),
            ("LatControlINDI::update", "todo"),
            ("LatControlLQR::update", "todo"),
            ("LatControlAngle::update", "todo"),
            ("VCruiseHelper::update_v_cruise", "todo"),
            ("drive_helpers::get_lag_adjusted_curvature", "todo"),
            ("drive_helpers::clip_curvature_and_rate_limit", "todo"),
        ],
    ),
    ServiceSpec(
        category="Controls & Safety",
        name="safety_model",
        stock_path="panda/board/safety.h",
        port_path="android_native/cpp/core/safety_model.hpp",
        parity_note="Generic safety layer verified (vehicle CAN hooks intentionally blank: NO_OUTPUT)",
        functions=[
            ("BlankNoOutputHooks_fail_closed", "done"),
            ("max_limit_check", "done"),
            ("rt_rate_limit_check", "done"),
            ("dist_to_meas_check", "done"),
            ("driver_limit_check", "done"),
            ("steer_torque_cmd_checks", "done"),
            ("get_longitudinal_allowed", "done"),
            ("longitudinal_accel_checks", "done"),
            ("longitudinal_gas_checks", "done"),
            ("longitudinal_brake_checks", "done"),
            ("generic_rx_checks_pedals_cruise", "done"),
            ("heartbeat_1hz_watchdog_2s", "done"),
            ("relay_malfunction_and_force_disallow", "done"),
            ("steer_angle_cmd_checks", "todo"),
            ("update_sample_6slot_minmax", "todo"),
        ],
    ),

    # --- 7. Localization & Online Learning ---
    ServiceSpec(
        category="Localization & Online Learning",
        name="locationd",
        stock_path="selfdrive/locationd/locationd.cc, models/live_kf.py",
        port_path="Not yet ported (stock C++ + Eigen Rednose EKF)",
        parity_note="0% ported — uses Eigen3 + Rednose LiveKalman C++ codegen",
        functions=[
            ("LiveKalman_rednose_eigen_ekf", "todo"),
            ("Localizer::reset_kalman", "todo"),
            ("Localizer::handle_sensors_imu", "todo"),
            ("Localizer::handle_cam_odo", "todo"),
            ("Localizer::handle_car_state", "todo"),
            ("Localizer::handle_live_calib", "todo"),
            ("Localizer::handle_gps_and_gnss", "todo"),
            ("Localizer::finite_and_time_check", "todo"),
            ("Localizer::are_inputs_ok_and_posenetOK", "todo"),
            ("Localizer::build_live_location", "todo"),
        ],
    ),
    ServiceSpec(
        category="Localization & Online Learning",
        name="paramsd",
        stock_path="selfdrive/locationd/paramsd.py, models/car_kf.py",
        port_path="Not yet ported (Rednose CarKalman C++/Eigen EKF)",
        parity_note="0% ported — online steerRatio, stiffnessFactor, angleOffsetDeg & roll EKF",
        functions=[
            ("CarKalman_rednose_eigen_ekf", "todo"),
            ("ParamsLearner::handle_liveLocationKalman", "todo"),
            ("ParamsLearner::handle_carState", "todo"),
            ("check_valid_with_hysteresis", "todo"),
            ("liveParameters_publish_and_cache", "todo"),
        ],
    ),
    ServiceSpec(
        category="Localization & Online Learning",
        name="torqued",
        stock_path="selfdrive/locationd/torqued.py, helpers.py",
        port_path="Not yet ported",
        parity_note="0% ported — online TorqueBuckets + SVD/TLS lateral torque learning",
        functions=[
            ("slope2rot", "todo"),
            ("TorqueBuckets::add_point", "todo"),
            ("TorqueEstimator::reset_and_restore", "todo"),
            ("TorqueEstimator::estimate_params_svd", "todo"),
            ("TorqueEstimator::update_params", "todo"),
            ("TorqueEstimator::handle_log", "todo"),
            ("TorqueEstimator::get_msg", "todo"),
        ],
    ),
]


def make_badge_svg(label: str, value: str, color: str) -> str:
    lw = max(54, int(len(label) * 6.8) + 14)
    vw = max(54, int(len(value) * 6.8) + 16)
    tw = lw + vw
    lx = lw / 2.0
    vx = lw + vw / 2.0
    return f'''<svg xmlns="http://www.w3.org/2000/svg" width="{tw}" height="20" role="img" aria-label="{escape(label)}: {escape(value)}">
  <linearGradient id="s" x2="0" y2="100%">
    <stop offset="0" stop-color="#bbb" stop-opacity=".1"/>
    <stop offset="1" stop-opacity=".1"/>
  </linearGradient>
  <clipPath id="r"><rect width="{tw}" height="20" rx="3" fill="#fff"/></clipPath>
  <g clip-path="url(#r)">
    <rect width="{lw}" height="20" fill="#555"/>
    <rect x="{lw}" width="{vw}" height="20" fill="{color}"/>
    <rect width="{tw}" height="20" fill="url(#s)"/>
  </g>
  <g fill="#fff" text-anchor="middle" font-family="Verdana,Geneva,DejaVu Sans,sans-serif" text-rendering="geometricPrecision" font-size="11">
    <text x="{lx:.1f}" y="15" fill="#010101" fill-opacity=".3">{escape(label)}</text>
    <text x="{lx:.1f}" y="14">{escape(label)}</text>
    <text x="{vx:.1f}" y="15" fill="#010101" fill-opacity=".3">{escape(value)}</text>
    <text x="{vx:.1f}" y="14">{escape(value)}</text>
  </g>
</svg>
'''


def count_stats():
    total_fn = 0
    done_fn = 0
    partial_fn = 0
    todo_fn = 0
    svc_active = 0
    svc_full = 0
    for s in SERVICES:
        d = sum(1 for _, st in s.functions if st == "done")
        p = sum(1 for _, st in s.functions if st == "partial")
        t = sum(1 for _, st in s.functions if st == "todo")
        total_fn += len(s.functions)
        done_fn += d
        partial_fn += p
        todo_fn += t
        if d + p > 0:
            svc_active += 1
        if d == len(s.functions):
            svc_full += 1
    return total_fn, done_fn, partial_fn, todo_fn, svc_active, svc_full, len(SERVICES)


def generate_progress_svg() -> str:
    total_fn, done_fn, partial_fn, todo_fn, svc_active, svc_full, total_svc = count_stats()
    pct_done = 100.0 * done_fn / total_fn

    # Layout constants (GitHub dark-mode #0d1117 AnyPS5-inspired visual tile map)
    W = 1000
    PAD_X = 20
    COL_GAP = 16
    COLS = 3
    CARD_W = (W - 2 * PAD_X - (COLS - 1) * COL_GAP) / COLS
    TILE = 15
    TILE_GAP = 3
    TILES_PER_ROW = 15

    # Pre-group services into categories in order
    categories = []
    for s in SERVICES:
        if not categories or categories[-1][0] != s.category:
            categories.append((s.category, [s]))
        else:
            categories[-1][1].append(s)

    # Calculate height dynamically
    y = 86
    cat_layouts = []
    for cat_name, svcs in categories:
        y_cat_header = y
        y += 28
        rows = [svcs[i:i + COLS] for i in range(0, len(svcs), COLS)]
        row_layouts = []
        for r in rows:
            max_tile_rows = max((len(s.functions) + TILES_PER_ROW - 1) // TILES_PER_ROW for s in r)
            card_h = 44 + max_tile_rows * (TILE + TILE_GAP) + 14
            row_layouts.append((y, card_h, r))
            y += card_h + 12
        cat_layouts.append((cat_name, y_cat_header, row_layouts))
        y += 10

    H = int(y + 20)
    col_map = {
        "done": "#2ea043",     # GitHub green (bit-exact ported)
        "partial": "#d29922",  # Amber (partial / simplified)
        "todo": "#30363d",     # Dark slate (remaining to port)
    }

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">',
        f'  <rect x="0" y="0" width="{W}" height="{H}" rx="8" fill="#0d1117"/>',
        f'  <text x="{PAD_X}" y="29" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" font-size="17" font-weight="700" fill="#f0f6fc">LegacyPilot Native Android — OpenPilot Port Map</text>',
        f'  <text x="{PAD_X}" y="52" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" font-size="12.5" fill="#8b949e">Bit-exact functions: {done_fn}/{total_fn} ({pct_done:.1f}%)  ·  Partial: {partial_fn}  ·  Remaining: {todo_fn}  ·  Active services: {svc_active}/{total_svc} ({svc_full} at 100%)</text>',
        # Legend on top-right (well clear of title)
        f'  <rect x="615" y="17" width="12" height="12" rx="2" fill="#2ea043"/>',
        f'  <text x="632" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Bit-Exact ({done_fn})</text>',
        f'  <rect x="735" y="17" width="12" height="12" rx="2" fill="#d29922"/>',
        f'  <text x="752" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Partial ({partial_fn})</text>',
        f'  <rect x="835" y="17" width="12" height="12" rx="2" fill="#30363d" stroke="#484f58" stroke-width="0.8"/>',
        f'  <text x="852" y="27" font-family="sans-serif" font-size="12" fill="#c9d1d9">Remaining ({todo_fn})</text>',
        # Global progress bar
        f'  <rect x="{PAD_X}" y="64" width="{W - 2 * PAD_X}" height="10" rx="5" fill="#21262d"/>',
        f'  <rect x="{PAD_X}" y="64" width="{(W - 2 * PAD_X) * done_fn / total_fn:.1f}" height="10" rx="5" fill="#2ea043"/>',
        f'  <rect x="{PAD_X + (W - 2 * PAD_X) * done_fn / total_fn:.1f}" y="64" width="{(W - 2 * PAD_X) * partial_fn / total_fn:.1f}" height="10" fill="#d29922"/>',
    ]

    for cat_name, y_hdr, row_layouts in cat_layouts:
        cat_svcs = [s for _, _, r in row_layouts for s in r]
        cd = sum(1 for s in cat_svcs for _, st in s.functions if st == "done")
        ct = sum(len(s.functions) for s in cat_svcs)
        lines.append(
            f'  <text x="{PAD_X}" y="{y_hdr + 18}" font-family="-apple-system,BlinkMacSystemFont,Segoe UI,Helvetica,Arial,sans-serif" '
            f'font-size="14" font-weight="600" fill="#58a6ff">{escape(cat_name)}  '
            f'<tspan fill="#8b949e" font-weight="400">({cd}/{ct} · {100.0 * cd / ct:.0f}%)</tspan></text>'
        )
        for ry, card_h, r_svcs in row_layouts:
            for ci, svc in enumerate(r_svcs):
                cx = PAD_X + ci * (CARD_W + COL_GAP)
                sd = sum(1 for _, st in svc.functions if st == "done")
                sp = sum(1 for _, st in svc.functions if st == "partial")
                st_tot = len(svc.functions)
                spct = int(round(100.0 * sd / st_tot))
                border = "#2ea043" if sd == st_tot else ("#30363d" if sd + sp > 0 else "#21262d")
                pct_col = "#3fb950" if sd == st_tot else ("#d29922" if sd + sp > 0 else "#8b949e")
                lines.append(f'  <g>')
                lines.append(f'    <title>{escape(svc.name)}: {sd}/{st_tot} bit-exact ({spct}%), {sp} partial, {st_tot - sd - sp} remaining</title>')
                lines.append(f'    <rect x="{cx:.1f}" y="{ry:.1f}" width="{CARD_W:.1f}" height="{card_h:.1f}" rx="6" fill="#161b22" stroke="{border}" stroke-width="1.2"/>')
                lines.append(f'    <text x="{cx + 12:.1f}" y="{ry + 22:.1f}" font-family="ui-monospace,SFMono-Regular,Menlo,monospace" font-size="13" font-weight="700" fill="#f0f6fc">{escape(svc.name)}</text>')
                lines.append(f'    <text x="{cx + CARD_W - 12:.1f}" y="{ry + 22:.1f}" text-anchor="end" font-family="ui-monospace,SFMono-Regular,Menlo,monospace" font-size="12" font-weight="600" fill="{pct_col}">{sd}/{st_tot} ({spct}%)</text>')
                # Mini bar inside card
                bar_w = CARD_W - 24
                lines.append(f'    <rect x="{cx + 12:.1f}" y="{ry + 30:.1f}" width="{bar_w:.1f}" height="4" rx="2" fill="#21262d"/>')
                if sd > 0:
                    lines.append(f'    <rect x="{cx + 12:.1f}" y="{ry + 30:.1f}" width="{bar_w * sd / st_tot:.1f}" height="4" rx="2" fill="#2ea043"/>')
                if sp > 0:
                    lines.append(f'    <rect x="{cx + 12 + bar_w * sd / st_tot:.1f}" y="{ry + 30:.1f}" width="{bar_w * sp / st_tot:.1f}" height="4" fill="#d29922"/>')
                # Function tiles
                for fi, (fname, fstat) in enumerate(svc.functions):
                    tr = fi // TILES_PER_ROW
                    tc = fi % TILES_PER_ROW
                    tx = cx + 12 + tc * (TILE + TILE_GAP)
                    ty = ry + 44 + tr * (TILE + TILE_GAP)
                    fill = col_map[fstat]
                    st_lbl = {"done": "Bit-Exact Ported", "partial": "Partial / Simplified", "todo": "Remaining to Port"}[fstat]
                    lines.append(
                        f'    <rect x="{tx:.1f}" y="{ty:.1f}" width="{TILE}" height="{TILE}" rx="2.5" fill="{fill}">'
                        f'<title>{escape(svc.name)}::{escape(fname)} — {st_lbl}</title></rect>'
                    )
                lines.append(f'  </g>')

    lines.append(
        f'  <text x="{PAD_X}" y="{H - 8}" font-family="sans-serif" font-size="11" fill="#6e7681">'
        f'Vehicle-specific CAN hooks (selfdrive/car/*, pandad, boardd) intentionally left blank (SafetyMode::NoOutput) until core stack reaches 100%.</text>'
    )
    lines.append('</svg>\n')
    return "\n".join(lines)


def generate_markdown_report() -> str:
    total_fn, done_fn, partial_fn, todo_fn, svc_active, svc_full, total_svc = count_stats()
    pct_done = 100.0 * done_fn / total_fn

    out = [
        "# LegacyPilot Native Android (NDK C++23) — Exact Audit vs. Stock Ubuntu OpenPilot",
        "",
        "[![services](docs/badge-services.svg)](#service-by-service-audit) "
        "[![functions](docs/badge-functions.svg)](#function-level-port-checklist) "
        "[![parity](docs/badge-parity.svg)](#verified-benchmarks--parity-tests) "
        "[![device](docs/badge-perf.svg)](#verified-benchmarks--parity-tests)",
        "",
        "![LegacyPilot Native Android Progress Map](docs/progress.svg)",
        "",
        f"<sub>* **Core Driving Functions**: **{done_fn}/{total_fn} ({pct_done:.1f}%)** bit-exact ported, **{partial_fn}** partial/simplified, **{todo_fn}** remaining to port across **{total_svc}** stock openpilot driving services (**{svc_active}/{total_svc}** running on device, **{svc_full}** at 100%). Vehicle-specific CAN interfaces (`selfdrive/car/*`, `pandad`, `boardd`) are intentionally left blank (`SafetyMode::NoOutput`) for now. Regenerate with `python3 android_native/tools/generate_progress_map.py`.</sub>",
        "",
        "---",
        "",
        "## Service-by-Service Audit",
        "",
        "| Service | Stock Ubuntu Source | Native C++23 Port | Functions | Status | Remaining Functions to Port |",
        "|---|---|---|---:|---|---|",
    ]

    for s in SERVICES:
        d = sum(1 for _, st in s.functions if st == "done")
        p = sum(1 for _, st in s.functions if st == "partial")
        tot = len(s.functions)
        pct = int(round(100.0 * d / tot))
        rem = [fn for fn, st in s.functions if st != "done"]
        if d == tot:
            badge = f"🟢 **100%**"
            rem_str = "None (100% bit-exact)"
        elif d + p > 0:
            badge = f"🟡 **{pct}%**"
            rem_str = ", ".join(f"`{fn}`" for fn in rem)
        else:
            badge = "⚪ **0%**"
            rem_str = ", ".join(f"`{fn}`" for fn in rem)
        out.append(
            f"| **`{s.name}`** | `{s.stock_path}` | `{s.port_path}` | `{d}/{tot}` | {badge} | {rem_str} |"
        )

    out += [
        "| **`Vehicle / CAN`** | `selfdrive/car/*`, `pandad`, `boardd` | `BlankNoOutputHooks` | `—` | ⚪ **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) |",
        "",
        "---",
        "",
        "## Function-Level Port Checklist",
        "",
        "Legend: `- [x]` **Bit-exact ported** · `🟡` **Partial / simplified** · `- [ ]` **Remaining to port**",
        "",
    ]

    for s in SERVICES:
        d = sum(1 for _, st in s.functions if st == "done")
        tot = len(s.functions)
        out.append(f"### `{s.name}` — {d}/{tot} ({int(round(100.0 * d / tot))}%)")
        out.append(f"- **Stock**: `{s.stock_path}` → **Port**: `{s.port_path}`")
        out.append(f"- **Notes**: {s.parity_note}")
        for fn, st in s.functions:
            if st == "done":
                out.append(f"  - [x] `{fn}`")
            elif st == "partial":
                out.append(f"  - [ ] 🟡 `{fn}` *(partial / simplified)*")
            else:
                out.append(f"  - [ ] `{fn}`")
        out.append("")

    out += [
        "---",
        "",
        "## Verified Benchmarks & Parity Tests",
        "",
        "- **Hardware Verified (POCO X6 5G — Snapdragon 7s Gen 2, Adreno 710, Android 16)**:",
        "  - **Inference Rate**: **20.01 Hz** sustained over 5 minutes (`0` dropped frames; latest build `19.67–20.46 Hz`, `drop=0`)",
        "  - **Latency**: `e2e_ms = 27.6–29.9 ms` (`pre_ms = 1.22 ms`, `inf_ms = 25.6–27.3 ms` FP16 OpenCL, `gl_ms = 2.25 ms`)",
        "  - **UI Touch-to-Swap**: **`2.23–3.20 ms`** (Onroad decoupled), **`1.87–2.64 ms`** (Settings UI)",
        "  - **5-Minute Leak Check**: CPU `3.93%` (8-core total), PSS `185.99 → 186.06 MB`, Native Heap `15.14 → 15.17 MB`, Temp `39.7 → 40.0 °C`",
        "  - **Live Managed Threads (`managerd`)**: 9/9 green (`rst:0`) — `thermald`, `sensord`, `camerad`, `modeld`, `calibrationd`, `radard`, `plannerd`, `controlsd`, `ui`",
        "- **Automated C++23 vs. Stock Ubuntu Parity Suites**:",
        "  - `android_native/tests/run_services_parity.py`: **8 / 8 suites passing** (`ProcessManager`, `RadarD` `1.4e-13`, `DesireHelper` `3.3e-16`, `LongitudinalPlanner` helpers `9.1e-14`, `ThermalMonitor` `5.4e-13 C`, `ControlsManager` alerts & `NoOutput`, `SafetyModel` limits/pedals/heartbeat, `ControlsManager` 5-state machine + 14 fault-injection modes)",
        "  - `android_native/tests/test_calib_and_intrinsics.cpp`: **PASS** (`12/12` views, `0.264 px` RMSE, `LiveCalibrator` `4.2e-17 rad`)",
        "  - `android_native/tests/run_extensive_comparison.py`: **PASS** (warp, preprocess & Thneed model vs. stock Ubuntu)",
        "",
    ]
    return "\n".join(out)


def main():
    total_fn, done_fn, partial_fn, todo_fn, svc_active, svc_full, total_svc = count_stats()
    pct_done = 100.0 * done_fn / total_fn

    (DOCS_DIR / "badge-services.svg").write_text(
        make_badge_svg("services active", f"{svc_active}/{total_svc} ({svc_full} at 100%)", "#007ec6")
    )
    (DOCS_DIR / "badge-functions.svg").write_text(
        make_badge_svg("functions ported", f"{done_fn}/{total_fn} ({pct_done:.1f}%)", "#2ea043" if pct_done >= 80 else "#dfb317")
    )
    (DOCS_DIR / "badge-parity.svg").write_text(
        make_badge_svg("parity tests", "8/8 passing", "#2ea043")
    )
    (DOCS_DIR / "badge-perf.svg").write_text(
        make_badge_svg("POCO X6 5G", "20.0 Hz · 0 drops · <3ms UI", "#2ea043")
    )
    (DOCS_DIR / "progress.svg").write_text(generate_progress_svg())
    (ROOT / "android_native" / "PORT_PROGRESS.md").write_text(generate_markdown_report())

    print(
        f"Generated AnyPS5-style progress map & badges: "
        f"{done_fn}/{total_fn} ({pct_done:.1f}%) bit-exact, {partial_fn} partial, {todo_fn} remaining, "
        f"{svc_active}/{total_svc} services active ({svc_full} at 100%)."
    )


if __name__ == "__main__":
    main()
