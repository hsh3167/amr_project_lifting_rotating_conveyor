"""중앙 1축 리니어 액추에이터 + 4코너 2단 LM 가이드 마스트(C0.2-LM) 상세 컨셉 설계 계산.

입력: params.json["linear_central_lift"], cad/geom_lm.py, docs/mass_budget_linear_central.json
출력: docs/calc_results_linear_central.json, web/params_linear_central.js
실행: py cad\\calc_linear_central.py  (build_linear_central.py 끝에서도 자동 호출)
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_mount  # noqa: E402
import geom as G  # noqa: E402
import geom_lm as M  # noqa: E402

ROOT, P = M.ROOT, M.P
RV, LM, RT, CV, CAM, PL, ST = M.RV, M.LM, M.RT, M.CV, M.CAM, M.PL, M.ST
DU, EL, SF = P["duty"], P["electrical"], P["safety"]
g = 9.81
r1 = lambda v, n=1: round(v, n)  # noqa: E731

# ------------------------------------------------------------------ 질량 (CAD 우선)
mb_path = ROOT / "docs" / "mass_budget_linear_central.json"
if mb_path.exists():
    MB = json.loads(mb_path.read_text(encoding="utf-8"))["groups"]
    MASS_SRC = "CAD (docs/mass_budget_linear_central.json)"
else:
    MB = {k: {"mass": m, "cg_local": c} for k, m, c in (
        ("rover_body", RV["mass"], [0, 0, RV["cg_z"]]), ("lm_lift_fixed", 46.0, [10, 0, 445]),
        ("lm_stage1", 11.5, [10, 0, 520]), ("lm_top_fixed", 39.0, [-10, -10, -2]),
        ("rot", 60.7, [20, -5, 164]), ("belt", 1.93, [0, 0, 133]), ("finger", 0.14, [48, 0, 6]), ("cover", 2.5, [0, 0, 0]))}
    MASS_SRC = "추정 (CAD 미실행)"

m_tf = MB["lm_top_fixed"]["mass"]
m_s1 = MB["lm_stage1"]["mass"]
m_rot = MB["rot"]["mass"] + MB["belt"]["mass"] + 4 * MB["finger"]["mass"]
m_top_load = m_tf + m_rot
res = {"mass_source": MASS_SRC}

# ------------------------------------------------------------------ 1. 높이 적층
res["geometry"] = {
    "z_base_top": M.Z_BASE_TOP, "z_bevel_top": M.Z_BEVEL_TOP, "rot_h": G.ROT_H, "belt_rel_lift_top": G.BELT_REL,
    "act_xy": [M.ACT_X, M.ACT_Y],
    "lift_top": [r1(M.lift_top_z(0)), r1(M.lift_top_z(M.STROKE))],
    "belt": [r1(M.belt_z(0)), r1(M.belt_z(M.STROKE))],
    "stroke": r1(M.STROKE),
    "overall_height": [r1(M.lift_top_z(0) + G.OVERALL_TOP_REL), r1(M.lift_top_z(M.STROKE) + G.OVERALL_TOP_REL)],
    "collapsed_lift_h": r1(M.LIFT_TOP_MIN - RV["deck_z"]),
    "without_hood_belt_min": r1(M.WITHOUT_HOOD_LIFT_TOP_MIN + G.BELT_REL),
    "s_A": r1(M.s_for_belt(ST["A_height"])), "s_B": r1(M.s_for_belt(ST["B_height"])),
    "gear": {"module": RT["module"], "ring_z": RT["ring_z"], "pinion_z": RT["pinion_z"], "ring_pcd": G.PITCH_RING,
             "center_dist": G.CENTER_DIST, "ratio_gear": r1(G.GEAR_RATIO, 3), "ratio_total": r1(G.ROT_RATIO, 1)},
}
belt_ok = M.belt_z(0) <= min(ST["A_height"], ST["B_height"]) and M.belt_z(M.STROKE) >= max(ST["A_height"], ST["B_height"])
res["geometry"]["stations_reachable"] = belt_ok

# ------------------------------------------------------------------ 2. 4코너 2단 LM 가이드 마스트 · H-프레임 정역학
dyn = LM["dynamic_factor"]
k_uneven = 1.25
cg_top_x = (m_tf * MB["lm_top_fixed"]["cg_local"][0] + m_rot * MB["rot"]["cg_local"][0]) / m_top_load
cg_top_y = (m_tf * MB["lm_top_fixed"]["cg_local"][1] + m_rot * MB["rot"]["cg_local"][1]) / m_top_load
h_cg_above_top = ((m_tf * MB["lm_top_fixed"]["cg_local"][2] + m_rot * MB["rot"]["cg_local"][2]
                   + PL["max_mass"] * (G.BELT_REL + PL["max_height"] / 2)) / (m_top_load + PL["max_mass"]))

cx_col, cy_col = LM["col_x"], LM["col_y"]
p_blk = 44.0  # HGH15CA 2블록 중심간 거리 (전체 스팬 82 mm)
load_cases = {
    "중앙": (0.0, 0.0),
    "스토퍼 정지(+)": (G.STOP_FACE - PL["max_length"] / 2, 0.0),
    "이송 끝단(-)": (-200.0, 0.0),
    "90° 회전 끝단(Y)": (0.0, 200.0),
}

case_rows, worst_lm = [], None
for nm, (xp, yp) in load_cases.items():
    m_all = m_top_load + PL["max_mass"]
    W_tot = m_all * g * dyn
    x_cg = (m_top_load * cg_top_x + PL["max_mass"] * xp) / m_all
    y_cg = (m_top_load * cg_top_y + PL["max_mass"] * yp) / m_all
    V_estop = m_all * RV["estop_decel"]
    # 중앙 액추에이터(+64, 0) 기준 편심 모멘트 + 비상정지 전도 모멘트
    M_x = W_tot * (x_cg - M.ACT_X) + V_estop * h_cg_above_top
    M_y = W_tot * y_cg + V_estop * h_cg_above_top
    F_corner_z = k_uneven * (W_tot / 4.0 + abs(M_x) / (4.0 * cx_col) + abs(M_y) / (4.0 * cy_col))
    # 코너 마스트 수평 전단 + 잔류 국부 모멘트에 의한 LM 블록 반경방향 하중
    V_col = k_uneven * V_estop / 4.0
    M_local = V_col * (M.STROKE / 2.0) + 0.15 * max(abs(M_x), abs(M_y)) / 4.0
    F_block = M_local / p_blk + V_col / 2.0
    row = {"case": nm, "F_strap_N": round(F_corner_z), "F_block_N": round(F_block)}
    case_rows.append(row)
    if worst_lm is None or F_corner_z > worst_lm["F_strap_N"]:
        worst_lm = {**row, "M_max_Nm": r1(max(abs(M_x), abs(M_y)) / 1000.0, 1)}

# H-프레임(A6061-T6, Sy=275 MPa) 굽힘 응력 (중앙 크로스빔 60x28, 좌우 사이드빔 28x28)
W_top_dyn = (m_top_load + PL["max_mass"]) * g * dyn
F_screw_max = (2.0 * W_top_dyn + m_s1 * g * dyn) / LM["eta_mast"]
Z_cross = 60.0 * 28.0 ** 2 / 6.0
Z_side = 28.0 * 28.0 ** 2 / 6.0
M_cross = (F_screw_max / 2.0) * (153.0 - 30.0)
M_side = worst_lm["F_strap_N"] * 2.0 * (289.0 - M.ACT_X - 30.0) * 0.5   # 전후 2코너 분담 등가 모멘트
sigma_hframe = max(M_cross / Z_cross, M_side / Z_side)
Sy_al = 275.0

# 중앙 Ø25 볼스크류 압축 좌굴 (양단 지지 K=1.0 보수적 평가)
I_scr = math.pi * LM["screw_root_d"] ** 4 / 64.0
P_cr_scr = math.pi ** 2 * 205000.0 * I_scr / (LM["screw_len"] ** 2)

strap_SF = LM["strap_allowable_N"] / worst_lm["F_strap_N"]
lm_SF_C0 = LM["lm_block_C0_N"] / worst_lm["F_block_N"]

res["lm_guide"] = {
    "load_factor": dyn, "uneven_factor": k_uneven, "W_top_kg": r1(m_top_load + PL["max_mass"]),
    "cases": case_rows, "worst": worst_lm,
    "lm_spec": LM["lm_spec"],
    "lm_block_C0_N": LM["lm_block_C0_N"], "lm_SF_static": r1(lm_SF_C0, 1),
    "strap_allowable_N": LM["strap_allowable_N"], "strap_SF": r1(strap_SF, 2),
    "hframe_sigma_MPa": r1(sigma_hframe, 1), "hframe_SF": r1(Sy_al / sigma_hframe, 2),
    "buckling_screw": {"P_cr_kN": r1(P_cr_scr / 1000.0, 1), "F_max_kN": r1(F_screw_max / 1000.0, 2),
                       "SF": r1(P_cr_scr / F_screw_max, 1)},
}

# ------------------------------------------------------------------ 3. 중앙 1축 리프트 구동 (750W ×1 + 1:5 직교 + Ø25 리드10)
lead, gratio = LM["screw_lead"], LM["gear_ratio"]
eta_g, eta_s, eta_m = LM["eta_gear"], LM["eta_screw"], LM["eta_mast"]
vz, az = LM["vertical_speed_max"], LM["vertical_accel"]
screw_rpm = (vz / 2.0) / lead * 60.0    # 2:1 마스트 → 볼너트 속도는 상판의 1/2 (40 mm/s → 240 rpm)
motor_rpm = screw_rpm * gratio          # 1200 rpm


def move_time(dist_mm):
    d_ramp = vz ** 2 / az
    if dist_mm >= d_ramp:
        return dist_mm / vz + vz / az
    return 2.0 * math.sqrt(dist_mm / az)


T_screw_peak = F_screw_max * (lead / 1000.0) / (2.0 * math.pi * eta_s)
T_mot_peak = T_screw_peak / (gratio * eta_g)

F_scr_loaded = (2.0 * (m_top_load + PL["max_mass"]) * g + m_s1 * g) / eta_m
F_scr_empty = (2.0 * m_top_load * g + m_s1 * g) / eta_m
Fm = ((F_scr_loaded ** 3 + F_scr_empty ** 3) / 2.0) ** (1.0 / 3.0)
fw = 1.2
rev_per_lift = 2.0 * (M.STROKE / 2.0) / lead    # 왕복 34 rev
lifts_year = DU["missions_per_hour"] * DU["lifts_per_mission"] * DU["hours_per_day"] * DU["days_per_year"]
L10_rev = (LM["screw_Ca_kN"] * 1000.0 / (fw * Fm)) ** 3 * 1e6
Ca_req = fw * Fm * ((rev_per_lift * lifts_year * DU["design_life_years"]) / 1e6) ** (1.0 / 3.0) / 1000.0
n_crit = 3.4 * LM["screw_root_d"] / (LM["screw_len"] ** 2) * 1e7
T_hold = F_scr_loaded * (lead / 1000.0) * 0.8 / (2.0 * math.pi) / gratio * eta_g

res["lift_drive"] = {
    "vz_mm_s": vz, "accel_mm_s2": az,
    "time_full_s": r1(move_time(M.STROKE), 2),
    "time_to_A_s": r1(move_time(M.s_for_belt(ST["A_height"])), 2),
    "time_to_B_s": r1(move_time(M.s_for_belt(ST["B_height"])), 2),
    "motor_T_peak_Nm": r1(T_mot_peak, 2), "motor_T_ratio_rated": r1(T_mot_peak / LM["motor_rated_Nm"], 2),
    "motor_rpm": round(motor_rpm), "screw_rpm": round(screw_rpm), "brake_hold_req_Nm": r1(T_hold, 2),
    "P_mech_total_W": round((m_top_load + PL["max_mass"] + 0.5 * m_s1) * g * vz / 1000.0),
    "screw": {"F_max_N": round(F_screw_max), "Fm_N": round(Fm), "fw": fw, "Ca_kN": LM["screw_Ca_kN"],
              "Ca_required_kN": r1(Ca_req, 2), "L10_rev_M": r1(L10_rev / 1e6), "rev_per_lift": r1(rev_per_lift),
              "lifts_per_year": lifts_year, "life_years": r1(L10_rev / rev_per_lift / lifts_year),
              "target_years": DU["design_life_years"], "critical_rpm": round(n_crit), "max_rpm": round(screw_rpm),
              "DN": round((LM["screw_d"] + 0.6) * screw_rpm), "load_dir": "순수 축압축 (횡모멘트는 4코너 LM 가이드가 부담)"},
}

# ------------------------------------------------------------------ 4. 회전 모듈
def J_payload(mass, s=0.0):
    return mass * ((PL["max_length"] / 1000) ** 2 + (PL["max_width"] / 1000) ** 2) / 12 + mass * (s / 1000) ** 2


J_rot = MB["rot"]["Izz_kgm2"] + MB["belt"].get("Izz_kgm2", 0) + 4 * (MB["finger"]["mass"] * (math.hypot(CV["stopper_x"], CV["stopper_y"]) / 1000) ** 2)
J = J_rot + J_payload(PL["max_mass"])
alpha = math.radians(RT["accel_dps2"])
T_out = J * alpha + RT["start_friction_Nm"]
T_mot = T_out / G.ROT_RATIO / RT["eta"]
Ft = T_out / (G.PITCH_RING / 2000)
sig_gear = Ft * 1.5 / (RT["pinion_face"] * RT["module"] * 0.31)
m_rot_all = m_rot + PL["max_mass"]
h_cg_rot = (MB["rot"]["cg_local"][2] * m_rot + (G.BELT_REL + PL["max_height"] / 2) * PL["max_mass"]) / m_rot_all - RT["bearing_h"] / 2
Mk_static = PL["max_mass"] * g * 0.2 + m_rot * g * math.hypot(*MB["rot"]["cg_local"][:2]) / 1000
Mk_dyn = m_rot_all * RV["estop_decel"] * h_cg_rot / 1000
res["rotation"] = {
    "J_kgm2": r1(J, 2), "J_rot_only": r1(J_rot, 2), "T_out_Nm": r1(T_out), "T_motor_Nm": r1(T_mot, 3),
    "T_motor_ratio_rated": r1(T_mot / RT["motor_rated_Nm"], 2), "motor_rpm": round(RT["max_speed_dps"] / 360 * 60 * G.ROT_RATIO),
    "inertia_ratio_est": r1(J / G.ROT_RATIO ** 2 / 0.000037, 1),
    "t_90deg_s": r1(2 * math.sqrt(math.radians(90) / alpha) if RT["max_speed_dps"] ** 2 / RT["accel_dps2"] > 90 else 90 / RT["max_speed_dps"] + RT["max_speed_dps"] / RT["accel_dps2"], 2),
    "gear_Ft_N": round(Ft), "gear_sigma_MPa": r1(sig_gear), "gear_SF": r1(200 / sig_gear, 1),
    "bearing_Fa_N": round(m_rot_all * g * 1.25), "bearing_Mk_Nm": round((Mk_static + Mk_dyn) * 1.25),
    "yaw_hold_Nm": r1(J * RV["yaw_accel"], 1),
    "sweep_r": round(max(math.hypot(CV["stopper_x"] + 14.25, CV["frame_width"] / 2 + 36),
                         math.hypot(CAM["mount"]["brace_foot_x"] + 28, CAM["mast_y"] + 28),
                         math.hypot(60, CAM["mast_y"] + 65))),
    "sweep_r_frame": round(math.hypot(CV["frame_length"] / 2, CV["frame_width"] / 2)),
}
res["rotation"]["dock_clear_mm"] = round(CV["frame_length"] / 2 + ST["dock_gap"])
res["rotation"]["rotate_at_dock_ok"] = res["rotation"]["sweep_r"] < res["rotation"]["dock_clear_mm"]
res["rotation"]["standoff_needed_mm"] = res["rotation"]["sweep_r"] - res["rotation"]["dock_clear_mm"] + SF["rotate_standoff"] // 2

# ------------------------------------------------------------------ 5. 컨베이어
mp = PL["max_mass"]
m_belt_top = MB["belt"]["mass"] / 2
Te = (CV["mu_bed"] * (mp + m_belt_top) * g + mp * CV["accel"]) * 1.05
e = math.exp(CV["mu_drum"] * math.pi)
T1 = Te * e / (e - 1)
r_d = CV["pulley_d"] / 2000
res["conveyor"] = {
    "Te_N": round(Te), "T1_N": round(T1), "T2_N": round(T1 - Te), "drum_torque_Nm": r1(Te * r_d, 2),
    "power_W": round(Te * CV["speed"] / 0.85), "motor_W": CV["motor_rated_W"], "drum_rpm": round(CV["speed"] / (math.pi * CV["pulley_d"] / 1000) * 60),
    "transfer_time_s": r1((PL["max_length"] + CV["frame_length"]) / 1000 / CV["speed"] + CV["speed"] / CV["accel"], 1),
    "stopper_push_N_each": round(CV["mu_bed"] * mp * g / 2), "stopper_moment_Nm": r1(CV["mu_bed"] * mp * g / 2 * (CV["stopper_len"] + 5) / 1000, 1),
    "stopper_estop_N_each": round(mp * RV["estop_decel"] / 2), "impact_J": r1(0.5 * mp * CV["speed"] ** 2, 2),
    "stop_position_mm": r1(G.STOP_FACE - PL["max_length"] / 2), "guide_clear_mm": r1(CV["guide_inner_y"] - PL["max_width"] / 2),
}

# ------------------------------------------------------------------ 6. 카메라
hf, vf = math.tan(math.radians(CAM["hfov_deg"] / 2)), math.tan(math.radians(CAM["vfov_deg"] / 2))
footprint = lambda d: [round(2 * d * hf), round(2 * d * vf)]  # noqa: E731
d_belt = CAM["height_above_belt"]
d_top = d_belt - PL["max_height"]
fp_top = footprint(d_top)
MOUNT = camera_mount.evaluate("factory")
res["camera"] = {
    "footprint_belt": footprint(d_belt), "footprint_box_top": fp_top, "d_box_top": d_top,
    "box_fits": fp_top[0] >= PL["max_length"] + 40 and fp_top[1] >= PL["max_width"] + 20,
    "min_range_ok": d_top >= CAM["min_range"], "conveyor_covered": footprint(d_belt)[0] >= CV["frame_length"] and footprint(d_belt)[1] >= CV["frame_width"],
    "mount": MOUNT, "mast_f_Hz": MOUNT["new"]["f1_Hz"],
    "px_per_mm_belt_1280": r1(1280 / footprint(d_belt)[0], 2),
}

# ------------------------------------------------------------------ 7. 무게중심 / 전도
def cg_total(s_mm, phi_deg, payload, sx_mm=0.0, dy_mm=0.0):
    phi = math.radians(phi_deg)
    lt = M.lift_top_z(s_mm)
    rotxy = lambda x, y: (x * math.cos(phi) - y * math.sin(phi), x * math.sin(phi) + y * math.cos(phi))  # noqa: E731
    it = [
        (MB["rover_body"]["mass"], *MB["rover_body"]["cg_local"]),
        (MB["lm_lift_fixed"]["mass"], *MB["lm_lift_fixed"]["cg_local"]),
        (MB["lm_stage1"]["mass"], MB["lm_stage1"]["cg_local"][0], MB["lm_stage1"]["cg_local"][1], MB["lm_stage1"]["cg_local"][2] + s_mm / 2.0),
        (MB["lm_top_fixed"]["mass"], MB["lm_top_fixed"]["cg_local"][0], MB["lm_top_fixed"]["cg_local"][1], lt + MB["lm_top_fixed"]["cg_local"][2]),
    ]
    ro = MB["rot"]["cg_local"]
    rx, ry = rotxy(ro[0], ro[1])
    it.append((m_rot, rx, ry, lt + ro[2]))
    it.append((MB["cover"]["mass"], 0, 0, (RV["deck_z"] + lt) / 2.0))
    if payload:
        px_, py_ = rotxy(sx_mm, dy_mm)
        it.append((payload, px_, py_, lt + G.BELT_REL + PL["max_height"] / 2.0))
    M_tot = sum(i[0] for i in it)
    return M_tot, sum(i[0] * i[1] for i in it) / M_tot, sum(i[0] * i[2] for i in it) / M_tot, sum(i[0] * i[3] for i in it) / M_tot


stab = []
for name, s_, phi, mkg, sx_ in (
    ("공차, 최저", 0.0, 0, 0, 0),
    ("최대적재, 최저", 0.0, 0, PL["max_mass"], 0),
    ("최대적재, 최고", M.STROKE, 0, PL["max_mass"], 0),
    ("최대적재, 최고, 90° 회전 이송 중(끝단)", M.STROKE, 90, PL["max_mass"], 200),
):
    M_tot, x, y, z = cg_total(s_, phi, mkg, sx_)
    ax_ = g * (RV["wheelbase"] / 2 - abs(x)) / z
    ay_ = g * (RV["track"] / 2 - abs(y)) / z
    stab.append({"case": name, "mass": round(M_tot), "cg": [round(x), round(y), round(z)], "tip_ax": r1(ax_, 2), "tip_ay": r1(ay_, 2),
                 "sf_estop": r1(min(ax_, ay_) / RV["estop_decel"], 1),
                 "static_margin_mm": round(min(RV["wheelbase"] / 2 - abs(x), RV["track"] / 2 - abs(y)))})
res["stability"] = stab
upper = sum(MB[k]["mass"] * (4 if k == "finger" else 1) for k in MB if k not in ("rover_body", "wheel"))
res["deck_load"] = {"upper_kg": r1(upper), "with_payload_kg": r1(upper + PL["max_mass"]), "capacity_kg_EST": RV["payload_capacity"],
                    "ratio": r1((upper + PL["max_mass"]) / RV["payload_capacity"], 2)}

# ------------------------------------------------------------------ 8. 전력·배터리
T_cycle = 3600 / DU["missions_per_hour"]
t_lift = 2 * (res["lift_drive"]["time_to_A_s"] + res["lift_drive"]["time_to_B_s"])
t_rot = 2 * res["rotation"]["t_90deg_s"]
t_conv = 2 * res["conveyor"]["transfer_time_s"]
act = {"lift": t_lift / T_cycle, "rot": t_rot / T_cycle, "conv": t_conv / T_cycle, "always": 1.0}
rows, P48, P24, Ppk48, Ppk24 = [], 0.0, 0.0, 0.0, 0.0
for ld in LM["loads"]:
    pa = ld["P_avg_active"] * act[ld["duty_key"]]
    rows.append({"name": ld["name"], "bus": ld["bus"], "P_peak": ld["P_peak"], "P_avg": r1(pa)})
    if ld["bus"] == 48:
        P48 += pa
        Ppk48 += ld["P_peak"]
    else:
        P24 += pa
        Ppk24 += ld["P_peak"]
P_avg = P48 + P24 / 0.9
res["power"] = {
    "cycle_s": T_cycle, "active_s": {"lift": r1(t_lift), "rot": r1(t_rot), "conv": r1(t_conv)}, "rows": rows,
    "P_avg_W": round(P_avg), "Wh_per_hour": round(P_avg), "battery_pct_per_hour_EST": r1(P_avg / RV["battery_Wh"] * 100),
    "I_peak_48V_A": r1((Ppk48 + Ppk24 / 0.9) / EL["bus_V"]), "P_peak_24V_W": round(Ppk24), "dcdc_W": 240,
    "slip_ring_48V_A": r1(CV["motor_rated_W"] * 2 / 48, 1), "slip_ring_24V_A": r1((8 + 40 + 15) / 24, 1),
}

# ------------------------------------------------------------------ 9. 판정 요약
checks = [
    ("스테이션 A/B 높이 도달", belt_ok, f"{res['geometry']['belt'][0]}~{res['geometry']['belt'][1]} mm"),
    ("4코너 LM 블록 정적 안전율 ≥ 5", lm_SF_C0 >= 5.0, f"SF {lm_SF_C0:.1f} (최대 {worst_lm['F_block_N']} N / C0 {LM['lm_block_C0_N']} N)"),
    ("1단 H-프레임 굽힘 SF ≥ 2", res["lm_guide"]["hframe_SF"] >= 2.0, f"SF {res['lm_guide']['hframe_SF']} (σ {res['lm_guide']['hframe_sigma_MPa']} MPa)"),
    ("2:1 마스트 벨트 안전율 ≥ 2", strap_SF >= 2.0, f"SF {strap_SF:.2f} ({worst_lm['F_strap_N']} / {LM['strap_allowable_N']} N)"),
    ("중앙 볼스크류 압축 좌굴 SF ≥ 5", res["lm_guide"]["buckling_screw"]["SF"] >= 5.0, f"SF {res['lm_guide']['buckling_screw']['SF']}"),
    ("중앙 볼스크류 수명 ≥ 목표", res["lift_drive"]["screw"]["life_years"] >= DU["design_life_years"], f"{res['lift_drive']['screw']['life_years']}년"),
    ("리프트 모터 피크 ≤ 정격 ×1.0", res["lift_drive"]["motor_T_ratio_rated"] <= 1.0, f"{res['lift_drive']['motor_T_ratio_rated']} (750W ×1)"),
    ("리프트 모터 회전수 ≤ 최고", res["lift_drive"]["motor_rpm"] <= LM["motor_max_rpm"], f"{res['lift_drive']['motor_rpm']} rpm"),
    ("회전 모터 토크 여유", res["rotation"]["T_motor_ratio_rated"] <= 0.8, f"정격의 {res['rotation']['T_motor_ratio_rated']}"),
    ("컨베이어 모터 출력", res["conveyor"]["power_W"] <= CV["motor_rated_W"] * 0.8, f"{res['conveyor']['power_W']} W / {CV['motor_rated_W']} W"),
    ("카메라: 최대 높이 박스 전체 시야", res["camera"]["box_fits"] and res["camera"]["min_range_ok"], f"{fp_top[0]}x{fp_top[1]} @ {d_top} mm"),
    ("카메라 거치대 1차 고유진동수 ≥ 30 Hz (골조 FE)", MOUNT["new"]["f1_Hz"] >= MOUNT["f_min_Hz"],
     f"{MOUNT['new']['f1_Hz']} Hz ({MOUNT['new']['modes'][0]['dir']}) — 기존 3030 L형 {MOUNT['old_L_3030']['f1_Hz']} Hz"),
    ("카메라: 비상정지 감속 시 기울기 ≤ 0.05°", MOUNT["estop_tilt_deg"] <= MOUNT["estop_tilt_max_deg"],
     f"{MOUNT['estop_tilt_deg']}° (기존 {max(MOUNT['old_L_3030']['estop_X']['rot_deg'], MOUNT['old_L_3030']['estop_Y']['rot_deg'])}°)"),
    ("전도: 비상정지 대비 ≥ 2배", min(s["sf_estop"] for s in stab) >= 2, f"최소 {min(s['sf_estop'] for s in stab)}배"),
    ("데크 하중 ≤ ROVER-X 적재능력(EST)", res["deck_load"]["ratio"] <= 1.0, f"{res['deck_load']['with_payload_kg']} / {RV['payload_capacity']} kg"),
    ("스테이션 앞 회전 금지(포락 > 도킹 간격)", not res["rotation"]["rotate_at_dock_ok"], f"포락 r{res['rotation']['sweep_r']} > {res['rotation']['dock_clear_mm']} → 이격 후 회전"),
]
res["checks"] = [{"item": a, "ok": bool(b), "value": c} for a, b, c in checks]

GEOM = {k: getattr(G, k) for k in ("ROT_H", "PITCH_RING", "PITCH_PIN", "CENTER_DIST", "ROT_RATIO", "PIN_XY",
                                    "Z_CONV0", "BELT_REL", "PULLEY_ZC", "CAM_REL", "STOP_FACE", "OVERALL_TOP_REL")}
GEOM.update({k: getattr(M, k) for k in ("Z_BASE_TOP", "Z_BEVEL_TOP", "LIFT_TOP_MIN", "LIFT_TOP_MAX", "STROKE",
                                        "ACT_X", "ACT_Y", "WITHOUT_HOOD_LIFT_TOP_MIN")})

(ROOT / "docs").mkdir(exist_ok=True)
(ROOT / "docs" / "calc_results_linear_central.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
(ROOT / "web").mkdir(exist_ok=True)
(ROOT / "web" / "params_linear_central.js").write_text(
    "// 자동 생성: py cad/calc_linear_central.py  (원본 params.json, docs/mass_budget_linear_central.json)\n"
    + "window.PARAMS = " + json.dumps(P, ensure_ascii=False) + ";\n"
    + "window.CALC = " + json.dumps(res, ensure_ascii=False) + ";\n"
    + "window.GEOM = " + json.dumps(GEOM, ensure_ascii=False) + ";\n"
    + "window.MASS = " + json.dumps(MB, ensure_ascii=False) + ";\n", encoding="utf-8")

if __name__ == "__main__":
    for c in res["checks"]:
        print(("OK " if c["ok"] else "NG ") + c["item"], "—", c["value"])
    print(json.dumps({k: res[k] for k in ("geometry", "deck_load")}, ensure_ascii=False))
    print("lm_guide", res["lm_guide"])
    print("lift", res["lift_drive"])
    print("power", {k: v for k, v in res["power"].items() if k != "rows"})
    for s in stab:
        print(s)
