"""상세 컨셉 설계 계산 (의존성 없음, Python 3.8+).

입력: params.json, cad/geom.py, docs/mass_budget.json (build_cad.py 가 CAD 부품별 질량으로 생성; 없으면 추정값 사용)
출력: docs/calc_results.json (문서용), web/params.js (window.PARAMS / CALC / GEOM / MASS)
실행: py cad\\calc.py      (build_cad.py 실행 끝에서도 자동 호출)

범위: 1차 정적·준정적 검토 (구조해석 FEM·동역학 해석 아님). 하중 계수/가정은 각 항목에 명시.
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geom as G  # noqa: E402
import camera_mount  # noqa: E402

ROOT, P = G.ROOT, G.P
RV, LF, RT, CV, CAM, PL, ST = G.RV, G.LF, G.RT, G.CV, G.CAM, G.PL, G.ST
DU, EL, SF = P["duty"], P["electrical"], P["safety"]
g = 9.81
r1 = lambda v, n=1: round(v, n)  # noqa: E731

# ------------------------------------------------------------------ 질량 (CAD 우선)
mb_path = ROOT / "docs" / "mass_budget.json"
if mb_path.exists():
    MB = json.loads(mb_path.read_text(encoding="utf-8"))["groups"]
    MASS_SRC = "CAD (docs/mass_budget.json)"
else:  # CAD 미실행 시 대략값
    MB = {k: {"mass": m, "cg_local": c} for k, m, c in (
        ("rover_body", RV["mass"], [0, 0, RV["cg_z"]]), ("lift_fixed", 43, [-57, 0, 445]), ("slider", 2.8, [0, 0, 24]),
        ("armA", 10.9, [46, 0, 0]), ("armB", 11.0, [62, 0, 0]), ("top_fixed", 28.5, [-6, -14, -10]),
        ("rot", 43, [28, 8, 124]), ("belt", 1.9, [0, 0, 122]), ("finger", 0.14, [48, 0, 6]), ("cover", 2.5, [0, 0, 0]))}
    MASS_SRC = "추정 (CAD 미실행)"
m_tf = MB["top_fixed"]["mass"]
m_rot = MB["rot"]["mass"] + MB["belt"]["mass"] + 4 * MB["finger"]["mass"]
m_arms = MB["armA"]["mass"] + MB["armB"]["mass"]
m_top_load = m_tf + m_rot                         # 시저 상판에 얹히는 질량 (페이로드 제외)
res = {"mass_source": MASS_SRC}

# ------------------------------------------------------------------ 1. 높이 적층
th0, th1 = G.TH0, G.TH1
res["geometry"] = {
    "pivot_h": G.PIVOT_H, "z_pivot_bottom": G.Z_PIV_B, "rot_h": G.ROT_H, "belt_rel_lift_top": G.BELT_REL,
    "lift_top": [r1(G.lift_top_z(th0)), r1(G.lift_top_z(th1))],
    "belt": [r1(G.belt_z(th0)), r1(G.belt_z(th1))],
    "stroke": r1(G.belt_z(th1) - G.belt_z(th0)),
    "overall_height": [r1(G.lift_top_z(th0) + G.OVERALL_TOP_REL), r1(G.lift_top_z(th1) + G.OVERALL_TOP_REL)],
    "collapsed_lift_h": r1(G.lift_top_z(th0) - RV["deck_z"]),
    "slider_x": [r1(G.slider_x(th1)), r1(G.slider_x(th0))],
    "slider_travel": r1(G.slider_x(th0) - G.slider_x(th1)),
    "theta_A": r1(G.theta_for_belt(ST["A_height"]), 2), "theta_B": r1(G.theta_for_belt(ST["B_height"]), 2),
    "gear": {"module": RT["module"], "ring_z": RT["ring_z"], "pinion_z": RT["pinion_z"], "ring_pcd": G.PITCH_RING,
             "center_dist": G.CENTER_DIST, "ratio_gear": r1(G.GEAR_RATIO, 3), "ratio_total": r1(G.ROT_RATIO, 1)},
}
belt_ok = G.belt_z(th0) <= min(ST["A_height"], ST["B_height"]) and G.belt_z(th1) >= max(ST["A_height"], ST["B_height"])
res["geometry"]["stations_reachable"] = belt_ok


# ------------------------------------------------------------------ 2. 시저 정역학 (2D, 측면 1열)
def scissor(th_deg, W_side, x_load):
    """측면 1열 하중 W_side[N], 상판 하중 위치 x_load[mm] → 반력/암 모멘트/핀 하중."""
    th = math.radians(th_deg)
    c, h = G.L_ARM * math.cos(th), G.L_ARM * math.sin(th)
    RT2 = min(max(W_side * (x_load - G.XF) / c, 0.0), W_side)   # 상부 롤러(A) 반력
    RT1 = W_side - RT2                                           # 상부 고정핀(B)
    Hx = W_side * c / h                                          # 슬라이더 수평력(=하부 고정핀 수평반력)
    V = RT2                                                      # 하부 롤러(B) 수직반력
    Az = W_side - V
    M_A, M_B = c / 2 * V, c / 2 * Az                             # 중앙핀 위치 굽힘 모멘트 [N·mm]
    N_B = Hx * math.cos(th) + V * math.sin(th)                   # 축 압축력
    N_A = Hx * math.cos(th) + Az * math.sin(th)
    F_center = math.hypot(Hx, V - RT1)
    F_botpin = math.hypot(Hx, Az)
    return dict(RT1=RT1, RT2=RT2, V=V, Hx=Hx, M=max(M_A, M_B), N=max(N_A, N_B), F_center=F_center, F_botpin=F_botpin, F_toppin=RT1)


h_a, t_a, d_p = LF["arm_h"], LF["arm_t"], LF["pin_d"] + 0.4
Z_net = t_a * (h_a ** 3 - d_p ** 3) / (6 * h_a)
A_net = t_a * (h_a - d_p)
Sy_arm, Sy_pin_tau = 345.0, 0.577 * 640.0      # S45C(불림) 항복, SCM435(조질) 전단항복
dyn = LF["dynamic_factor"]
# 상판 하중 위치 케이스: 상부질량 CG(x) + 페이로드 위치 (정지 중앙 / 스토퍼 / 이송 중 끝단 1/2 지지 → 보수적으로 전량)
cg_top_x = (m_tf * MB["top_fixed"]["cg_local"][0] + m_rot * MB["rot"]["cg_local"][0]) / m_top_load
load_cases = {"중앙": 0.0, "스토퍼 정지(+)": G.STOP_FACE - PL["max_length"] / 2, "이송 끝단(+)": 200.0, "이송 끝단(-)": -200.0}
arm_rows, worst = [], None
thetas = sorted(set([th0, th1] + [th0 + 4 * i for i in range(int((th1 - th0) / 4) + 1)]))
for th in thetas:
    row = {"theta": r1(th, 1)}
    for nm, xp in load_cases.items():
        m_all = m_top_load + PL["max_mass"]
        xL = (m_top_load * cg_top_x + PL["max_mass"] * xp) / m_all
        s = scissor(th, m_all * g * dyn / 2, xL)
        sig = s["M"] / Z_net + s["N"] / A_net
        if worst is None or sig > worst["sigma"]:
            worst = {"theta": th, "case": nm, "sigma": sig, **s}
    s0 = scissor(th, (m_top_load + PL["max_mass"]) * g * dyn / 2, (m_top_load * cg_top_x) / (m_top_load + PL["max_mass"]))
    row.update({"Hx_side_N": round(s0["Hx"]), "M_center_Nm": r1(s0["M"] / 1000), "N_arm_N": round(s0["N"]),
                "sigma_MPa": r1(s0["M"] / Z_net + s0["N"] / A_net)})
    arm_rows.append(row)
Ib = h_a * t_a ** 3 / 12          # 약축 좌굴
P_cr = math.pi ** 2 * 205000 * Ib / G.L_ARM ** 2
res["scissor"] = {
    "load_factor": dyn, "W_top_kg": r1(m_top_load + PL["max_mass"]), "arm_section": f"{h_a}x{t_a} 중앙구멍 Ø{d_p:.1f}",
    "Z_net_mm3": round(Z_net), "A_net_mm2": round(A_net), "rows": arm_rows,
    "worst": {"theta": worst["theta"], "case": worst["case"], "sigma_MPa": r1(worst["sigma"]), "SF_yield": r1(Sy_arm / worst["sigma"], 2),
              "M_Nm": r1(worst["M"] / 1000), "N_N": round(worst["N"])},
    "pins": {
        "center_F_N": round(worst["F_center"]), "center_tau_MPa": r1(worst["F_center"] / (math.pi * LF["pin_d"] ** 2 / 4)),
        "center_bearing_MPa": r1(worst["F_center"] / (LF["pin_d"] * t_a)),
        "bottom_F_N": round(worst["F_botpin"]), "bottom_tau_MPa": r1(worst["F_botpin"] / (2 * math.pi * LF["pin_d"] ** 2 / 4)),
        "bottom_bearing_MPa": r1(worst["F_botpin"] / (LF["pin_d"] * t_a)),
        "SF_center_shear": r1(Sy_pin_tau / (worst["F_center"] / (math.pi * LF["pin_d"] ** 2 / 4)), 1),
        "bushing_limit_MPa": 50,
    },
    "buckling": {"P_cr_weak_kN": r1(P_cr / 1000), "N_max_kN": r1(worst["N"] / 1000), "SF": r1(P_cr / worst["N"], 1)},
    "rollers": {"top_A_max_N": round(max(worst["RT2"], 0)), "bottom_B_max_N": round(worst["V"]), "note": "트랙롤러 OD50 C0 ≈ 20 kN급 대비 충분"},
}


# ------------------------------------------------------------------ 3. 리프트 구동 (볼스크류 · 모터 · 속도 프로파일)
lead, ratio = LF["screw_lead"], LF["gear_ratio"]
eta_s, eta_g, fr = LF["eta_screw"], LF["eta_gear"], LF["roller_friction"]
v_slider_max = LF["motor_max_rpm"] / ratio * lead / 60.0          # mm/s


def screw_force(th, payload, factor=1.0):
    W = (m_top_load + payload + 0.5 * m_arms) * g * factor
    return W / math.tan(math.radians(th)) * fr


def vz_allowed(th):
    return min(LF["vertical_speed_max"], v_slider_max / math.tan(math.radians(th)))


def lift_time(b0, b1, n=400):
    """벨트면 b0→b1 이동 시간 (속도 = min(최대 수직속도, 모터 최고회전 한계))."""
    a0, a1 = G.theta_for_belt(b0), G.theta_for_belt(b1)
    t = 0.0
    for i in range(n):
        th = a0 + (a1 - a0) * (i + 0.5) / n
        dz = abs(G.L_ARM * math.cos(math.radians(th)) * math.radians((a1 - a0) / n))
        t += dz / vz_allowed(th)
    return t


lift_rows = []
for th in thetas:
    F = screw_force(th, PL["max_mass"], dyn)
    Ts = F * lead / 1000 / (2 * math.pi * eta_s)
    Tm = Ts / ratio / eta_g
    vz = vz_allowed(th)
    rpm = vz * math.tan(math.radians(th)) / lead * 60 * ratio
    lift_rows.append({"theta": r1(th), "belt_z": round(G.belt_z(th)), "F_N": round(F), "T_motor_Nm": r1(Tm, 2), "vz_mm_s": r1(vz),
                      "motor_rpm": round(rpm), "P_mech_W": round((m_top_load + PL["max_mass"] + 0.5 * m_arms) * g * vz / 1000)})


def Fm_stroke(payload):
    """슬라이더 변위 균등 가중 3승 평균 하중 (전 스트로크)."""
    n, num, den = 400, 0.0, 0.0
    for i in range(n):
        th = th0 + (th1 - th0) * (i + 0.5) / n
        dx = G.L_ARM * math.sin(math.radians(th)) * math.radians((th1 - th0) / n)
        num += screw_force(th, payload) ** 3 * dx
        den += dx
    return (num / den) ** (1 / 3)


Fm = ((Fm_stroke(PL["max_mass"]) ** 3 + Fm_stroke(0) ** 3) / 2) ** (1 / 3)
fw = 1.2
travel = G.slider_x(th0) - G.slider_x(th1)
rev_per_lift = 2 * travel / lead
lifts_year = DU["missions_per_hour"] * DU["lifts_per_mission"] * DU["hours_per_day"] * DU["days_per_year"]
L10_rev = (LF["screw_Ca_kN"] * 1000 / (fw * Fm)) ** 3 * 1e6
need_rev = rev_per_lift * lifts_year * DU["design_life_years"]
Ca_req = fw * Fm * (need_rev / 1e6) ** (1 / 3) / 1000
Lu = LF["screw_x1"] - (LF["screw_x0"] - 25)
n_crit = 3.4 * LF["screw_root_d"] / Lu ** 2 * 1e7
F0 = screw_force(th0, PL["max_mass"], dyn)
T0m = F0 * lead / 1000 / (2 * math.pi * eta_s) / ratio / eta_g
T_hold = screw_force(th0, PL["max_mass"]) * lead / 1000 * 0.8 / (2 * math.pi) / ratio * eta_g     # 역구동 토크(브레이크 요구)
t_full = lift_time(G.belt_z(th0), G.belt_z(th1))
res["lift_drive"] = {
    "rows": lift_rows, "v_slider_max_mm_s": r1(v_slider_max),
    "time_full_s": r1(t_full), "time_to_A_s": r1(lift_time(G.belt_z(th0), ST["A_height"])),
    "time_to_B_s": r1(lift_time(G.belt_z(th0), ST["B_height"])),
    "motor_T_peak_Nm": r1(T0m, 2), "motor_T_ratio_rated": r1(T0m / LF["motor_rated_Nm"], 2),
    "motor_rpm_max": max(r["motor_rpm"] for r in lift_rows), "brake_hold_req_Nm": r1(T_hold, 2),
    "screw": {"F_max_N": round(F0), "Fm_N": round(Fm), "fw": fw, "Ca_kN": LF["screw_Ca_kN"], "Ca_required_kN": r1(Ca_req),
              "L10_rev_M": r1(L10_rev / 1e6), "rev_per_lift": r1(rev_per_lift), "lifts_per_year": lifts_year,
              "life_years": r1(L10_rev / rev_per_lift / lifts_year), "target_years": DU["design_life_years"],
              "critical_rpm": round(n_crit), "max_rpm": round(v_slider_max / lead * 60),
              "DN": round((LF["screw_d"] + 0.6) * v_slider_max / lead * 60), "load_dir": "상승·하강 모두 인장(좌굴 없음)"},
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
Y_lewis = 0.31
sig_gear = Ft * 1.5 / (RT["pinion_face"] * RT["module"] * Y_lewis)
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
    "sweep_r": round(max(math.hypot(CV["stopper_x"] + 14.25, CV["frame_width"] / 2 + 36),                    # 스토퍼
                         math.hypot(CAM["mount"]["brace_foot_x"] + 28, CAM["mast_y"] + 28),                # 브레이스 발
                         math.hypot(60, CAM["mast_y"] + 65))),                                              # I/O 박스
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


def footprint(d):
    return [round(2 * d * hf), round(2 * d * vf)]


d_belt = CAM["height_above_belt"]
d_top = d_belt - PL["max_height"]
fp_top = footprint(d_top)
MOUNT = camera_mount.evaluate("factory")                     # 골조 FE (포스트·크로스빔·브레이스·체결 강성)
res["camera"] = {
    "footprint_belt": footprint(d_belt), "footprint_box_top": fp_top, "d_box_top": d_top,
    "box_fits": fp_top[0] >= PL["max_length"] + 40 and fp_top[1] >= PL["max_width"] + 20,
    "min_range_ok": d_top >= CAM["min_range"], "conveyor_covered": footprint(d_belt)[0] >= CV["frame_length"] and footprint(d_belt)[1] >= CV["frame_width"],
    "mount": MOUNT, "mast_f_Hz": MOUNT["new"]["f1_Hz"],
    "px_per_mm_belt_1280": r1(1280 / footprint(d_belt)[0], 2),
}


# ------------------------------------------------------------------ 7. 무게중심 / 전도
def cg_total(th, phi_deg, payload, s_mm=0.0, d_mm=0.0):
    thr, phi = math.radians(th), math.radians(phi_deg)
    c, h = G.L_ARM * math.cos(thr), G.L_ARM * math.sin(thr)
    mx, mz = G.XF + c / 2, G.Z_PIV_B + h / 2
    lt = G.lift_top_z(th)

    def rotxy(x, y):
        return x * math.cos(phi) - y * math.sin(phi), x * math.sin(phi) + y * math.cos(phi)
    it = []
    gr = MB
    it.append((gr["rover_body"]["mass"], *gr["rover_body"]["cg_local"]))
    it.append((gr["lift_fixed"]["mass"], *gr["lift_fixed"]["cg_local"]))
    sl = gr["slider"]["cg_local"]
    it.append((gr["slider"]["mass"], G.slider_x(th) + sl[0], sl[1], G.Z_PIV_B + sl[2]))
    for k_, sgn in (("armA", 1), ("armB", -1)):
        a = gr[k_]["cg_local"]
        it.append((gr[k_]["mass"], mx + a[0] * math.cos(thr), a[1], mz + sgn * a[0] * math.sin(thr)))
    tf = gr["top_fixed"]["cg_local"]
    it.append((gr["top_fixed"]["mass"], tf[0], tf[1], lt + tf[2]))
    ro = gr["rot"]["cg_local"]
    x, y = rotxy(ro[0], ro[1])
    it.append((m_rot, x, y, lt + ro[2]))
    it.append((gr["cover"]["mass"], 0, 0, (RV["deck_z"] + lt) / 2))
    if payload:
        x, y = rotxy(s_mm, d_mm)
        it.append((payload, x, y, lt + G.BELT_REL + PL["max_height"] / 2))
    M = sum(i[0] for i in it)
    return M, sum(i[0] * i[1] for i in it) / M, sum(i[0] * i[2] for i in it) / M, sum(i[0] * i[3] for i in it) / M


stab = []
for name, th, phi, mkg, s_ in (("공차, 최저", th0, 0, 0, 0), ("최대적재, 최저", th0, 0, PL["max_mass"], 0),
                              ("최대적재, 최고", th1, 0, PL["max_mass"], 0),
                              ("최대적재, 최고, 90° 회전 이송 중(끝단)", th1, 90, PL["max_mass"], 200)):
    M, x, y, z = cg_total(th, phi, mkg, s_)
    ax = g * (RV["wheelbase"] / 2 - abs(x)) / z
    ay = g * (RV["track"] / 2 - abs(y)) / z
    stab.append({"case": name, "mass": round(M), "cg": [round(x), round(y), round(z)], "tip_ax": r1(ax, 2), "tip_ay": r1(ay, 2),
                 "sf_estop": r1(min(ax, ay) / RV["estop_decel"], 1),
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
for ld in EL["loads"]:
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
    ("시저 암 응력 SF ≥ 2", res["scissor"]["worst"]["SF_yield"] >= 2, f"SF {res['scissor']['worst']['SF_yield']}"),
    ("중앙핀 부시 면압 ≤ 50 MPa", res["scissor"]["pins"]["center_bearing_MPa"] <= 50, f"{res['scissor']['pins']['center_bearing_MPa']} MPa"),
    ("볼스크류 수명 ≥ 목표", res["lift_drive"]["screw"]["life_years"] >= DU["design_life_years"], f"{res['lift_drive']['screw']['life_years']}년"),
    ("리프트 모터 피크 ≤ 정격 ×1.0", res["lift_drive"]["motor_T_ratio_rated"] <= 1.0, f"{res['lift_drive']['motor_T_ratio_rated']}"),
    ("리프트 모터 회전수 ≤ 최고", res["lift_drive"]["motor_rpm_max"] <= LF["motor_max_rpm"], f"{res['lift_drive']['motor_rpm_max']} rpm"),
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

GEOM = {k: getattr(G, k) for k in ("PIVOT_H", "Z_BASE_TOP", "Z_PIV_B", "L_ARM", "XF", "ROT_H", "PITCH_RING", "PITCH_PIN",
                                    "CENTER_DIST", "ROT_RATIO", "PIN_XY", "Z_CONV0", "BELT_REL", "PULLEY_ZC", "CAM_REL",
                                    "STOP_FACE", "TH0", "TH1", "OVERALL_TOP_REL")}
GEOM["V_SLIDER_MAX"] = v_slider_max
(ROOT / "docs").mkdir(exist_ok=True)
(ROOT / "docs" / "calc_results.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
(ROOT / "web").mkdir(exist_ok=True)
(ROOT / "web" / "params.js").write_text(
    "// 자동 생성: py cad/calc.py  (원본 params.json, docs/mass_budget.json)\n"
    + "window.PARAMS = " + json.dumps(P, ensure_ascii=False) + ";\n"
    + "window.CALC = " + json.dumps(res, ensure_ascii=False) + ";\n"
    + "window.GEOM = " + json.dumps(GEOM, ensure_ascii=False) + ";\n"
    + "window.MASS = " + json.dumps(MB, ensure_ascii=False) + ";\n", encoding="utf-8")

if __name__ == "__main__":
    for c in res["checks"]:
        print(("OK " if c["ok"] else "NG ") + c["item"], "—", c["value"])
    print(json.dumps({k: res[k] for k in ("geometry", "deck_load")}, ensure_ascii=False))
    print("worst arm", res["scissor"]["worst"], res["scissor"]["pins"])
    print("lift", {k: v for k, v in res["lift_drive"].items() if k != "rows"})
    print("rot", res["rotation"])
    print("conv", res["conveyor"])
    print("cam", res["camera"])
    print("power", {k: v for k, v in res["power"].items() if k != "rows"})
    for s in stab:
        print(s)
