"""식당용 서빙 AMR 상세 컨셉 계산 (의존성 없음).

입력: params.json (serving 섹션), cad/geom.py, cad/geom_r.py, docs/mass_budget_restaurant.json (build_restaurant.py 가 생성)
출력: docs/calc_results_restaurant.json, web/params_restaurant.js (window.PARAMS / CALC / GEOM / MASS)
범위: 1차 정적·준정적 검토. 리프트·회전 하드웨어는 공장용과 동일하므로 같은 식으로 식당 하중에서 재검토한다.
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geom as G  # noqa: E402
import geom_r as R  # noqa: E402
import camera_mount  # noqa: E402

ROOT, P = G.ROOT, G.P
RV, LF, RT, CAM = G.RV, G.LF, G.RT, G.CAM
SV = P["serving"]
TR, ER, EX, PU, LP, CM, SE, DU = R.TR, R.ER, R.EX, R.PU, R.LP, R.CM, R.SE, SV["duty"]
g = 9.81
r1 = lambda v, n=1: round(v, n)  # noqa: E731

MB = json.loads((ROOT / "docs" / "mass_budget_restaurant.json").read_text(encoding="utf-8"))["groups"]
m_tf = MB["top_fixed"]["mass"]
m_rr, m_dk, m_pu, m_lp = (MB[k]["mass"] for k in ("r_rot", "r_deck", "r_pusher", "r_lip"))
m_mod = m_rr + m_dk + m_pu + m_lp                 # 회전부 전체 (트레이 제외)
m_arms = MB["armA"]["mass"] + MB["armB"]["mass"]
mp = TR["max_mass"]
res = {"mass_source": "CAD (docs/mass_budget_restaurant.json)"}
th0, th1 = G.TH0, G.TH1


def cgx(k, dx=0.0):
    return MB[k]["cg_local"][0] + dx


# ------------------------------------------------------------------ 1. 높이 / 서빙 기하
tables = SV["tables"]
srv = [r1(R.serve_z(th0)), r1(R.serve_z(th1))]
need = [t["h"] + SE["deck_above_table"] for t in tables] + [SE["load_height"]]
reach = all(srv[0] <= z <= srv[1] for z in need)
side_D = RV["body_width"] / 2 + SE["side_clear"]
head_D = RV["body_length"] / 2 + SE["head_clear"]
E_side, E_head = R.ext_for_table(side_D), R.ext_for_table(head_D)
res["geometry"] = {
    "serve_rel_lift_top": R.SERVE_REL, "serve_z": srv, "stroke": r1(srv[1] - srv[0]),
    "table_range_ok": [r1(srv[0] - SE["deck_above_table"]), r1(srv[1] - SE["deck_above_table"])],
    "overall_height": [r1(G.lift_top_z(th0) + R.OVERALL_TOP_REL), r1(G.lift_top_z(th1) + R.OVERALL_TOP_REL)],
    "tables": [{"id": t["id"], "h": t["h"], "theta": r1(R.theta_for_serve(t["h"] + SE["deck_above_table"]), 2)} for t in tables],
    "theta_load": r1(R.theta_for_serve(SE["load_height"]), 2), "reachable": reach,
    "tray_carry_x": [R.FENCE_CARRY, R.TRAY_FRONT_CARRY], "lip_end_x": R.LIP_END, "table_edge_local": R.TABLE_EDGE_LOCAL,
    "fence_range": [R.FENCE_HOME, R.FENCE_MAX], "fence_final_need": R.FENCE_FINAL,
    "side": {"center_to_table_mm": side_D, "E_mm": r1(E_side)}, "head": {"center_to_table_mm": head_D, "E_mm": r1(E_head)},
    "E_max": EX["stroke"], "loading_gap_mm": r1(R.TRAY_FRONT_CARRY - R.FENCE_HOME - TR["length_x"]),
}


# ------------------------------------------------------------------ 2. 시저 (공장용과 같은 식, 식당 하중) — 좌우 열 분담 포함
def scissor(th_deg, W_side, x_load):
    th = math.radians(th_deg)
    c, h = G.L_ARM * math.cos(th), G.L_ARM * math.sin(th)
    RT2 = min(max(W_side * (x_load - G.XF) / c, 0.0), W_side)
    RT1 = W_side - RT2
    Hx = W_side * c / h
    V = RT2
    Az = W_side - V
    M = max(c / 2 * V, c / 2 * Az)
    N = max(Hx * math.cos(th) + V * math.sin(th), Hx * math.cos(th) + Az * math.sin(th))
    return dict(M=M, N=N, F_center=math.hypot(Hx, V - RT1), RT2=RT2, V=V, Hx=Hx)


h_a, t_a, d_p = LF["arm_h"], LF["arm_t"], LF["pin_d"] + 0.4
Z_net = t_a * (h_a ** 3 - d_p ** 3) / (6 * h_a)
A_net = t_a * (h_a - d_p)
dyn = LF["dynamic_factor"]
y_col = (LF["armA_y"] + LF["armB_y"]) / 2


def top_load(E, phi_deg, tray_x):
    """상판 하중 (질량, x, y) — 회전 프레임 하중을 로봇 좌표로."""
    ph = math.radians(phi_deg)
    items = [(m_tf, *MB["top_fixed"]["cg_local"][:2]), (m_rr, *MB["r_rot"]["cg_local"][:2])]
    for k, dx in (("r_deck", E), ("r_pusher", E + R.XC_CARRY), ("r_lip", E + R.LIP_X)):
        x, y = MB[k]["cg_local"][:2]
        items.append((MB[k]["mass"], x + dx, y))
    if tray_x is not None:
        items.append((mp, tray_x + E, 0.0))
    M = sum(i[0] for i in items)
    x = sum(i[0] * i[1] for i in items) / M
    y = sum(i[0] * i[2] for i in items) / M
    return M, x * math.cos(ph) - y * math.sin(ph), x * math.sin(ph) + y * math.cos(ph)


cases = {"주행(트레이 중앙)": (0, 0, R.TRAY_CX_CARRY), "정면 서빙 최대 연장(트레이 CG=립 끝)": (EX["stroke"], 0, R.LIP_END),
         "후방(180°) 최대 연장": (EX["stroke"], 180, R.LIP_END), "측면 서빙(90°) 연장": (E_side, 90, R.LIP_END)}
worst = None
for th in sorted(set([th0, th1] + [th0 + 4 * i for i in range(int((th1 - th0) / 4) + 1)])):
    for nm, (E, ph, tx) in cases.items():
        M, x, y = top_load(E, ph, tx)
        W = (M + 0.5 * m_arms) * g * dyn
        W_side = W / 2 * (1 + abs(y) / y_col)                     # 편하중 측 열
        s = scissor(th, W_side, x)
        sig = s["M"] / Z_net + s["N"] / A_net
        if worst is None or sig > worst["sigma"]:
            worst = {"theta": th, "case": nm, "sigma": sig, "W_side_N": W_side, **s}
res["scissor"] = {"W_top_kg": r1(m_tf + m_mod + mp), "worst": {"theta": worst["theta"], "case": worst["case"], "sigma_MPa": r1(worst["sigma"]),
                  "SF_yield": r1(345 / worst["sigma"], 1), "W_side_N": round(worst["W_side_N"]), "pin_center_N": round(worst["F_center"])},
                  "note": "공장용(최대 124 kg 상부하중) 대비 하중이 작아 같은 암·핀 사용"}

# ------------------------------------------------------------------ 3. 리프트 구동
lead, ratio = LF["screw_lead"], LF["gear_ratio"]
fr, eta_s, eta_g = LF["roller_friction"], LF["eta_screw"], LF["eta_gear"]
v_slider_max = LF["motor_max_rpm"] / ratio * lead / 60.0
m_lift = m_tf + m_mod + 0.5 * m_arms


def screw_force(th, payload, factor=1.0):
    return (m_lift + payload) * g * factor / math.tan(math.radians(th)) * fr


def vz_allowed(th):
    return min(LF["vertical_speed_max"], v_slider_max / math.tan(math.radians(th)))


def lift_time(z0, z1, n=300):
    a0, a1 = R.theta_for_serve(z0), R.theta_for_serve(z1)
    t = 0.0
    for i in range(n):
        th = a0 + (a1 - a0) * (i + 0.5) / n
        t += abs(G.L_ARM * math.cos(math.radians(th)) * math.radians((a1 - a0) / n)) / vz_allowed(th)
    return t


F0 = screw_force(th0, mp, dyn)
T0 = F0 * lead / 1000 / (2 * math.pi * eta_s) / ratio / eta_g
n_, num, den = 300, 0.0, 0.0
for i in range(n_):
    th = th0 + (th1 - th0) * (i + 0.5) / n_
    dx = G.L_ARM * math.sin(math.radians(th)) * math.radians((th1 - th0) / n_)
    num += ((screw_force(th, mp) ** 3 + screw_force(th, 0) ** 3) / 2) * dx
    den += dx
Fm = (num / den) ** (1 / 3)
travel = G.slider_x(th0) - G.slider_x(th1)
lifts_year = DU["missions_per_hour"] * DU["lifts_per_mission"] * DU["hours_per_day"] * DU["days_per_year"]
L10 = (LF["screw_Ca_kN"] * 1000 / (1.2 * Fm)) ** 3 * 1e6
life = L10 / (2 * travel / lead) / lifts_year     # 보수적: 매 리프트 전 스트로크 왕복
t_tbl = [lift_time(srv[0] + 0.01, t["h"] + SE["deck_above_table"]) for t in tables]
res["lift_drive"] = {"screw_F_max_N": round(F0), "motor_T_peak_Nm": r1(T0, 2), "motor_T_ratio_rated": r1(T0 / LF["motor_rated_Nm"], 2),
                     "time_full_s": r1(lift_time(srv[0] + 0.01, srv[1] - 0.01)), "time_to_load_s": r1(lift_time(srv[0] + 0.01, SE["load_height"])),
                     "time_to_tables_s": [r1(t) for t in t_tbl], "screw_life_years": r1(life), "Fm_N": round(Fm),
                     "basis": "전 스트로크 왕복 × 3회/미션 (보수적)"}

# ------------------------------------------------------------------ 4. 회전
pts = [(R.BP["x"][0], R.BP["y"]), (R.BP["x"][1], R.BP["y"]), (PU["housing_x"][0], 300), (PU["housing_x"][1], PU["housing_y"][1]),
       (280, LP["shaft_y"][0] - 30), (272, 300), (-290, -300), (CM["mast_x"] - 50, CM["mast_y"] - 48), (CM["mount"]["brace_foot_x"][0] + 25, CM["mast_y"] - 22),
       (CM["mount"]["brace_foot_x"][1] - 25, CM["mast_y"] - 22), (R.LIP_X + 3, 230)]
sweep_r = max(math.hypot(x, y) for x, y in pts)
J_mod = sum(MB[k]["Izz_kgm2"] for k in ("r_rot", "r_deck", "r_pusher", "r_lip"))
J_tray = mp * ((TR["length_x"] / 1000) ** 2 + (TR["width_y"] / 1000) ** 2) / 12 + mp * (R.TRAY_CX_CARRY / 1000) ** 2
J = J_mod + J_tray
alpha = math.radians(RT["accel_dps2"])
T_out = J * alpha + RT["start_friction_Nm"]
T_mot = T_out / G.ROT_RATIO / RT["eta"]
res["rotation"] = {"J_kgm2": r1(J, 2), "T_out_Nm": r1(T_out), "T_motor_ratio_rated": r1(T_mot / RT["motor_rated_Nm"], 2),
                   "sweep_r": round(sweep_r), "rotate_clear_needed_mm": round(sweep_r + 50),
                   "side_serve_dist_mm": side_D, "rotate_at_table_ok": sweep_r + 50 < side_D,
                   "bearing_Mk_Nm": round((mp * g * (R.LIP_END + EX["stroke"]) / 1000 + m_dk * g * EX["stroke"] / 1000) * 1.25)}

# ------------------------------------------------------------------ 5. 익스텐션 (슬라이드 덱)
F_push_need = (TR["mu_table"] * mp * g + mp * PU["accel"]) * 1.2      # 테이블 위 밀기(최악) × 1.2
F_push_deck = (TR["mu_deck"] * mp * g + mp * PU["accel"]) * 1.2
m_move = m_dk + m_pu + m_lp + mp
F_ext = m_move * EX["accel"] + 0.01 * m_move * g
F_ext_hold = PU["force_limit_N"]                                      # 밀기 반력(전류 제한값) 유지
r_p = EX["pulley_pd"] / 2000
T_ext_mot = max(F_ext, F_ext_hold) * r_p / EX["gear_ratio"] / EX["eta"]
rpm_ext = EX["speed"] / (math.pi * EX["pulley_pd"] / 1000) * 60 * EX["gear_ratio"]
def t_ext(E):
    """익스텐션 시간: 0.15 m/s 구간 + 마지막 30 mm 0.03 m/s (끼임 방지 저속 접근)."""
    fs = EX["final_slow_mm"]
    return max(E - fs, 0) / 1000 / EX["speed"] + EX["speed"] / EX["accel"] + min(E, fs) / 1000 / EX["final_slow_speed"]


# LM 블록 하중: 최대 연장 + 트레이가 립 끝 (정면), 앞·뒤 블록 간격으로 모멘트 분해
bxr, bxf = [b + EX["stroke"] for b in ER["block_x"]]
items = [(m_dk, cgx("r_deck", EX["stroke"])), (m_pu, cgx("r_pusher", EX["stroke"] + R.XC_MAX)), (m_lp, EX["stroke"] + R.LIP_X),
         (mp * 0.5, R.LIP_END + EX["stroke"])]           # 트레이 절반은 이미 테이블 위 (CG가 립 끝일 때)
Wt = sum(m for m, _ in items) * g
F_front = sum(m * g * (x - bxr) for m, x in items) / (bxf - bxr)   # 뒤 블록 기준 모멘트 평형
F_rear = Wt - F_front                                                 # 음수 = 뒤 블록 들림(인장)
blk_F = max(abs(F_front), abs(F_rear)) / 2 * 1.5     # 레일 2열, 충격 1.5
# 덱 노즈 처짐: 덱판(t8) + 푸셔 모듈 하우징(40×30 알루미늄, I≈5.5e4) 병렬, 앞블록 기준 캔틸레버
I_deck = (2 * R.BP["y"]) * R.DK["t"] ** 3 / 12
I_house = 5.5e4
L_c = R.DK["nose_x"][1] + EX["stroke"] - (bxf + ER["block_len"] / 2)
P_tip = mp * 0.5 * g * 1.3 + m_lp * g
w_self = (m_dk * g) / (R.DK["x"][1] - R.DK["x"][0])
EI = 69000 * (I_deck + I_house)
d_tip = P_tip * L_c ** 3 / (3 * EI) + w_self * L_c ** 4 / (8 * EI)
res["extension"] = {"m_moving_kg": r1(m_move), "F_accel_N": r1(F_ext), "F_hold_N": F_ext_hold, "motor_T_Nm": r1(T_ext_mot, 3),
                    "motor_T_ratio_rated": r1(T_ext_mot / EX["motor_rated_Nm"], 2), "motor_rpm": round(rpm_ext),
                    "t_side_s": r1(t_ext(E_side)), "t_head_s": r1(t_ext(E_head)),
                    "pinch": {"final_mm": EX["final_slow_mm"], "v_final": EX["final_slow_speed"], "F_limit_N": EX["approach_force_N"],
                              "KE_J": r1(0.5 * m_move * EX["final_slow_speed"] ** 2, 4), "gap_final_mm": SE["lip_gap"]},
                    "block_F_max_N": round(blk_F), "block_C0_N": ER["C0_N"], "block_SF": r1(ER["C0_N"] / blk_F, 1),
                    "nose_cantilever_mm": round(L_c), "nose_sag_mm": r1(d_tip, 2)}

# ------------------------------------------------------------------ 6. 푸셔
T_pu = PU["force_limit_N"] * PU["lead"] / 1000 / (2 * math.pi) / PU["gear_ratio"] / 0.85
push_len = R.FENCE_FINAL - R.FENCE_CARRY
res["pusher"] = {"F_need_table_N": r1(F_push_need), "F_need_deck_N": r1(F_push_deck), "force_limit_N": PU["force_limit_N"],
                 "rated_N": PU["rated_thrust_N"], "motor_T_at_limit_Nm": r1(T_pu, 3), "motor_T_ratio_rated": r1(T_pu / PU["motor_rated_Nm"], 2),
                 "stroke_mm": R.FENCE_MAX - R.FENCE_HOME, "push_len_mm": push_len, "t_push_s": r1(push_len / 1000 / PU["speed"] + PU["speed"] / PU["accel"]),
                 "fence_final_ok": R.FENCE_MAX >= R.FENCE_FINAL, "tray_inside_table_mm": R.FENCE_MAX - R.TABLE_EDGE_LOCAL,
                 "pinch_note": f"밀기력 전류 제한 {PU['force_limit_N']} N, 속도 {PU['speed']} m/s (ISO/TS 15066 손 준정적 한계 140 N 이하)"}

# ------------------------------------------------------------------ 7. 트레이 고정·음식 (주행·비상정지)
a_tr, a_es = SE["travel_accel"], RV["estop_decel"]
r_corner = math.hypot(R.TRAY_FRONT_CARRY, TR["width_y"] / 2) / 1000      # 회전축 → 트레이 앞 모서리
def rot_slosh(v_dps, a_dps2):
    w, al = math.radians(v_dps), math.radians(a_dps2)
    return math.degrees(math.atan(math.hypot(al * r_corner, w * w * r_corner) / g))


# 정면 접근: 통로 중앙 제자리회전 (차체 모서리 포락 vs 통로 반폭), 차체 요 회전 시 트레이 앞 모서리 가속
r_body = math.hypot(RV["body_length"] / 2, RV["body_width"] / 2)
yaw_slosh = math.degrees(math.atan(math.hypot(SE["yaw_accel_loaded"] * r_corner, SE["yaw_speed_loaded"] ** 2 * r_corner) / g))
res["head_on"] = {"center_to_table_mm": head_D, "E_mm": r1(E_head), "body_sweep_r_mm": round(r_body), "aisle_half_mm": SE["aisle_w"] / 2,
                  "turn_clear_mm": round(SE["aisle_w"] / 2 - r_body), "yaw_slosh_deg": r1(yaw_slosh, 2),
                  "t_turn_s": r1(math.pi / 2 / SE["yaw_speed_loaded"] + SE["yaw_speed_loaded"] / SE["yaw_accel_loaded"]),
                  "t_ext_s": r1(t_ext(E_head)), "note": SE["_head_note"]}

res["tray"] = {
    "rot_slosh_factory_settings_deg": r1(rot_slosh(RT["max_speed_dps"], RT["accel_dps2"]), 2),
    "rot_slosh_loaded_deg": r1(rot_slosh(SE["rot_speed_loaded_dps"], SE["rot_accel_loaded_dps2"]), 2),
    "rot_loaded": [SE["rot_speed_loaded_dps"], SE["rot_accel_loaded_dps2"]],
    "slosh_tilt_travel_deg": r1(math.degrees(math.atan(a_tr / g)), 2), "slosh_limit_deg": SE["slosh_limit_deg"],
    "estop_tray_force_N": r1(mp * a_es), "lip_moment_Nm": r1(mp * a_es * (LP["len"] - 15) / 1000, 2),
    "dish_slip_a": r1(TR["mu_dish"] * g, 2), "cup_tip_a_hd2": r1(g / 2, 2), "estop_a": a_es,
    "transfer_drop_mm": SE["deck_above_table"], "transfer_tilt_deg": r1(math.degrees(math.atan(SE["deck_above_table"] / (TR["length_x"] / 2))), 2),
    "tol_window_mm": SE["deck_above_table_tol"],
}

# ------------------------------------------------------------------ 8. 카메라 (전방 틸트)
hf, vf = math.radians(CAM["hfov_deg"] / 2), math.radians(CAM["vfov_deg"] / 2)
pt = math.radians(CM["pitch_deg"])
hcam = CM["height_above_deck"]
x_near = R.CAM_XY[0] + hcam * math.tan(pt - hf)
x_far = R.CAM_XY[0] + hcam * math.tan(pt + hf)
need_far = max(side_D, head_D) + SE["tray_inside_table"] + TR["length_x"] + 40
slant_far = math.hypot(hcam, x_far - R.CAM_XY[0])
w_far = 2 * slant_far * math.tan(vf)
d_food = (hcam - TR["food_h_max"]) / math.cos(pt)
MOUNT = camera_mount.evaluate("restaurant", R)              # 골조 FE
f_mast = MOUNT["new"]["f1_Hz"]
x_occ = R.TRAY_FRONT_CARRY + TR["food_h_max"] * (R.TRAY_FRONT_CARRY - R.CAM_XY[0]) / (hcam - TR["food_h_max"])
zone0 = side_D + SE["tray_inside_table"]
res["camera"] = {"occluded_until_mm": round(x_occ), "zone_start_mm": round(zone0), "occluded_strip_mm": max(0, round(x_occ - zone0)),
                 "occlusion_note": "최대 높이 음식이 트레이 앞끝에 있을 때 배치영역 앞쪽 띠가 가려짐 → 노즈 레이저 변위센서 2개(하향 15°)로 보완","x_range_deck_mm": [round(x_near), round(x_far)], "tray_covered": x_near <= R.FENCE_CARRY - 20,
                 "placement_far_need_mm": round(need_far), "placement_covered": x_far >= need_far, "y_width_far_mm": round(w_far),
                 "d_food_top_mm": round(d_food), "min_range_ok": d_food >= CAM["min_range"], "mount": MOUNT, "mast_f_Hz": f_mast}


# ------------------------------------------------------------------ 9. 무게중심·전도
def cg_total(th, phi_deg, E, xc, tray_x):
    thr, ph = math.radians(th), math.radians(phi_deg)
    c, h = G.L_ARM * math.cos(thr), G.L_ARM * math.sin(thr)
    mx, mz = G.XF + c / 2, G.Z_PIV_B + h / 2
    lt = G.lift_top_z(th)

    def rot(x, y):
        return x * math.cos(ph) - y * math.sin(ph), x * math.sin(ph) + y * math.cos(ph)
    it = [(MB["rover_body"]["mass"], *MB["rover_body"]["cg_local"]), (MB["lift_fixed"]["mass"], *MB["lift_fixed"]["cg_local"])]
    sl = MB["slider"]["cg_local"]
    it.append((MB["slider"]["mass"], G.slider_x(th) + sl[0], sl[1], G.Z_PIV_B + sl[2]))
    for k_, sg in (("armA", 1), ("armB", -1)):
        a = MB[k_]["cg_local"]
        it.append((MB[k_]["mass"], mx + a[0] * math.cos(thr), a[1], mz + sg * a[0] * math.sin(thr)))
    tf = MB["top_fixed"]["cg_local"]
    it.append((m_tf, tf[0], tf[1], lt + tf[2]))
    for k_, dx, dz in (("r_rot", 0, 0), ("r_deck", E, 0), ("r_pusher", E + xc, 0), ("r_lip", E + R.LIP_X, R.LIP_Z)):
        cgl = MB[k_]["cg_local"]
        x, y = rot(cgl[0] + dx, cgl[1])
        it.append((MB[k_]["mass"], x, y, lt + cgl[2] + dz))
    it.append((MB["cover"]["mass"], 0, 0, (RV["deck_z"] + lt) / 2))
    if tray_x is not None:
        x, y = rot(tray_x + E, 0)
        it.append((mp, x, y, lt + R.SERVE_REL + 60))
    M = sum(i[0] for i in it)
    return M, sum(i[0] * i[1] for i in it) / M, sum(i[0] * i[2] for i in it) / M, sum(i[0] * i[3] for i in it) / M


th_bar = R.theta_for_serve(1050 + SE["deck_above_table"])
stab = []
for nm, th, ph, E, xc, tx, a_lim in (("주행 (최저, 트레이)", th0, 0, 0, R.XC_CARRY, R.TRAY_CX_CARRY, a_es),
                                    ("적재 높이 900 (정지)", R.theta_for_serve(SE["load_height"]), 0, 0, R.XC_CARRY, R.TRAY_CX_CARRY, a_es),
                                    ("하이테이블 정면 서빙, 최대 연장", th_bar, 0, EX["stroke"], R.XC_MAX, R.LIP_END, a_es),
                                    ("하이테이블 측면(90°) 서빙", th_bar, 90, E_side, R.XC_MAX, R.LIP_END, a_es)):
    M, x, y, z = cg_total(th, ph, E, xc, tx)
    ax = g * (RV["wheelbase"] / 2 - abs(x)) / z
    ay = g * (RV["track"] / 2 - abs(y)) / z
    stab.append({"case": nm, "mass": round(M), "cg": [round(x), round(y), round(z)], "tip_ax": r1(ax, 2), "tip_ay": r1(ay, 2),
                 "sf_estop": r1(min(ax, ay) / a_lim, 1), "static_margin_mm": round(min(RV["wheelbase"] / 2 - abs(x), RV["track"] / 2 - abs(y)))})
res["stability"] = stab
upper = sum(MB[k]["mass"] * MB[k].get("count", 1) for k in MB if k not in ("rover_body", "wheel"))
res["deck_load"] = {"upper_kg": r1(upper), "with_payload_kg": r1(upper + mp), "capacity_kg_EST": RV["payload_capacity"]}

# ------------------------------------------------------------------ 10. 전력
T_cycle = 3600 / DU["missions_per_hour"]
t_lift = sum(t_tbl) / len(t_tbl) * 2 + res["lift_drive"]["time_to_load_s"] * 2
t_rot = 2 * (2 * math.sqrt(math.radians(90) / alpha))
t_srv = 2 * (res["extension"]["t_side_s"] + res["pusher"]["t_push_s"])
act = {"lift": t_lift / T_cycle, "rot": t_rot / T_cycle, "serve": t_srv / T_cycle, "always": 1.0}
P_avg = sum(ld["P_avg_active"] * act[ld["duty_key"]] / (1 if ld["bus"] == 48 else 0.9) for ld in SV["loads"])
res["power"] = {"cycle_s": T_cycle, "P_avg_W": round(P_avg), "battery_pct_per_hour_EST": r1(P_avg / RV["battery_Wh"] * 100),
                "hours_on_battery_EST": r1(RV["battery_Wh"] * 0.8 / (P_avg + 120), 1), "note": "ROVER-X 주행 전력 120 W 가정 포함 운용시간"}

# ------------------------------------------------------------------ 11. 판정
st_min = min(s["sf_estop"] for s in stab)
# 테이블 변위센서 (레이저): 측정거리·스폿 위치·높이 분해능
TSN = R.SV["table_sensor"]
h_ts = TSN["z_center_above_serve"] + SE["deck_above_table"]          # 센서 중심 → 테이블 윗면
L_ts = h_ts / math.sin(math.radians(TSN["tilt_deg"]))
res["table_sensor"] = {"model": TSN["model"], "h_above_table_mm": h_ts, "range_mm": r1(L_ts), "spot_ahead_mm": r1(L_ts * math.cos(math.radians(TSN["tilt_deg"]))),
                       "spot_x_local_mm": r1(TSN["x_face"] + L_ts * math.cos(math.radians(TSN["tilt_deg"]))),
                       "dh_resolution_mm": r1(TSN["repeat_um"] / 1000 * math.sin(math.radians(TSN["tilt_deg"])), 3)}

checks = [
    ("테이블 720~1050·패스 900 높이 도달", reach, f"트레이면 {srv[0]}~{srv[1]} mm"),
    ("시저 암 응력 SF ≥ 2 (편하중 포함)", res["scissor"]["worst"]["SF_yield"] >= 2, f"SF {res['scissor']['worst']['SF_yield']}"),
    ("볼스크류 수명 ≥ 5년", life >= DU["design_life_years"], f"{r1(life)}년"),
    ("리프트 모터 피크 ≤ 정격", T0 / LF["motor_rated_Nm"] <= 1.0, f"정격의 {r1(T0 / LF['motor_rated_Nm'], 2)}"),
    ("회전 모터 토크 여유", T_mot / RT["motor_rated_Nm"] <= 0.8, f"정격의 {res['rotation']['T_motor_ratio_rated']}"),
    ("익스텐션 스트로크 (측면·정면 서빙)", max(E_side, E_head) <= EX["stroke"], f"측면 {r1(E_side)} / 정면 {r1(E_head)} ≤ {EX['stroke']} mm"),
    ("익스텐션 모터 토크 (밀기 반력 유지)", res["extension"]["motor_T_ratio_rated"] <= 1.0, f"정격의 {res['extension']['motor_T_ratio_rated']}"),
    ("익스텐션 끼임 방지 (최종 저속·힘 제한)", EX["final_slow_speed"] <= 0.05 and EX["approach_force_N"] <= 65,
     f"마지막 {EX['final_slow_mm']} mm {EX['final_slow_speed']} m/s, ≤ {EX['approach_force_N']} N, 잔여 간격 {SE['lip_gap']} mm"),
    ("LM 블록 정하중 SF ≥ 3", res["extension"]["block_SF"] >= 3, f"SF {res['extension']['block_SF']}"),
    ("덱 노즈 처짐 ≤ 1.5 mm (최대 연장)", d_tip <= 1.5, f"{r1(d_tip, 2)} mm"),
    ("푸셔 밀기력: 필요 ≤ 제한 ≤ 정격", F_push_need <= PU["force_limit_N"] <= PU["rated_thrust_N"], f"{r1(F_push_need)} ≤ {PU['force_limit_N']} ≤ {PU['rated_thrust_N']} N"),
    ("푸셔 모터 토크 (밀기력 제한값)", res["pusher"]["motor_T_ratio_rated"] <= 1.0, f"정격의 {res['pusher']['motor_T_ratio_rated']}"),
    ("푸셔: 트레이를 테이블 안쪽 30 mm까지", res["pusher"]["fence_final_ok"], f"테이블 안 {res['pusher']['tray_inside_table_mm']} mm"),
    ("트레이 적재 여유 ≥ 15 mm", res["geometry"]["loading_gap_mm"] >= 15, f"{res['geometry']['loading_gap_mm']} mm"),
    ("주행 가속 국물 기울기 ≤ 3°", res["tray"]["slosh_tilt_travel_deg"] <= SE["slosh_limit_deg"], f"{res['tray']['slosh_tilt_travel_deg']}°"),
    ("회전 중 국물 기울기 ≤ 3° (적재 시 60°/s, 45°/s²)", res["tray"]["rot_slosh_loaded_deg"] <= SE["slosh_limit_deg"],
     f"{res['tray']['rot_slosh_loaded_deg']}° (공장 설정이면 {res['tray']['rot_slosh_factory_settings_deg']}°)"),
    ("테이블 변위센서 측정거리 범위 내", TSN["range_mm"][0] <= L_ts <= TSN["range_mm"][1],
     f"{r1(L_ts)} mm (범위 {TSN['range_mm'][0]}~{TSN['range_mm'][1]}), 높이 분해능 {res['table_sensor']['dh_resolution_mm']} mm ≪ 허용 1~6 mm"),
    ("카메라 가림 띠 ≤ 100 mm (변위센서 보완)", res["camera"]["occluded_strip_mm"] <= 100, f"{res['camera']['occluded_strip_mm']} mm"),
    ("비상정지 시 그릇 미끄럼 없음", res["tray"]["dish_slip_a"] > a_es, f"한계 {res['tray']['dish_slip_a']} > {a_es} m/s²"),
    ("카메라: 트레이 + 테이블 배치영역 시야", res["camera"]["tray_covered"] and res["camera"]["placement_covered"] and res["camera"]["min_range_ok"],
     f"x {res['camera']['x_range_deck_mm'][0]}~{res['camera']['x_range_deck_mm'][1]} mm"),
    ("카메라 거치대 1차 고유진동수 ≥ 30 Hz (골조 FE)", f_mast >= MOUNT["f_min_Hz"],
     f"{f_mast} Hz ({MOUNT['new']['modes'][0]['dir']}) — 기존 3030 L형 {MOUNT['old_L_3030']['f1_Hz']} Hz"),
    ("카메라: 비상정지 감속 시 기울기 ≤ 0.05°", MOUNT["estop_tilt_deg"] <= MOUNT["estop_tilt_max_deg"],
     f"{MOUNT['estop_tilt_deg']}° (기존 {max(MOUNT['old_L_3030']['estop_X']['rot_deg'], MOUNT['old_L_3030']['estop_Y']['rot_deg'])}°)"),
    ("전도: 비상정지 대비 ≥ 2배", st_min >= 2, f"최소 {st_min}배"),
    ("정면 접근: 통로 중앙 제자리회전 여유 ≥ 50 mm", res["head_on"]["turn_clear_mm"] >= 50,
     f"차체 포락 r{res['head_on']['body_sweep_r_mm']} / 통로 반폭 {SE['aisle_w'] / 2:.0f} → 여유 {res['head_on']['turn_clear_mm']} mm"),
    ("정면 접근: 제자리회전 국물 기울기 ≤ 3°", yaw_slosh <= SE["slosh_limit_deg"], f"{r1(yaw_slosh, 2)}° (0.5 rad/s, 0.6 rad/s²)"),
    ("테이블 옆 회전 금지(포락+50 > 서빙거리)", not res["rotation"]["rotate_at_table_ok"],
     f"포락 r{round(sweep_r)} +50 > {side_D} → 통로에서 회전 후 접근"),
]
res["checks"] = [{"item": a, "ok": bool(b), "value": c} for a, b, c in checks]

GEOM = {k: getattr(G, k) for k in ("PIVOT_H", "Z_BASE_TOP", "Z_PIV_B", "L_ARM", "XF", "ROT_H", "TH0", "TH1")}
GEOM.update({k: getattr(R, k) for k in ("SERVE_REL", "LIP_X", "LIP_Z", "LIP_END", "TRAY_FRONT_CARRY", "TRAY_CX_CARRY", "FENCE_CARRY", "XC_CARRY",
                                        "XC_HOME", "XC_MAX", "FENCE_HOME", "FENCE_MAX", "TABLE_EDGE_LOCAL", "FENCE_FINAL", "CAM_REL", "CAM_XY",
                                        "OVERALL_TOP_REL", "Z_DECK1")})
GEOM["V_SLIDER_MAX"] = v_slider_max
(ROOT / "docs" / "calc_results_restaurant.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
(ROOT / "web" / "params_restaurant.js").write_text(
    "// 자동 생성: cad/calc_restaurant.py  (원본 params.json serving 섹션, docs/mass_budget_restaurant.json)\n"
    + "window.PARAMS = " + json.dumps(P, ensure_ascii=False) + ";\n"
    + "window.CALC = " + json.dumps(res, ensure_ascii=False) + ";\n"
    + "window.GEOM = " + json.dumps(GEOM, ensure_ascii=False) + ";\n"
    + "window.MASS = " + json.dumps(MB, ensure_ascii=False) + ";\n", encoding="utf-8")

if __name__ in ("__main__", "calc_from_cad"):
    for c in res["checks"]:
        print(("OK " if c["ok"] else "NG ") + c["item"], "—", c["value"])
    for k in ("geometry", "scissor", "lift_drive", "rotation", "extension", "pusher", "tray", "camera", "deck_load", "power"):
        print(k, json.dumps(res[k], ensure_ascii=False))
    for s in stab:
        print(s)
