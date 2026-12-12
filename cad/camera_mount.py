"""카메라 거치대 골조 모델 (공장용 문형 프레임 / 식당용 브레이스 마스트) + 기존 L형 비교.

좌표 = 회전부 로컬 (리프트 상판 윗면 중심, mm). calc.py / calc_restaurant.py 에서 사용.
"""
import geom as G
from frame_fe import Frame, block, section

P, CAM = G.P, G.CAM
MC = CAM["mount_common"]
KB, KJ = MC["k_base_Nmm_rad"], MC["k_joint_Nmm_rad"]
RIGID_T = 1.0e6                      # 체결부 병진 강성 (N/mm) — 사실상 강체
GROUND = [RIGID_T] * 3 + [KB] * 3
PIN = [RIGID_T * 0.1] * 3 + [1.0] * 3     # 브레이스 발 (핀)
JOINT = [RIGID_T] * 3 + [KJ] * 3
M_CAM = CAM["mass"] + MC["bracket_kg"] + MC["cable_kg"]
M_LIGHT, M_IO = 0.25, 1.2


def _report(F, probe, estop):
    out = {"modes": F.modes(probe, 3)}
    out["f1_Hz"] = out["modes"][0]["f_Hz"]
    out["estop_X"] = F.inertial(probe, estop, "X")
    out["estop_Y"] = F.inertial(probe, estop, "Y")
    out["frame_kg"] = round(F.total_kg(), 2)
    return out


# ------------------------------------------------------------------ 공장용
def factory(new=True):
    F = Frame()
    zb0 = G.Z_CONV0 + 25
    cam_c = G.CAM_REL + CAM["body"][2] / 2
    if new:
        M = CAM["mount"]
        post, beam, br = section(P, M["post"]), section(P, M["beam"]), section(P, M["brace"])
        ps, h = CAM["mast_y"], P["profiles"][M["beam"]]["h"]
        zt = G.CAM_ARM_Z0 + h / 2
        F.node("C", (0, 0, zt))
        for s, t in ((1, "L"), (-1, "R")):
            F.node(f"B{t}", (0, s * ps, zb0)); F.ground(f"B{t}", GROUND)
            F.node(f"K{t}", (0, s * ps, zb0 + M["brace_top_dz"]))
            F.node(f"T{t}", (0, s * ps, zt)); F.node(f"J{t}", (0, s * ps, zt))
            F.beam(f"B{t}", f"K{t}", post, ref=(0, 1, 0)); F.beam(f"K{t}", f"T{t}", post, ref=(0, 1, 0))
            F.spring(f"T{t}", f"J{t}", JOINT)                 # 포스트-크로스빔 거셋 체결
            F.beam(f"J{t}", "C", beam, ref=(0, 0, 1))
            for sx in (1, -1):
                ft = F.node(f"F{t}{sx}", (sx * M["brace_foot_x"], s * ps, G.Z_CONV0 + 40)); F.ground(ft, PIN)
                F.truss(f"K{t}", ft, br)
        F.mass("KL", M_LIGHT)              # 상태등 (+Y 포스트)
        F.mass("KR", M_IO)                 # 회전부 I/O 박스 (−Y 포스트 외측으로 이전)
    else:                                                    # 기존: 3030 마스트 + 3030 수평암 (L형 외팔)
        s30 = section(P, "3030")
        my = 295
        zt = G.CAM_REL + CAM["body"][2] + 10 + 15
        F.node("B", (0, my, zb0)); F.ground("B", GROUND)
        F.node("T", (0, my, zt)); F.node("J", (0, my, zt)); F.node("C", (0, 0, zt))
        F.beam("B", "T", s30); F.spring("T", "J", JOINT); F.beam("J", "C", s30)
        F.mass("T", M_LIGHT)
    F.node("CAM", (0, 0, cam_c))
    F.beam("C", "CAM", block(40, 50), ref=(0, 1, 0), n=1)
    F.mass("CAM", M_CAM)
    return F


# ------------------------------------------------------------------ 식당용
def restaurant(R, new=True):
    F = Frame()
    CM = R.CM
    zb0 = R.Z_BASE1 + 10
    cx, _, cz = R.CAM_CENTER
    if new:
        M = CM["mount"]
        post, arm, br = section(P, M["post"]), section(P, M["arm"]), section(P, M["brace"])
        mx, my = CM["mast_x"], CM["mast_y"]
        h = P["profiles"][M["arm"]]["h"]
        zt = R.ARM_Z0 + h / 2
        F.node("B", (mx, my, zb0)); F.ground("B", GROUND)
        F.node("N", (mx, my, zt - M["knee"]))
        F.node("T", (mx, my, zt)); F.node("J", (mx, my, zt))
        F.node("A", (mx, my + M["knee"], zt)); F.node("A2", (mx, my + M["knee"] + M["node_dy"], zt)); F.node("C", (mx, 0, zt))
        # 4080: 80 방향 = Y → 국부 y = Y 일 때 Iz(국부 y 처짐) = 강축
        post_y = {**post, "Iy": post["Iz"], "Iz": post["Iy"]} if post["Iy"] > post["Iz"] else post
        F.beam("B", "N", post_y, ref=(0, 1, 0), n=6); F.beam("N", "T", post_y, ref=(0, 1, 0), n=2)
        F.spring("T", "J", JOINT)
        F.beam("J", "A", arm, ref=(0, 0, 1), n=2); F.beam("A", "A2", arm, ref=(0, 0, 1), n=1); F.beam("A2", "C", arm, ref=(0, 0, 1))
        F.truss("N", "A", br)                                  # 니브레이스
        for i, xf in enumerate(M["brace_foot_x"]):
            ft = F.node(f"F{i}", (xf, my, zb0 + 15)); F.ground(ft, PIN)
            F.node(f"E{i}", (mx + (35 if xf > mx else -35), my + M["knee"] + M["node_dy"], zt - 33))
            F.beam("A2", f"E{i}", block(44, 26), ref=(0, 1, 0), n=1)     # 연결 블록 (강체에 가까움)
            F.truss(f"E{i}", ft, br)                               # 전후 브레이스 → 수평암 중간(니브레이스 절점): 마스트 비틀림 차단
        F.mass("T", M_LIGHT)
    else:
        s30 = section(P, "3030")
        mx, my = CM["mast_x"], -285
        zt = 817 + 15
        F.node("B", (mx, my, zb0 - 2)); F.ground("B", GROUND)
        F.node("T", (mx, my, zt)); F.node("J", (mx, my, zt)); F.node("C", (mx, 0, zt))
        F.beam("B", "T", s30); F.spring("T", "J", JOINT); F.beam("J", "C", s30)
        F.mass("T", M_LIGHT)
    F.node("CAM", (cx, 0, cz))
    F.beam("C", "CAM", block(40, 50), ref=(0, 1, 0), n=1)
    F.mass("CAM", M_CAM)
    return F


def evaluate(kind, R=None):
    estop = G.RV["estop_decel"]
    if kind == "factory":
        old, new = factory(False), factory(True)
    else:
        old, new = restaurant(R, False), restaurant(R, True)
    o, n = _report(old, "CAM", estop), _report(new, "CAM", estop)
    tilt = max(n["estop_X"]["rot_deg"], n["estop_Y"]["rot_deg"])
    return {"type": (CAM["mount"] if kind == "factory" else R.CM["mount"])["type"], "old_L_3030": o, "new": n,
            "f_min_Hz": MC["f_min_Hz"], "estop_tilt_deg": tilt, "estop_tilt_max_deg": MC["estop_tilt_max_deg"],
            "ok": n["f1_Hz"] >= MC["f_min_Hz"] and tilt <= MC["estop_tilt_max_deg"], "basis": MC["_basis"]}


if __name__ == "__main__":
    import json

    import geom_r as R
    print(json.dumps(evaluate("factory"), ensure_ascii=False, indent=1))
    print(json.dumps(evaluate("restaurant", R), ensure_ascii=False, indent=1))
