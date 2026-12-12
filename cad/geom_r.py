"""식당용 서빙 모듈 공통 형상 공식 (build_restaurant.py, calc_restaurant.py 공용).

모듈 좌표 = 회전 프레임: 원점 = 리프트 상판 윗면 중심, +X = 서빙(밀어내기) 방향, Z 위, mm.
적층:  상판 윗면 → 선회베어링 50 → 턴테이블 15 → 베이스판 8 → LM 블록 높이 16 → 덱판 8 → UHMW 스트립 3 = 트레이면
"""
import math

import geom as G

P, SV = G.P, G.P["serving"]
TR, BP, ER, DK, EX, PU, LP, GD, CM, SE = (SV[k] for k in ("tray", "base_plate", "ext_rail", "deck", "extension", "pusher",
                                                          "lip", "guide", "camera", "serve"))

Z_BASE0 = G.ROT_H                          # 베이스판 아랫면 (= 턴테이블 윗면)
Z_BASE1 = Z_BASE0 + BP["t"]                # 베이스판 윗면 = 레일 바닥
Z_RAIL1 = Z_BASE1 + ER["rail_h"]
Z_DECK0 = Z_BASE1 + ER["block_H"]          # 덱판 아랫면 (LM 블록 윗면)
Z_DECK1 = Z_DECK0 + DK["t"]
SERVE_REL = Z_DECK1 + DK["strip_t"]        # 트레이 하면(트레이면) — 상판 윗면 기준
LIP_X = LP["hinge_x"]
LIP_Z = SERVE_REL + LP["hinge_dz"]
LIP_END = LIP_X + 3 + LP["len"] - 3        # 눕힘 시 립 끝 (힌지 + 판 길이)
TRAY_FRONT_CARRY = LIP_X - 1               # 세운 립 뒷면 = 주행 중 트레이 앞면
TRAY_CX_CARRY = TRAY_FRONT_CARRY - TR["length_x"] / 2
FENCE_CARRY = TRAY_FRONT_CARRY - TR["length_x"]
XC_CARRY = FENCE_CARRY - PU["fence_offset"]
XC_HOME, XC_MAX = PU["xc"]
FENCE_HOME, FENCE_MAX = XC_HOME + PU["fence_offset"], XC_MAX + PU["fence_offset"]
TABLE_EDGE_LOCAL = LIP_END + SE["lip_gap"]  # 덱 좌표에서 테이블 모서리 (익스텐션 E 만큼 앞으로)
FENCE_FINAL = TABLE_EDGE_LOCAL + SE["tray_inside_table"]
CAM_REL = SERVE_REL + CM["height_above_deck"]
CAM_XY = (CM["mast_x"], 0.0)
# 카메라 몸체: 폭 W=body[0] (좌우 Y), 높이 H=body[1], 깊이 D=body[2] (광축 방향) — 전방 pitch 하향 틸트
CAM_CENTER = (CM["mast_x"], 0.0, CAM_REL + G.CAM["body"][2] / 2)
_p = math.radians(CM["pitch_deg"])
CAM_BODY_TOP = CAM_CENTER[2] + G.CAM["body"][1] / 2 * math.cos(_p) + G.CAM["body"][2] / 2 * math.sin(_p)
ARM_Z0 = math.ceil(CAM_BODY_TOP) + 15
OVERALL_TOP_REL = ARM_Z0 + P["profiles"][CM["mount"]["arm"]]["h"]


def serve_z(th_deg):
    """트레이면 지면 높이."""
    return G.lift_top_z(th_deg) + SERVE_REL


def theta_for_serve(z):
    s = (z - SERVE_REL - G.LF["top_plate"][2] - G.PIVOT_H - G.Z_PIV_B) / G.L_ARM
    return math.degrees(math.asin(max(-1.0, min(1.0, s))))


def ext_for_table(dist_center_to_edge):
    """로봇(회전축) 중심 ~ 테이블 모서리 거리 → 필요한 익스텐션 E."""
    return dist_center_to_edge - TABLE_EDGE_LOCAL
