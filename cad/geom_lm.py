"""중앙 1축 리니어 액추에이터 + 4코너 2단 LM 가이드 마스트(C0.2-LM) 공통 형상 공식.

좌표: X 전방, Y 좌측, Z 위, 원점 = 차체 중심 지면, mm.
적층: ROVER-X 데크(400) → 베이스판(15) → 중앙(+64, 0) 직교 베벨·유성 하우징(40) + Ø25 리드10 볼스크류(L213)
      → 1단 H-프레임(+s/2) + 4코너 2단 HIWIN HGR15/HGH15CA 마스트(2:1 승강)
      → 리프트 상판 윗면(618~958, 스트로크 340) → 회전모듈(75) → 컨베이어(100) → 벨트면(793~1133)
"""
import geom as G

ROOT, P = G.ROOT, G.P
RV, RT, CV, CAM, PL, ST = G.RV, G.RT, G.CV, G.CAM, G.PL, G.ST
LM = P["linear_central_lift"]

Z_BASE_TOP = RV["deck_z"] + LM["base_plate"][2]                  # 415.0
Z_BEVEL_TOP = Z_BASE_TOP + 40.0                                  # 455.0
LIFT_TOP_MIN = LM["lift_top_min"]                                # 618.0
STROKE = LM["stroke"]                                            # 340.0
LIFT_TOP_MAX = LIFT_TOP_MIN + STROKE                             # 958.0

ACT_X, ACT_Y = LM["act_xy"]                                      # 64.0, 0.0
HOOD_CEIL_LOCAL = LM["hood_h"] - LM["hood_cap_t"]                # 59.0
SCREW_Z = (Z_BEVEL_TOP, Z_BEVEL_TOP + LM["screw_len"])           # (455.0, 668.0), 턴테이블 하면(678) 아래 10 mm 여유

WITHOUT_HOOD_LIFT_TOP_MIN = 672.0 + LM["top_plate"][2]           # 687.0 (벨트 862.0 mm)
COL_XY = [(sx * LM["col_x"], sy * LM["col_y"]) for sx in (1, -1) for sy in (1, -1)]


def lift_top_z(s_mm):
    """스트로크 s(0~340 mm)에 따른 리프트 상판 윗면 Z [mm]."""
    return LIFT_TOP_MIN + s_mm


def belt_z(s_mm):
    """스트로크 s(0~340 mm)에 따른 컨베이어 벨트면 Z [mm]."""
    return lift_top_z(s_mm) + G.BELT_REL


def s_for_belt(belt_mm):
    """목표 벨트면 높이 [mm] → 필요 스트로크 s [mm]."""
    return belt_mm - G.BELT_REL - LIFT_TOP_MIN
