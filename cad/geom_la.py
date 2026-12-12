"""리니어 액추에이터 리프트 버전(C0.2-LA) 공통 형상 공식 (build_linear.py, calc_linear.py 공용).

좌표: X 전방, Y 좌측, Z 위, 원점 = 차체 중심 지면, mm.
적층: ROVER-X 데크(400) → 베이스판(15) → 하부 기어/벨트 하우징(24) → 3단 텔레스코픽 컬럼(탑햇 리세스)
      → 리프트 상판 윗면(620~970) → 회전모듈(75) → 컨베이어(100) → 벨트면(795~1145)
"""
import geom as G

ROOT, P = G.ROOT, G.P
RV, RT, CV, CAM, PL, ST = G.RV, G.RT, G.CV, G.CAM, G.PL, G.ST
LA = P["linear_lift"]

# ---- 리니어 액추에이터 높이·스트로크 공식
Z_BASE_TOP = RV["deck_z"] + LA["base_plate"][2]                 # 415.0
Z_GEAR_TOP = Z_BASE_TOP + LA["gear_h"]                          # 439.0
LIFT_TOP_MIN = LA["lift_top_min"]                               # 620.0
STROKE = LA["stroke"]                                           # 350.0
LIFT_TOP_MAX = LIFT_TOP_MIN + STROKE                            # 970.0

TURRET_CEIL_LOCAL = LA["turret_h"] - LA["turret_cap_t"]         # 59.0 (상판 윗면 기준 2단 상단 고정면)
STAGE0_Z = (Z_GEAR_TOP, Z_GEAR_TOP + LA["stage0_len"])          # (439.0, 675.0)
STAGE1_Z0 = (Z_GEAR_TOP + 2.0, Z_GEAR_TOP + 2.0 + LA["stage1_len"])   # (441.0, 675.0), +s/2 이동
STAGE2_Z_LOCAL = (TURRET_CEIL_LOCAL - LA["stage2_len"], TURRET_CEIL_LOCAL)  # (-172.0, 59.0), 상판 기준
SCREW_Z = (Z_GEAR_TOP, Z_GEAR_TOP + LA["screw_len"])            # (439.0, 667.0)

# 최고 상승 시 단간 겹침 길이 (Guide overlap)
OVERLAP_01 = STAGE0_Z[1] - (STAGE1_Z0[0] + STROKE / 2)          # 59.0 mm
OVERLAP_12 = (STAGE1_Z0[1] + STROKE / 2) - (LIFT_TOP_MAX + STAGE2_Z_LOCAL[0])  # 52.0 mm

# 탑햇 리세스 미적용(일반 상판 체결) 시 최저 높이 비교값
WITHOUT_TURRET_LIFT_TOP_MIN = Z_GEAR_TOP + LA["stage0_len"] + LA["top_plate"][2]  # 690.0 mm (벨트 865 mm)

COL_XY = [(sx * LA["col_x"], sy * LA["col_y"]) for sx in (1, -1) for sy in (1, -1)]
MOTOR_XY = [(sx * LA["motor_x"], sy * LA["motor_y"]) for sx in (1, -1) for sy in (1, -1)]


def lift_top_z(s_mm):
    """스트로크 s(0~350 mm)에 따른 리프트 상판 윗면 Z [mm]."""
    return LIFT_TOP_MIN + s_mm


def belt_z(s_mm):
    """스트로크 s(0~350 mm)에 따른 컨베이어 벨트면 Z [mm]."""
    return lift_top_z(s_mm) + G.BELT_REL


def s_for_belt(belt_mm):
    """목표 벨트면 높이 [mm] → 필요 스트로크 s [mm]."""
    return belt_mm - G.BELT_REL - LIFT_TOP_MIN
