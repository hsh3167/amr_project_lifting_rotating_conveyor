"""공통 형상 공식 (calc.py, build_cad.py 공용). params.json 하나에서 모든 높이/위치를 유도한다.

좌표: X 전방, Y 좌측, Z 위, 원점 = 차체 중심 지면, mm.
리프트 적층:  ROVER-X 데크 → 베이스판 → 하부 트랙 → (롤러 반경) 하부 피벗 → L·sinθ → 상부 피벗
              → (롤러 반경) 상부 트랙 → 상판 → 선회베어링 → 턴테이블 → 컨베이어 → 벨트면
"""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
P = json.loads((ROOT / "params.json").read_text(encoding="utf-8"))
RV, LF, RT, CV, CAM, PL, ST = (P[k] for k in ("rover", "lift", "rotation", "conveyor", "camera", "payload", "stations"))

# ---- 리프트
PIVOT_H = LF["track_t"] + LF["roller_d"] / 2          # 판 표면 → 피벗 중심 (하부/상부 동일)
Z_BASE_TOP = RV["deck_z"] + LF["base_plate"][2]        # 베이스판 윗면
Z_PIV_B = Z_BASE_TOP + PIVOT_H                         # 하부 피벗 높이
L_ARM = LF["arm_length"]
XF = LF["x_fixed"]                                     # 고정 피벗 X (하부 A, 상부 B 동일)


def top_pivot_z(th_deg):
    return Z_PIV_B + L_ARM * math.sin(math.radians(th_deg))


def lift_top_z(th_deg):
    """리프트 상판 윗면 (= 회전모듈 기준면)."""
    return top_pivot_z(th_deg) + PIVOT_H + LF["top_plate"][2]


def slider_x(th_deg):
    return XF + L_ARM * math.cos(math.radians(th_deg))


# ---- 회전 모듈 (상판 윗면 기준 상대 높이)
ROT_H = RT["bearing_h"] + RT["turntable_t"]            # 상판 윗면 → 턴테이블 윗면
PITCH_RING = RT["module"] * RT["ring_z"]                # 링기어 피치원 지름
PITCH_PIN = RT["module"] * RT["pinion_z"]
CENTER_DIST = (PITCH_RING + PITCH_PIN) / 2
GEAR_RATIO = RT["ring_z"] / RT["pinion_z"]
ROT_RATIO = GEAR_RATIO * RT["gearhead_ratio"]
PIN_XY = (CENTER_DIST * math.cos(math.radians(RT["pinion_dir_deg"])),
          CENTER_DIST * math.sin(math.radians(RT["pinion_dir_deg"])))

# ---- 컨베이어 (상판 윗면 기준)
Z_CONV0 = ROT_H                                         # 컨베이어 바닥판 아랫면
BELT_REL = ROT_H + CV["height"]                         # 벨트면
PULLEY_ZC = BELT_REL - CV["belt_t"] - CV["pulley_d"] / 2
CAM_REL = BELT_REL + CAM["height_above_belt"]           # 카메라 렌즈면
STOP_FACE = CV["stopper_x"] - 6                         # 스토퍼 손가락 접촉면 X


def belt_z(th_deg):
    return lift_top_z(th_deg) + BELT_REL


def theta_for_belt(belt):
    s = (belt - BELT_REL - LF["top_plate"][2] - PIVOT_H - Z_PIV_B) / L_ARM
    return math.degrees(math.asin(max(-1.0, min(1.0, s))))


TH0, TH1 = LF["theta_min_deg"], LF["theta_max_deg"]
CAM_ARM_Z0 = CAM_REL + CAM["body"][2] + 10               # 카메라 크로스빔 아랫면
OVERALL_TOP_REL = CAM_ARM_Z0 + P["profiles"][CAM["mount"]["beam"]]["h"]   # 카메라 + 브래킷 + 크로스빔
