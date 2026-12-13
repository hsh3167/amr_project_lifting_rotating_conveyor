"""식당용 서빙 AMR — 상세 컨셉 CAD (build123d).

ROVER-X·시저 리프트·회전 모듈(고정측)은 공장용(build_cad.py)과 **동일 그룹을 그대로 재사용**하고,
회전부 위의 컨베이어를 트레이 서빙 모듈(슬라이드 덱 + 벨트 푸셔 + 플립 립)로 교체한다.
  - cad-output/restaurant/assembly_*.step, modules/*.step
  - web/models/r_rot.glb, r_deck.glb, r_pusher.glb, r_lip.glb  (공통 그룹 GLB는 공장용 것을 공유)
  - cad-output/restaurant/validation.json  (전 부품 쌍 간섭: 리프트 θ × 회전각 × 익스텐션 × 푸셔 × 립 상태)
  - docs/mass_budget_restaurant.json → calc_restaurant.py 자동 실행
실행: C:\\AI_Work\\build123d-lab\\.venv\\Scripts\\python.exe cad\\build_restaurant.py
"""
import json
import math
import runpy
import sys
import time
from collections import OrderedDict
from pathlib import Path

from build123d import Axis, Box, Compound, Cylinder, Plane, Pos, Rectangle, Rot, Vector, chamfer, export_gltf, export_step, extrude

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_cad as B  # noqa: E402
import geom as G  # noqa: E402
import geom_r as R  # noqa: E402
from build_cad import (CAM_LENSES, PROF, Part, bx, cx, cy, cz, plate_xz, plate_yz, prof_kg, rgbd_body, ring_z,  # noqa: E402,F401
                       shcs, slewing_outer, status_tower, tslot, tslot_socket, yr)

ROOT = G.ROOT
OUT = ROOT / "cad-output" / "restaurant"
WEBM = ROOT / "web" / "models"
RT, CAM = G.RT, G.CAM
TR, BP, ER, DK, EX, PU, LP, GD, CM = R.TR, R.BP, R.ER, R.DK, R.EX, R.PU, R.LP, R.GD, R.CM
B.COL.update({"tray": (0.30, 0.20, 0.14), "food": (0.95, 0.93, 0.88), "uhmw": (0.93, 0.94, 0.95), "deckc": (0.70, 0.73, 0.77),
              "fence": (0.20, 0.55, 0.85), "lip": (0.98, 0.55, 0.15)})


def mgn_rail_x(x0, x1, yc, z0, rw, rh, pitch=40.0, cb_r=3.0, cb_d=3.2, hole_r=1.75):
    """HIWIN MGNR 계열 프로파일 레일 (X축 길이방향, 양측 고딕아치 볼 전동홈 + 카운터보어 장착홀 + 체결볼트)."""
    rail = chamfer(bx(x0, x1, yc - rw / 2, yc + rw / 2, z0, z0 + rh).edges().filter_by(Axis.X), min(0.8, rh * 0.1))
    gw, gh0, gh1 = rw * 0.11, z0 + rh * 0.34, z0 + rh * 0.68
    for sy in (-1, 1):
        gy0, gy1 = (yc + rw / 2 - gw, yc + rw / 2 + 0.2) if sy > 0 else (yc - rw / 2 - 0.2, yc - rw / 2 + gw)
        rail = rail - bx(x0 - 1, x1 + 1, gy0, gy1, gh0, gh1)
    bolts = []
    xm = (x0 + x1) / 2
    n_half = int((x1 - x0 - 24) / (2 * pitch))
    for i in range(-n_half, n_half + 1):
        xh = xm + i * pitch
        rail = rail - cz(xh, yc, cb_r, z0 + rh - cb_d, z0 + rh + 0.5) - cz(xh, yc, hole_r, z0 - 0.5, z0 + rh)
        bolts.append(cz(xh, yc, cb_r * 0.86, z0 + rh - cb_d + 0.2, z0 + rh - 0.5))
    return rail, Compound(children=bolts)


def mgn_block_x(xc, yc, z_rail0, rw, rh, blen, bw, z_top, end_len=5.8, seal_len=1.4):
    """HIWIN MGN 계열 블록 (강재 본체 + 볼 전동 리브 + 녹색 순환 엔드캡 + 적색/흑색 와이퍼 씰)."""
    xs0, xs1 = xc - blen / 2 + end_len + seal_len, xc + blen / 2 - end_len - seal_len
    zb0 = z_rail0 + rh * 0.22
    gw = rw * 0.11

    def saddle_cut(xa, xb):
        c = bx(xa, xb, yc - rw / 2 - 0.35, yc + rw / 2 + 0.35, z_rail0 - 0.5, z_rail0 + rh + 0.35)
        for sy in (-1, 1):
            ry0, ry1 = (yc + rw / 2 - gw + 0.35, yc + rw / 2 + 0.4) if sy > 0 else (yc - rw / 2 - 0.4, yc - rw / 2 + gw - 0.35)
            c = c - bx(xa, xb, ry0, ry1, z_rail0 + rh * 0.38, z_rail0 + rh * 0.64)
        return c

    body = chamfer(bx(xs0, xs1, yc - bw / 2, yc + bw / 2, zb0, z_top).edges().filter_by(Axis.X), 1.0) - saddle_cut(xs0 - 0.5, xs1 + 0.5)
    caps = []
    for sx in (-1, 1):
        ce0 = xs1 + 0.1 if sx > 0 else xs0 - end_len - 0.1
        ce1 = ce0 + end_len
        cap = bx(ce0, ce1, yc - bw / 2 + 0.5, yc + bw / 2 - 0.5, zb0 + 0.3, z_top - 0.4) - saddle_cut(ce0 - 0.3, ce1 + 0.3)
        caps.append(cap)
    return body, Compound(children=caps)


# ============================================================ 회전부 (턴테이블 + 베이스 + 익스텐션 구동 + 비전)
def g_r_rot():
    bh, off = RT["bearing_h"], RT["ring_offset"]
    z_tt = bh
    x0, x1 = BP["x"]
    yb = BP["y"]
    z0, z1 = R.Z_BASE0, R.Z_BASE1
    parts = [
        Part(slewing_outer(), "slewing_outer_ring_gear", "ring2", mass=RT["outer_ring_mass"],
             ko="선회베어링 외륜(외치, 회전)", spec=f"{RT['slewing_model'].split(':')[0]} 외륜, PCD {G.PITCH_RING:.0f} (공장용과 동일)", src="구매"),
        Part(cz(0, 0, RT["turntable_d"] / 2, z_tt, z_tt + RT["turntable_t"]) - cz(0, 0, 20, z_tt - 1, z_tt + RT["turntable_t"] + 1),
             "turntable", "plate", "al", ko="턴테이블", spec=f"A6061 Ø{RT['turntable_d']} t{RT['turntable_t']}"),
        Part(cz(0, 0, 43, 30, z_tt), "slip_ring_rotor", "black", mass=0.3, ko="슬립링 회전자", spec="(고정자와 세트)", src="구매"),
        Part(bx(185, 205, -5, 5, z_tt - 4, z_tt), "home_dog", "steel", "steel", ko="원점 도그", spec="SS400"),
    ]
    # 베이스판: 중앙 케이블 구멍 + 경량화 포켓 4 + 익스텐션 구동축 구멍
    base = bx(x0, x1, -yb, yb, z0, z1) - cz(0, 0, 20, z0 - 1, z1 + 1)
    for px, py in ((-165, 115), (125, 115), (-165, -135), (125, -135)):
        base = base - bx(px - 55, px + 55, py - 30, py + 30, z0 - 1, z1 + 1)
    pxd, pxi = EX["pulley_x"]
    yb_ = EX["belt_y"]
    base = base - cz(pxd, yb_, 6, z0 - 1, z1 + 1)
    parts.append(Part(base, "serve_base_plate", "plate", "al", ko="서빙 베이스판", spec=BP["spec"]))
    # 익스텐션 LM 레일 2열 (HIWIN MGNR15R 상세 프로파일 + 카운터보어 체결볼트)
    rx0, rx1 = ER["x"]
    rail_bolts = []
    for s, t in ((1, "L"), (-1, "R")):
        y = s * ER["y"]
        rl_shape, rb_shape = mgn_rail_x(rx0, rx1, y, z1, ER["rail_w"], ER["rail_h"], pitch=40.0, cb_r=3.0, cb_d=3.5, hole_r=1.75)
        parts.append(Part(rl_shape, f"ext_rail_{t}", "steel", "steel",
                          ko="익스텐션 LM 레일", spec=ER["type"] + f", L{rx1 - rx0} (M3 카운터보어 P40)", src="구매"))
        rail_bolts.extend(rb_shape.solids())
    parts.append(Part(Compound(children=rail_bolts), "ext_rail_bolts", "dark_steel", "steel",
                      ko="익스텐션 LM 레일 체결볼트", spec="SCM435 M3×10 렌치볼트", src="구매"))
    # 익스텐션 벨트 구동 (수평 루프, 구동풀리 후방 / 아이들 전방)
    rp = EX["pulley_pd"] / 2
    zb0, zb1 = z1 + 2, R.Z_DECK0 - 2
    for x, nm, ko in ((pxd, "ext_drive_pulley", "익스텐션 구동풀리"), (pxi, "ext_idler_pulley", "익스텐션 아이들풀리")):
        parts.append(Part(cz(x, yb_, rp, zb0, zb1), nm, "steel", "steel", ko=ko, spec="MISUMI 경제형 타이밍풀리 S3M 20T", src="구매"))
    for side in (-1, 1):
        yc = yb_ + side * (rp + 1.5)
        parts.append(Part(bx(pxd + rp + 0.5, pxi - rp - 0.5, yc - 1.5, yc + 1.5, zb0 + 1, zb1 - 1), f"ext_belt_{'a' if side < 0 else 'b'}",
                          "black", "pu", ko="익스텐션 타이밍벨트", spec=EX["belt"], src="구매"))
    parts.append(Part(cz(pxd, yb_, 21, 10, z0), "ext_motor_BLDC42", "black", mass=0.9, ko="익스텐션 모터(베이스판 아래)",
                      spec=EX["motor"], src="구매"))
    # 슬라이드 덱 케이블 (플랫 케이블 체인, 고정측)
    parts.append(Part(bx(-280, -40, 80, 120, z1 + 1, R.Z_DECK0 - 1), "flat_cable_chain", "black", mass=0.3,
                      ko="플랫 케이블 체인(덱 이동부 배선)", spec="내고 8 mm 슬림 체인", src="구매"))
    # 회전부 I/O 박스 (−Y 외측)
    parts.append(Part(bx(-290, -190, -300, -yb - 2, 25, 95), "rot_io_box", "cabinet", mass=1.2, ko="회전부 I/O 박스",
                      spec="CAN I/O, 모터 드라이버 2, 립 서보 버스, 변위센서·센서 단자", src="구매/조립"))
    # 카메라 거치대 (−Y 외측): 4080 마스트(80=Y) + 4040 수평암 + 3030 니브레이스 + 전후 3030 삼각 브레이스(바닥 밀착 + 클레비스·거셋 체결)
    MT = CM["mount"]
    mx, my = CM["mast_x"], CM["mast_y"]
    pw, pd = PROF[MT["post"]]["w"], PROF[MT["post"]]["h"]          # X 40 / Y 80
    ah = PROF[MT["arm"]]["h"]
    zp0, za = z1 + 10, R.ARM_Z0 + ah / 2                            # 마스트·브레이스 지지 선반 윗면(93), 수평암 중심선(778)
    ztop = R.ARM_Z0 + ah
    y_in = my + pd / 2                                              # 마스트 안쪽 면 (-275)
    yk = my + MT["knee"]                                            # 브레이스 상단 절점 (수평암 중간)
    cb = CAM["body"]
    post_env = bx(mx - pw / 2, mx + pw / 2, my - pd / 2, y_in, zp0, ztop)
    arm_env = bx(mx - ah / 2, mx + ah / 2, y_in, 20, R.ARM_Z0, ztop)
    r_fasteners = []

    # 1) 마스트 베이스 브래킷: 베이스판 하부 랩 플랜지(Z 65..74.9) + 외측 선반(Z 65..93) + 양측 삼각 보강리브 + 4면 4080 클램핑 소켓
    m_sock, m_sbolts = tslot_socket(
        (mx, my, zp0), (mx, my, ztop), MT["post"], 0.0, 38.0, wall=6.0, gap=0.2,
        bolt_s=(20.0,), bolt_sides=("+x", "-x", "-y"), bolt_d=8.0,
    )
    m_base = (bx(mx - 50, mx + 50, my - pd / 2 - 8, -yb - 0.1, z0 - 10, zp0)
              + bx(mx - 50, mx + 50, -yb - 2.0, -yb + 28.0, z0 - 10, z0 - 0.1)
              + m_sock)
    m_rib_pts = [(-yb - 0.2, zp0), (-yb - 0.2, zp0 + 52), (-yb - 12.0, zp0 + 52), (my - pd / 2 - 6, zp0 + 8), (my - pd / 2 - 6, zp0)]
    m_base = m_base + plate_yz(m_rib_pts, mx - 50, mx - 42) + plate_yz(m_rib_pts, mx + 42, mx + 50)
    parts.append(Part(m_base, "mast_base_bracket", "steel", "steel",
                      ko="마스트 베이스 브래킷", spec="SS400 t18 하부 랩 플랜지 + 양측 삼각 거셋 리브 + 4면 클램핑 소켓(H38), M8×6"))
    for bx_m in (mx - 34, mx, mx + 34):
        r_fasteners.append(shcs(bx_m, -yb + 14.0, z1, "+Z", d=8))
    r_fasteners.extend(m_sbolts)

    post, Lp = tslot((mx, my, zp0), (mx, my, ztop), MT["post"])
    parts.append(Part(post, f"camera_mast_{MT['post']}", "alu", mass=prof_kg(MT["post"], Lp), ko="카메라 마스트",
                      spec=f"알루미늄 프로파일 {MT['post']} (80=좌우) L{Lp:.0f}", src="구매(재단)"))
    arm, La = tslot((mx, y_in, za), (mx, 20, za), MT["arm"])
    parts.append(Part(arm, f"camera_arm_{MT['arm']}", "alu", mass=prof_kg(MT["arm"], La), ko="카메라 수평암",
                      spec=f"알루미늄 프로파일 {MT['arm']} L{La:.0f}", src="구매(재단)"))

    # 2) 45° 니브레이스 (양단 4면 클램핑 소켓 + 마이터 밀착 + 양면 코너 거셋 플레이트)
    p_kn0, p_kn1 = Vector(mx, my, za - MT["knee"]), Vector(mx, yk, za)
    u_kn = (p_kn1 - p_kn0).normalized()
    p_kns, p_kne = tuple(p_kn0 - 35.0 * u_kn), tuple(p_kn1 + 35.0 * u_kn)
    kn, Lk = tslot(p_kns, p_kne, MT["brace"])
    kn = (kn
          - bx(mx - 30, mx + 30, my - 60, y_in, za - MT["knee"] - 60, ztop + 20)
          - bx(mx - 30, mx + 30, y_in - 10, 40, R.ARM_Z0, ztop + 30))
    parts.append(Part(kn, "camera_knee_brace", "alu", mass=prof_kg(MT["brace"], Lk), ko="수평암 니브레이스",
                      spec=f"알루미늄 프로파일 {MT['brace']} L{Lk:.0f}, 양단 45° 밀착 마이터 + 4면 클램핑 소켓", src="구매(재단)"))
    kn_clear = extrude(Plane(origin=Vector(*p_kns), x_dir=Vector(1, 0, 0), z_dir=u_kn) * Rectangle(30.4, 30.4),
                       amount=(Vector(*p_kne) - Vector(*p_kns)).length)
    ks0, kb0 = tslot_socket(p_kns, p_kne, MT["brace"], 76.0, 132.0, wall=5.0, gap=0.2, bolt_s=(120.0,), bolt_sides=("+x", "-x"), bolt_d=6.0)
    ks1, kb1 = tslot_socket(p_kns, p_kne, MT["brace"], 152.0, 208.0, wall=5.0, gap=0.2, bolt_s=(164.0,), bolt_sides=("+x", "-x"), bolt_d=6.0)
    ks0_fl = bx(mx - 20.2, mx + 20.2, y_in, y_in + 5.0, 645.0, 705.0) - kn_clear
    ks1_fl = bx(mx - 20.2, mx + 20.2, -230.0, -168.0, R.ARM_Z0 - 5.0, R.ARM_Z0 - 0.1) - kn_clear
    ks0 = (ks0 - post_env) + ks0_fl
    ks1 = (ks1 - arm_env) + ks1_fl
    parts.append(Part(ks0, "knee_brace_socket_low", "steel", "al", ko="니브레이스 하부 클램핑 소켓", spec="A6061-T6 4면 소켓 + 마스트 M6·브레이스 M6"))
    parts.append(Part(ks1, "knee_brace_socket_high", "steel", "al", ko="니브레이스 상부 클램핑 소켓", spec="A6061-T6 4면 소켓 + 수평암 M6·브레이스 M6"))
    r_fasteners.extend(kb0 + kb1)
    r_fasteners.append(shcs(mx, y_in + 5.0, 654.0, "+Y", d=6))
    r_fasteners.append(shcs(mx, -175.0, R.ARM_Z0 - 5.0, "-Z", d=6))

    kn_gus_pts = [(my - 15, ztop), (my - 15, R.ARM_Z0 - 38), (y_in, R.ARM_Z0 - 38), (y_in + 38, R.ARM_Z0), (y_in + 38, ztop)]
    kn_gus = plate_yz(kn_gus_pts, mx - pw / 2 - 5.1, mx - pw / 2 - 0.1) + plate_yz(kn_gus_pts, mx + pw / 2 + 0.1, mx + pw / 2 + 5.1)
    parts.append(Part(kn_gus, "camera_mast_arm_gusset", "steel", "steel",
                      ko="마스트-수평암 양면 코너 거셋", spec="SS400 t5 양면 5각형 거셋, M8 T너트 체결"))
    for sx_g in (-1, 1):
        xf_g = mx + sx_g * (pw / 2 + 5.1)
        nd_g = "+X" if sx_g > 0 else "-X"
        for gy_g, gz_g in ((my + 20, ztop - 20), (y_in - 15, ztop - 20), (y_in - 15, R.ARM_Z0 - 20), (y_in + 18, ztop - 20)):
            r_fasteners.append(shcs(xf_g, gy_g, gz_g, nd_g, d=8))

    # 3) 전후 삼각 대각 브레이스: 상부 3D 클램핑 소켓 일체형 노드 블록 + 하부 3D 경사 4면 클램핑 소켓 발 브래킷
    yn = yk + MT["node_dy"]
    node = (bx(mx - 35, mx + 35, yn - 22, yn + 22, R.ARM_Z0 - 26, R.ARM_Z0 - 0.1)
            + bx(mx - pw / 2 - 5.1, mx - pw / 2 - 0.1, yn - 22, yn + 22, R.ARM_Z0 - 26, ztop - 4)
            + bx(mx + pw / 2 + 0.1, mx + pw / 2 + 5.1, yn - 22, yn + 22, R.ARM_Z0 - 26, ztop - 4))
    for sx_g in (-1, 1):
        for ny_b in (yn - 12, yn + 12):
            r_fasteners.append(shcs(mx + sx_g * (pw / 2 + 5.1), ny_b, za, "+X" if sx_g > 0 else "-X", d=8))

    for xf, tg in zip(MT["brace_foot_x"], ("f", "r")):
        xe = mx + (35 if xf > mx else -35)
        p_bot_v = Vector(xf, my, zp0 + 15)
        p_top_v = Vector(xe, yn, R.ARM_Z0 - 13)
        u_br = (p_top_v - p_bot_v).normalized()
        p_s_v, p_e_v = p_bot_v - 45.0 * u_br, p_top_v + 45.0 * u_br
        L_ext = (p_e_v - p_s_v).length
        br, Lb = tslot(tuple(p_s_v), tuple(p_e_v), MT["brace"])
        top_x_cut = bx(mx - 80, xe, yn - 75, yn + 75, R.ARM_Z0 - 85, ztop + 30) if xf > mx else bx(xe, mx + 80, yn - 75, yn + 75, R.ARM_Z0 - 85, ztop + 30)
        br = (br
              - post_env
              - arm_env
              - bx(xf - 85, xf + 85, my - 75, -yb + 30, z0 - 40, zp0)
              - top_x_cut
              - bx(mx - 90, mx + 90, yn - 75, yn + 75, R.ARM_Z0 - 0.1, ztop + 40))
        parts.append(Part(br, f"camera_brace_{tg}", "alu", mass=prof_kg(MT["brace"], Lb),
                          ko="마스트 전후 삼각 대각 브레이스(→ 수평암)",
                          spec=f"알루미늄 프로파일 {MT['brace']} L{Lb:.0f}, 상·하 3D 마이터 밀착 + 4면 경사 소켓 체결", src="구매(재단)"))

        # 상부 3D 소켓을 node 블록에 일체화 + 수직 T슬롯 볼트 필터링
        sock_top, b_top = tslot_socket(
            tuple(p_s_v), tuple(p_e_v), MT["brace"], s_start=L_ext - 88.0, s_end=L_ext - 15.0,
            wall=6.0, gap=0.2, bolt_s=(L_ext - 74.0,), bolt_sides=("+x", "-x", "+y", "-y"), bolt_d=6.0,
        )
        sock_top = sock_top - post_env - arm_env - bx(mx - 90, mx + 90, yn - 75, yn + 75, R.ARM_Z0 - 0.1, ztop + 40)
        node = node + sock_top
        for blt in b_top:
            bc = blt.bounding_box().center()
            if not (mx - 36 <= bc.X <= mx + 36 and yn - 23 <= bc.Y <= yn + 23 and R.ARM_Z0 - 27 <= bc.Z <= ztop + 2) and bc.Z < R.ARM_Z0 - 5.0:
                r_fasteners.append(blt)

        # 하부 3D 경사 4면 클램핑 소켓 발 브래킷 (L선반 + 하부 랩 플랜지 + 경사 4면 소켓)
        sock_bot, b_bot = tslot_socket(
            tuple(p_s_v), tuple(p_e_v), MT["brace"], s_start=5.0, s_end=84.0,
            wall=6.0, gap=0.2, bolt_s=(52.0, 72.0), bolt_sides=("+x", "-x", "+y", "-y"), bolt_d=6.0,
        )
        sock_bot = sock_bot - bx(xf - 95, xf + 95, -400, -yb + 40, z0 - 40, zp0) - bx(xf - 95, xf + 95, -yb - 0.1, 0, z0 - 40, zp0 + 90)
        fx0, fx1 = (xf - 32, xf + 32) if xf > mx else (-183, -125)
        foot = (bx(fx0, fx1, -348.0, -yb - 0.1, z0 - 10, zp0)
                + bx(fx0, fx1, -yb - 2.0, -yb + 26.0, z0 - 10, z0 - 0.1)
                + sock_bot)
        parts.append(Part(foot, f"brace_foot_{tg}", "steel", "steel", ko="삼각 브레이스 하부 3D 소켓 발 브래킷",
                          spec="SS400 일체형 하부 랩 플랜지·t18 선반 + 3D 경사 4면 클램핑 소켓, 베이스판 M8×2 + 브레이스 M6"))
        for fx_b in (xf - 16, xf + 16):
            r_fasteners.append(shcs(fx_b, -yb + 13.0, z1, "+Z", d=8))
        for blt in b_bot:
            bc = blt.bounding_box().center()
            if bc.X > -189.0 and bc.Y < -261.0 and bc.Z > zp0 + 6.0:
                r_fasteners.append(blt)

    parts.append(Part(node, "brace_node_block", "steel", "al", ko="삼각 브레이스 상부 3D 소켓 클램프 블록",
                      spec="A6061-T6 70×44×26 + 수평암 양면 클램프 + 좌우 브레이스 3D 4면 소켓 일체형, M8×4 + M6"))

    # 4) 전방 20° 틸트 다중 부품 카메라 거치 브래킷 (수평암 새들 클램프 + 20° 틸트 요크·백플레이트)
    cxm, _, czm = R.CAM_CENTER
    loc = Pos(cxm, 0, czm) * Rot(0, CM["pitch_deg"] - 90, 0) * Rot(0, 0, 90)
    z_cam_top = math.ceil(R.CAM_BODY_TOP) + 2
    r_saddle = (bx(cxm - 26, cxm + 26, -46, 20, R.ARM_Z0 - 4.5, R.ARM_Z0 - 0.1)
                + bx(cxm - 25.1, cxm - 20.1, -46, 20, R.ARM_Z0 - 4.5, ztop - 4.0)
                + bx(cxm + 20.1, cxm + 25.1, -46, 20, R.ARM_Z0 - 4.5, ztop - 4.0))
    for sy_c in (-1, 1):
        r_saddle = r_saddle + bx(cxm - 16, cxm + 16, *sorted((sy_c * 22.0, sy_c * 28.0)), z_cam_top + 0.5, R.ARM_Z0 - 4.5)
        r_fasteners.append(shcs(cxm, sy_c * 28.0, z_cam_top + 3.2, "+Y" if sy_c > 0 else "-Y", d=5))
    for sx_c in (-1, 1):
        for sy_b in (-30, 6):
            r_fasteners.append(shcs(cxm + sx_c * 25.1, sy_b, za, "+X" if sx_c > 0 else "-X", d=8))
    r_cradle = (bx(cxm - 18, cxm + 14, -21.8, 21.8, z_cam_top + 0.5, R.ARM_Z0 - 4.9)
                + loc * (Pos(0, 0, cb[2] / 2 + 2.5) * Box(cb[0] + 4, cb[1] + 2, 4.6)
                         + Pos(0, -8.0, cb[2] / 2 + 7.0) * Box(43.6, 12.0, 9.0)))
    r_cradle = r_cradle - bx(cxm - 40, cxm + 40, -35, 35, R.ARM_Z0 - 4.8, ztop + 10)
    parts += [
        Part(r_saddle, "camera_arm_saddle", "steel", "al",
             ko="카메라 수평암 새들 클램프", spec="A6061-T6 4040 T슬롯 양면 클램프 M8×4 + 피벗 요크"),
        Part(r_cradle, "camera_bracket", "alu", "al",
             ko="카메라 20° 틸트 크래들 브래킷", spec=f"A6061-T6, 전방 {CM['pitch_deg']}° 틸트 백플레이트 + M6 피벗 잠금"),
        Part(loc * rgbd_body(), "rgbd_camera", "black", mass=CAM["mass"], ko="RGB-D 카메라(전방 틸트)", spec=CM["type"], src="구매"),
        Part(Compound(children=r_fasteners), "camera_mount_fasteners", "dark_steel", "steel",
             ko="식당용 카메라 거치대·삼각 브레이스 체결 볼트 세트", spec="SCM435 흑착색 렌치볼트(M8/M6) + 평와셔·T너트", src="구매"),
    ]
    for x, r in CAM_LENSES:
        parts.append(Part(loc * (Pos(x, 0, -cb[2] / 2 + 0.25) * Cylinder(r, 1.5)), f"camera_lens_{x:+d}", "lens", mass=0,
                          ko="카메라 렌즈창(표시)", spec="—", src="구매"))
    for (seg, col, tag) in status_tower(mx, my, ztop):
        parts.append(Part(seg, f"status_light_{tag}", col, mass=0.05, ko="상태 표시등(3색 적층)",
                          spec="24V LED 3색 + 부저 (서빙 도착 알림음)", src="구매"))
    return parts


# ============================================================ 슬라이드 덱 (익스텐션으로 +X 이동)
def g_r_deck():
    x0, x1 = DK["x"]
    zd0, zd1 = R.Z_DECK0, R.Z_DECK1
    yw = BP["y"]
    parts = [Part(bx(x0, x1, -yw, yw, zd0, zd1), "slide_deck_plate", "deckc", "al", ko="슬라이드 덱판", spec=DK["spec"])]
    sw = DK["strip_w"]
    for yc in (-DK["strip_y"][1], -DK["strip_y"][0], DK["strip_y"][0], DK["strip_y"][1]):
        parts.append(Part(bx(x0 + 5, x1, yc - sw / 2, yc + sw / 2, zd1, R.SERVE_REL), f"uhmw_strip_{yc:+d}", "uhmw", "pu",
                          ko="UHMW 슬라이드 스트립", spec=f"UHMW-PE t{DK['strip_t']} 폭{sw}, 식품접촉 등급"))
    n0, n1 = DK["nose_x"]
    parts.append(Part(bx(n0, n1, -240, 240, zd0, R.SERVE_REL), "nose_bar", "uhmw", "pu", ko="노즈바", spec="UHMW-PE, 상면 R3"))
    # 익스텐션 LM 블록 (HIWIN MGN15H 상세 본체 + 녹색 순환 엔드캡)
    ext_caps = []
    for s, t in ((1, "L"), (-1, "R")):
        y = s * ER["y"]
        for bxp in ER["block_x"]:
            blk_body, blk_cap = mgn_block_x(bxp, y, R.Z_BASE1, ER["rail_w"], ER["rail_h"], ER["block_len"], ER["block_w"], zd0 - 0.1)
            parts.append(Part(blk_body, f"ext_block_{t}_{bxp}", "steel", mass=0.15, ko="익스텐션 LM 블록", spec=ER["type"] + " 블록(본체)", src="구매"))
            ext_caps.extend(blk_cap.solids())
    parts.append(Part(Compound(children=ext_caps), "ext_block_endcaps", "hiwin_green", mass=0.08,
                      ko="익스텐션 LM 블록 순환 엔드캡·씰", spec="HIWIN MGN15H 엔드캡 세트", src="구매"))
    # 벨트 클램프 (한쪽 스트랜드를 잡음)
    yb_ = EX["belt_y"]
    rp = EX["pulley_pd"] / 2
    ys = yb_ - rp - 1.5
    for a, b in ((ys - 4.5, ys - 1.7), (ys + 1.7, ys + 4.5)):
        parts.append(Part(bx(-240, -220, a, b, R.Z_BASE1 + 3, zd0), f"ext_belt_clamp_{'o' if a < ys else 'i'}", "steel", "steel",
                          ko="익스텐션 벨트 클램프", spec="S45C, 덱 하면 체결"))
    # 측면 가이드
    gi, gt, gh = GD["y_in"], GD["t"], GD["h"]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(bx(GD["x"][0], GD["x"][1], *yr(s, gi, gi + gt), zd1, R.SERVE_REL + gh), f"tray_side_guide_{t}", "alu", "al",
                          ko="트레이 측면 가이드", spec=f"A6061 t{gt} H{gh}, 양끝 R 모따기, UHMW 라이너"))
    # 푸셔 리니어 모듈 (+Y, 모터 폴딩) / 보조 레일 (−Y)
    hx0, hx1 = PU["housing_x"]
    hy0, hy1 = PU["housing_y"]
    parts.append(Part(bx(hx0, hx1, hy0, hy1, zd1, zd1 + PU["housing_h"]), "pusher_linear_module", "alu", mass=2.1,
                      ko="푸셔 리니어 모듈(벨트 구동)", spec=PU["module"], src="구매"))
    parts.append(Part(bx(hx0, hx0 + 60, yw + 2, 300, zd1 - 60, zd1), "pusher_motor_folded", "black", mass=0.6, ko="푸셔 모터(폴딩, 덱 측면 아래)",
                      spec=PU["motor"], src="구매"))
    p_rail, p_rbolts = mgn_rail_x(-295, 235, -250.0, zd1, 9.0, 6.5, pitch=40.0, cb_r=2.2, cb_d=2.3, hole_r=1.3)
    parts.append(Part(p_rail, "pusher_passive_rail", "steel", "steel", ko="푸셔 보조 레일(−Y)",
                      spec=PU["passive_rail"] + " L530 (M3 카운터보어)", src="구매"))
    parts.append(Part(p_rbolts, "pusher_passive_rail_bolts", "dark_steel", "steel",
                      ko="푸셔 보조 레일 체결볼트", spec="SCM435 M3 렌치볼트", src="구매"))
    # 플립 립 베어링 + 서보 (−Y 외측) + 레이저 변위센서 2
    for a, b, t in ((234, 240, "L"), (-240, -234, "R")):
        brg = bx(n1, n1 + 10, a, b, zd0, R.LIP_Z + 6) - cy(R.LIP_X, R.LIP_Z, 3.2, a - 1, b + 1)
        parts.append(Part(brg, f"lip_bearing_{t}", "steel", "steel", ko="립 축 베어링 블록", spec="플랜지 부시 Ø6"))
    ly0, ly1 = LP["shaft_y"]
    parts.append(Part(bx(251, 279.5, ly0 - 34, ly0, R.LIP_Z - 11.5, R.LIP_Z + 35), "lip_servo", "black", mass=0.082,
                      ko="립 서보", spec=LP["servo"], src="구매"))
    parts.append(Part(bx(250, 280, ly0, -yw, zd0 - 8, zd1) - cy(R.LIP_X, R.LIP_Z, 3.5, ly0 - 1, -yw + 1), "lip_servo_bracket", "steel", "steel",
                      ko="립 서보 브래킷", spec="SS400 t2, 축 관통 Ø7"))
    TS = R.SV["table_sensor"]
    parts.append(Part(bx(255, 280, ly0 - 34 - 22, ly0 - 34 - 2, zd1, zd1 + 44), "table_sensor_R", "green", mass=0.06,
                      ko="테이블 변위센서(−Y)", spec=TS["model"] + " — " + TS["mount"], src="구매"))
    parts.append(Part(bx(255, 280, hy1 + 2, hy1 + 22, zd1, zd1 + 44), "table_sensor_L", "green", mass=0.06,
                      ko="테이블 변위센서(+Y)", spec=TS["model"] + " — " + TS["mount"], src="구매"))
    return parts


# ============================================================ 푸셔 (덱 위 +X 이동, 원점 = 캐리지 중심 xc)
def g_r_pusher():
    hy0, hy1 = PU["housing_y"]
    zt = R.Z_DECK1 + PU["housing_h"]
    fo, fw = PU["fence_offset"], PU["fence_half_w"]
    f0, f1 = (R.SERVE_REL + z for z in PU["fence_z_above_serve"])     # 트레이면 기준 (선회베어링 높이 변경에 자동 추종)
    b0, b1 = (R.SERVE_REL + z for z in PU["beam_z_above_serve"])
    cl = PU["carriage_len"] / 2
    blk, blk_cap = mgn_block_x(0.0, -250.0, R.Z_DECK1, 9.0, 6.5, 39.9, 20.0, R.Z_DECK1 + 10.0, end_len=4.2, seal_len=1.0)
    return [
        Part(bx(-cl, cl, hy0, hy1, zt, zt + 8), "pusher_carriage", "steel", mass=0.35, ko="리니어 모듈 캐리지", spec="(모듈 세트)", src="구매"),
        Part(bx(-cl, fo, hy0, hy1, b0, b1), "pusher_arm_L", "fence", "al", ko="푸셔 암(+Y)", spec="A6061 t12"),
        Part(bx(fo - 20, fo, -258, hy0, b0, b1), "pusher_front_bar", "fence", "al", ko="푸셔 전면 바", spec="A6061 t12 × 20"),
        Part(bx(fo - 12, fo - 4, -fw, fw, f0, f1), "pusher_fence", "fence", "al", ko="푸셔 펜스", spec="A6061 t8"),
        Part(bx(fo - 4, fo, -fw, fw, f0, f1), "pusher_fence_pad", "pu", "pu", ko="펜스 우레탄 패드", spec="우레탄 Hs70 t4 (트레이 테 접촉)"),
        Part(blk, "pusher_passive_block", "steel", mass=0.024, ko="보조 레일 블록", spec="HIWIN MGN9H 블록(본체)", src="구매"),
        Part(blk_cap, "pusher_passive_endcaps", "hiwin_green", mass=0.006, ko="보조 레일 블록 엔드캡", spec="HIWIN MGN9H 엔드캡", src="구매"),
        Part(bx(-15, 15, -258, -242, R.Z_DECK1 + 10.1, b0), "pusher_post_R", "fence", "al", ko="푸셔 포스트(−Y)", spec="A6061"),
        Part(bx(-15, fo - 20, -258, -242, b0, b1), "pusher_arm_R", "fence", "al", ko="푸셔 암(−Y)", spec="A6061 t12"),
    ]


# ============================================================ 플립 립 (원점 = 힌지축, 세움 = 로컬 +Z, 눕힘 = Y축 +90°)
def g_r_lip():
    ly0, ly1 = LP["shaft_y"]
    hw = LP["half_w"]
    return [Part(cy(0, 0, 3, ly0, ly1), "lip_shaft", "steel", "steel", ko="립 축", spec="Ø6 SUS303"),
            Part(bx(-1, -1 + LP["t"], -hw, hw, 3, LP["len"]), "lip_plate", "lip", "al", ko="플립 립(리테이너/브리지)",
                 spec=f"A5052 t{LP['t']} × {LP['len'] - 3} × {2 * hw}, 상면 논슬립")]


def tray_parts(E, phi, theta):
    """주행 자세의 트레이 + 음식 포락 (덱 좌표)."""
    L, W, h, wt = TR["length_x"], TR["width_y"], TR["rim_h"], TR["wall_t"]
    f = R.TRAY_FRONT_CARRY
    loc = Pos(0, 0, G.lift_top_z(theta)) * Rot(0, 0, phi) * Pos(E, 0, 0)
    z0 = R.SERVE_REL
    tray = bx(f - L, f, -W / 2, W / 2, z0, z0 + h) - bx(f - L + wt, f - wt, -W / 2 + wt, W / 2 - wt, z0 + 4, z0 + h + 1)
    food = bx(f - L + wt + 8, f - wt - 8, -W / 2 + wt + 8, W / 2 - wt - 8, z0 + 4, z0 + TR["food_h_max"] + 4)
    return [Part(loc * tray, "serving_tray_460x360", "tray", mass=TR["tray_mass"], ko="서빙 트레이", src="—"),
            Part(loc * food, "food_envelope_250", "food", mass=TR["max_mass"] - TR["tray_mass"], ko="음식 포락(최대)", src="—")]


LIFT_GROUPS = ("rover_body", "wheel", "lift_fixed", "slider", "armA", "armB", "top_fixed")
GROUPS = OrderedDict([(k, B.GROUPS[k]) for k in LIFT_GROUPS] + [("r_rot", g_r_rot), ("r_deck", g_r_deck), ("r_pusher", g_r_pusher),
                                                                ("r_lip", g_r_lip)])


def placements(theta, phi=0.0, E=0.0, xc=R.XC_CARRY, lip_down=False):
    base = [p for p in B.placements(theta, phi) if p[0] in LIFT_GROUPS]
    rotL = Pos(0, 0, G.lift_top_z(theta)) * Rot(0, 0, phi)
    base += [("r_rot", "r_rot", rotL), ("r_deck", "r_deck", rotL * Pos(E, 0, 0)), ("r_pusher", "r_pusher", rotL * Pos(E + xc, 0, 0)),
             ("r_lip", "r_lip", rotL * Pos(E + R.LIP_X, 0, R.LIP_Z) * Rot(0, 90 if lip_down else 0, 0))]
    return base


def world_parts(lib, theta, phi=0.0, E=0.0, xc=R.XC_CARRY, lip_down=False, tray=True):
    out = []
    for grp, inst, loc in placements(theta, phi, E, xc, lip_down):
        for p in lib[grp]:
            out.append((grp, inst, p, loc * p.shape))
    if tray:
        for p in tray_parts(E, phi, theta):
            out.append(("payload", "payload", p, p.shape))
    cv = B.bellows_part(theta)
    out.append(("cover", "cover", cv, cv.shape))
    return out


def main():
    t0 = time.time()
    (OUT / "modules").mkdir(parents=True, exist_ok=True)
    lib = OrderedDict((k, fn()) for k, fn in GROUPS.items())
    rep = {"revision": G.P["serving"]["revision"], "note": "공통 그룹(ROVER-X·리프트·회전 고정측)은 공장용과 동일 형상",
           "groups": {k: len(v) for k, v in lib.items()}, "configs": {}}
    rep["invalid_solids"] = [f"{g}/{p.label}" for g, ps in lib.items() for p in ps if not (p.shape.is_valid and p.shape.volume > 0)]
    rigid = set()
    for name, th in (("lowered", G.TH0), ("raised", G.TH1)):
        items = world_parts(lib, th)
        comp = B.to_compound(items, f"ROVERX_serving_AMR_{name}")
        export_step(comp, str(OUT / f"assembly_{name}.step"))
        hits, nb = B.interferences(items, rigid_pairs_done=rigid)
        bb = comp.bounding_box()
        strip = [s for g, i, p, s in items if p.label.startswith("uhmw_strip")][0]
        sz = strip.bounding_box().max.Z
        rep["configs"][name] = {"theta_deg": th, "serve_z_cad": round(sz, 2), "serve_z_geom": round(R.serve_z(th), 2),
                                "serve_matches": abs(sz - R.serve_z(th)) < 0.5, "solids": len(items), "boolean_checks": nb,
                                "bbox_z": [round(bb.min.Z), round(bb.max.Z)], "interference": hits}
        print(name, "solids", len(items), "checks", nb, "hits", hits, f"{time.time() - t0:.0f}s")
    # 서빙 동작 상태 (익스텐션 E, 푸셔 xc, 립) — 인터록상 가능한 조합
    states = [("주행(트레이 고정)", 0, R.XC_CARRY, False, True), ("적재 대기(펜스 후퇴)", 0, R.XC_HOME, False, False),
              ("측면 서빙 밀기 끝", R.ext_for_table(G.RV["body_width"] / 2 + R.SE["side_clear"]), R.XC_MAX, True, False),
              ("정면 서빙 밀기 끝(최대)", EX["stroke"], R.XC_MAX, True, False), ("익스텐션 최대·펜스 복귀", EX["stroke"], R.XC_HOME, True, False)]
    thetas = [G.TH0 + i * 4 for i in range(int((G.TH1 - G.TH0) / 4) + 1)] + [G.TH1]
    cases = [(th, 0, states[0]) for th in thetas]
    cases += [(th, ph, st) for th in (G.TH0, G.TH1) for ph in (0, 90, 180) for st in states[1:]]
    cases += [(th, ph, states[0]) for th in (G.TH0, G.TH1) for ph in (45, 90, 180)]
    sweep = []
    for th, ph, st in cases:
        nm, E, xc, lip, tray = st
        items = world_parts(lib, th, ph, E, xc, lip, tray)
        hits, nb = B.interferences(items, rigid_pairs_done=set(rigid))
        sweep.append({"theta": th, "rot": ph, "state": nm, "E": round(E, 1), "xc": xc, "checks": nb, "hits": hits})
    rep["sweep"] = {"cases": len(sweep), "total_hits": sum(len(s["hits"]) for s in sweep), "hits": [s for s in sweep if s["hits"]],
                    "states": [s[0] for s in states]}
    print("sweep cases", len(sweep), "hits", rep["sweep"]["total_hits"], f"{time.time() - t0:.0f}s")
    for s in rep["sweep"]["hits"][:6]:
        print("  ", s["theta"], s["rot"], s["state"], s["hits"][:4])
    for g in ("r_rot", "r_deck", "r_pusher", "r_lip"):
        comp = Compound(children=[B.labeled(p.shape, p.label, p.color) for p in lib[g]], label=g)
        export_step(comp, str(OUT / "modules" / f"{g}.step"))
        export_gltf(comp, str(WEBM / f"{g}.glb"), binary=True, linear_deflection=0.25, angular_deflection=0.3)
    groups, rows = B.mass_budget(lib)
    cv = B.bellows_part(G.TH0)
    groups["cover"] = {"mass": cv.mass, "cg_local": [0, 0, 0], "Izz_kgm2": 0}
    groups["wheel"]["count"] = 4
    mb = {"revision": rep["revision"], "frames": {"r_rot": "리프트 상판 윗면(회전)", "r_deck": "r_rot + (E,0,0)", "r_pusher": "r_deck + (xc,0,0)",
                                                    "r_lip": "힌지축"}, "groups": groups, "parts": rows}
    (ROOT / "docs" / "mass_budget_restaurant.json").write_text(json.dumps(mb, ensure_ascii=False, indent=1), encoding="utf-8")
    rep["upper_mass_kg"] = round(sum(v["mass"] * v.get("count", 1) for k, v in groups.items() if k not in ("rover_body", "wheel")), 1)
    rep["glb_kb"] = {g: round((WEBM / f"{g}.glb").stat().st_size / 1024) for g in ("r_rot", "r_deck", "r_pusher", "r_lip")}
    rep["elapsed_s"] = round(time.time() - t0)
    (OUT / "validation.json").write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: rep[k] for k in ("invalid_solids", "upper_mass_kg", "glb_kb", "elapsed_s")}, ensure_ascii=False))
    for k, v in groups.items():
        print(f"  {k:11s} {v['mass']:7.2f} kg  cg {v['cg_local']}  Izz {v['Izz_kgm2']}")
    runpy.run_path(str(Path(__file__).resolve().parent / "calc_restaurant.py"), run_name="calc_from_cad")


if __name__ == "__main__":
    main()
