"""ROVER-X 중앙 1축 리니어 액추에이터 + 4코너 2단 LM 가이드 AMR — 최적화 컨셉 CAD (build123d).

설계 핵심:
  1. 중앙 1축 볼스크류 액추에이터(+64, 0): 슬립링(r≤43)·선회베어링 내륜(r≥85)·회전 서보(Y -132..-70)를 모두 피해
     선회베어링 중공 보어 사이 환형 공간으로 스크류 상단이 진입하고, 하부 직교 베벨·유성 감속기(1:5) + 수평 750W 서보가 구동.
  2. 중계 H-프레임(1단, +s/2 이동): 볼너트 추력을 받아 4코너 2단 마스트를 상승시키며, 하부 리프트 서보(Z≤495.5)와
     상부 회전 서보(Z≥541) 사이(Z0 502..518)를 간섭 없이 통과.
  3. 4코너 2단 마스트형 LM 가이드(HIWIN HGR15 ×8 + HGH15CA ×16 + 2:1 마스트 롤러 ×4):
     전도 모멘트와 수평 전단력을 4모서리 예압 볼 LM 가이드가 전담하고 중앙 스크류는 순수 수직 추력만 담당.

산출물:
  - cad-output/linear_central/assembly_lowered.step / assembly_raised.step
  - cad-output/linear_central/modules/lm_lift_fixed.step, lm_stage1.step, lm_top_fixed.step
  - web/models/lm_lift_fixed.glb, lm_stage1.glb, lm_top_fixed.glb
  - cad-output/linear_central/validation.json
  - docs/mass_budget_linear_central.json → calc_linear_central.py 자동 실행
  - bom/bom_detail_linear_central.csv
"""
import csv
import json
import math
import runpy
import sys
import time
from collections import OrderedDict
from pathlib import Path

from build123d import Axis, Box, Compound, Pos, Rot, chamfer, export_gltf, export_step

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_cad as B  # noqa: E402
import geom as G  # noqa: E402
import geom_lm as M  # noqa: E402
from build_cad import Part, bx, cx, cy, cz, gear_z, ring_z, servo_x  # noqa: E402

ROOT, P = M.ROOT, M.P
RV, LM, RT, CV, PL = M.RV, M.LM, M.RT, M.CV, M.PL
OUT = ROOT / "cad-output" / "linear_central"
WEBM = ROOT / "web" / "models"

B.COL.update({
    "anodized": (0.28, 0.34, 0.42),
    "lm_rail": (0.78, 0.81, 0.85),
    "lm_block": (0.18, 0.48, 0.32),
})


def corner_iter():
    for sx in (1, -1):
        for sy in (1, -1):
            tag = f"{'F' if sx > 0 else 'R'}{'L' if sy > 0 else 'R'}"
            yield sx, sy, tag


# ============================================================ 그룹 1: 고정부 (베이스판 + 중앙 1축 액추에이터 + 4코너 0단 LM 포스트)
def g_lm_lift_fixed():
    bl, bw, bt = LM["base_plate"]
    z0, z1 = RV["deck_z"], M.Z_BASE_TOP
    base = bx(-bl / 2, bl / 2, -bw / 2, bw / 2, z0, z1)
    for hx in (-340, 0, 340):
        for hy in (-235, 235):
            base = base - cz(hx, hy, 4.5, z0 - 1, z1 + 1)
    parts = [Part(base, "lm_base_plate", "plate", "al", ko="리프트 베이스판 (ROVER-X 어댑터 겸용)",
                  spec=f"A6061-T6 {bl}x{bw}x{bt}, M8 장공 6개")]

    # 중앙(+64, 0) 1축 볼스크류 리니어 액추에이터 구동부
    ax = M.ACT_X
    gb_body = chamfer(bx(ax - 36, 97, -36, 36, z1, M.Z_BEVEL_TOP).edges().filter_by(Axis.Z), 6)
    gb_flange = chamfer(bx(97, 105, -34, 34, z1, 490).edges().filter_by(Axis.X), 5)
    gb_neck = cx(0, 455.5, 29, 105, 145)
    parts += [
        Part(gb_body + gb_flange + gb_neck, "lm_bevel_gearbox_1to5", "steel", mass=2.8,
             ko="중앙 리프트 직교 베벨·유성 감속기(1:5)", spec=LM["gearhead"], src="구매"),
        Part(servo_x(145, 145 + LM["motor_len"], 0, 455.5, 80), "lm_servo_750W", "black", mass=3.3,
             ko="중앙 리프트 서보모터(750W)", spec=LM["motor"], src="구매"),
        Part(bx(260, 288, -24, 24, z1, 419.4), "lm_servo_foot", "steel", "steel", ko="서보 후단 지지 받침", spec="SS400"),
        Part(cz(ax, 0, LM["screw_d"] / 2, M.SCREW_Z[0], M.SCREW_Z[1]), "lm_ball_screw_D25", "steel", "steel",
             ko="중앙 리프팅 볼스크류(Ø25 리드10)", spec=LM["screw_spec"].split(" ×1")[0], src="구매"),
    ]

    # 4코너 고정 마스트 포스트 + 1단 LM 레일 (HIWIN HGR15)
    for sx, sy, tag in corner_iter():
        parts.append(Part(bx(*sorted((sx * 321, sx * 337)), *sorted((sy * 173, sy * 217)), z1, 672), f"lm_fixed_post_{tag}",
                          "anodized", "al", ko="코너 고정 가이드 포스트(0단)", spec="A6061-T6 경질아노다이징 16x44x257"))
        parts.append(Part(bx(*sorted((sx * 337, sx * 349)), *sorted((sy * 183, sy * 207)), z1, 465), f"lm_fixed_rib_{tag}",
                          "anodized", "al", ko="고정 포스트 보강 거셋", spec="A6061-T6 t12"))
        parts.append(Part(bx(*sorted((sx * 306, sx * 321)), *sorted((sy * 187.5, sy * 202.5)), 416, 670), f"lm_rail1_{tag}",
                          "lm_rail", "steel", ko="1단 LM 레일", spec="HIWIN HGR15R L254", src="구매"))

    parts += [
        Part(cz(215, -120, 6, z1, z1 + 30), "lm_limit_low", "black", mass=0.05, ko="리프트 하한 근접센서",
             spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(cz(235, -120, 6, z1, z1 + 30), "lm_limit_high", "black", mass=0.05, ko="리프트 상한 근접센서",
             spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(bx(-18, 18, 215, 240, z1, z1 + 25), "lm_cable_bracket", "steel", "steel",
             ko="수직 케이블 체인 하부 브래킷", spec="SS400 t5"),
    ]

    eb_z = RV["deck_z"] + 130
    parts += [
        Part(bx(-495, -399, -200, 200, RV["deck_z"], eb_z), "ebox_rear", "cabinet", mass=LM["ebox_rear_mass"], ko="후방 전장박스",
             spec="서보드라이브 2(리프트1+회전1), 안전릴레이, 단자대, 퓨즈 (IP54)", src="구매/조립"),
        Part(bx(399, 495, -200, 200, RV["deck_z"], eb_z), "ebox_front", "cabinet", mass=LM["ebox_front_mass"], ko="전방 전장박스",
             spec="상부 IPC, DC/DC 48→24V, I/O, 스위치 허브 (IP54)", src="구매/조립"),
    ]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(cz(-445, s * 150, 20, eb_z, eb_z + 30), f"estop_{t}", "red", mass=0.15,
                          ko="상부 비상정지 스위치", spec="Ø40 머시룸, 2NC (ROVER-X E-stop 루프 직렬)", src="구매"))
    return parts


# ============================================================ 그룹 2: 1단 중계 H-프레임 + 중간 마스트 (원점 = s=0 월드, 이동 +s/2)
def g_lm_stage1():
    ax = M.ACT_X
    rs = LM["screw_d"] / 2 + 0.3
    nut = ring_z(ax, 0, 24, rs, 457, 485) + ring_z(ax, 0, 31, rs, 485, 495)
    collar = ring_z(ax, 0, 31, 15.0, 495, 500)
    cross = bx(ax - 30, ax + 30, -139, 139, 500, 528) - cz(ax, 0, 15.0, 499, 529)
    parts = [
        Part(nut, "lm_ball_nut_D25", "steel", mass=0.65, ko="중앙 볼너트(플랜지형)", spec="BSST2510 볼너트", src="구매"),
        Part(collar, "lm_nut_collar", "steel", "steel", ko="볼너트 연결 하우징", spec="S45C Ø62"),
        Part(cross, "lm_hframe_cross", "plate", "al", ko="1단 H-프레임 중앙 크로스빔", spec="A6061-T6 60x278x28"),
    ]
    for sy, tg in ((1, "L"), (-1, "R")):
        parts.append(Part(bx(-303, 303, *sorted((sy * 139, sy * 167)), 500, 528), f"lm_hframe_side_{tg}", "plate", "al",
                          ko="1단 H-프레임 종방향 사이드빔", spec="A6061-T6 606x28x28"))

    for sx, sy, tag in corner_iter():
        parts.append(Part(bx(*sorted((sx * 289, sx * 303)), *sorted((sy * 167, sy * 217)), 418, 672), f"lm_mid_mast_{tag}",
                          "plate", "al", ko="1단 중간 마스트 플레이트", spec="A6061-T6 14x50x254"))
        blk1 = (bx(*sorted((sx * 303, sx * 319)), *sorted((sy * 178, sy * 212)), 418, 500)
                - bx(*sorted((sx * 305.5, sx * 322)), *sorted((sy * 187.0, sy * 203.0)), 417, 501))
        parts.append(Part(blk1, f"lm_block1_{tag}", "lm_block", mass=0.36,
                          ko="1단 LM 블록 세트(2개/열)", spec="HIWIN HGH15CA ×2", src="구매"))
        parts.append(Part(bx(*sorted((sx * 274, sx * 289)), *sorted((sy * 187.5, sy * 202.5)), 418, 671), f"lm_rail2_{tag}",
                          "lm_rail", "steel", ko="2단 LM 레일", spec="HIWIN HGR15R L253", src="구매"))
        parts.append(Part(cy(sx * 296, 658, 11, *sorted((sy * 151, sy * 165))), f"lm_sync_roller_{tag}",
                          "steel", mass=0.14, ko="2:1 마스트 승강 아이들 롤러", spec="Ø22 복열 베어링 롤러 + HTD5M 스트랩", src="구매"))
        parts.append(Part(cy(sx * 296, 658, 4, *sorted((sy * 165, sy * 167))), f"lm_roller_pin_{tag}",
                          "steel", "steel", ko="마스트 롤러 핀", spec="Ø8 SCM435"))
    return parts


# ============================================================ 그룹 3: 상판 + 2단 LM 캐리지 + 마스트 후드 + 회전 고정측 (로컬 원점 = 상판 윗면)
def g_lm_top_fixed():
    tl, tw, tt = LM["top_plate"]
    px, py = G.PIN_XY
    ax = M.ACT_X
    plate = (bx(-tl / 2, tl / 2, -tw / 2, tw / 2, -tt, 0)
             - cz(0, 0, 24, -tt - 1, 1)
             - cz(ax, 0, 16, -tt - 1, 1)
             - cz(px, py, 15, -tt - 1, 1))
    for sx, sy, _ in corner_iter():
        plate = plate - bx(*sorted((sx * 258, sx * 351)), *sorted((sy * 148, sy * 222)), -tt - 1, 1)
    parts = [Part(plate, "lm_top_plate", "plate", "al", ko="리프트 상판(코너 LM 마스트 관통)",
                  spec=f"A6061-T6 {tl}x{tw}x{tt}, 선회베어링 탭 + 중앙 스크류 여유홀 Ø32 + 코너 마스트 포켓 4개")]

    z_ceil = M.HOOD_CEIL_LOCAL
    z_cap = LM["hood_h"]
    for sx, sy, tag in corner_iter():
        hood = (bx(*sorted((sx * 252, sx * 357)), *sorted((sy * 142, sy * 228)), 0, z_cap)
                - bx(*sorted((sx * 258, sx * 351)), *sorted((sy * 148, sy * 222)), -1, z_ceil))
        parts.append(Part(hood, f"lm_hood_{tag}", "plate", "al", ko="상판 LM 마스트 보호 후드(탑햇)",
                          spec=f"A6061-T6 105x86x{z_cap:.0f} (방진·끼임 방지 및 상부 캐리지 고정)"))
        parts.append(Part(bx(*sorted((sx * 260, sx * 272)), *sorted((sy * 173, sy * 217)), -200, z_ceil), f"lm_carriage2_{tag}",
                          "steel", "steel", ko="2단 상부 LM 캐리지 플레이트", spec="S45C 12x44x259"))
        blk2 = (bx(*sorted((sx * 272, sx * 288)), *sorted((sy * 178, sy * 212)), -200, -118)
                - bx(*sorted((sx * 273.5, sx * 290)), *sorted((sy * 187.0, sy * 203.0)), -201, -117))
        parts.append(Part(blk2, f"lm_block2_{tag}", "lm_block", mass=0.36,
                          ko="2단 LM 블록 세트(2개/열)", spec="HIWIN HGH15CA ×2", src="구매"))

    ri, ro = RT["inner_ring"]
    bh, off = RT["bearing_h"], RT["ring_offset"]
    parts += [
        Part(ring_z(0, 0, ro / 2, ri / 2, 0, bh - off), "slewing_inner_ring_fixed", "ring", mass=RT["inner_ring_mass"],
             ko="선회베어링 내륜(고정)", spec=RT["slewing_model"], src="구매"),
        Part(cz(0, 0, 43, 0, 30), "slip_ring_stator", "black", mass=0.5, ko="슬립링 고정자", spec=RT["slip_ring"], src="구매"),
        Part(chamfer(bx(px - 31, px + 31, py - 31, py + 31, -tt - 62, -tt).edges().filter_by(Axis.Z), 6),
             "rot_gearhead_RA_1to20", "steel", mass=2.0, ko="회전 직교 유성감속기", spec=RT["gearhead"], src="구매"),
        Part(servo_x(px + 31, px + 31 + RT["motor_len"], py, -tt - 31, 60), "rot_servo_200W", "black", mass=1.4,
             ko="회전 서보모터", spec=RT["motor"], src="구매"),
        Part(cz(px, py, 8, -tt, 15), "rot_output_shaft", "steel", "steel", ko="감속기 출력축(표시)", spec="—", src="구매"),
        Part(gear_z(px, py, RT["module"], RT["pinion_z"], 15, 15 + RT["pinion_face"],
                    RT["pinion_dir_deg"] + 180 + 180 / RT["pinion_z"], bore=16), "pinion_gear", "steel", "steel",
             ko="피니언", spec=f"m{RT['module']} z{RT['pinion_z']} 폭{RT['pinion_face']} S45C 고주파", src="구매"),
        Part(cz(0, 195, 6, 8, 45), "home_sensor", "black", mass=0.05, ko="회전 원점 근접센서",
             spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(bx(-15, 15, 180, 210, 0, 8), "home_sensor_bracket", "steel", "steel", ko="원점 센서 브래킷", spec="SS400"),
    ]
    a = math.radians(RT["pinion_dir_deg"])
    guard = Pos(244 * math.cos(a), 244 * math.sin(a), 22) * Rot(0, 0, RT["pinion_dir_deg"]) * Box(6, 90, 40)
    parts.append(Part(guard, "pinion_guard", "yellow", "steel", ko="피니언 가드", spec="SPCC t1.6 (표시는 t6)"))
    return parts


NEW_GROUPS = OrderedDict([
    ("lm_lift_fixed", g_lm_lift_fixed),
    ("lm_stage1", g_lm_stage1),
    ("lm_top_fixed", g_lm_top_fixed),
])


def placements(s_mm, phi=0.0, deployed=True):
    lt = M.lift_top_z(s_mm)
    topL = Pos(0, 0, lt)
    rotL = topL * Rot(0, 0, phi)
    pl = [
        ("rover_body", "rover_body", Pos(0, 0, 0)),
        ("lm_lift_fixed", "lm_lift_fixed", Pos(0, 0, 0)),
        ("lm_stage1", "lm_stage1", Pos(0, 0, s_mm / 2)),
        ("lm_top_fixed", "lm_top_fixed", topL),
        ("rot", "rot", rotL),
        ("belt", "belt", rotL),
    ]
    for i, (x, y) in enumerate(B.WHEELS):
        pl.append(("wheel", f"wheel_{i}", Pos(x, y, RV["wheel_diameter"] / 2)))
    zf = G.BELT_REL + CV["stopper_z_above_belt"]
    for sx, s in B.FINGERS:
        pl.append(("finger", f"finger_{'p' if sx > 0 else 'n'}{'L' if s > 0 else 'R'}",
                   rotL * Pos(sx * CV["stopper_x"], s * CV["stopper_y"], zf) * Rot(0, 0, B.finger_angle(sx, s, deployed))))
    return pl


def payload_part(s_mm, phi=0.0):
    l, w, h = PL["demo_box"]
    shp = Pos(0, 0, M.lift_top_z(s_mm)) * Rot(0, 0, phi) * Pos(0, 0, G.BELT_REL + h / 2) * Box(l, w, h)
    return Part(shp, "payload_demo_box_600x400x280", "box", mass=PL["demo_mass"], ko="데모 물품", src="—")


def bellows_part(s_mm):
    lt = M.lift_top_z(s_mm)
    o = bx(-396, 396, -270, 270, RV["deck_z"], lt)
    i = bx(-390, 390, -264, 264, RV["deck_z"] - 1, lt + 1)
    return Part(o - i, "lift_bellows", "bellows", mass=2.5, ko="리프트 벨로즈 커버(끼임 방지)",
                spec="나일론 코팅 직물 주름 벨로즈 792x540 (접힘 ≤ 218, 신장 ≥ 560)", src="구매")


def world_parts(lib, s_mm, phi=0.0, deployed=True, extras=True):
    out = []
    for grp, inst, loc in placements(s_mm, phi, deployed):
        for p in lib[grp]:
            out.append((grp, inst, p, loc * p.shape))
    if extras:
        out.append(("payload", "payload", payload_part(s_mm, phi), None))
        out.append(("cover", "cover", bellows_part(s_mm), None))
    return [(g, i, p, s if s is not None else p.shape) for g, i, p, s in out]


def write_bom_central(rows, counts):
    agg = OrderedDict()
    for r in rows:
        if r["group"] in ("rover_body", "wheel") or r["spec"] == "—":
            continue
        key = (r["ko"], r["spec"])
        n = counts.get(r["group"], 1)
        matko = {"steel": "강", "al": "알루미늄", "al_profile": "알루미늄 프로파일", "al_channel": "알루미늄 채널", "pu": "우레탄/PU"}
        a = agg.setdefault(key, {"그룹": r["group"], "품명": r["ko"], "사양": r["spec"], "구분": r["src"],
                                 "재질": matko.get(r["material"], r["material"]), "수량": 0, "단중(kg)": r["mass_kg"], "labels": []})
        a["수량"] += n
        a["labels"].append(r["label"])
    path = ROOT / "bom" / "bom_detail_linear_central.csv"
    path.parent.mkdir(exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["No", "모듈", "품명", "사양", "구분", "재질", "수량", "단중(kg)", "소계(kg)", "CAD 라벨"])
        mod = {"lm_lift_fixed": "중앙리니어·LM(고정)", "lm_stage1": "1단 H프레임·마스트", "lm_top_fixed": "상판·2단LM·회전고정",
               "rot": "회전부·컨베이어·비전", "belt": "컨베이어", "finger": "컨베이어(스토퍼)", "cover": "커버"}
        for i, a in enumerate(agg.values(), 1):
            w.writerow([i, mod.get(a["그룹"], a["그룹"]), a["품명"], a["사양"], a["구분"], a["재질"], a["수량"], a["단중(kg)"],
                        round(a["단중(kg)"] * a["수량"], 2), " ".join(sorted(set(a["labels"])))])
    return len(agg)


def main():
    t0 = time.time()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "modules").mkdir(exist_ok=True)
    WEBM.mkdir(parents=True, exist_ok=True)

    lib = OrderedDict()
    for k in ("rover_body", "wheel", "rot", "belt", "finger"):
        lib[k] = B.GROUPS[k]()
    for k, fn in NEW_GROUPS.items():
        lib[k] = fn()
    counts = {"wheel": 4, "finger": 4}

    report = {"revision": LM["revision"], "units": "mm",
              "note": "중앙(+64, 0) 1축 볼스크류 리니어 액추에이터(750W ×1) + 4코너 2단 마스트 HIWIN LM 가이드.",
              "groups": {k: len(v) for k, v in lib.items()}, "configs": {}}

    bad = [f"{g}/{p.label}" for g, ps in lib.items() for p in ps if not (p.shape.is_valid and p.shape.volume > 0)]
    report["invalid_solids"] = bad

    rigid_done = set()
    for name, s_mm in (("lowered", 0.0), ("raised", M.STROKE)):
        items = world_parts(lib, s_mm)
        comp = B.to_compound(items, f"ROVERX_linear_central_AMR_{name}")
        export_step(comp, str(OUT / f"assembly_{name}.step"))
        hits, nb = B.interferences(items, rigid_pairs_done=rigid_done)
        bb = comp.bounding_box()
        belt = [s for g, i, p, s in items if p.label == "conv_belt_PU"][0]
        bz = belt.bounding_box().max.Z
        report["configs"][name] = {
            "stroke_mm": s_mm, "belt_z_cad": round(bz, 2), "belt_z_geom": round(M.belt_z(s_mm), 2),
            "belt_matches": abs(bz - M.belt_z(s_mm)) < 0.5, "solids": len(items), "boolean_checks": nb,
            "bbox": {"x": [round(bb.min.X), round(bb.max.X)], "y": [round(bb.min.Y), round(bb.max.Y)],
                     "z": [round(bb.min.Z), round(bb.max.Z)]},
            "interference": hits,
        }
        print(name, "solids", len(items), "checks", nb, "hits", hits, f"{time.time() - t0:.0f}s")

    sweep = []
    strokes = [float(s) for s in range(0, int(M.STROKE) + 1, 20)]
    if strokes[-1] != M.STROKE:
        strokes.append(M.STROKE)
    cases = [(s, 0, True) for s in strokes] + [(s, ph, dep) for s in (0.0, M.STROKE) for ph in (45, 90, 180) for dep in (True, False)]
    for s, ph, dep in cases:
        items = world_parts(lib, s, ph, dep, extras=True)
        hits, nb = B.interferences(items, rigid_pairs_done=set(rigid_done))
        sweep.append({"stroke_mm": s, "rot": ph, "stopper_deployed": dep, "checks": nb, "hits": hits})
    report["sweep"] = {"cases": len(sweep), "total_hits": sum(len(s["hits"]) for s in sweep),
                       "hits": [s for s in sweep if s["hits"]], "strokes": strokes}
    print("sweep cases", len(sweep), "hits", report["sweep"]["total_hits"], f"{time.time() - t0:.0f}s")

    for g in NEW_GROUPS:
        parts = lib[g]
        comp = Compound(children=[B.labeled(p.shape, p.label, p.color) for p in parts], label=g)
        export_step(comp, str(OUT / "modules" / f"{g}.step"))
        export_gltf(comp, str(WEBM / f"{g}.glb"), binary=True, linear_deflection=0.25, angular_deflection=0.3)
    report["glb_kb"] = {f.stem: round(f.stat().st_size / 1024) for f in sorted(WEBM.glob("lm_*.glb"))}

    groups, rows = B.mass_budget(lib)
    cover = bellows_part(0.0)
    groups["cover"] = {"mass": cover.mass, "cg_local": [0, 0, 0], "Izz_kgm2": 0}
    rows.append({"group": "cover", "label": cover.label, "ko": cover.ko, "spec": cover.spec, "src": cover.src,
                 "material": "카탈로그", "mass_kg": cover.mass})
    for k in ("wheel", "finger"):
        groups[k]["count"] = counts[k]
    mb = {"revision": LM["revision"], "note": "그룹 질량·로컬 무게중심(mm). ROVER-X는 추정 질량(휠 포함).",
          "frames": {"rover_body": "world", "wheel": "휠 중심", "lm_lift_fixed": "world", "lm_stage1": "s=0 월드(이동 +s/2)",
                     "lm_top_fixed": "리프트 상판 윗면", "rot": "리프트 상판 윗면(회전)", "belt": "리프트 상판 윗면(회전)",
                     "finger": "스토퍼 회전축", "cover": "—"},
          "groups": groups, "parts": rows}
    (ROOT / "docs" / "mass_budget_linear_central.json").write_text(json.dumps(mb, ensure_ascii=False, indent=1), encoding="utf-8")
    report["bom_lines"] = write_bom_central(rows, counts)
    upper = sum(v["mass"] * v.get("count", 1) for k, v in groups.items() if k not in ("rover_body", "wheel"))
    report["upper_mass_kg"] = round(upper, 1)
    report["elapsed_s"] = round(time.time() - t0)
    (OUT / "validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("invalid_solids", "glb_kb", "bom_lines", "upper_mass_kg", "elapsed_s")}, ensure_ascii=False))
    for k, v in groups.items():
        print(f"  {k:15s} {v['mass']:7.2f} kg  cg {v['cg_local']}")

    runpy.run_path(str(Path(__file__).resolve().parent / "calc_linear_central.py"), run_name="calc_from_cad")
    print("calc_linear_central.py 재실행 완료 → docs/calc_results_linear_central.json, web/params_linear_central.js")


if __name__ == "__main__":
    main()
