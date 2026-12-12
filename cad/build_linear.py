"""ROVER-X 리니어 액추에이터 리프트·회전 컨베이어 AMR — 상세 컨셉 CAD (build123d).

ROVER-X·회전부·컨베이어·스토퍼는 공장용(build_cad.py)과 **동일 그룹을 그대로 재사용**하고,
시저 리프트 대신 4축 동기 3단 텔레스코픽 리니어 액추에이터를 적용한다.
  - cad-output/linear/assembly_lowered.step / assembly_raised.step
  - cad-output/linear/modules/la_lift_fixed.step, la_stage1.step, la_top_fixed.step
  - web/models/la_lift_fixed.glb, la_stage1.glb, la_top_fixed.glb  (공통 그룹 GLB는 공장용 공유)
  - cad-output/linear/validation.json   (전 부품 쌍 간섭 검사: 스트로크 전 구간 × 회전각 × 스토퍼)
  - docs/mass_budget_linear.json        (부품별 질량·그룹 무게중심 → calc_linear.py 가 사용)
  - bom/bom_detail_linear.csv           (CAD 부품 목록에서 자동 생성한 상세 BOM)
실행 (build123d-lab 가상환경):
  C:\\AI_Work\\build123d-lab\\.venv\\Scripts\\python.exe cad\\build_linear.py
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
import geom_la as L  # noqa: E402
from build_cad import Part, bx, cz, gear_z, ring_z, servo_x  # noqa: E402

ROOT, P = L.ROOT, L.P
RV, LA, RT, CV, PL = L.RV, L.LA, L.RT, L.CV, L.PL
OUT = ROOT / "cad-output" / "linear"
WEBM = ROOT / "web" / "models"

B.COL.update({
    "chrome": (0.86, 0.88, 0.91),
    "bronze": (0.72, 0.56, 0.28),
    "anodized": (0.28, 0.34, 0.42),
})


def servo_z(zf, zr, xc, yc, sq):
    """AC 서보모터 (Z축 수직): zf = 출력 플랜지 면, zr = 후단 엔코더 캡."""
    d = 1 if zr > zf else -1

    def seg(a, b, inset, ch):
        z0, z1 = min(a, b), max(a, b)
        blk = bx(xc - sq / 2 + inset, xc + sq / 2 - inset, yc - sq / 2 + inset, yc + sq / 2 - inset, z0, z1)
        return chamfer(blk.edges().filter_by(Axis.Z), ch)

    ln = abs(zr - zf)
    return (seg(zf, zf + d * 10, 0, sq * 0.10) + seg(zf + d * 10, zr - d * 0.3 * ln, 2.5, sq * 0.16)
            + seg(zr - d * 0.3 * ln, zr - d * 6, 4, sq * 0.2) + seg(zr - d * 6, zr, 7, sq * 0.2))


def corner_tags():
    for sx in (1, -1):
        for sy in (1, -1):
            tag = f"{'F' if sx > 0 else 'R'}{'L' if sy > 0 else 'R'}"
            yield sx, sy, sx * LA["col_x"], sy * LA["col_y"], sx * LA["motor_x"], sy * LA["motor_y"], tag


# ============================================================ 그룹: 리니어 리프트 고정부 (데크 위, 월드 좌표)
def g_la_lift_fixed():
    bl, bw, bt = LA["base_plate"]
    z0, z1 = RV["deck_z"], L.Z_BASE_TOP
    base = bx(-bl / 2, bl / 2, -bw / 2, bw / 2, z0, z1)
    for hx in (-340, 0, 340):
        for hy in (-235, 235):
            base = base - cz(hx, hy, 4.5, z0 - 1, z1 + 1)
    parts = [Part(base, "la_base_plate", "plate", "al", ko="리니어 리프트 베이스판 (ROVER-X 어댑터 겸용)",
                  spec=f"A6061-T6 {bl}x{bw}x{bt}, M8 장공 6개 (ROVER-X 홀패턴 확정 후 가공)")]

    zg = L.Z_GEAR_TOP
    s0_z0, s0_z1 = L.STAGE0_Z
    sc_z0, sc_z1 = L.SCREW_Z
    r0_o, r0_i = LA["stage0_od"] / 2, LA["stage0_id"] / 2
    r1_o = LA["stage1_od"] / 2

    for sx, sy, cx, cy, mx, my, tag in corner_tags():
        gx0, gx1 = sorted((cx + sx * 43, mx - sx * 35))
        gy0, gy1 = sorted((cy - 40, cy + 40))
        gb = chamfer(bx(gx0, gx1, gy0, gy1, z1, zg).edges().filter_by(Axis.Z), 8)
        parts.append(Part(gb, f"la_gearbox_{tag}", "frame", mass=1.4,
                          ko=f"타이밍벨트 감속 하우징(1:{LA['belt_ratio']:.0f})", spec=f"A6061 케이스 + HTD 3M/5M 풀리·벨트 (감속 1:{LA['belt_ratio']:.0f})", src="가공/구매"))
        parts.append(Part(servo_z(zg, zg + LA["motor_len"], mx, my, 60), f"la_servo_200W_{tag}", "black", mass=1.4,
                          ko="리프트 서보모터(병렬 폴딩)", spec=LA["motor"].split(" ×4")[0], src="구매"))
        parts.append(Part(ring_z(cx, cy, r0_o, r0_i, s0_z0, s0_z1), f"la_stage0_tube_{tag}", "anodized", "al",
                          ko="0단 외통(고정 튜브)", spec=f"A6061-T6 경질아노다이징 Ø{LA['stage0_od']}/Ø{LA['stage0_id']} L{LA['stage0_len']}"))
        parts.append(Part(ring_z(cx, cy, r0_i - 0.1, r1_o + 0.3, s0_z1 - 17, s0_z1), f"la_stage0_collar_{tag}", "bronze", mass=0.08,
                          ko="0단 상부 가이드 부시", spec="오일리스 청동/폴리머 슬라이드 부시", src="구매"))
        parts.append(Part(cz(cx, cy, LA["screw_d"] / 2, sc_z0, sc_z1), f"la_ball_screw_{tag}", "steel", "steel",
                          ko="리니어 리프트 볼스크류", spec=LA["screw_spec"].split(" ×4")[0], src="구매"))

    parts.append(Part(cz(280, -140, 6, z1, z1 + 30), "la_limit_low", "black", mass=0.05,
                      ko="리프트 하한 근접센서", spec=P["electrical"]["proximity_sensor"], src="구매"))
    parts.append(Part(cz(320, -140, 6, z1, z1 + 30), "la_limit_high", "black", mass=0.05,
                      ko="리프트 상한 근접센서", spec=P["electrical"]["proximity_sensor"], src="구매"))
    parts.append(Part(bx(-18, 18, 210, 240, z1, z1 + 25), "la_cable_bracket", "steel", "steel",
                      ko="수직 케이블 체인 하부 브래킷", spec="SS400 t5, 상부 배선 루프 고정"))

    eb_z = RV["deck_z"] + 130
    parts += [
        Part(bx(-495, -399, -200, 200, RV["deck_z"], eb_z), "ebox_rear", "cabinet", mass=LA["ebox_rear_mass"], ko="후방 전장박스",
             spec="서보드라이브 5(리프트4+회전1), 안전릴레이, 단자대, 퓨즈 (IP54)", src="구매/조립"),
        Part(bx(399, 495, -200, 200, RV["deck_z"], eb_z), "ebox_front", "cabinet", mass=LA["ebox_front_mass"], ko="전방 전장박스",
             spec="상부 IPC, DC/DC 48→24V, I/O, 스위치 허브 (IP54)", src="구매/조립"),
    ]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(cz(-445, s * 150, 20, eb_z, eb_z + 30), f"estop_{t}", "red", mass=0.15,
                          ko="상부 비상정지 스위치", spec="Ø40 머시룸, 2NC (ROVER-X E-stop 루프 직렬)", src="구매"))
    return parts


# ============================================================ 그룹: 1단 중간 튜브 (로컬 원점 = s=0 월드, 배치 +s/2)
def g_la_stage1():
    z0, z1 = L.STAGE1_Z0
    r1_o, r1_i = LA["stage1_od"] / 2, LA["stage1_id"] / 2
    r2_o = LA["stage2_od"] / 2
    r_sc = LA["screw_d"] / 2
    parts = []
    for _, _, cx, cy, _, _, tag in corner_tags():
        parts.append(Part(ring_z(cx, cy, r1_o, r1_i, z0, z1), f"la_stage1_tube_{tag}", "chrome", "steel",
                          ko="1단 중간 튜브(2:1 텔레스코픽)", spec=f"STKM/S45C 경질크롬 Ø{LA['stage1_od']}/Ø{LA['stage1_id']} L{LA['stage1_len']}"))
        parts.append(Part(ring_z(cx, cy, r1_i - 0.1, r2_o + 0.3, z1 - 17, z1), f"la_stage1_collar_{tag}", "bronze", mass=0.06,
                          ko="1단 상부 가이드 부시", spec="오일리스 청동/폴리머 슬라이드 부시", src="구매"))
        parts.append(Part(ring_z(cx, cy, r1_i - 0.1, r_sc + 0.5, z0, z0 + 6), f"la_stage1_nut_{tag}", "steel", mass=0.55,
                          ko="1단 하부 볼너트·풀리 플랜지(2:1 동기)", spec="볼너트 + 와이어/타이밍벨트 2:1 동기 풀리 블록", src="구매/가공"))
    return parts


# ============================================================ 그룹: 상판 + 탑햇 터릿 + 2단 튜브 + 회전 고정측 (로컬 원점 = 상판 윗면)
def g_la_top_fixed():
    tl, tw, tt = LA["top_plate"]
    px, py = G.PIN_XY
    plate = bx(-tl / 2, tl / 2, -tw / 2, tw / 2, -tt, 0) - cz(0, 0, 30, -tt - 1, 1) - cz(px, py, 15, -tt - 1, 1)
    r_tur_i, r_tur_o = LA["turret_id"] / 2, LA["turret_od"] / 2
    for _, _, cx, cy, _, _, _ in corner_tags():
        plate = plate - cz(cx, cy, r_tur_i, -tt - 1, 1)
    parts = [Part(plate, "la_top_plate", "plate", "al", ko="리프트 상판(탑햇 관통)",
                  spec=f"A6061-T6 {tl}x{tw}x{tt}, 선회베어링 탭 + 코너 Ø{LA['turret_id']} 리세스 홀 4개")]

    z_ceil = L.TURRET_CEIL_LOCAL
    z_cap = LA["turret_h"]
    s2_z0, s2_z1 = L.STAGE2_Z_LOCAL
    r2_o, r2_i = LA["stage2_od"] / 2, LA["stage2_id"] / 2
    for _, _, cx, cy, _, _, tag in corner_tags():
        parts.append(Part(ring_z(cx, cy, r_tur_o, r_tur_i, 0, z_ceil), f"la_turret_wall_{tag}", "plate", "al",
                          ko="상판 탑햇 리세스 하우징", spec=f"A6061-T6 Ø{LA['turret_od']}/Ø{LA['turret_id']} H{z_ceil:.0f}"))
        parts.append(Part(cz(cx, cy, r_tur_o, z_ceil, z_cap), f"la_turret_cap_{tag}", "steel", "steel",
                          ko="탑햇 상단 고정 캡", spec=f"S45C Ø{LA['turret_od']} t{LA['turret_cap_t']}"))
        parts.append(Part(ring_z(cx, cy, r2_o, r2_i, s2_z0, s2_z1), f"la_stage2_tube_{tag}", "chrome", "steel",
                          ko="2단 내통 튜브(상판 고정)", spec=f"S45C 경질크롬 Ø{LA['stage2_od']}/Ø{LA['stage2_id']} L{LA['stage2_len']}"))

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
    ("la_lift_fixed", g_la_lift_fixed),
    ("la_stage1", g_la_stage1),
    ("la_top_fixed", g_la_top_fixed),
])


def placements(s_mm, phi=0.0, deployed=True):
    lt = L.lift_top_z(s_mm)
    topL = Pos(0, 0, lt)
    rotL = topL * Rot(0, 0, phi)
    pl = [
        ("rover_body", "rover_body", Pos(0, 0, 0)),
        ("la_lift_fixed", "la_lift_fixed", Pos(0, 0, 0)),
        ("la_stage1", "la_stage1", Pos(0, 0, s_mm / 2)),
        ("la_top_fixed", "la_top_fixed", topL),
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
    shp = Pos(0, 0, L.lift_top_z(s_mm)) * Rot(0, 0, phi) * Pos(0, 0, G.BELT_REL + h / 2) * Box(l, w, h)
    return Part(shp, "payload_demo_box_600x400x280", "box", mass=PL["demo_mass"], ko="데모 물품", src="—")


def bellows_part(s_mm):
    lt = L.lift_top_z(s_mm)
    o = bx(-396, 396, -270, 270, RV["deck_z"], lt)
    i = bx(-390, 390, -264, 264, RV["deck_z"] - 1, lt + 1)
    return Part(o - i, "lift_bellows", "bellows", mass=2.5, ko="리프트 벨로즈 커버(끼임 방지)",
                spec="나일론 코팅 직물 주름 벨로즈 792x540 (접힘 ≤ 220, 신장 ≥ 570)", src="구매")


def world_parts(lib, s_mm, phi=0.0, deployed=True, extras=True):
    out = []
    for grp, inst, loc in placements(s_mm, phi, deployed):
        for p in lib[grp]:
            out.append((grp, inst, p, loc * p.shape))
    if extras:
        out.append(("payload", "payload", payload_part(s_mm, phi), None))
        out.append(("cover", "cover", bellows_part(s_mm), None))
    return [(g, i, p, s if s is not None else p.shape) for g, i, p, s in out]


def write_bom_linear(rows, counts):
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
    path = ROOT / "bom" / "bom_detail_linear.csv"
    path.parent.mkdir(exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["No", "모듈", "품명", "사양", "구분", "재질", "수량", "단중(kg)", "소계(kg)", "CAD 라벨"])
        mod = {"la_lift_fixed": "리니어 리프트(고정)", "la_stage1": "리니어 리프트(1단)", "la_top_fixed": "상판·회전(고정측)",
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

    report = {"revision": LA["revision"], "units": "mm",
              "note": "ROVER-X·회전부·컨베이어는 공장용(C0.2)과 동일, 리프트만 4축 3단 텔레스코픽 리니어 액추에이터.",
              "groups": {k: len(v) for k, v in lib.items()}, "configs": {}}

    bad = [f"{g}/{p.label}" for g, ps in lib.items() for p in ps if not (p.shape.is_valid and p.shape.volume > 0)]
    report["invalid_solids"] = bad

    rigid_done = set()
    for name, s_mm in (("lowered", 0.0), ("raised", L.STROKE)):
        items = world_parts(lib, s_mm)
        comp = B.to_compound(items, f"ROVERX_linear_AMR_{name}")
        export_step(comp, str(OUT / f"assembly_{name}.step"))
        hits, nb = B.interferences(items, rigid_pairs_done=rigid_done)
        bb = comp.bounding_box()
        belt = [s for g, i, p, s in items if p.label == "conv_belt_PU"][0]
        bz = belt.bounding_box().max.Z
        report["configs"][name] = {
            "stroke_mm": s_mm, "belt_z_cad": round(bz, 2), "belt_z_geom": round(L.belt_z(s_mm), 2),
            "belt_matches": abs(bz - L.belt_z(s_mm)) < 0.5, "solids": len(items), "boolean_checks": nb,
            "bbox": {"x": [round(bb.min.X), round(bb.max.X)], "y": [round(bb.min.Y), round(bb.max.Y)],
                     "z": [round(bb.min.Z), round(bb.max.Z)]},
            "interference": hits,
        }
        print(name, "solids", len(items), "checks", nb, "hits", hits, f"{time.time() - t0:.0f}s")

    # --- 리프트 스트로크 전 구간 (25 mm 간격) × 회전 0/45/90/180° × 스토퍼 전개/후퇴
    sweep = []
    strokes = [i * 25.0 for i in range(int(L.STROKE / 25) + 1)]
    if strokes[-1] != L.STROKE:
        strokes.append(L.STROKE)
    cases = [(s, 0, True) for s in strokes] + [(s, ph, dep) for s in (0.0, L.STROKE) for ph in (45, 90, 180) for dep in (True, False)]
    for s, ph, dep in cases:
        items = world_parts(lib, s, ph, dep, extras=True)
        hits, nb = B.interferences(items, rigid_pairs_done=set(rigid_done))
        sweep.append({"stroke_mm": s, "rot": ph, "stopper_deployed": dep, "checks": nb, "hits": hits})
    report["sweep"] = {"cases": len(sweep), "total_hits": sum(len(s["hits"]) for s in sweep),
                       "hits": [s for s in sweep if s["hits"]], "strokes": strokes}
    print("sweep cases", len(sweep), "hits", report["sweep"]["total_hits"], f"{time.time() - t0:.0f}s")

    # --- 신규 그룹만 STEP / GLB 저장 (공통 그룹은 기존 web/models/*.glb 공유)
    for g in NEW_GROUPS:
        parts = lib[g]
        comp = Compound(children=[B.labeled(p.shape, p.label, p.color) for p in parts], label=g)
        export_step(comp, str(OUT / "modules" / f"{g}.step"))
        export_gltf(comp, str(WEBM / f"{g}.glb"), binary=True, linear_deflection=0.25, angular_deflection=0.3)
    report["glb_kb"] = {f.stem: round(f.stat().st_size / 1024) for f in sorted(WEBM.glob("la_*.glb"))}

    # --- 질량 / BOM
    groups, rows = B.mass_budget(lib)
    cover = bellows_part(0.0)
    groups["cover"] = {"mass": cover.mass, "cg_local": [0, 0, 0], "Izz_kgm2": 0}
    rows.append({"group": "cover", "label": cover.label, "ko": cover.ko, "spec": cover.spec, "src": cover.src,
                 "material": "카탈로그", "mass_kg": cover.mass})
    for k in ("wheel", "finger"):
        groups[k]["count"] = counts[k]
    mb = {"revision": LA["revision"], "note": "그룹 질량·로컬 무게중심(mm). ROVER-X는 추정 질량(휠 포함).",
          "frames": {"rover_body": "world", "wheel": "휠 중심", "la_lift_fixed": "world", "la_stage1": "s=0 월드(이동 +s/2)",
                     "la_top_fixed": "리프트 상판 윗면", "rot": "리프트 상판 윗면(회전)", "belt": "리프트 상판 윗면(회전)",
                     "finger": "스토퍼 회전축", "cover": "—"},
          "groups": groups, "parts": rows}
    (ROOT / "docs" / "mass_budget_linear.json").write_text(json.dumps(mb, ensure_ascii=False, indent=1), encoding="utf-8")
    report["bom_lines"] = write_bom_linear(rows, counts)
    upper = sum(v["mass"] * v.get("count", 1) for k, v in groups.items() if k not in ("rover_body", "wheel"))
    report["upper_mass_kg"] = round(upper, 1)
    report["elapsed_s"] = round(time.time() - t0)
    (OUT / "validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("invalid_solids", "glb_kb", "bom_lines", "upper_mass_kg", "elapsed_s")}, ensure_ascii=False))
    for k, v in groups.items():
        print(f"  {k:15s} {v['mass']:7.2f} kg  cg {v['cg_local']}")

    runpy.run_path(str(Path(__file__).resolve().parent / "calc_linear.py"), run_name="calc_from_cad")
    print("calc_linear.py 재실행 완료 → docs/calc_results_linear.json, web/params_linear.js")


if __name__ == "__main__":
    main()
