"""ROVER-X 1모터 동기 리니어 리프트·회전 컨베이어 AMR — 대안 컨셉 CAD (build123d).

ROVER-X·회전부·컨베이어·스토퍼는 공장용(build_cad.py)과 동일 그룹을 재사용하고,
1단·상판·탑햇 그룹(la_stage1, la_top_fixed)은 리니어 버전(build_linear.py)과 공유하며,
하부 구동부만 750W 1모터 + 직교 1:5 + HTD5M 타이밍벨트 기계 동기(las_lift_fixed)로 구성한다.
  - cad-output/linear_sync/assembly_lowered.step / assembly_raised.step
  - cad-output/linear_sync/modules/las_lift_fixed.step
  - web/models/las_lift_fixed.glb
  - cad-output/linear_sync/validation.json
  - docs/mass_budget_linear_sync.json → calc_linear_sync.py 자동 실행
  - bom/bom_detail_linear_sync.csv
실행 (build123d-lab 가상환경):
  C:\\AI_Work\\build123d-lab\\.venv\\Scripts\\python.exe cad\\build_linear_sync.py
"""
import csv
import json
import math
import runpy
import sys
import time
from collections import OrderedDict
from pathlib import Path

from build123d import Axis, Box, Compound, Polygon, Pos, Rot, chamfer, export_gltf, export_step, extrude

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_cad as B  # noqa: E402
import build_linear as BL  # noqa: E402
import geom as G  # noqa: E402
import geom_la as L  # noqa: E402
from build_cad import Part, bx, cz, ring_z, servo_x  # noqa: E402

ROOT, P = L.ROOT, L.P
RV, RT, CV, PL = L.RV, L.RT, L.CV, L.PL
LS = P["linear_sync_lift"]
OUT = ROOT / "cad-output" / "linear_sync"
WEBM = ROOT / "web" / "models"


def _internal_tan_deg(c1, r1, c2, r2):
    """두 원(c1 r1 반시계 → c2 r2 시계) 내접선 법선 각도(deg, c1 기준)."""
    dx, dy = c2[0] - c1[0], c2[1] - c1[1]
    d = math.hypot(dx, dy)
    return math.degrees(math.atan2(dy, dx) - math.acos((r1 + r2) / d))


def make_sync_belt_solid(z0=419.0, z1=431.0):
    """4코너 풀리 + 구동풀리 + 배면 아이들러 2개를 잇는 단일 HTD5M 동기 벨트 솔리드."""
    cx, cy = LS["col_x"], LS["col_y"]
    dx, dy = LS["drive_xy"]
    ix, iy = LS["idler_x"], LS["idler_y"]
    rp = LS["pulley_pd"] / 2.0 + 1.85     # 30.5 mm (내면 29.0 > 28.65, 외면 32.0)
    ri = LS["idler_d"] / 2.0 + 1.85       # 16.85 mm (외면 15.35 > 15.0)
    ht = LS["belt_t"] / 2.0               # 1.5 mm

    c_fl, c_rl, c_rr, c_fr = (cx, cy), (-cx, cy), (-cx, -cy), (cx, -cy)
    c_dr, c_ir, c_il = (dx, dy), (ix, iy), (-ix, iy)

    a_fl_out = _internal_tan_deg(c_fl, rp, c_ir, ri)
    a_ir_in1 = a_fl_out + 180.0
    a_ir_in2 = _internal_tan_deg(c_dr, rp, c_ir, ri) + 180.0
    # 구동풀리(CCW) → 우측 아이들러(CW) 내접선 (상단→하단)
    d_dr_ir = math.hypot(c_ir[0] - c_dr[0], c_ir[1] - c_dr[1])
    base_dr_ir = math.degrees(math.atan2(c_ir[1] - c_dr[1], c_ir[0] - c_dr[0]))
    a_dr_r = base_dr_ir + math.degrees(math.acos((rp + ri) / d_dr_ir))
    a_ir_in2 = a_dr_r + 180.0
    a_dr_l = 180.0 - a_dr_r
    a_il_in1 = a_dr_l + 180.0
    a_il_in2 = 540.0 - a_ir_in1
    a_rl_in = a_il_in2 - 180.0

    arcs = [
        (c_fl, rp, 0.0, a_fl_out, +1),
        (c_ir, ri, a_ir_in1, a_ir_in2, -1),
        (c_dr, rp, a_dr_r, a_dr_l, +1),
        (c_il, ri, a_il_in1, a_il_in2, -1),
        (c_rl, rp, a_rl_in, 180.0, +1),
        (c_rr, rp, 180.0, 270.0, +1),
        (c_fr, rp, 270.0, 360.0, +1),
    ]

    outer_pts, inner_pts = [], []
    for (x, y), rc, a0, a1, sgn in arcs:
        n = max(4, int(abs(a1 - a0) / 5.0) + 1)
        for i in range(n + 1):
            a = math.radians(a0 + (a1 - a0) * i / n)
            ro = rc + sgn * ht
            ri_ = rc - sgn * ht
            outer_pts.append((x + ro * math.cos(a), y + ro * math.sin(a)))
            inner_pts.append((x + ri_ * math.cos(a), y + ri_ * math.sin(a)))

    face = Polygon(*outer_pts, align=None) - Polygon(*inner_pts, align=None)
    return Pos(0, 0, z0) * extrude(face, amount=z1 - z0)


# ============================================================ 그룹: 1모터 동기 리니어 고정부
def g_las_lift_fixed():
    bl, bw, bt = LS["base_plate"]
    z0, z1 = RV["deck_z"], L.Z_BASE_TOP
    base = bx(-bl / 2, bl / 2, -bw / 2, bw / 2, z0, z1)
    for hx in (-340, 0, 340):
        for hy in (-235, 235):
            base = base - cz(hx, hy, 4.5, z0 - 1, z1 + 1)
    parts = [Part(base, "las_base_plate", "plate", "al", ko="리니어 리프트 베이스판 (ROVER-X 어댑터 겸용)",
                  spec=f"A6061-T6 {bl}x{bw}x{bt}, M8 장공 6개")]

    zg = L.Z_GEAR_TOP
    s0_z0, s0_z1 = L.STAGE0_Z
    sc_z1 = L.SCREW_Z[1]
    r0_o, r0_i = LS["stage0_od"] / 2, LS["stage0_id"] / 2
    r1_o = LS["stage1_od"] / 2
    rp = LS["pulley_pd"] / 2

    for sx, sy, cx, cy, _, _, tag in BL.corner_tags():
        parts.append(Part(ring_z(cx, cy, rp, LS["screw_d"] / 2 + 0.2, 418, 432), f"las_pulley_{tag}", "steel", "steel",
                          ko="코너 종동 타이밍풀리(36T)", spec="HTD5M 36T 폭15 S45C", src="구매"))
        bx0, bx1 = sorted((cx - sx * 56, cx + sx * 38))
        by0, by1 = sorted((cy - sy * 56, cy + sy * 38))
        br = bx(bx0, bx1, by0, by1, 434, zg) - cz(cx, cy, 12, 433, zg + 1)
        parts.append(Part(br, f"las_corner_bridge_{tag}", "plate", "al", ko="코너 컬럼 지지 브리지", spec="A6061-T6 t5"))
        parts.append(Part(bx(*sorted((cx - sx * 54, cx - sx * 40)), cy - 8, cy + 8, z1, 434), f"las_post_x_{tag}", "steel", "steel",
                          ko="브리지 지지 포스트", spec="SS400 14x16"))
        parts.append(Part(bx(cx - 8, cx + 8, *sorted((cy - sy * 54, cy - sy * 40)), z1, 434), f"las_post_y_{tag}", "steel", "steel",
                          ko="브리지 지지 포스트", spec="SS400 16x14"))
        parts.append(Part(ring_z(cx, cy, r0_o, r0_i, s0_z0, s0_z1), f"la_stage0_tube_{tag}", "anodized", "al",
                          ko="0단 외통(고정 튜브)", spec=f"A6061-T6 경질아노다이징 Ø{LS['stage0_od']}/Ø{LS['stage0_id']} L{LS['stage0_len']}"))
        parts.append(Part(ring_z(cx, cy, r0_i - 0.1, r1_o + 0.3, s0_z1 - 17, s0_z1), f"la_stage0_collar_{tag}", "bronze", mass=0.08,
                          ko="0단 상부 가이드 부시", spec="오일리스 청동/폴리머 슬라이드 부시", src="구매"))
        parts.append(Part(cz(cx, cy, LS["screw_d"] / 2, 416, sc_z1), f"la_ball_screw_{tag}", "steel", "steel",
                          ko="리니어 리프트 볼스크류", spec=LS["screw_spec"].split(" ×4")[0], src="구매"))

    # 중앙 후측 1모터 구동부 (750W + 직교 1:5 + 구동풀리 + 배면 아이들러 2)
    dx, dy = LS["drive_xy"]
    ix, iy = LS["idler_x"], LS["idler_y"]
    d_br = bx(-48, 48, 150, 255, 434, zg) - cz(dx, dy, 12, 433, zg + 1)
    parts += [
        Part(ring_z(dx, dy, rp, 8.2, 418, 432), "las_drive_pulley", "steel", "steel", ko="구동 타이밍풀리(36T)", spec="HTD5M 36T 폭15 S45C", src="구매"),
        Part(cz(dx, dy, 8.0, 416, zg), "las_drive_shaft", "steel", "steel", ko="감속기 출력축", spec="Ø16 S45C", src="구매"),
        Part(d_br, "las_drive_bridge", "plate", "al", ko="구동 감속기 브리지", spec="A6061-T6 t5"),
        Part(bx(-37, -23, 151, 165, z1, 434), "las_drive_post_FL", "steel", "steel", ko="구동 브리지 포스트", spec="SS400 14x14"),
        Part(bx(23, 37, 151, 165, z1, 434), "las_drive_post_FR", "steel", "steel", ko="구동 브리지 포스트", spec="SS400 14x14"),
        Part(bx(-32, -18, 243, 253, z1, 434), "las_drive_post_RL", "steel", "steel", ko="구동 브리지 포스트", spec="SS400 14x10"),
        Part(bx(18, 32, 243, 253, z1, 434), "las_drive_post_RR", "steel", "steel", ko="구동 브리지 포스트", spec="SS400 14x10"),
        Part(chamfer(bx(-45, 45, 160, 250, zg, zg + 90).edges().filter_by(Axis.Z), 8), "las_gearhead_RA_1to5", "steel", mass=2.8,
             ko="리프트 직교 유성감속기(1:5)", spec=LS["gearhead"], src="구매"),
        Part(servo_x(45, 45 + LS["motor_len"], dy, zg + 45, 80), "las_servo_750W", "black", mass=3.3,
             ko="리프트 서보모터(1모터)", spec=LS["motor"], src="구매"),
        Part(bx(115, 140, 168, 190, z1, zg + 7.5), "las_servo_foot", "steel", "steel", ko="서보 후단 받침", spec="SS400"),
        Part(make_sync_belt_solid(419.0, 431.0), "las_sync_belt", "black", mass=0.45, ko="4축 동기 타이밍벨트", spec=LS["belt_spec"], src="구매"),
    ]
    for s, t in ((-1, "L"), (1, "R")):
        parts += [
            Part(ring_z(s * ix, iy, LS["idler_d"] / 2, 5.2, 418, 432), f"las_idler_{t}", "alu", mass=0.15,
                 ko="배면 아이들러(텐션 겸용)", spec="Ø30 평 아이들러, 베어링 내장", src="구매"),
            Part(cz(s * ix, iy, 5.0, z1, 435), f"las_idler_shaft_{t}", "steel", "steel", ko="아이들러 축", spec="Ø10 S45C"),
        ]

    parts += [
        Part(cz(235, -140, 6, z1, z1 + 30), "la_limit_low", "black", mass=0.05, ko="리프트 하한 근접센서",
             spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(cz(215, -140, 6, z1, z1 + 30), "la_limit_high", "black", mass=0.05, ko="리프트 상한 근접센서",
             spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(bx(-18, 18, -255, -235, z1, z1 + 25), "las_cable_bracket", "steel", "steel",
             ko="수직 케이블 체인 하부 브래킷", spec="SS400 t5, 상부 배선 루프 고정"),
    ]

    eb_z = RV["deck_z"] + 130
    parts += [
        Part(bx(-495, -399, -200, 200, RV["deck_z"], eb_z), "ebox_rear", "cabinet", mass=LS["ebox_rear_mass"], ko="후방 전장박스",
             spec="서보드라이브 2(리프트1+회전1), 안전릴레이, 단자대, 퓨즈 (IP54)", src="구매/조립"),
        Part(bx(399, 495, -200, 200, RV["deck_z"], eb_z), "ebox_front", "cabinet", mass=LS["ebox_front_mass"], ko="전방 전장박스",
             spec="상부 IPC, DC/DC 48→24V, I/O, 스위치 허브 (IP54)", src="구매/조립"),
    ]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(cz(-445, s * 150, 20, eb_z, eb_z + 30), f"estop_{t}", "red", mass=0.15,
                          ko="상부 비상정지 스위치", spec="Ø40 머시룸, 2NC (ROVER-X E-stop 루프 직렬)", src="구매"))
    return parts


def placements(s_mm, phi=0.0, deployed=True):
    lt = L.lift_top_z(s_mm)
    topL = Pos(0, 0, lt)
    rotL = topL * Rot(0, 0, phi)
    pl = [
        ("rover_body", "rover_body", Pos(0, 0, 0)),
        ("las_lift_fixed", "las_lift_fixed", Pos(0, 0, 0)),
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


def world_parts(lib, s_mm, phi=0.0, deployed=True, extras=True):
    out = []
    for grp, inst, loc in placements(s_mm, phi, deployed):
        for p in lib[grp]:
            out.append((grp, inst, p, loc * p.shape))
    if extras:
        out.append(("payload", "payload", BL.payload_part(s_mm, phi), None))
        out.append(("cover", "cover", BL.bellows_part(s_mm), None))
    return [(g, i, p, s if s is not None else p.shape) for g, i, p, s in out]


def write_bom_sync(rows, counts):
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
    path = ROOT / "bom" / "bom_detail_linear_sync.csv"
    path.parent.mkdir(exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["No", "모듈", "품명", "사양", "구분", "재질", "수량", "단중(kg)", "소계(kg)", "CAD 라벨"])
        mod = {"las_lift_fixed": "동기 리니어 리프트(고정)", "la_stage1": "리니어 리프트(1단)", "la_top_fixed": "상판·회전(고정측)",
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
    lib["las_lift_fixed"] = g_las_lift_fixed()
    lib["la_stage1"] = BL.g_la_stage1()
    lib["la_top_fixed"] = BL.g_la_top_fixed()
    counts = {"wheel": 4, "finger": 4}

    report = {"revision": LS["revision"], "units": "mm",
              "note": "1모터(750W) + 직교 1:5 + HTD5M 타이밍벨트 기계 동기 4코너 3단 텔레스코픽 리니어.",
              "groups": {k: len(v) for k, v in lib.items()}, "configs": {}}

    bad = [f"{g}/{p.label}" for g, ps in lib.items() for p in ps if not (p.shape.is_valid and p.shape.volume > 0)]
    report["invalid_solids"] = bad

    rigid_done = set()
    for name, s_mm in (("lowered", 0.0), ("raised", L.STROKE)):
        items = world_parts(lib, s_mm)
        comp = B.to_compound(items, f"ROVERX_linear_sync_AMR_{name}")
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

    parts = lib["las_lift_fixed"]
    comp = Compound(children=[B.labeled(p.shape, p.label, p.color) for p in parts], label="las_lift_fixed")
    export_step(comp, str(OUT / "modules" / "las_lift_fixed.step"))
    export_gltf(comp, str(WEBM / "las_lift_fixed.glb"), binary=True, linear_deflection=0.25, angular_deflection=0.3)
    report["glb_kb"] = {"las_lift_fixed": round((WEBM / "las_lift_fixed.glb").stat().st_size / 1024)}

    groups, rows = B.mass_budget(lib)
    cover = BL.bellows_part(0.0)
    groups["cover"] = {"mass": cover.mass, "cg_local": [0, 0, 0], "Izz_kgm2": 0}
    rows.append({"group": "cover", "label": cover.label, "ko": cover.ko, "spec": cover.spec, "src": cover.src,
                 "material": "카탈로그", "mass_kg": cover.mass})
    for k in ("wheel", "finger"):
        groups[k]["count"] = counts[k]
    mb = {"revision": LS["revision"], "note": "그룹 질량·로컬 무게중심(mm). ROVER-X는 추정 질량(휠 포함).",
          "frames": {"rover_body": "world", "wheel": "휠 중심", "las_lift_fixed": "world", "la_stage1": "s=0 월드(이동 +s/2)",
                     "la_top_fixed": "리프트 상판 윗면", "rot": "리프트 상판 윗면(회전)", "belt": "리프트 상판 윗면(회전)",
                     "finger": "스토퍼 회전축", "cover": "—"},
          "groups": groups, "parts": rows}
    (ROOT / "docs" / "mass_budget_linear_sync.json").write_text(json.dumps(mb, ensure_ascii=False, indent=1), encoding="utf-8")
    report["bom_lines"] = write_bom_sync(rows, counts)
    upper = sum(v["mass"] * v.get("count", 1) for k, v in groups.items() if k not in ("rover_body", "wheel"))
    report["upper_mass_kg"] = round(upper, 1)
    report["elapsed_s"] = round(time.time() - t0)
    (OUT / "validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("invalid_solids", "glb_kb", "bom_lines", "upper_mass_kg", "elapsed_s")}, ensure_ascii=False))
    for k, v in groups.items():
        print(f"  {k:15s} {v['mass']:7.2f} kg  cg {v['cg_local']}")

    runpy.run_path(str(Path(__file__).resolve().parent / "calc_linear_sync.py"), run_name="calc_from_cad")
    print("calc_linear_sync.py 재실행 완료 → docs/calc_results_linear_sync.json, web/params_linear_sync.js")


if __name__ == "__main__":
    main()
