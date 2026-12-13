"""ROVER-X 리프트·회전 컨베이어 AMR — 상세 컨셉 CAD (build123d).

params.json + cad/geom.py 하나를 원본으로 부품 단위 조립체를 만든다.
  - cad-output/assembly_lowered.step / assembly_raised.step  (리프트 최저/최고, 페이로드·벨로즈 포함)
  - cad-output/modules/<group>.step                            (기구 그룹별, 각자 로컬 좌표)
  - web/models/<group>.glb                                     (웹 시뮬레이션용, CAD와 동일 형상)
  - cad-output/validation.json   (형상 유효성, 전 부품 쌍 간섭: 리프트 θ 전 구간 × 회전각 × 스토퍼 상태)
  - docs/mass_budget.json        (부품별 질량·그룹 무게중심 → calc.py 가 사용)
  - bom/bom_detail.csv           (CAD 부품 목록에서 자동 생성한 상세 BOM)
실행 (build123d-lab 가상환경):
  C:\\AI_Work\\build123d-lab\\.venv\\Scripts\\python.exe cad\\build_cad.py
좌표: X 전방, Y 좌측, Z 위, 원점 = 차체 중심 지면, mm. ROVER-X 형상은 공개 사진 기반 **추정 외곽**.
"""
import csv
import json
import math
import sys
import time
from collections import OrderedDict
from pathlib import Path

from build123d import (Axis, Box, CenterOf, Circle, Color, Compound, Cylinder, Plane, Polygon, Pos, Rectangle,
                       RectangleRounded, Rot, Vector, chamfer, export_gltf, export_step, extrude, fillet, revolve)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geom as G  # noqa: E402

ROOT, P = G.ROOT, G.P
RV, LF, RT, CV, CAM, PL = G.RV, G.LF, G.RT, G.CV, G.CAM, G.PL
OUT = ROOT / "cad-output"
WEBM = ROOT / "web" / "models"

COL = {
    "body": (0.17, 0.19, 0.21), "deck": (0.23, 0.25, 0.27), "tire": (0.08, 0.08, 0.08), "rim": (0.72, 0.75, 0.78),
    "plate": (0.62, 0.66, 0.70), "arm": (0.88, 0.65, 0.15), "armB": (0.80, 0.55, 0.10), "steel": (0.45, 0.47, 0.50),
    "ring": (0.18, 0.38, 0.69), "ring2": (0.25, 0.48, 0.84), "frame": (0.36, 0.40, 0.44), "belt": (0.18, 0.19, 0.21),
    "stop": (0.98, 0.45, 0.09), "alu": (0.79, 0.81, 0.84), "black": (0.11, 0.11, 0.12), "box": (0.79, 0.60, 0.35),
    "teal": (0.10, 0.83, 0.77), "red": (0.84, 0.16, 0.16), "yellow": (0.96, 0.80, 0.10), "pu": (0.95, 0.55, 0.12),
    "cabinet": (0.30, 0.33, 0.36), "bellows": (0.20, 0.22, 0.24), "lens": (0.05, 0.08, 0.20), "green": (0.20, 0.75, 0.35),
    "dark_steel": (0.20, 0.22, 0.25), "brass": (0.82, 0.67, 0.26),
    "hiwin_green": (0.13, 0.52, 0.24), "hiwin_red": (0.76, 0.16, 0.16),
}
DENS = {"steel": 7.85, "al": 2.70, "al_profile": 1.10, "al_channel": 0.95, "pu": 1.20}  # g/cm3


# ============================================================ 형상 도우미
def bx(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cy(x, z, r, y0, y1):
    return Pos(x, (y0 + y1) / 2, z) * Cylinder(r, y1 - y0, rotation=(90, 0, 0))


def cx(y, z, r, x0, x1):
    return Pos((x0 + x1) / 2, y, z) * Cylinder(r, x1 - x0, rotation=(0, 90, 0))


def cz(x, y, r, z0, z1):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def ring_y(x, z, ro, ri, y0, y1):
    return cy(x, z, ro, y0, y1) - cy(x, z, ri, y0 - 1, y1 + 1)


def ring_z(x, y, ro, ri, z0, z1):
    return cz(x, y, ro, z0, z1) - cz(x, y, ri, z0 - 1, z1 + 1)


def plate_xz(pts, y0, y1):
    """XZ 평면 다각형을 Y 방향 [min, max]로 돌출 (y_dir = (-y) × x = +Z, dir=(0,1,0) 고정)."""
    ya, yb = min(y0, y1), max(y0, y1)
    sk = Plane(origin=(0, ya, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * Polygon(*pts, align=None)
    return extrude(sk, amount=yb - ya, dir=(0, 1, 0))


def plate_yz(pts, x0, x1):
    """YZ 평면 다각형을 X 방향 [min, max]로 돌출."""
    xa, xb = min(x0, x1), max(x0, x1)
    sk = Plane(origin=(xa, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*pts, align=None)
    return extrude(sk, amount=xb - xa, dir=(1, 0, 0))


def plate_xy(pts, z0, z1):
    """XY 평면 다각형을 Z 방향 [min, max]로 돌출."""
    za, zb = min(z0, z1), max(z0, z1)
    return extrude(Pos(0, 0, za) * Polygon(*pts, align=None), amount=zb - za)


_SHCS_CACHE = {}


def shcs(x, y, z, normal, d=8.0, gap=0.05):
    """소켓 볼트(렌치볼트 헤드 + 평와셔 + 육각 소켓 홈). 체결면 바깥 gap 만큼 띄워 간섭 0 보장."""
    key = (round(d, 2), round(gap, 3))
    b = _SHCS_CACHE.get(key)
    if b is None:
        rw, tw = d * 0.92, max(1.0, d * 0.18)
        rh, hh = d * 0.78, d * 0.72
        rs, hs = d * 0.38, d * 0.40
        b = (cz(0, 0, rw, gap, gap + tw)
             + cz(0, 0, rh, gap + tw, gap + tw + hh)
             - cz(0, 0, rs, gap + tw + hh - hs, gap + tw + hh + 0.5))
        _SHCS_CACHE[key] = b
    rot_map = {
        "+Z": (0, 0, 0), "-Z": (180, 0, 0),
        "+X": (0, 90, 0), "-X": (0, -90, 0),
        "+Y": (-90, 0, 0), "-Y": (90, 0, 0),
    }
    return Pos(x, y, z) * Rot(*rot_map[normal]) * b


# ---- 실제 부품 형상 도우미 (표시 품질용; 외곽 치수는 카탈로그 값)
PROF = P["profiles"]


def _rect(x0, x1, y0, y1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)


def tslot_face(name):
    """알루미늄 T슬롯 프로파일 단면 (시리즈 6/8 근사: 슬롯 개구·내부 홈·중심 보어)."""
    sp = PROF[name]
    w, h = sp["w"], sp["h"]
    op, d1, cav, d2, bore = (8.2, 3.0, 16.0, 6.0, 7.0) if sp["series"] == 8 else (6.2, 2.2, 12.0, 4.5, 5.0)
    cy_ = [0.0] if h == w else [-h / 4, h / 4]
    f = _rect(-w / 2, w / 2, -h / 2, h / 2)
    for c in cy_:
        for sx in (1, -1):
            a, b = sx * (w / 2 - d1), sx * (w / 2 + 1)
            f = f - _rect(min(a, b), max(a, b), c - op / 2, c + op / 2)
            a, b = sx * (w / 2 - d1 - d2), sx * (w / 2 - d1)
            f = f - _rect(min(a, b), max(a, b), c - cav / 2, c + cav / 2)
        f = f - Pos(0, c) * Circle(bore / 2)
    for sy in (1, -1):
        a, b = sy * (h / 2 - d1), sy * (h / 2 + 1)
        f = f - _rect(-op / 2, op / 2, min(a, b), max(a, b))
        a, b = sy * (h / 2 - d1 - d2), sy * (h / 2 - d1)
        f = f - _rect(-cav / 2, cav / 2, min(a, b), max(a, b))
    return f


def tslot(p1, p2, name, xdir=(1, 0, 0)):
    """p1→p2 (단면 중심선) T슬롯 프로파일. xdir = 단면 폭(w) 방향. 반환 (형상, 길이 mm)."""
    v1, v2 = Vector(*p1), Vector(*p2)
    d = v2 - v1
    n = d.normalized()
    xv = Vector(*xdir)
    xv = (xv - n * xv.dot(n)).normalized()                  # 축에 직교화
    pl = Plane(origin=v1, x_dir=xv, z_dir=n)
    return extrude(pl * tslot_face(name), amount=d.length), d.length


def tslot_socket(p1, p2, name, s_start, s_end, wall=6.0, gap=0.2, xdir=(1, 0, 0), bolt_s=(), bolt_sides=(), bolt_d=6.0):
    """프로파일 축(p1→p2)과 동일한 로컬 좌표계에 4면 폐단면 클램핑 소켓과 수직 T슬롯 체결볼트를 생성."""
    v1, v2 = Vector(*p1), Vector(*p2)
    n = (v2 - v1).normalized()
    xv = Vector(*xdir)
    xv = (xv - n * xv.dot(n)).normalized()
    pl = Plane(origin=v1, x_dir=xv, z_dir=n)
    w, h = PROF[name]["w"], PROF[name]["h"]
    outer = Rectangle(w + 2 * (gap + wall), h + 2 * (gap + wall))
    inner = Rectangle(w + 2 * gap, h + 2 * gap)
    pl_s = Plane(origin=v1 + n * s_start, x_dir=xv, z_dir=n)
    sleeve = extrude(pl_s * (outer - inner), amount=s_end - s_start)
    key = (round(bolt_d, 2), 0.05)
    b = _SHCS_CACHE.get(key)
    if b is None:
        shcs(0, 0, 0, "+Z", d=bolt_d, gap=0.05)
        b = _SHCS_CACHE[key]
    loc = pl.location
    side_tf = {
        "+x": lambda sb: loc * Pos(w / 2 + gap + wall, 0, sb) * Rot(0, 90, 0) * b,
        "-x": lambda sb: loc * Pos(-(w / 2 + gap + wall), 0, sb) * Rot(0, -90, 0) * b,
        "+y": lambda sb: loc * Pos(0, h / 2 + gap + wall, sb) * Rot(-90, 0, 0) * b,
        "-y": lambda sb: loc * Pos(0, -(h / 2 + gap + wall), sb) * Rot(90, 0, 0) * b,
    }
    bolts = [side_tf[sd](sb) for sb in bolt_s for sd in bolt_sides]
    return sleeve, bolts


def prof_kg(name, L):
    return PROF[name]["kg_m"] * L / 1000


def servo_x(xf, xr, yc, zc, sq):
    """AC 서보모터 (X축): xf = 출력 플랜지 끝, xr = 후단. 각형 플랜지 + 모따기 몸체 + 엔코더·브레이크 캡."""
    d = 1 if xr > xf else -1

    def seg(a, b, inset, ch):
        x0, x1 = min(a, b), max(a, b)
        blk = bx(x0, x1, yc - sq / 2 + inset, yc + sq / 2 - inset, zc - sq / 2 + inset, zc + sq / 2 - inset)
        return chamfer(blk.edges().filter_by(Axis.X), ch)
    L = abs(xr - xf)
    return (seg(xf, xf + d * 10, 0, sq * 0.10) + seg(xf + d * 10, xr - d * 0.3 * L, 2.5, sq * 0.16)
            + seg(xr - d * 0.3 * L, xr - d * 6, 4, sq * 0.2) + seg(xr - d * 6, xr, 7, sq * 0.2))


def gear_face(m, z, phase_deg=0.0, backlash=0.15):
    """평기어 외치 단면 (압력각 20°, 인벌류트 치형, 이뿌리 1.25m)."""
    rp, a0 = m * z / 2, math.radians(20)
    ra, rf, rb = rp + m, rp - 1.25 * m, rp * math.cos(a0)
    inv = lambda a: math.tan(a) - a                      # noqa: E731
    half = math.pi / (2 * z) - backlash / (2 * rp)
    r0 = max(rb, rf)
    rs = [r0 + (ra - r0) * i / 5 for i in range(6)]
    fl = [(r, half + inv(a0) - inv(math.acos(min(1.0, rb / r)))) for r in rs]
    pts = []
    for i in range(z):
        th = math.radians(phase_deg) + 2 * math.pi * i / z
        o0 = fl[0][1]
        if rf < rb:
            pts.append((rf * math.cos(th - o0), rf * math.sin(th - o0)))
        pts += [(r * math.cos(th - o), r * math.sin(th - o)) for r, o in fl]
        pts += [(r * math.cos(th + o), r * math.sin(th + o)) for r, o in reversed(fl)]
        if rf < rb:
            pts.append((rf * math.cos(th + o0), rf * math.sin(th + o0)))
        tm = th + math.pi / z
        pts.append((rf * math.cos(tm), rf * math.sin(tm)))
    return Polygon(*pts, align=None)


def gear_z(x, y, m, z, z0, z1, phase_deg=0.0, bore=0.0):
    g = Pos(x, y, z0) * extrude(gear_face(m, z, phase_deg), amount=z1 - z0)
    return g - cz(x, y, bore / 2, z0 - 1, z1 + 1) if bore > 0 else g


def rgbd_body():
    """RGB-D 카메라 (로컬: 폭 W=X, 높이 H=Y, 깊이 D=Z, 렌즈면 = z −D/2, 중심 원점)."""
    W, H, D = CAM["body"]
    b = fillet(Box(W, H, D).edges().filter_by(Axis.Z), min(H / 2 - 1, 8))
    return b - Pos(0, 0, -D / 2) * Box(W - 16, H - 8, 2)           # 전면 유리창 단차


CAM_LENSES = ((-46, 6.5), (46, 6.5), (22, 5.0), (-14, 4.0))       # (x, r): IR 좌·우, RGB, 프로젝터


def status_tower(x, y, z0, scale=1.0):
    """3색 적층 표시등 + 부저 (아래→위: 받침, 녹, 황, 적, 캡). [(형상, 색, 라벨접미)]"""
    r, hs = 15 * scale, 20 * scale
    segs = [("black", "base", 10 * scale)] + [(c, c, hs) for c in ("green", "yellow", "red")] + [("black", "cap", 6 * scale)]
    out, z = [], z0
    for col, tag, h in segs:
        out.append((cz(x, y, r if tag != "cap" else r - 2, z, z + h), col, tag))
        z += h
    return out


def yr(s, a, b):
    """한쪽(s=+1 좌/-1 우) Y 범위 [a,b] (a<b, 양수 기준)를 실제 좌표로."""
    return (a, b) if s > 0 else (-b, -a)


def stadium_arm(L, h, t, y0, y1, holes):
    """XZ 평면 스타디움형 시저 암 (양끝 R=h/2), 로컬 원점 = 중앙. holes = 구멍 X 위치 목록."""
    a = bx(-L / 2, L / 2, y0, y1, -h / 2, h / 2) + cy(-L / 2, 0, h / 2, y0, y1) + cy(L / 2, 0, h / 2, y0, y1)
    for hx in holes:
        a = a - cy(hx, 0, LF["pin_d"] / 2 + 0.2, y0 - 1, y1 + 1)
    return a


# ============================================================ 부품 레코드
class Part:
    __slots__ = ("shape", "label", "color", "mat", "mass", "ko", "spec", "src", "cg")

    def __init__(self, shape, label, color, mat=None, mass=None, ko="", spec="", src="가공", cg=None):
        self.shape, self.label, self.color, self.mat, self.mass = shape, label, color, mat, mass
        self.ko, self.spec, self.src, self.cg = ko, spec, src, cg

    def kg(self):
        if self.mass is not None:
            return self.mass
        return self.shape.volume * DENS[self.mat] * 1e-6

    def cg_local(self):
        if self.cg is not None:
            return self.cg
        c = self.shape.center(CenterOf.MASS)
        return (c.X, c.Y, c.Z)


def side_parts(fn):
    """좌우 대칭 부품 생성: fn(s, tag) → Part 목록."""
    out = []
    for s, tag in ((1, "L"), (-1, "R")):
        out += fn(s, tag)
    return out


# ============================================================ 그룹: ROVER-X (추정)
def g_rover_body():
    L, W = RV["body_length"], RV["body_width"]
    ax, ay = RV["wheel_arch_x"], RV["wheel_arch_y"]
    zb, dz, dt = RV["body_bottom_z"], RV["deck_z"], RV["deck_t"]
    sk = Rectangle(L, W - 2 * ay) + Rectangle(L - 2 * ax, W)
    lower = Pos(0, 0, zb) * extrude(sk, amount=dz - dt - zb)
    for sx in (1, -1):
        lower = lower - cz(sx * L / 2, 0, 45, zb - 1, dz)          # 라이다 노치
    deck = Pos(0, 0, dz - dt / 2) * fillet(Box(L, W - 80, dt).edges().filter_by(Axis.Z), radius=90)
    strip = Pos(0, 0, dz - 18) * fillet(Box(L + 8, W - 72, 8).edges().filter_by(Axis.Z), radius=92)
    parts = [
        Part(lower, "ROVERX_body_EST", "body", mass=RV["mass"], cg=(0, 0, RV["cg_z"]),
             ko="ROVER-X 차체(추정 외곽, 휠 포함 질량)", spec="클레빌 제공 — 치수·질량 추정", src="클레빌"),
        Part(deck, "ROVERX_deck_EST", "deck", mass=0, ko="ROVER-X 데크(추정)", src="클레빌"),
        Part(strip - deck, "ROVERX_light_strip", "teal", mass=0, ko="ROVER-X 라이트 스트립", src="클레빌"),
    ]
    for sx, n in ((1, "F"), (-1, "R")):
        parts.append(Part(cz(sx * L / 2, 0, 40, 275, 325), f"ROVERX_lidar_{n}_EST", "black", mass=0,
                          ko="ROVER-X 안전 라이다(추정 위치)", src="클레빌"))
    return parts


def g_wheel():
    r, w = RV["wheel_diameter"] / 2, RV["wheel_width"]
    tire = revolve(Pos((r + 90) / 2, 0) * RectangleRounded(r - 90, w, min(16, (r - 90) / 2 - 1)), Axis.Y)
    for gy in (-w / 4, 0, w / 4):                                     # 트레드 홈
        tire = tire - ring_y(0, 0, r + 1, r - 3, gy - 2, gy + 2)
    rim = ring_y(0, 0, 90, 82, -w / 2 + 7, w / 2 - 7) + ring_y(0, 0, 82, 30.2, -7, 7)
    for i in range(5):
        a = math.radians(72 * i + 36)
        rim = rim - cy(56 * math.cos(a), 56 * math.sin(a), 13, -8, 8)
    hub = cy(0, 0, 30, -w / 2 - 1, w / 2 + 1)
    for i in range(5):
        a = math.radians(72 * i)
        hub = hub + cy(20 * math.cos(a), 20 * math.sin(a), 4.5, w / 2 + 1, w / 2 + 5)
    return [Part(tire, "wheel_tire_EST", "tire", mass=0, ko="ROVER-X 휠", src="클레빌"),
            Part(rim, "wheel_rim_EST", "rim", mass=0, ko="ROVER-X 휠 림", src="클레빌"),
            Part(hub, "wheel_hub_EST", "steel", mass=0, ko="ROVER-X 허브", src="클레빌")]


# ============================================================ 그룹: 리프트 고정부 (데크 위, 월드 좌표)
def g_lift_fixed():
    bl, bw, bt = LF["base_plate"]
    z0, z1 = RV["deck_z"], G.Z_BASE_TOP
    base = bx(-bl / 2, bl / 2, -bw / 2, bw / 2, z0, z1)
    for hx in (-340, 0, 340):
        for hy in (-235, 235):
            base = base - cz(hx, hy, 4.5, z0 - 1, z1 + 1)
    parts = [Part(base, "lift_base_plate", "plate", "al", ko="리프트 베이스판 (ROVER-X 어댑터 겸용)",
                  spec=f"A6061-T6 {bl}x{bw}x{bt}, M8 장공 6개 (ROVER-X 홀패턴 확정 후 가공)")]
    xs_min, xs_max = G.slider_x(G.TH1), G.slider_x(G.TH0)
    rB = LF["roller_d"] / 2

    def per_side(s, t):
        ps = []
        y0, y1 = yr(s, LF["rollerB_y"] - 11, LF["rollerB_y"] + 11)
        ps.append(Part(bx(xs_min - rB - 6, bl / 2 - 5, y0, y1, z1, z1 + LF["track_t"]), f"track_B_{t}", "steel", "steel",
                       ko="하부 롤러 트랙(B암)", spec="S45C 평강 22x5 고주파 경화"))
        ya = LF["armA_y"]
        for (a, b) in ((ya - 15, ya - 9), (ya + 9, ya + 15)):
            e0, e1 = yr(s, a, b)
            ear = bx(G.XF - 20, G.XF + 20, e0, e1, z1, G.Z_PIV_B + 25) - cy(G.XF, G.Z_PIV_B, LF["pin_d"] / 2 + 0.1, e0 - 1, e1 + 1)
            ps.append(Part(ear, f"clevis_A_bottom_{t}_{'in' if a < ya else 'out'}", "steel", "steel",
                           ko="A암 하부 고정 피벗 브래킷", spec="SS400 t6, 베이스판 볼트 체결"))
        p0, p1 = yr(s, ya - 17, ya + 17)
        ps.append(Part(cy(G.XF, G.Z_PIV_B, LF["pin_d"] / 2, p0, p1), f"pin_A_bottom_{t}", "steel", "steel",
                       ko="A암 하부 피벗핀", spec=f"Ø{LF['pin_d']} SCM435 고주파, 스냅링 (숄더볼트 BN1359 적용 검토)", src="구매"))
        # 하강·상승 기계 스토퍼 (슬라이더 크로스축이 닿음)
        q0, q1 = yr(s, 60, 100)
        ps.append(Part(bx(xs_max + LF["cross_d"] / 2 + 1, bl / 2, q0, q1, z1 + 5, G.Z_PIV_B + 15), f"stop_low_{t}", "pu", "pu",
                       ko="하한 우레탄 스토퍼", spec="C-USLH10 + 브래킷", src="보유"))
        ps.append(Part(bx(xs_min - LF["cross_d"] / 2 - 21, xs_min - LF["cross_d"] / 2 - 1, q0, q1, z1 + 5, G.Z_PIV_B + 15),
                       f"stop_high_{t}", "pu", "pu", ko="상한 우레탄 스토퍼", spec="C-USLH10 + 브래킷", src="보유"))
        return ps
    parts += side_parts(per_side)
    # 리미트 센서 (하한/상한) — 크로스축 도그 감지
    parts.append(Part(cz(xs_max + 26, -120, 6, z1, z1 + 30), "limit_sensor_low", "black", mass=0.05,
                      ko="리프트 하한 근접센서", spec=P["electrical"]["proximity_sensor"], src="구매"))
    parts.append(Part(cz(xs_min - 26, -120, 6, z1, z1 + 30), "limit_sensor_high", "black", mass=0.05,
                      ko="리프트 상한 근접센서", spec=P["electrical"]["proximity_sensor"], src="구매"))
    # 구동부: 서보 + 유성감속기 + 브래킷 + 커플링 + 고정측 지지 + 볼스크류
    zs = LF["screw_z"]
    parts += [
        Part(servo_x(-228, -228 - LF["motor_len"], 0, zs, 80), "lift_servo_750W", "black", mass=3.3, ko="리프트 서보모터",
             spec=LF["motor"], src="구매"),
        Part(bx(-340, -320, -30, 30, z1, zs - 40), "lift_servo_foot", "steel", "steel", ko="서보 후단 받침", spec="SS400"),
        Part(chamfer(bx(-228, -214, -38, 38, zs - 38, zs + 38).edges().filter_by(Axis.X), 9) + cx(0, zs, 36, -214, -150)
             + cx(0, zs, 30, -150, -138), "lift_gearbox_1to10", "steel", mass=2.4, ko="리프트 유성감속기",
             spec=LF["gearbox"], src="구매"),
        Part(bx(-138, -126, -55, 55, z1, zs + 42) - cx(0, zs, 15, -140, -124), "lift_drive_bracket", "plate", "al",
             ko="감속기 플랜지 브래킷", spec="A6061 t12"),
        Part(cx(0, zs, 9.5, -126, -116), "lift_output_shaft", "steel", "steel", ko="감속기 출력축(표시)", spec="—", src="구매"),
        Part(cx(0, zs, 20, -116, -98), "lift_coupling", "alu", mass=0.3, ko="커플링", spec="디스크형 Ø40, 클램프", src="구매"),
        Part(bx(-98, -48, -32, 32, z1, zs + 30), "screw_support_BK20", "steel", mass=1.2, ko="볼스크류 고정측 지지유닛",
             spec=LF["support_unit"], src="구매"),
        Part(cx(0, zs, LF["screw_d"] / 2, LF["screw_x0"], LF["screw_x1"]), "ball_screw_D25_L10", "steel", "steel",
             ko="볼스크류", spec=LF["screw_spec"] + ", 고정-자유 지지", src="구매"),
    ]
    # 전장 박스 + 비상정지
    eb_z = RV["deck_z"] + 130
    parts += [
        Part(bx(-495, -399, -200, 200, RV["deck_z"], eb_z), "ebox_rear", "cabinet", mass=9.0, ko="후방 전장박스",
             spec="서보드라이브 2, 안전릴레이, 단자대, 퓨즈 (IP54)", src="구매/조립"),
        Part(bx(399, 495, -200, 200, RV["deck_z"], eb_z), "ebox_front", "cabinet", mass=7.0, ko="전방 전장박스",
             spec="상부 IPC, DC/DC 48→24V, I/O, 스위치 허브 (IP54)", src="구매/조립"),
    ]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(cz(-445, s * 150, 20, eb_z, eb_z + 30), f"estop_{t}", "red", mass=0.15,
                          ko="상부 비상정지 스위치", spec="Ø40 머시룸, 2NC (ROVER-X E-stop 루프 직렬)", src="구매"))
    return parts


# ============================================================ 그룹: 슬라이더 (로컬 원점 = B암 하단 크로스축 중심)
def g_slider():
    zs = LF["screw_z"] - G.Z_PIV_B
    parts = []
    for s, t in ((1, "L"), (-1, "R")):
        y0, y1 = yr(s, LF["rollerB_y"] - 9, LF["rollerB_y"] + 9)
        parts.append(Part(ring_y(0, 0, LF["roller_d"] / 2, LF["cross_d"] / 2 + 0.2, y0, y1), f"roller_B_{t}", "black", "steel",
                          ko="B암 하단 롤러", spec="트랙롤러 OD50 W18 (NUTR급, 내경 Ø30)", src="구매"))
    br = bx(-18, 20, -40, 40, -25, 65) - cy(0, 0, LF["cross_d"] / 2 + 0.2, -41, 41) - cx(0, zs, 14, -19, 21)
    parts.append(Part(br, "nut_bracket", "steel", "steel", ko="너트 브래킷(크로스축 부시 일체)",
                      spec="S45C, 오일리스 부시 Ø30 2개 (표준 부시 검토)"))
    nut = cx(0, zs, 20, -78, -30) + cx(0, zs, 32, -30, -18)
    nut = nut - cx(0, zs, LF["screw_d"] / 2 + 0.2, -80, -16)
    parts.append(Part(nut, "ball_nut_flange", "steel", mass=0.9, ko="볼너트(플랜지형)", spec="볼스크류 세트", src="구매"))
    return parts


# ============================================================ 그룹: A암 세트 (외측; 로컬 원점 = 중앙핀, -X=하부고정, +X=상부롤러)
def g_armA():
    L, h, t = L_, LF["arm_h"], LF["arm_t"]
    ya, yrA = LF["armA_y"], LF["rollerA_y"]
    parts = []
    for s, tg in ((1, "L"), (-1, "R")):
        y0, y1 = yr(s, ya - t / 2, ya + t / 2)
        parts.append(Part(stadium_arm(L, h, t, y0, y1, (-L / 2, 0, L / 2)), f"arm_A_{tg}", "arm", "steel",
                          ko="시저 A암(외측)", spec=LF["arm_material"] + f", 피벗간 {L}"))
        a0, a1 = yr(s, ya - t / 2, yrA + 11)
        parts.append(Part(cy(L / 2, 0, LF["pin_d"] / 2, a0, a1), f"axle_A_top_{tg}", "steel", "steel",
                          ko="A암 상부 롤러축", spec=f"Ø{LF['pin_d']} S45C"))
        r0, r1 = yr(s, yrA - 9, yrA + 9)
        parts.append(Part(ring_y(L / 2, 0, LF["roller_d"] / 2, LF["pin_d"] / 2 + 0.2, r0, r1), f"roller_A_{tg}", "black", "steel",
                          ko="A암 상단 롤러", spec="트랙롤러 OD50 W18 (내경 Ø20)", src="구매"))
        c0, c1 = yr(s, LF["armB_y"] - t / 2 - 7, ya + t / 2 + 8)
        h0, h1 = yr(s, LF["armB_y"] - t / 2 - 12, LF["armB_y"] - t / 2 - 7)
        k0, k1 = yr(s, ya + t / 2 + 8, ya + t / 2 + 13)
        parts.append(Part(cy(0, 0, LF["pin_d"] / 2, c0, c1) + cy(0, 0, 15, h0, h1) + cy(0, 0, 15, k0, k1), f"pin_center_{tg}",
                          "steel", "steel", ko="시저 중앙핀", spec=f"Ø{LF['pin_d']} SCM435 + 오일리스 부시 + 스러스트 와셔", src="구매"))
    tube = cy(L / 2, 0, LF["cross_d"] / 2, -(ya - t / 2), ya - t / 2) - cy(L / 2, 0, LF["cross_d"] / 2 - 3, -ya, ya)
    parts.append(Part(tube, "cross_tube_A_top", "arm", "steel", ko="A암 상부 크로스튜브", spec="STKM Ø30x3, 암 용접"))
    return parts


# ============================================================ 그룹: B암 세트 (내측; 로컬 원점 = 중앙핀, -X=상부고정, +X=하부슬라이더)
def g_armB():
    L, h, t = L_, LF["arm_h"], LF["arm_t"]
    yb = LF["armB_y"]
    parts = []
    for s, tg in ((1, "L"), (-1, "R")):
        y0, y1 = yr(s, yb - t / 2, yb + t / 2)
        parts.append(Part(stadium_arm(L, h, t, y0, y1, (-L / 2, 0)), f"arm_B_{tg}", "armB", "steel",
                          ko="시저 B암(내측)", spec=LF["arm_material"] + f", 피벗간 {L}"))
    parts.append(Part(cy(L / 2, 0, LF["cross_d"] / 2, -(yb - t / 2), yb - t / 2), "cross_shaft_B_bottom", "steel", "steel",
                      ko="B암 하부 크로스축(구동)", spec="S45C Ø30 연마, 암 용접"))
    return parts


# ============================================================ 그룹: 상판 고정부 (로컬 원점 = 리프트 상판 윗면 중심)
def g_top_fixed():
    tl, tw, tt = LF["top_plate"]
    px, py = G.PIN_XY
    zp = -tt - G.PIVOT_H       # 상부 피벗 높이(로컬)
    plate = bx(-tl / 2, tl / 2, -tw / 2, tw / 2, -tt, 0) - cz(0, 0, 30, -tt - 1, 1) - cz(px, py, 15, -tt - 1, 1)
    parts = [Part(plate, "lift_top_plate", "plate", "al", ko="리프트 상판", spec=f"A6061-T6 {tl}x{tw}x{tt}, 선회베어링 탭 가공")]
    xs_min, xs_max = G.slider_x(G.TH1), G.slider_x(G.TH0)
    rr = LF["roller_d"] / 2
    x0c, x1c = xs_min - rr - 5, tl / 2 - 5

    def per_side(s, t):
        yA, yB = LF["rollerA_y"], LF["armB_y"]
        ps = [
            Part(bx(x0c, x1c, *yr(s, yA - 12, yA + 18), -tt - LF["track_t"], -tt), f"track_A_top_{t}", "steel", "steel",
                 ko="상부 롤러 트랙(C채널 상부)", spec="S45C 평강 30x5 경화"),
            Part(bx(x0c, x1c, *yr(s, yA + 12, yA + 18), zp - rr - 6, -tt - LF["track_t"]), f"channel_web_A_{t}", "steel", "steel",
                 ko="C채널 웹(이탈 방지)", spec="SS400 t6"),
            Part(bx(x0c, x1c, *yr(s, yA - 9, yA + 12), zp - rr - 6, zp - rr - 1), f"channel_lip_A_{t}", "steel", "steel",
                 ko="C채널 하부 립(들림 방지)", spec="SS400 t5"),
        ]
        for (a, b) in ((yB - 15, yB - 9), (yB + 9, yB + 15)):
            e0, e1 = yr(s, a, b)
            ear = bx(G.XF - 20, G.XF + 20, e0, e1, zp - 25, -tt) - cy(G.XF, zp, LF["pin_d"] / 2 + 0.1, e0 - 1, e1 + 1)
            ps.append(Part(ear, f"clevis_B_top_{t}_{'in' if a < yB else 'out'}", "steel", "steel",
                           ko="B암 상부 고정 피벗 브래킷", spec="SS400 t6, 상판 볼트 체결"))
        p0, p1 = yr(s, yB - 17, yB + 17)
        ps.append(Part(cy(G.XF, zp, LF["pin_d"] / 2, p0, p1), f"pin_B_top_{t}", "steel", "steel",
                       ko="B암 상부 피벗핀", spec=f"Ø{LF['pin_d']} SCM435", src="구매"))
        return ps
    parts += side_parts(per_side)
    ri, ro = RT["inner_ring"]
    bh, off = RT["bearing_h"], RT["ring_offset"]
    parts += [
        Part(ring_z(0, 0, ro / 2, ri / 2, 0, bh - off), "slewing_inner_ring_fixed", "ring", mass=RT["inner_ring_mass"],
             ko="선회베어링 내륜(고정)", spec=RT["slewing_model"], src="구매"),
        Part(cz(0, 0, 43, 0, 30), "slip_ring_stator", "black", mass=0.5, ko="슬립링 고정자", spec=RT["slip_ring"], src="구매"),
        Part(chamfer(bx(px - 31, px + 31, py - 31, py + 31, -tt - 62, -tt).edges().filter_by(Axis.Z), 6), "rot_gearhead_RA_1to20", "steel", mass=2.0,
             ko="회전 직교 유성감속기", spec=RT["gearhead"], src="구매"),
        Part(servo_x(px + 31, px + 31 + RT["motor_len"], py, -tt - 31, 60), "rot_servo_200W", "black", mass=1.4,
             ko="회전 서보모터", spec=RT["motor"], src="구매"),
        Part(cz(px, py, 8, -tt, 15), "rot_output_shaft", "steel", "steel", ko="감속기 출력축(표시)", spec="—", src="구매"),
        Part(gear_z(px, py, RT["module"], RT["pinion_z"], 15, 15 + RT["pinion_face"],
                    RT["pinion_dir_deg"] + 180 + 180 / RT["pinion_z"], bore=16), "pinion_gear", "steel", "steel",
             ko="피니언", spec=f"m{RT['module']} z{RT['pinion_z']} 폭{RT['pinion_face']} S45C 고주파", src="구매"),
        Part(cz(0, 195, 6, 8, 45), "home_sensor", "black", mass=0.05, ko="회전 원점 근접센서", spec=P["electrical"]["proximity_sensor"], src="구매"),
        Part(bx(-15, 15, 180, 210, 0, 8), "home_sensor_bracket", "steel", "steel", ko="원점 센서 브래킷", spec="SS400"),
    ]
    a = math.radians(RT["pinion_dir_deg"])
    guard = Pos(244 * math.cos(a), 244 * math.sin(a), 22) * Rot(0, 0, RT["pinion_dir_deg"]) * Box(6, 90, 40)
    parts.append(Part(guard, "pinion_guard", "yellow", "steel", ko="피니언 가드", spec="SPCC t1.6 (표시는 t6)"))
    return parts


def slewing_outer():
    """선회베어링 외륜 + 외치 기어 (피니언 방향에 이 중심 정렬)."""
    bh, off = RT["bearing_h"], RT["ring_offset"]
    return gear_z(0, 0, RT["module"], RT["ring_z"], off, bh, RT["pinion_dir_deg"], bore=RT["outer_ring_id"])


# ============================================================ 그룹: 회전부 (로컬 원점 = 리프트 상판 윗면 중심, Z축 회전)
def g_rot():
    bh, off = RT["bearing_h"], RT["ring_offset"]
    z_tt = bh                       # 턴테이블 아랫면
    z_c0 = G.Z_CONV0                # 컨베이어 바닥판 아랫면
    zb = G.BELT_REL
    Lc, Wc = CV["frame_length"], CV["frame_width"]
    st, bt = CV["side_t"], CV["bottom_t"]
    side_top = zb + 5
    parts = [
        Part(slewing_outer(), "slewing_outer_ring_gear", "ring2", mass=RT["outer_ring_mass"],
             ko="선회베어링 외륜(외치, 회전)", spec=f"{RT['slewing_model'].split(':')[0]} 외륜, 외치 m{RT['module']} z{RT['ring_z']}", src="구매"),
        Part(cz(0, 0, RT["turntable_d"] / 2, z_tt, z_tt + RT["turntable_t"]) - cz(0, 0, 20, z_tt - 1, z_tt + RT["turntable_t"] + 1),
             "turntable", "plate", "al", ko="턴테이블", spec=f"A6061 Ø{RT['turntable_d']} t{RT['turntable_t']}"),
        Part(cz(0, 0, 43, 30, z_tt), "slip_ring_rotor", "black", mass=0.3, ko="슬립링 회전자", spec="(고정자와 세트)", src="구매"),
        Part(bx(185, 205, -5, 5, z_tt - 4, z_tt), "home_dog", "steel", "steel", ko="원점 도그", spec="SS400"),
        Part(bx(-Lc / 2, Lc / 2, -Wc / 2, Wc / 2, z_c0, z_c0 + bt), "conv_bottom_plate", "frame", "al", ko="컨베이어 바닥판",
             spec=f"A5052 t{bt}"),
    ]
    for s, t in ((1, "L"), (-1, "R")):
        parts.append(Part(bx(-Lc / 2, Lc / 2, *yr(s, Wc / 2 - st, Wc / 2), z_c0 + bt, side_top), f"conv_side_plate_{t}", "frame", "al",
                          ko="컨베이어 사이드판", spec=f"A6061 t{st}, 풀리 장공(텐션 조정)"))
    pr, dl = CV["pulley_d"] / 2, CV["drum_length"]
    for sx, nm, ko, m, spec in ((1, "drum_motor_D80", "드럼모터(구동)", 7.0, CV["motor"]),
                                (-1, "idler_pulley_D80", "아이들 풀리(텐션측)", 3.0, "Ø80 크라운, 베어링 내장")):
        x = sx * CV["pulley_x"]
        drum = cy(x, G.PULLEY_ZC, pr, -dl / 2, dl / 2) + cy(x, G.PULLEY_ZC, 10, -(Wc / 2 - st), -dl / 2) + cy(x, G.PULLEY_ZC, 10, dl / 2, Wc / 2 - st)
        parts.append(Part(drum, nm, "steel", mass=m, ko=ko, spec=spec, src="구매"))
    bw2 = CV["belt_width"] / 2
    parts.append(Part(bx(-CV["pulley_x"] + pr + 5, CV["pulley_x"] - pr - 5, -bw2 - 5, bw2 + 5, zb - CV["belt_t"] - CV["bed_t"], zb - CV["belt_t"]),
                      "slider_bed", "alu", "al", ko="슬라이더 베드", spec=f"A5052 t{CV['bed_t']} + UHMW 테이프"))
    for sx in (1, -1):
        parts.append(Part(bx(sx * 130 - 20, sx * 130 + 20, -(Wc / 2 - st), Wc / 2 - st, G.PULLEY_ZC - pr + 3.5, zb - CV["belt_t"] - CV["bed_t"]),
                          f"bed_support_{'p' if sx > 0 else 'n'}", "frame", "al_channel", ko="베드 지지 채널", spec="A6063 ㄷ채널 40x70"))
    gi, gt, gh, gg, fl = CV["guide_inner_y"], CV["guide_t"], CV["guide_h"], CV["guide_gap"], CV["guide_flare"]
    xg = Lc / 2 - fl - 5
    for s, t in ((1, "L"), (-1, "R")):
        g = bx(-xg, xg, *yr(s, gi, gi + gt), zb + gg, zb + gg + gh)
        for sx in (1, -1):
            ang = math.degrees(math.atan2(fl * math.tan(math.radians(30)), fl))
            ln = fl / math.cos(math.radians(30))
            cxp = sx * (xg + fl / 2)
            cyp = s * (gi + gt / 2 + fl * math.tan(math.radians(30)) / 2)
            g = g + Pos(cxp, cyp, zb + gg + gh / 2) * Rot(0, 0, ang * sx * s) * Box(ln + 2, gt, gh)
        parts.append(Part(g, f"side_guide_{t}", "alu", "al", ko="사이드 가이드(양끝 30° 플레어)", spec=f"A6061 t{gt} H{gh}, UHMW 라이너"))
        for gx in (-200, 0, 200):
            parts.append(Part(bx(gx - 15, gx + 15, *yr(s, gi + gt, Wc / 2), side_top, zb + gg + 30), f"guide_bracket_{t}_{gx}",
                              "frame", "al", ko="가이드 브래킷", spec="A6061 L브래킷"))
    # 회전식 사이드 스토퍼 액추에이터 + 브래킷 + 연장축 (손가락은 별도 그룹)
    sxp, syp = CV["stopper_x"], CV["stopper_y"]
    zf = zb + CV["stopper_z_above_belt"]
    for sx in (1, -1):
        for s in (1, -1):
            tg = f"{'p' if sx > 0 else 'n'}{'L' if s > 0 else 'R'}"
            parts.append(Part(bx(sx * sxp - 20, sx * sxp + 20, *yr(s, Wc / 2, Wc / 2 + 2), z_c0 + 35, side_top), f"stopper_mount_{tg}",
                              "steel", "steel", ko="스토퍼 액추에이터 브래킷", spec="SS400 t2"))
            parts.append(Part(bx(sx * sxp - 14.25, sx * sxp + 14.25, *yr(s, Wc / 2 + 2, Wc / 2 + 36), side_top - 50.5, side_top - 4),
                              f"stopper_actuator_{tg}", "black", mass=0.12, ko="스토퍼 로터리 액추에이터",
                              spec=CV["stopper_actuator"], src="구매"))
            parts.append(Part(cz(sx * sxp, s * syp, 4, side_top - 4, zf), f"stopper_shaft_{tg}", "steel", "steel",
                              ko="스토퍼 연장축", spec="Ø8 SUS303"))
    for sx in (1, -1):
        parts.append(Part(bx(sx * CV["sensor_x"] - 6, sx * CV["sensor_x"] + 6, gi + gt, gi + gt + 16, zb + 15, zb + 35),
                          f"photo_sensor_{'p' if sx > 0 else 'n'}", "green", mass=0.05, ko="광전센서(끝단 도착)",
                          spec="소형 확산반사형, 가이드 관통 Ø8", src="구매"))
    # 카메라 거치대: 문형 프레임 (4040 포스트 2 + 4040 크로스빔) + 포스트별 전후 3030 삼각 브레이스 + 양면 거셋·클레비스 체결
    MT = CAM["mount"]
    ps, pw = CAM["mast_y"], PROF[MT["post"]]["w"]
    bh_ = PROF[MT["beam"]]["h"]
    bw_br = PROF[MT["brace"]]["w"]
    cam_z = G.CAM_REL
    cb = CAM["body"]
    zt0 = G.CAM_ARM_Z0                       # 크로스빔 아랫면 (915)
    z_top = zt0 + bh_                        # 크로스빔 윗면 (955)
    zp0 = z_c0 + 25                          # 포스트·삼각 브레이스 지지 선반 윗면 (100)
    xf, zbt = MT["brace_foot_x"], zp0 + MT["brace_top_dz"]
    zf = z_c0 + 40                           # 브레이스 하부 핀 기준점 (115, camera_mount.py FE 절점과 동일)
    fasteners = []

    for s, t in ((1, "L"), (-1, "R")):
        y = s * ps
        y_in, y_out = s * (ps - pw / 2), s * (ps + pw / 2)
        yn_out = "+Y" if s > 0 else "-Y"
        yn_in = "-Y" if s > 0 else "+Y"

        # 1) 포스트 베이스 브래킷: 컨베이어 사이드판 체결판 + 수평 선반 + 양측 삼각 보강 거셋 리브 + 4면 포스트 클램핑 소켓
        post_sock, post_sbolts = tslot_socket(
            (0, y, zp0), (0, y, z_top), MT["post"], 0.0, 38.0, wall=6.0, gap=0.2,
            bolt_s=(20.0,), bolt_sides=("+x", "-x", "+y" if s > 0 else "-y"), bolt_d=8.0,
        )
        base = (bx(-48, 48, *sorted((s * Wc / 2, s * (Wc / 2 + 12))), z_c0 + 7, side_top - 4)
                + bx(-48, 48, *sorted((s * Wc / 2, y_out + s * 8)), z_c0 + 7, zp0)
                + post_sock)
        rib_pts = [(s * (Wc / 2 + 12), zp0), (s * (Wc / 2 + 12), side_top - 10),
                   (s * (Wc / 2 + 22), side_top - 10), (y_out + s * 6, zp0 + 8), (y_out + s * 6, zp0)]
        base = base + plate_yz(rib_pts, -48, -40) + plate_yz(rib_pts, 40, 48)
        parts.append(Part(base, f"mast_base_bracket_{t}", "steel", "al", ko="포스트 베이스 브래킷",
                          spec="A6061-T6 일체형 L선반(t18) + 양측 삼각 보강리브(t8) + 4면 클램핑 소켓(H38), M8×5·M6×2"))
        for bx_p in (-29, 29):
            fasteners.append(shcs(bx_p, s * (Wc / 2 + 12), 156, yn_out, d=8))
        for bx_p in (-33, 33):
            fasteners.append(shcs(bx_p, s * (Wc / 2 + 12), 118, yn_out, d=6))
        fasteners.extend(post_sbolts)

        # 2) 수직 4040 포스트
        post, Lp = tslot((0, y, zp0), (0, y, z_top), MT["post"])
        parts.append(Part(post, f"camera_post_{MT['post']}_{t}", "alu", mass=prof_kg(MT["post"], Lp), ko="카메라 포스트",
                          spec=f"알루미늄 프로파일 {MT['post']} L{Lp:.0f}", src="구매(재단)"))

        # 3) 전후 삼각 브레이스 발 브래킷(4면 경사 클램핑 소켓 + 전단 웹 + M8/M6 T슬롯 볼트) 및 마이터 밀착 3030 대각 브레이스
        for sx in (1, -1):
            ptg = f"{t}{'p' if sx > 0 else 'n'}"
            # 대각 브레이스 중심선(P_top → P_pin)을 충분히 연장한 뒤 포스트 측면(|X|=20)과 하부 선반 상면(Z=zp0)에 완전 밀착 절단
            p_top_v = Vector(0.0, y, zbt)
            p_pin_v = Vector(sx * xf, y, zf)
            u_br = (p_pin_v - p_top_v).normalized()
            p_s_v = p_top_v - 45.0 * u_br
            p_e_v = p_pin_v + 55.0 * u_br
            L_ext = (p_e_v - p_s_v).length
            br, _ = tslot(tuple(p_s_v), tuple(p_e_v), MT["brace"], xdir=(0, 1, 0))
            x_cut = (-80.0, pw / 2) if sx > 0 else (-pw / 2, 80.0)
            br = (br
                  - bx(x_cut[0], x_cut[1], y - pw, y + pw, zbt - 160, zbt + 70)
                  - bx(sx * xf - 95, sx * xf + 95, y - pw, y + pw, z_c0 - 30, zp0))
            Lb_true = math.hypot(420.0 * xf / (zbt - zf) - pw / 2, (zbt - (pw / 2) * (zbt - zf) / xf) - zp0)
            parts.append(Part(br, f"camera_brace_{ptg}", "alu", mass=prof_kg(MT["brace"], Lb_true),
                              ko="카메라 포스트 삼각 대각 브레이스",
                              spec=f"알루미늄 프로파일 {MT['brace']} L{Lb_true:.0f}, 상·하 마이터 밀착 가공 + 4면 소켓 M6 체결", src="구매(재단)"))

            # 하부 발 브래킷: 브레이스 축 정렬 4면 경사 클램핑 소켓 + L선반 + 사이드판 플랜지 + 보강 웹
            pl_br = Plane(origin=p_s_v, x_dir=(Vector(0, 1, 0) - u_br * Vector(0, 1, 0).dot(u_br)).normalized(), z_dir=u_br)
            out_x_side = "+x" if s > 0 else "-x"
            out_y_side = "+y" if pl_br.y_dir.X * sx > 0 else "-y"
            in_y_side = "-y" if out_y_side == "+y" else "+y"
            sock_f, f_sbolts_hi = tslot_socket(
                tuple(p_s_v), tuple(p_e_v), MT["brace"], s_start=L_ext - 98.0, s_end=L_ext - 10.0,
                wall=6.0, gap=0.2, xdir=(0, 1, 0),
                bolt_s=(L_ext - 84.0,), bolt_sides=(out_x_side, out_y_side, in_y_side), bolt_d=6.0,
            )
            _, f_sbolts_lo = tslot_socket(
                tuple(p_s_v), tuple(p_e_v), MT["brace"], s_start=L_ext - 98.0, s_end=L_ext - 10.0,
                wall=6.0, gap=0.2, xdir=(0, 1, 0),
                bolt_s=(L_ext - 62.0,), bolt_sides=(out_x_side, out_y_side), bolt_d=6.0,
            )
            sock_f = sock_f - bx(sx * xf - 95, sx * xf + 95, y - 40, y + 40, z_c0 - 30, zp0)
            foot = (bx(*sorted((sx * 170, sx * 262)), *sorted((s * Wc / 2, s * 324)), z_c0 + 7, zp0)
                    + bx(*sorted((sx * 170, sx * 262)), *sorted((s * Wc / 2, s * (Wc / 2 + 8))), z_c0 + 7, z_c0 + 55)
                    + bx(*sorted((sx * 188, sx * 244)), *sorted((s * (Wc / 2 + 8), s * (ps - bw_br / 2 - 5.5))), zp0, z_c0 + 45)
                    + sock_f)
            parts.append(Part(foot, f"brace_foot_{ptg}", "steel", "al", ko="삼각 브레이스 하부 4면 소켓 발 브래킷",
                              spec="A6061-T6 일체형 L선반(t18) + 경사 4면 클램핑 소켓(H45) + 전단 웹, 사이드판 M8×2 + 브레이스 M6×5"))
            for fx_b in (178, 255):
                fasteners.append(shcs(sx * fx_b, s * (Wc / 2 + 8), z_c0 + 38, yn_out, d=8))
            fasteners.extend(f_sbolts_hi)
            fasteners.extend(f_sbolts_lo)

        # 4) 상부 브레이스-포스트 일체형 K-거셋 플레이트 (내·외측 양면, 4040↔3030 5 mm 단차 패드 일체형)
        k_pts = [(-20, 526), (20, 526), (58, 444), (58, 384), (20, 442), (-20, 442), (-58, 384), (-58, 444)]
        for side_tag, y_g0, y_g1, y_p0, y_p1, n_dir in (
            ("out", s * 315.1, s * 321.0, s * 310.1, s * 315.1, yn_out),
            ("in", s * 269.0, s * 274.9, s * 274.9, s * 279.9, yn_in),
        ):
            kgus = plate_xz(k_pts, y_g0, y_g1)
            for sx in (1, -1):
                pad_pts = [(sx * 20.2, 513), (sx * 58, 443), (sx * 58, 385), (sx * 20.2, 453)]
                kgus = kgus + plate_xz(pad_pts, y_p0, y_p1)
            parts.append(Part(kgus, f"brace_top_gusset_{t}_{side_tag}", "steel", "steel",
                              ko="삼각 브레이스 상부 K-거셋 플레이트",
                              spec="SS400 t6 + 5 mm 단차 보스 일체형, 포스트 M8×3 + 전후 브레이스 M6×4"))
            y_face = y_g1 if side_tag == "out" else y_g0
            for kz in (456, 486, 516):
                fasteners.append(shcs(0, y_face, kz, n_dir, d=8))
            for sx in (1, -1):
                for kx, kz in ((32.0, 461.1), (48.0, 431.6)):
                    fasteners.append(shcs(sx * kx, y_face, kz, n_dir, d=6))

        # 5) 문형 상단 모서리 거셋(외측 양면 t6) + 내측 4040 직각 다이캐스트 브래킷
        p_pts = [(y_out, z_top), (y_out, zt0 - 100), (y_in, zt0 - 100), (s * (ps - pw / 2 - 100), zt0), (s * (ps - pw / 2 - 100), z_top)]
        for sx in (1, -1):
            xg0, xg1 = (pw / 2 + 0.1, pw / 2 + 6.1) if sx > 0 else (-pw / 2 - 6.1, -pw / 2 - 0.1)
            parts.append(Part(plate_yz(p_pts, xg0, xg1), f"portal_gusset_{t}{'p' if sx > 0 else 'n'}", "steel", "steel",
                              ko="문형 모서리 거셋", spec="SS400 t6 5각형 거셋, 포스트·크로스빔 M8×5 T너트 체결"))
            xf_face = xg1 if sx > 0 else xg0
            xn_dir = "+X" if sx > 0 else "-X"
            for gy_b, gz_b in ((y, z_top - 20), (y, zt0 - 35), (y, zt0 - 80), (s * (ps - pw / 2 - 35), z_top - 20), (s * (ps - pw / 2 - 80), z_top - 20)):
                fasteners.append(shcs(xf_face, gy_b, gz_b, xn_dir, d=8))

        icb = (bx(-18, 18, *sorted((s * (ps - pw / 2 - 40), s * (ps - pw / 2 - 0.1))), zt0 - 6.1, zt0 - 0.1)
               + bx(-18, 18, *sorted((s * (ps - pw / 2 - 6.1), s * (ps - pw / 2 - 0.1))), zt0 - 40, zt0 - 0.1))
        ic_pts = [(s * (ps - pw / 2 - 0.1), zt0 - 0.1), (s * (ps - pw / 2 - 40), zt0 - 0.1), (s * (ps - pw / 2 - 0.1), zt0 - 40)]
        icb = icb + plate_yz(ic_pts, -18, -13) + plate_yz(ic_pts, 13, 18)
        parts.append(Part(icb, f"portal_inner_bracket_{t}", "alu", "al", ko="문형 내측 90° 코너 브래킷",
                          spec="다이캐스트 알루미늄 4040 전용 거셋 브래킷 40×40, M8×2", src="구매"))

    # 6) 크로스빔 + 다중 부품 정밀 카메라 마운트 (새들 클램프 + 틸트 크래들 + 보호 바이저·커넥터 + 체결 볼트류)
    beam, Lc_ = tslot((0, -(ps - pw / 2), zt0 + bh_ / 2), (0, ps - pw / 2, zt0 + bh_ / 2), MT["beam"])
    parts.append(Part(beam, f"camera_crossbeam_{MT['beam']}", "alu", mass=prof_kg(MT["beam"], Lc_), ko="카메라 크로스빔",
                      spec=f"알루미늄 프로파일 {MT['beam']} L{Lc_:.0f}", src="구매(재단)"))

    zc_top = cam_z + cb[2]                   # 카메라 상면 (905)
    saddle = (bx(-28, 28, -56, 56, zt0 - 5.0, zt0 - 0.1)
              + bx(-26, -20.1, -56, 56, zt0 - 5.0, z_top - 4.0)
              + bx(20.1, 26, -56, 56, zt0 - 5.0, z_top - 4.0))
    for sy in (1, -1):
        ear = bx(-18, 18, *sorted((sy * 46.0, sy * 54.0)), zc_top - 17.0, zt0 - 5.0) + cy(0, zc_top - 17.0, 18, *sorted((sy * 46.0, sy * 54.0)))
        saddle = saddle + ear
        for sx in (1, -1):
            fasteners.append(shcs(sx * 26.0, sy * 38.0, zt0 + bh_ / 2, "+X" if sx > 0 else "-X", d=8))
        fasteners.append(shcs(0, sy * 54.0, zc_top - 17.0, "+Y" if sy > 0 else "-Y", d=8))
        fasteners.append(shcs(11, sy * 54.0, zc_top - 9.0, "+Y" if sy > 0 else "-Y", d=5))

    cradle = (bx(-64, 64, -18.5, 18.5, zc_top + 0.1, zt0 - 5.4)
              + bx(-16, 16, -45.8, 45.8, zc_top + 0.1, zt0 - 5.4))
    for sy in (1, -1):
        arm_c = bx(-16, 16, *sorted((sy * 38.0, sy * 45.8)), zc_top - 27.0, zt0 - 5.4)
        cradle = cradle + arm_c
        for sx in (1, -1):
            cradle = cradle + bx(*sorted((sx * 48, sx * 68)), *sorted((sy * 14.6, sy * 18.5)), cam_z + 4.0, zc_top + 0.1)
    for sx in (1, -1):
        cradle = cradle + bx(*sorted((sx * 62.1, sx * 68.0)), -18.5, 18.5, cam_z + 4.0, zt0 - 5.4)
        for sy in (1, -1):
            fasteners.append(shcs(sx * 38.0, sy * 9.0, zt0 - 5.4, "+Z", d=4))

    visor = (bx(-68, 68, -21.6, -18.6, cam_z + 2.5, zc_top - 8.0)
             + bx(-68, 68, 18.6, 21.6, cam_z + 2.5, zc_top - 8.0)
             + cz(-44, 0, 6.5, zt0 - 5.3, zc_top + 17.0)
             + cy(-44, zc_top + 14.5, 4.8, -28.0, -6.0))

    light_brk = (bx(-16, 16, ps + pw / 2 + 0.1, ps + pw / 2 + 31.0, zbt + 32.0, zbt + 40.0)
                 + plate_yz([(ps + pw / 2 + 0.1, zbt + 32.0), (ps + pw / 2 + 28.0, zbt + 32.0), (ps + pw / 2 + 0.1, zbt + 10.0)], -6, 6))
    for sx_l in (-1, 1):
        fasteners.append(shcs(sx_l * 11.0, ps + pw / 2 + 18.0, zbt + 32.0, "-Z", d=4))

    io_brk = (bx(-45, 45, -(ps + pw / 2 + 22.0), -(ps + pw / 2 + 0.1), zp0 + 112.0, zp0 + 119.9)
              + bx(-45, 45, -(ps + pw / 2 + 22.0), -(ps + pw / 2 + 0.1), zp0 + 190.1, zp0 + 198.0))

    parts += [
        Part(saddle, "camera_beam_saddle", "steel", "al", ko="카메라 크로스빔 새들 클램프",
             spec="A6061-T6 경질아노다이징, 4040 T슬롯 양면 클램프 M8×4 + 피벗 요크"),
        Part(cradle, "camera_bracket", "alu", "al", ko="카메라 틸트 크래들 브래킷",
             spec="A6061-T6 U형 크래들, 피치 각도 미세조정 장공 + M8 피벗·M5 잠금 + 카메라 M4×4"),
        Part(visor, "camera_visor_guard", "dark_steel", "al", ko="카메라 보호 슈라우드 및 M12 커넥터",
             spec="A5052 t3 측면 보호 가드 + M12 X-coded GbE 직각 커넥터 스트레인릴리프"),
        Part(Pos(0, 0, cam_z + cb[2] / 2) * rgbd_body(), "rgbd_camera", "black", mass=CAM["mass"], ko="RGB-D 카메라",
             spec=CAM["type"], src="구매"),
        Part(io_brk, "rot_io_bracket", "steel", "steel", ko="회전부 I/O 박스 거치 브래킷", spec="SS400 t8 상하 브래킷, M6 T너트 체결"),
        Part(bx(-60, 60, -(ps + pw / 2 + 45), -(ps + pw / 2 + 0.2), zp0 + 120, zp0 + 190), "rot_io_box", "cabinet", mass=1.2,
             ko="회전부 I/O 박스", spec="CAN I/O, 드럼모터 드라이버, 스토퍼 버스, 단자 (−Y 포스트 외측)", src="구매/조립"),
        Part(light_brk, "status_light_bracket", "steel", "al", ko="상태 표시등 거치 브래킷", spec="A6061 L형 리브 브래킷, 포스트 T슬롯 체결"),
        Part(Compound(children=fasteners), "camera_mount_fasteners", "dark_steel", "steel",
             ko="카메라 거치대·삼각 브레이스 체결 볼트 세트", spec="SCM435 흑착색 렌치볼트(M8/M6/M5/M4) + 평와셔·T너트 일체", src="구매"),
    ]
    for (seg, col, tag) in status_tower(0, ps + pw / 2 + 16, zbt + 40):
        parts.append(Part(seg, f"status_light_{tag}", col, mass=0.05, ko="상태 표시등(3색 적층)", spec="24V LED 3색 + 부저", src="구매"))
    for x, r in CAM_LENSES:
        parts.append(Part(cz(x, 0, r, cam_z - 1, cam_z + 0.5), f"camera_lens_{x:+d}", "lens", mass=0,
                          ko="카메라 렌즈창(표시)", spec="—", src="구매"))
    return parts


def g_belt():
    zc, pr, t = G.PULLEY_ZC, CV["pulley_d"] / 2, CV["belt_t"]
    px, w = CV["pulley_x"], CV["belt_width"] / 2
    outer = bx(-px, px, -w, w, zc - pr - t, zc + pr + t) + cy(px, zc, pr + t, -w, w) + cy(-px, zc, pr + t, -w, w)
    inner = bx(-px, px, -w - 1, w + 1, zc - pr, zc + pr) + cy(px, zc, pr, -w - 1, w + 1) + cy(-px, zc, pr, -w - 1, w + 1)
    return [Part(outer - inner, "conv_belt_PU", "belt", "pu", ko="평벨트", spec=f"PU 폭{CV['belt_width']} t{CV['belt_t']}, 무단 이음",
                 src="구매")]


def g_finger():
    """스토퍼 손가락 (로컬 원점 = 회전축, +X 방향으로 뻗음, 두께는 Z 0~12)."""
    ln = CV["stopper_len"]
    return [Part(cz(0, 0, 10, 0, 12), "finger_hub", "steel", "steel", ko="스토퍼 허브", spec="S45C"),
            Part(bx(10, ln, -6, 6, 0, 12), "finger_bar", "stop", "steel", ko="스토퍼 손가락", spec="S45C 12x12"),
            Part(bx(ln, ln + 10, -6, 6, 0, 12), "finger_pad", "pu", "pu", ko="스토퍼 우레탄 패드", spec="우레탄 Hs90")]


L_ = LF["arm_length"]
GROUPS = OrderedDict([
    ("rover_body", g_rover_body), ("wheel", g_wheel), ("lift_fixed", g_lift_fixed), ("slider", g_slider),
    ("armA", g_armA), ("armB", g_armB), ("top_fixed", g_top_fixed), ("rot", g_rot), ("belt", g_belt), ("finger", g_finger),
])
WHEELS = [(sx * RV["wheelbase"] / 2, sy * RV["track"] / 2) for sx in (1, -1) for sy in (1, -1)]
FINGERS = [(sx, s) for sx in (1, -1) for s in (1, -1)]


def finger_angle(sx, s, deployed):
    return (-90 if s > 0 else 90) if deployed else (180 if sx > 0 else 0)


# ============================================================ 자세별 배치
def placements(theta, phi=0.0, deployed=True):
    """(그룹, 인스턴스명, Location) 목록."""
    th = math.radians(theta)
    c, h = L_ * math.cos(th), L_ * math.sin(th)
    mx, mz = G.XF + c / 2, G.Z_PIV_B + h / 2
    lt = G.lift_top_z(theta)
    topL = Pos(0, 0, lt)
    rotL = topL * Rot(0, 0, phi)
    pl = [("rover_body", "rover_body", Pos(0, 0, 0)), ("lift_fixed", "lift_fixed", Pos(0, 0, 0)),
          ("slider", "slider", Pos(G.slider_x(theta), 0, G.Z_PIV_B)),
          ("armA", "armA", Pos(mx, 0, mz) * Rot(0, -theta, 0)),
          ("armB", "armB", Pos(mx, 0, mz) * Rot(0, theta, 0)),
          ("top_fixed", "top_fixed", topL), ("rot", "rot", rotL), ("belt", "belt", rotL)]
    for i, (x, y) in enumerate(WHEELS):
        pl.append(("wheel", f"wheel_{i}", Pos(x, y, RV["wheel_diameter"] / 2)))
    zf = G.BELT_REL + CV["stopper_z_above_belt"]
    for sx, s in FINGERS:
        pl.append(("finger", f"finger_{'p' if sx > 0 else 'n'}{'L' if s > 0 else 'R'}",
                   rotL * Pos(sx * CV["stopper_x"], s * CV["stopper_y"], zf) * Rot(0, 0, finger_angle(sx, s, deployed))))
    return pl


def payload_part(theta, phi=0.0):
    l, w, h = PL["demo_box"]
    shp = Pos(0, 0, G.lift_top_z(theta)) * Rot(0, 0, phi) * Pos(0, 0, G.BELT_REL + h / 2) * Box(l, w, h)
    return Part(shp, "payload_demo_box_600x400x280", "box", mass=PL["demo_mass"], ko="데모 물품", src="—")


def bellows_part(theta):
    lt = G.lift_top_z(theta)
    o = bx(-396, 396, -270, 270, RV["deck_z"], lt)
    i = bx(-390, 390, -264, 264, RV["deck_z"] - 1, lt + 1)
    return Part(o - i, "lift_bellows", "bellows", mass=2.5, ko="리프트 벨로즈 커버(끼임 방지)",
                spec="나일론 코팅 직물 주름 벨로즈 792x540 (리프트 서보 Kinco L158 수용), 접힘 ≤ 200, 신장 ≥ 600", src="구매")


# ============================================================ 실행
def labeled(shape, label, color):
    shape.label = label
    shape.color = Color(*COL[color])
    return shape


def world_parts(lib, theta, phi=0.0, deployed=True, extras=True):
    out = []
    for grp, inst, loc in placements(theta, phi, deployed):
        for p in lib[grp]:
            out.append((grp, inst, p, loc * p.shape))
    if extras:
        out.append(("payload", "payload", payload_part(theta, phi), None))
        out.append(("cover", "cover", bellows_part(theta), None))
    return [(g, i, p, s if s is not None else p.shape) for g, i, p, s in out]


def to_compound(items, label):
    kids = []
    by_inst = OrderedDict()
    for g, inst, p, s in items:
        by_inst.setdefault(inst, []).append(labeled(s, p.label, p.color))
    for inst, ss in by_inst.items():
        kids.append(Compound(children=ss, label=inst))
    return Compound(children=kids, label=label)


def bbox_of(s):
    b = s.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)


def overlap(a, b, tol=0.05):
    return not (a[3] < b[0] + tol or b[3] < a[0] + tol or a[4] < b[1] + tol or b[4] < a[1] + tol or a[5] < b[2] + tol or b[5] < a[2] + tol)


MESH_PAIRS = [{"slewing_outer_ring_gear", "pinion_gear"}]   # 물림 기어쌍 (치형 근사라 체적 검사에서 제외)


def _sub_solids(s, b_top):
    ss = s.solids()
    if len(ss) <= 1:
        return [(s, b_top)]
    return [(sub, bbox_of(sub)) for sub in ss]


def interferences(items, only_moving=False, rigid_pairs_done=None):
    """모든 부품 쌍 교차 체적 (> 1 mm3). 다중 솔리드 Compound는 충돌 후보일 때만 지연 분해해 고속 검사."""
    sol = [(g, inst, p.label, s, bbox_of(s)) for g, inst, p, s in items]
    sub_cache = {}

    def get_subs(idx, s, b_top):
        res = sub_cache.get(idx)
        if res is None:
            res = _sub_solids(s, b_top)
            sub_cache[idx] = res
        return res

    hits, n_bool = [], 0
    for i in range(len(sol)):
        for j in range(i + 1, len(sol)):
            gi, ii, li, si, bi = sol[i]
            gj, ij, lj, sj, bj = sol[j]
            same = ii == ij
            if same:
                if rigid_pairs_done is None or (ii.split("_")[0], li, lj) in rigid_pairs_done:
                    continue
                rigid_pairs_done.add((ii.split("_")[0], li, lj))
            if not overlap(bi, bj) or {li, lj} in MESH_PAIRS:
                continue
            v = 0.0
            for sa, ba in get_subs(i, si, bi):
                for sb, bb in get_subs(j, sj, bj):
                    if not overlap(ba, bb):
                        continue
                    n_bool += 1
                    r = sa & sb
                    if r is not None:
                        v += r.volume
            if v > 1.0:
                hits.append({"a": f"{ii}/{li}", "b": f"{ij}/{lj}", "volume_mm3": round(v, 1)})
    return hits, n_bool


def mass_budget(lib):
    groups, rows = OrderedDict(), []
    for g, parts in lib.items():
        M = sx = sy = sz = Izz = 0.0
        for p in parts:
            m = p.kg()
            c = p.cg_local()
            bb = bbox_of(p.shape)
            M += m
            sx += m * c[0]
            sy += m * c[1]
            sz += m * c[2]
            Izz += m * (c[0] ** 2 + c[1] ** 2) * 1e-6 + m * ((bb[3] - bb[0]) ** 2 + (bb[4] - bb[1]) ** 2) / 12 * 1e-6
            rows.append({"group": g, "label": p.label, "ko": p.ko, "spec": p.spec, "src": p.src,
                         "material": p.mat or "카탈로그", "mass_kg": round(m, 3)})
        groups[g] = {"mass": round(M, 3), "cg_local": [round(v / M, 1) if M else 0 for v in (sx, sy, sz)],
                     "Izz_kgm2": round(Izz, 4)}
    return groups, rows


def write_bom(rows, counts):
    agg = OrderedDict()
    for r in rows:
        if r["group"] in ("rover_body", "wheel") or r["spec"] == "—":   # ROVER-X·표시용 형상 제외
            continue
        key = (r["ko"], r["spec"])
        n = counts.get(r["group"], 1)
        matko = {"steel": "강", "al": "알루미늄", "al_profile": "알루미늄 프로파일", "al_channel": "알루미늄 채널", "pu": "우레탄/PU"}
        a = agg.setdefault(key, {"그룹": r["group"], "품명": r["ko"], "사양": r["spec"], "구분": r["src"], "재질": matko.get(r["material"], r["material"]),
                                 "수량": 0, "단중(kg)": r["mass_kg"], "labels": []})
        a["수량"] += n
        a["labels"].append(r["label"])
    path = ROOT / "bom" / "bom_detail.csv"
    path.parent.mkdir(exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["No", "모듈", "품명", "사양", "구분", "재질", "수량", "단중(kg)", "소계(kg)", "CAD 라벨"])
        mod = {"lift_fixed": "리프트(고정)", "slider": "리프트(슬라이더)", "armA": "리프트(A암)", "armB": "리프트(B암)",
               "top_fixed": "회전(고정측)", "rot": "회전부·컨베이어·비전", "belt": "컨베이어", "finger": "컨베이어(스토퍼)", "cover": "커버"}
        for i, a in enumerate(agg.values(), 1):
            w.writerow([i, mod.get(a["그룹"], a["그룹"]), a["품명"], a["사양"], a["구분"], a["재질"], a["수량"], a["단중(kg)"],
                        round(a["단중(kg)"] * a["수량"], 2), " ".join(sorted(set(a["labels"])))])
    return len(agg)


def main():
    t0 = time.time()
    OUT.mkdir(exist_ok=True)
    (OUT / "modules").mkdir(exist_ok=True)
    WEBM.mkdir(parents=True, exist_ok=True)
    lib = OrderedDict((k, fn()) for k, fn in GROUPS.items())
    counts = {"wheel": 4, "finger": 4}
    report = {"revision": P["revision"], "units": "mm", "note": "ROVER-X 형상은 추정 외곽. 기어는 피치원으로 모델링(맞물림=접선).",
              "groups": {k: len(v) for k, v in lib.items()}, "configs": {}}

    # --- 형상 유효성
    bad = [f"{g}/{p.label}" for g, ps in lib.items() for p in ps if not (p.shape.is_valid and p.shape.volume > 0)]
    report["invalid_solids"] = bad

    # --- 대표 자세 STEP + 전 부품 간섭
    rigid_done = set()
    for name, th in (("lowered", G.TH0), ("raised", G.TH1)):
        items = world_parts(lib, th)
        comp = to_compound(items, f"ROVERX_transfer_AMR_{name}")
        export_step(comp, str(OUT / f"assembly_{name}.step"))
        hits, nb = interferences(items, rigid_pairs_done=rigid_done)
        bb = comp.bounding_box()
        belt = [s for g, i, p, s in items if p.label == "conv_belt_PU"][0]
        bz = belt.bounding_box().max.Z
        report["configs"][name] = {
            "theta_deg": th, "belt_z_cad": round(bz, 2), "belt_z_geom": round(G.belt_z(th), 2),
            "belt_matches": abs(bz - G.belt_z(th)) < 0.5, "solids": len(items), "boolean_checks": nb,
            "bbox": {"x": [round(bb.min.X), round(bb.max.X)], "y": [round(bb.min.Y), round(bb.max.Y)],
                     "z": [round(bb.min.Z), round(bb.max.Z)]},
            "interference": hits,
        }
        print(name, "solids", len(items), "checks", nb, "hits", hits, f"{time.time() - t0:.0f}s")

    # --- 리프트 θ 전 구간 (2° 간격) × 회전 0/45/90/180° × 스토퍼 전개/후퇴 (움직이는 강체 사이만)
    sweep = []
    thetas = [G.TH0 + i * 2 for i in range(int((G.TH1 - G.TH0) / 2) + 1)]
    if thetas[-1] != G.TH1:
        thetas.append(G.TH1)
    cases = [(th, 0, True) for th in thetas] + [(th, ph, dep) for th in (G.TH0, G.TH1) for ph in (45, 90, 180) for dep in (True, False)]
    for th, ph, dep in cases:
        items = world_parts(lib, th, ph, dep, extras=True)
        hits, nb = interferences(items, rigid_pairs_done=set(rigid_done))
        sweep.append({"theta": th, "rot": ph, "stopper_deployed": dep, "checks": nb, "hits": hits})
    report["sweep"] = {"cases": len(sweep), "total_hits": sum(len(s["hits"]) for s in sweep),
                       "hits": [s for s in sweep if s["hits"]], "thetas": thetas}
    print("sweep cases", len(sweep), "hits", report["sweep"]["total_hits"], f"{time.time() - t0:.0f}s")

    # --- 그룹별 STEP / GLB (로컬 좌표)
    for g, parts in lib.items():
        comp = Compound(children=[labeled(p.shape, p.label, p.color) for p in parts], label=g)
        export_step(comp, str(OUT / "modules" / f"{g}.step"))
        if g != "belt":
            export_gltf(comp, str(WEBM / f"{g}.glb"), binary=True, linear_deflection=0.25, angular_deflection=0.3)
    report["glb_kb"] = {f.stem: round(f.stat().st_size / 1024) for f in sorted(WEBM.glob("*.glb"))}

    # --- 질량 / BOM
    groups, rows = mass_budget(lib)
    cover = bellows_part(G.TH0)
    groups["cover"] = {"mass": cover.mass, "cg_local": [0, 0, 0], "Izz_kgm2": 0}
    rows.append({"group": "cover", "label": cover.label, "ko": cover.ko, "spec": cover.spec, "src": cover.src,
                 "material": "카탈로그", "mass_kg": cover.mass})
    for k in ("wheel", "finger"):
        groups[k]["count"] = counts[k]
    mb = {"revision": P["revision"], "note": "그룹 질량·로컬 무게중심(mm). ROVER-X는 추정 질량(휠 포함).",
          "frames": {"rover_body": "world", "wheel": "휠 중심", "lift_fixed": "world", "slider": "B암 하단 크로스축 중심",
                     "armA": "중앙핀", "armB": "중앙핀", "top_fixed": "리프트 상판 윗면", "rot": "리프트 상판 윗면(회전)",
                     "belt": "리프트 상판 윗면(회전)", "finger": "스토퍼 회전축", "cover": "—"},
          "groups": groups, "parts": rows}
    (ROOT / "docs" / "mass_budget.json").write_text(json.dumps(mb, ensure_ascii=False, indent=1), encoding="utf-8")
    report["bom_lines"] = write_bom(rows, counts)
    upper = sum(v["mass"] * v.get("count", 1) for k, v in groups.items() if k not in ("rover_body", "wheel"))
    report["upper_mass_kg"] = round(upper, 1)
    report["elapsed_s"] = round(time.time() - t0)
    (OUT / "validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("invalid_solids", "glb_kb", "bom_lines", "upper_mass_kg", "elapsed_s")}, ensure_ascii=False))
    for k, v in groups.items():
        print(f"  {k:11s} {v['mass']:7.2f} kg  cg {v['cg_local']}")
    # 질량이 갱신됐으므로 계산서·웹 파라미터 재생성
    import runpy
    runpy.run_path(str(Path(__file__).resolve().parent / "calc.py"), run_name="calc_from_cad")
    print("calc.py 재실행 완료 → docs/calc_results.json, web/params.js")


if __name__ == "__main__":
    main()
