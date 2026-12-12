"""소형 3D 골조 유한요소 (numpy만 사용) — 카메라 거치대 고유진동수·관성 처짐 계산용.

단위: mm, N, tonne(=1000 kg)  → 고유값 ω²[1/s²]이 그대로 나옴.
요소
  beam  : 12자유도 오일러-베르누이 보 (일관 질량행렬)
  truss : 축력 부재 (브레이스, 양끝 핀 가정 = 보수적)
  spring: 두 절점 사이 6자유도 대각 스프링 (프로파일 체결부 회전 강성)
  ground: 절점-지면 6자유도 스프링 (베이스 브래킷)
"""
import math

import numpy as np

E_AL, G_AL, RHO_AL = 69000.0, 26000.0, 2.70e-9      # MPa, MPa, t/mm³


class Frame:
    def __init__(self):
        self.nodes, self.beams, self.trusses, self.springs, self.grounds, self.masses = {}, [], [], [], [], {}

    # ---- 모델 정의
    def node(self, name, xyz):
        self.nodes[name] = np.array(xyz, float)
        return name

    def beam(self, a, b, sec, ref=(0, 0, 1), n=4, E=E_AL, G=G_AL):
        """a→b 를 n분할. sec = {A, Iy, Iz, J, kg_m}; Iz = 국부 y방향 처짐 강성(ref 방향이 국부 y)."""
        pa, pb = self.nodes[a], self.nodes[b]
        prev = a
        for i in range(1, n + 1):
            nm = b if i == n else self.node(f"{a}>{b}#{i}", pa + (pb - pa) * i / n)
            self.beams.append((prev, nm, sec, np.array(ref, float), E, G))
            prev = nm

    def truss(self, a, b, sec, E=E_AL):
        self.trusses.append((a, b, sec, E))

    def spring(self, a, b, k6):
        self.springs.append((a, b, np.array(k6, float)))

    def ground(self, a, k6):
        self.grounds.append((a, np.array(k6, float)))

    def mass(self, a, kg):
        self.masses[a] = self.masses.get(a, 0.0) + kg / 1000.0

    # ---- 조립
    def _assemble(self):
        names = list(self.nodes)
        idx = {n: i for i, n in enumerate(names)}
        N = 6 * len(names)
        K, M = np.zeros((N, N)), np.zeros((N, N))

        def dofs(*ns):
            return np.concatenate([np.arange(6 * idx[n], 6 * idx[n] + 6) for n in ns])

        for a, b, sec, ref, E, G in self.beams:
            d = self.nodes[b] - self.nodes[a]
            L = np.linalg.norm(d)
            ex = d / L
            r = ref if abs(np.dot(ref, ex)) < 0.99 else np.array([1.0, 0, 0]) if abs(ex[0]) < 0.9 else np.array([0, 1.0, 0])
            ez = np.cross(ex, r); ez /= np.linalg.norm(ez)
            ey = np.cross(ez, ex)
            lam = np.vstack([ex, ey, ez])
            T = np.kron(np.eye(4), lam)
            A, Iy, Iz, J = sec["A"], sec["Iy"], sec["Iz"], sec["J"]
            k = np.zeros((12, 12))
            ea, gj = E * A / L, G * J / L
            k[[0, 6], [0, 6]] = ea; k[0, 6] = k[6, 0] = -ea
            k[[3, 9], [3, 9]] = gj; k[3, 9] = k[9, 3] = -gj
            for (v, t, I, sgn) in ((1, 5, Iz, 1), (2, 4, Iy, -1)):
                c1, c2, c3, c4 = 12 * E * I / L**3, 6 * E * I / L**2, 4 * E * I / L, 2 * E * I / L
                v2, t2 = v + 6, t + 6
                k[v, v] = k[v2, v2] = c1; k[v, v2] = k[v2, v] = -c1
                k[t, t] = k[t2, t2] = c3; k[t, t2] = k[t2, t] = c4
                for (i, j, val) in ((v, t, sgn * c2), (v, t2, sgn * c2), (v2, t, -sgn * c2), (v2, t2, -sgn * c2)):
                    k[i, j] = k[j, i] = val
            m = np.zeros((12, 12))
            rho_l = sec["kg_m"] / 1000.0 / 1000.0          # t/mm
            mt = rho_l * L
            m[0, 0] = m[6, 6] = mt / 3; m[0, 6] = m[6, 0] = mt / 6
            Ip = (Iy + Iz) / A
            m[3, 3] = m[9, 9] = mt * Ip / 3; m[3, 9] = m[9, 3] = mt * Ip / 6
            for (v, t, sgn) in ((1, 5, 1), (2, 4, -1)):
                v2, t2 = v + 6, t + 6
                f = mt / 420
                m[v, v] = m[v2, v2] = 156 * f; m[v, v2] = m[v2, v] = 54 * f
                m[t, t] = m[t2, t2] = 4 * L * L * f; m[t, t2] = m[t2, t] = -3 * L * L * f
                for (i, j, val) in ((v, t, sgn * 22 * L * f), (v, t2, -sgn * 13 * L * f), (v2, t, sgn * 13 * L * f), (v2, t2, -sgn * 22 * L * f)):
                    m[i, j] = m[j, i] = val
            D = dofs(a, b)
            K[np.ix_(D, D)] += T.T @ k @ T
            M[np.ix_(D, D)] += T.T @ m @ T
        for a, b, sec, E in self.trusses:
            d = self.nodes[b] - self.nodes[a]
            L = np.linalg.norm(d)
            e = d / L
            kk = E * sec["A"] / L * np.outer(e, e)
            ta, tb = dofs(a)[:3], dofs(b)[:3]
            for (p, q, s) in ((ta, ta, 1), (tb, tb, 1), (ta, tb, -1), (tb, ta, -1)):
                K[np.ix_(p, q)] += s * kk
            mt = sec["kg_m"] / 1e6 * L
            for t in (ta, tb):
                M[t, t] += mt / 2
        for a, b, k6 in self.springs:
            da, db = dofs(a), dofs(b)
            for i in range(6):
                K[da[i], da[i]] += k6[i]; K[db[i], db[i]] += k6[i]
                K[da[i], db[i]] -= k6[i]; K[db[i], da[i]] -= k6[i]
        for a, k6 in self.grounds:
            da = dofs(a)
            K[da, da] += k6
        for a, mt in self.masses.items():
            da = dofs(a)
            M[da[:3], da[:3]] += mt
        M[np.diag_indices(N)] += 1e-12                   # 질량 없는 회전 자유도 안정화
        return names, idx, K, M

    # ---- 해석
    def modes(self, probe, n=3):
        names, idx, K, M = self._assemble()
        L = np.linalg.cholesky(M)
        Li = np.linalg.inv(L)
        w2, V = np.linalg.eigh(Li @ K @ Li.T)
        V = Li.T @ V
        out = []
        p = 6 * idx[probe]
        for i in range(len(w2)):
            if len(out) >= n:
                break
            f = math.sqrt(max(w2[i], 0)) / (2 * math.pi)
            if f < 0.5:
                continue
            u = V[p:p + 3, i]
            ax = "XYZ"[int(np.argmax(np.abs(u)))]
            out.append({"f_Hz": round(f, 1), "dir": ax})
        return out

    def inertial(self, probe, acc_ms2, axis):
        """전 질량에 axis 방향 가속도 acc 작용 시 probe 변위[mm]·회전[deg]."""
        names, idx, K, M = self._assemble()
        a = np.zeros(K.shape[0])
        a[np.arange(len(names)) * 6 + "XYZ".index(axis)] = acc_ms2 * 1000.0   # mm/s²
        u = np.linalg.solve(K, M @ a)
        p = 6 * idx[probe]
        return {"disp_mm": round(float(np.linalg.norm(u[p:p + 3])), 4),
                "rot_deg": round(math.degrees(float(np.linalg.norm(u[p + 3:p + 6]))), 4)}

    def total_kg(self):
        kg = sum(s["kg_m"] * np.linalg.norm(self.nodes[b] - self.nodes[a]) / 1000 for a, b, s, *_ in self.beams)
        kg += sum(s["kg_m"] * np.linalg.norm(self.nodes[b] - self.nodes[a]) / 1000 for a, b, s, _ in self.trusses)
        return float(kg + sum(self.masses.values()) * 1000)


def section(P, name, rot90=False):
    """params.json profiles[name] → 요소 단면. rot90 이면 국부 y/z 강성 교환."""
    s = P["profiles"][name]
    Iy, Iz = (s["I_strong"], s["I_weak"]) if "I_strong" in s else (s["I"], s["I"])
    if rot90:
        Iy, Iz = Iz, Iy
    return {"A": s["A"], "Iy": Iy, "Iz": Iz, "J": s["J_factor"] * (Iy + Iz), "kg_m": s["kg_m"]}


def block(b, h, mat="al"):
    """사각 블록(브래킷) 단면: 국부 y폭 b, 국부 z높이 h."""
    A = b * h
    dens = 2.7 if mat == "al" else 7.85
    return {"A": A, "Iy": b * h**3 / 12, "Iz": h * b**3 / 12, "J": 0.14 * max(b, h) * min(b, h)**3, "kg_m": dens * A / 1000}
