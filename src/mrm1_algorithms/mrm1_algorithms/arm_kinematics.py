"""Kinematika lengan GH-SR (lift + 4 sendi revolut) -- tidak ada import ROS di sini.

Implementasi langsung Bab 3.3 proposal TA (Ikmal Al Ais), nomor persamaan
dicantumkan di setiap baris supaya bisa dicocokkan dengan dokumen:

  (3.1)-(3.5)   batas ruang kerja        -> workspace_limits()
  (3.7)-(3.11)  cek jangkauan & reposisi -> check_reach()
  (3.12)-(3.26) IK dekomposisi geometris -> solve_ik()
  (3.27)-(3.34) FK verifikasi + galat    -> forward_kinematics(), position_error()

Sumbu putar theta1: proposal menganggapnya di sumbu lift. Pada MRM1 sumbu pan
berada pan_x di depan sumbu tiang, jadi target digeser -pan_x sebelum (3.7)
dan FK ditambah +pan_x setelah (3.33); untuk PROPOSAL_PARAMS pan_x = 0 sehingga
rumus identik dengan proposal.

Konvensi sudut = "konvensi simpangan" proposal: theta2 = theta3 = theta4 = 0
berarti lengan lurus mendatar, positif = ke atas. Kerangka {0} = pangkal lift
(sumbu Z ke atas). Konversi ke sudut joint URDF/firmware MRM1 (yang nol-nya
berbeda) ada di proposal_to_urdf() / urdf_to_proposal().
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# Toleransi numerik untuk perbandingan batas (hindari gagal karena 1e-16).
_EPS = 1e-9


@dataclass(frozen=True)
class ArmParams:
    """Parameter geometris Tabel 3.1 / 3.4. Semua dalam meter dan radian."""
    l1: float            # tautan bahu -> siku
    l2: float            # tautan siku -> pergelangan
    d1: float            # offset mendatar sumbu lift -> bahu
    d4: float            # panjang gripper (pergelangan -> ujung)
    h0: float            # tinggi dasar lift tetap terhadap {0}
    dl_max: float        # perpanjangan lift maksimum (dL in [0, dl_max])
    theta1_lim: Tuple[float, float]
    theta2_lim: Tuple[float, float]
    theta3_lim: Tuple[float, float]
    theta4_lim: Tuple[float, float]
    pan_x: float = 0.0   # sumbu tiang -> sumbu pan (mendatar ke depan)


# Nilai desain persis seperti Tabel 3.1 proposal.
PROPOSAL_PARAMS = ArmParams(
    l1=0.255, l2=0.300, d1=0.075, d4=0.100, h0=0.25, dl_max=0.48,
    theta1_lim=(-math.pi, math.pi),
    theta2_lim=(-math.pi / 2, math.pi / 2),
    theta3_lim=(-2 * math.pi / 3, 2 * math.pi / 3),
    theta4_lim=(-math.pi / 2, math.pi / 2),
)

# Offset URDF/firmware -> konvensi simpangan. Diturunkan dari origin rpy & axis
# di mrm1_description/urdf/arm/arm_links.urdf.xacro:
#   shoulder: rpy(0,-pi/2,0), axis -Y  -> q=0 lengan atas TEGAK   -> theta2 = q + pi/2
#   elbow   : rpy(0, pi,  0), axis -Y  -> q=0 lengan bawah terlipat -> theta3 = q - pi
#   wrist   : rpy 0,          axis +Y  -> +q menunduk               -> theta4 = -q
#   pan     : axis +Z                                               -> theta1 = q
_SHOULDER_OFFSET = math.pi / 2
_ELBOW_OFFSET = -math.pi


def _real_params() -> ArmParams:
    # Batas joint URDF/firmware (hard-stop terukur 2026-10-05, arm.ino JOINT_MIN/MAX).
    pan = (-0.49, 0.53)
    # Batas atas OPERASIONAL -3 deg (hard-stop 0.35): di sekitar lengan atas tegak ada
    # hambatan mekanis/kabel -- beban shoulder 0 deg 70 % vs -3 deg 23 %, dan memaksa
    # tepat 0 deg membuat kedua servo overload (uji 2026-10-27).
    shoulder = (-1.79, -0.0524)
    elbow = (-0.08, 3.30)
    wrist = (-1.87, 1.87)
    return ArmParams(
        # Diukur ulang 2026-10-21 (lengan lurus, mendatar dari sumbu tiang): pan 5,
        # shoulder 5, wrist 50, ujung 60 cm; shoulder->elbow 20, elbow->wrist 25 cm.
        # Shoulder tepat di sumbu pan -> d1 = 0, sumbu pan pan_x = 5 cm di depan tiang.
        # 2026-10-28: lengan atas dipotong 2,5 cm oleh user (20 -> 17,5 cm) untuk
        # mengurangi torsi shoulder; servo gripper dilepas (panjang gripper tetap).
        l1=0.175, l2=0.25, d1=0.0, d4=0.10, pan_x=0.05,
        # Bahu 27..50 cm dari tanah, atas base (mast_link) 9 cm dari tanah
        # (diukur 2026-10-21) -> 0.18..0.41 m di atas {0}. Travel 23 cm = firmware 22.7 cm.
        h0=0.18, dl_max=0.41 - 0.18,
        theta1_lim=pan,
        theta2_lim=(shoulder[0] + _SHOULDER_OFFSET, shoulder[1] + _SHOULDER_OFFSET),
        theta3_lim=(elbow[0] + _ELBOW_OFFSET, elbow[1] + _ELBOW_OFFSET),
        theta4_lim=(-wrist[1], -wrist[0]),
    )


# Dimensi & batas robot MRM1 fisik (bukan nilai desain proposal).
MRM1_REAL_PARAMS = _real_params()


@dataclass
class WorkspaceLimits:
    beta3_min: float     # (3.1) rad
    d_min: float         # (3.2)
    d_max: float         # (3.3)
    p_min: float         # (3.4)
    p_max: float         # (3.5)
    p_ref: float         # (3.10)


def workspace_limits(params: ArmParams) -> WorkspaceLimits:
    """Persamaan (3.1)-(3.5) dan (3.10)."""
    # Simpangan lipat maksimum siku = batas terjauh dari nol di sisi mana pun.
    theta3_max = max(abs(params.theta3_lim[0]), abs(params.theta3_lim[1]))
    beta3_min = max(0.0, math.pi - theta3_max)                                   # (3.1)
    d_min = math.sqrt(params.l1 ** 2 + params.l2 ** 2
                      - 2 * params.l1 * params.l2 * math.cos(beta3_min))         # (3.2)
    d_max = params.l1 + params.l2                                                # (3.3)
    p_min = params.d1 + d_min + params.d4                                        # (3.4)
    p_max = params.d1 + d_max + params.d4                                        # (3.5)
    p_ref = (p_min + p_max) / 2                                                  # (3.10)
    return WorkspaceLimits(beta3_min, d_min, d_max, p_min, p_max, p_ref)


@dataclass
class ReachCheck:
    p: float                 # (3.7)
    reachable: bool          # (3.8)
    phi_target: float        # (3.9)  arah hadap platform
    delta_p: float           # (3.11) >0 maju, <0 mundur, 0 bila terjangkau


def check_reach(target: Tuple[float, float, float], params: ArmParams,
                p_max_work: Optional[float] = None, p_ref: Optional[float] = None,
                p_min_work: Optional[float] = None) -> ReachCheck:
    """Persamaan (3.7)-(3.11): apakah target perlu reposisi mobile base.

    p_max_work / p_ref (opsional, None = proposal): batas jangkauan KERJA yang lebih
    pendek dari p_max geometris, karena torsi shoulder di robot asli tidak mampu
    menahan lengan terentang lama. Target di p_max_work < p <= p_max dianggap perlu
    reposisi mendekat ke p_ref. p_min_work sama untuk sisi dekat (mis. batas atas
    shoulder operasional membuat p kecil tak terjangkau dengan aturan lift Pers. 3.13).
    """
    xt, yt, _ = target
    xt -= params.pan_x                     # ke sumbu putar theta1 (0 di proposal)
    lim = workspace_limits(params)
    p_high = lim.p_max if p_max_work is None else min(lim.p_max, p_max_work)
    p_low = lim.p_min if p_min_work is None else max(lim.p_min, p_min_work)
    ref = lim.p_ref if p_ref is None else p_ref
    p = math.hypot(xt, yt)                                                       # (3.7)
    reachable = p_low - _EPS <= p <= p_high + _EPS                               # (3.8)
    phi_target = math.atan2(yt, xt)                                              # (3.9)
    delta_p = 0.0 if reachable else p - ref                                      # (3.11)
    return ReachCheck(p, reachable, phi_target, delta_p)


@dataclass
class JointSolution:
    """Konfigurasi sendi (konvensi simpangan) + seluruh besaran bantu."""
    config: str              # 'elbow-up' / 'elbow-down'
    d_l: float
    theta1: float
    theta2: float
    theta3: float
    theta4: float
    within_limits: bool = True
    violations: List[str] = field(default_factory=list)

    def as_tuple(self) -> Tuple[float, float, float, float, float]:
        return (self.d_l, self.theta1, self.theta2, self.theta3, self.theta4)


@dataclass
class IkResult:
    ok: bool
    reason: str
    reach: ReachCheck
    # Besaran bantu (None bila gagal sebelum dihitung)
    z_s: Optional[float] = None      # (3.14)
    r: Optional[float] = None        # (3.15)
    s: Optional[float] = None        # (3.16)
    d: Optional[float] = None        # (3.17)
    beta1: Optional[float] = None    # (3.19)
    beta2: Optional[float] = None    # (3.20)
    beta3: Optional[float] = None    # (3.23)
    candidates: List[JointSolution] = field(default_factory=list)
    best: Optional[JointSolution] = None


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _acos_safe(x: float) -> float:
    # Pembulatan floating point bisa memberi 1.0000000002 tepat di batas d_max.
    return math.acos(_clamp(x, -1.0, 1.0))


def _check_limits(sol: JointSolution, params: ArmParams) -> JointSolution:
    checks = (
        ('dL', sol.d_l, (0.0, params.dl_max)),
        ('theta1', sol.theta1, params.theta1_lim),
        ('theta2', sol.theta2, params.theta2_lim),
        ('theta3', sol.theta3, params.theta3_lim),
        ('theta4', sol.theta4, params.theta4_lim),
    )
    for name, value, (low, high) in checks:
        if not low - _EPS <= value <= high + _EPS:
            sol.violations.append(name)
    sol.within_limits = not sol.violations
    return sol


def solve_ik(target: Tuple[float, float, float], params: ArmParams,
             current: Optional[Tuple[float, float, float, float, float]] = None,
             p_max_work: Optional[float] = None, p_ref: Optional[float] = None,
             p_min_work: Optional[float] = None) -> IkResult:
    """IK geometris Subbab 3.3.7-3.3.10. target = G_base (x_t, y_t, z_t) di {0}.

    current = (dL, theta1..theta4) saat ini; dipakai memilih kandidat dengan
    perubahan konfigurasi terkecil. Tanpa current, elbow-up diutamakan.
    """
    xt, yt, zt = target
    reach = check_reach(target, params, p_max_work, p_ref, p_min_work)
    if not reach.reachable:
        arah = 'maju' if reach.delta_p > 0 else 'mundur'
        return IkResult(False, f'p={reach.p:.3f} m di luar [p_min, p_max]; '
                               f'reposisi {arah} {abs(reach.delta_p):.3f} m', reach)

    lim = workspace_limits(params)
    theta1 = math.atan2(yt, xt - params.pan_x)                                   # (3.12)
    d_l = _clamp(zt - params.h0, 0.0, params.dl_max)                             # (3.13)
    z_s = params.h0 + d_l                                                        # (3.14)
    r = reach.p - params.d1 - params.d4                                          # (3.15)
    s = zt - z_s                                                                 # (3.16)
    d = math.hypot(r, s)                                                         # (3.17)
    result = IkResult(False, '', reach, z_s=z_s, r=r, s=s, d=d)
    if not lim.d_min - _EPS <= d <= lim.d_max + _EPS:                            # (3.18)
        result.reason = f'd={d:.3f} m di luar [d_min={lim.d_min:.3f}, d_max={lim.d_max:.3f}]'
        return result

    beta1 = math.atan2(s, r)                                                     # (3.19)
    beta2 = _acos_safe((params.l1 ** 2 + d ** 2 - params.l2 ** 2)
                       / (2 * params.l1 * d))                                    # (3.20)
    beta3 = _acos_safe((params.l1 ** 2 + params.l2 ** 2 - d ** 2)
                       / (2 * params.l1 * params.l2))                            # (3.23)
    result.beta1, result.beta2, result.beta3 = beta1, beta2, beta3

    for config, sign in (('elbow-up', 1.0), ('elbow-down', -1.0)):
        theta2 = beta1 + sign * beta2                                            # (3.21)/(3.22)
        theta3 = -sign * (math.pi - beta3)                                       # (3.24)/(3.25)
        theta4 = -(theta2 + theta3)                                              # (3.26)
        sol = JointSolution(config, d_l, theta1, theta2, theta3, theta4)
        if abs(theta2 + theta3 + theta4) > 1e-9:                                 # konsistensi
            sol.violations.append('orientasi')
        result.candidates.append(_check_limits(sol, params))

    valid = [c for c in result.candidates if c.within_limits]
    if not valid:
        detail = '; '.join(f'{c.config}: {",".join(c.violations)}' for c in result.candidates)
        result.reason = f'semua kandidat melanggar batas sendi ({detail})'
        if any(c.violations == ['theta1'] for c in result.candidates):
            # Pan MRM1 asli hanya ~±30 deg: platform yang harus menghadap target.
            result.reason += f'; putar platform ke phi_target={math.degrees(reach.phi_target):.1f} deg'
        return result

    if current is not None:
        valid.sort(key=lambda c: sum((a - b) ** 2 for a, b in zip(c.as_tuple(), current)))
    result.ok, result.best, result.reason = True, valid[0], 'ok'
    return result


@dataclass
class FkResult:
    r_siku: float
    z_siku: float
    r_perg: float
    z_perg: float
    r_ujung: float
    z_ujung: float
    position: Tuple[float, float, float]     # (3.33) G_fk
    gripper_pitch: float                     # theta2+theta3+theta4


def forward_kinematics(d_l: float, theta1: float, theta2: float, theta3: float,
                       theta4: float, params: ArmParams) -> FkResult:
    """Persamaan (3.27)-(3.33). Hanya dari variabel sendi, tanpa besaran bantu IK."""
    z_s = params.h0 + d_l                                                        # (3.14)
    r_siku = params.d1 + params.l1 * math.cos(theta2)                            # (3.27)
    z_siku = z_s + params.l1 * math.sin(theta2)                                  # (3.28)
    r_perg = r_siku + params.l2 * math.cos(theta2 + theta3)                      # (3.29)
    z_perg = z_siku + params.l2 * math.sin(theta2 + theta3)                      # (3.30)
    pitch = theta2 + theta3 + theta4
    r_ujung = r_perg + params.d4 * math.cos(pitch)                               # (3.31)
    z_ujung = z_perg + params.d4 * math.sin(pitch)                               # (3.32)
    position = (params.pan_x + r_ujung * math.cos(theta1),
                r_ujung * math.sin(theta1), z_ujung)                             # (3.33)
    return FkResult(r_siku, z_siku, r_perg, z_perg, r_ujung, z_ujung, position, pitch)


def pitch_compensated_target(target: Tuple[float, float, float], params: ArmParams, pitch_rad: float,
                             sensor_length: float = 0.0) -> Tuple[float, float, float]:
    """Target untuk solve_ik (gripper horizontal) agar ujung SENSOR tetap di titik semula bila alat didongakkan pitch_rad.

    target = ujung gripper G dengan sensor tegak lurus ke bawah sepanjang sensor_length (konvensi soil_target).
    Alat didongakkan pitch_rad (pitch = theta2+theta3+theta4 > 0 = dongak, lihat forward_kinematics). Pergelangan harus
    berpindah sebesar d4 dan sensor ikut berputar; ujung sensor tidak boleh bergeser:
        G_ik = G + (d4 (1 - cos a) - Ls sin a) radial,  z: -d4 sin a - Ls (1 - cos a)
    Setelah solve_ik, tambahkan pitch_rad pada theta4.
    """
    xt, yt, zt = target
    r = math.hypot(xt - params.pan_x, yt)
    ux, uy = ((xt - params.pan_x) / r, yt / r) if r > 1e-9 else (1.0, 0.0)
    d_r = params.d4 * (1.0 - math.cos(pitch_rad)) - sensor_length * math.sin(pitch_rad)
    d_z = -params.d4 * math.sin(pitch_rad) - sensor_length * (1.0 - math.cos(pitch_rad))
    return (xt + d_r * ux, yt + d_r * uy, zt + d_z)


def position_error(fk_position: Tuple[float, float, float],
                   target: Tuple[float, float, float]) -> float:
    """Persamaan (3.34): e_pos = ||G_fk - G_base||_2 (meter)."""
    return math.dist(fk_position, target)


# ---------------------------------------------------------------------------
# Konversi ke joint URDF/firmware MRM1 (hanya berlaku untuk MRM1_REAL_PARAMS)
# ---------------------------------------------------------------------------
def proposal_to_urdf(sol: JointSolution, params: ArmParams = MRM1_REAL_PARAMS) -> Dict[str, float]:
    """Konvensi simpangan -> nilai joint yang dipakai /arm/joint_command & URDF.

    lift_joint di URDF = tinggi bahu absolut di atas pangkal mast (= h0 + dL).
    """
    return {
        'lift_joint': params.h0 + sol.d_l,
        'pan_joint': sol.theta1,
        'shoulder_joint': sol.theta2 - _SHOULDER_OFFSET,
        'elbow_joint': sol.theta3 - _ELBOW_OFFSET,
        'wrist_joint': -sol.theta4,
    }


def urdf_to_proposal(joints: Dict[str, float],
                     params: ArmParams = MRM1_REAL_PARAMS) -> Tuple[float, float, float, float, float]:
    """Kebalikan proposal_to_urdf -> (dL, theta1, theta2, theta3, theta4)."""
    return (
        joints['lift_joint'] - params.h0,
        joints['pan_joint'],
        joints['shoulder_joint'] + _SHOULDER_OFFSET,
        joints['elbow_joint'] + _ELBOW_OFFSET,
        -joints['wrist_joint'],
    )
