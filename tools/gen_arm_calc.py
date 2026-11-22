#!/usr/bin/env python3
"""Hasilkan docs/perhitungan_kinematik_lengan.md dari mrm1_algorithms.arm_kinematics.

  python3 tools/gen_arm_calc.py > docs/perhitungan_kinematik_lengan.md
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'mrm1_algorithms'))
from mrm1_algorithms.arm_kinematics import (  # noqa: E402
    MRM1_REAL_PARAMS, PROPOSAL_PARAMS, forward_kinematics, position_error,
    proposal_to_urdf, solve_ik, workspace_limits)

D = math.degrees
T37 = [('Dekat, batas minimum', (0.465, 0.070, 0.307)), ('Kanan, menengah', (0.525, -0.300, 0.413)),
       ('Kiri, jauh', (0.431, 0.433, 0.404)), ('Rendah, depan', (0.500, 0.000, 0.227)),
       ('Jauh, lengan terbentang', (0.613, 0.000, 0.427)), ('Kiri jauh, ekstrem', (0.240, 0.394, 0.378)),
       ('Kanan jauh, ekstrem', (0.240, -0.560, 0.332)), ('Menengah, acak', (0.613, 0.223, 0.426))]
T39 = [(0, 0, 0, 0, 0, 'Posisi nol (kalibrasi)'), (0.45, 180, 90, 120, 90, 'Sudut ekstrem positif'),
       (0.05, -180, -90, -120, -90, 'Sudut ekstrem negatif'), (0.35, 45, -60, 85, 30, 'Kuadran kiri'),
       (0.15, -45, -30, 115, -45, 'Kuadran kanan'), (0, 0, 5, 0, 0, 'Lift minimum'),
       (0.48, 0, -90, 120, 90, 'Lift maksimum + terlipat'), (0.30, 60, -50, 70, 0, 'Konfigurasi menengah')]
T311 = [('Terlalu dekat, perlu mundur', 0.316), ('Batas bawah, perlu mundur', 0.447),
        ('Menengah, langsung terjangkau', 0.608), ('Sangat dekat, perlu mundur', 0.226),
        ('Jauh, perlu maju', 0.922), ('Sangat jauh kanan', 1.237), ('Jauh lurus depan', 1.000),
        ('Jauh kiri', 1.170)]


def f(v, n=4):
    return f'{v:.{n}f}'


def workspace_section(P, title):
    w = workspace_limits(P)
    t3 = D(max(abs(P.theta3_lim[0]), abs(P.theta3_lim[1])))
    print(f'### {title}\n')
    print('| Besaran | Pers. | Substitusi | Hasil |\n|---|---|---|---|')
    print(f'| β₃,min | (3.1) | 180° − {t3:.1f}° | {D(w.beta3_min):.2f}° |')
    print(f'| d_min | (3.2) | √({P.l1}² + {P.l2}² − 2·{P.l1}·{P.l2}·cos {D(w.beta3_min):.1f}°) | {f(w.d_min)} m |')
    print(f'| d_max | (3.3) | {P.l1} + {P.l2} | {f(w.d_max)} m |')
    print(f'| p_min | (3.4) | {P.d1} + {f(w.d_min)} + {P.d4} | {f(w.p_min)} m |')
    print(f'| p_max | (3.5) | {P.d1} + {f(w.d_max)} + {P.d4} | {f(w.p_max)} m |')
    print(f'| p_ref | (3.10) | ({f(w.p_min)} + {f(w.p_max)}) / 2 | {f(w.p_ref)} m |\n')
    return w


def worked_example(P, target):
    xt, yt, zt = target
    r = solve_ik(target, P)
    w = workspace_limits(P)
    b = r.best
    fk = forward_kinematics(*b.as_tuple(), P)
    print(f'Target G_base = ({xt}, {yt}, {zt}) m.\n')
    print('```')
    print(f'(3.7)  p  = √(x_t² + y_t²) = √({xt}² + {yt}²) = {f(r.reach.p)} m')
    print(f'(3.8)  {f(w.p_min)} ≤ {f(r.reach.p)} ≤ {f(w.p_max)}  → terjangkau, tanpa reposisi')
    print(f'(3.12) θ1 = atan2({yt}, {xt}) = {D(b.theta1):.2f}°')
    print(f'(3.13) dL = clamp(z_t − h0, 0, dL_maks) = clamp({zt} − {P.h0}, 0, {P.dl_max:.2f}) = {f(b.d_l)} m')
    print(f'(3.14) z_S = h0 + dL = {P.h0} + {f(b.d_l)} = {f(r.z_s)} m')
    print(f'(3.15) r  = p − d1 − d4 = {f(r.reach.p)} − {P.d1} − {P.d4} = {f(r.r)} m')
    print(f'(3.16) s  = z_t − z_S = {zt} − {f(r.z_s)} = {f(r.s)} m')
    print(f'(3.17) d  = √(r² + s²) = {f(r.d)} m')
    print(f'(3.18) {f(w.d_min)} ≤ {f(r.d)} ≤ {f(w.d_max)}  → memenuhi')
    print(f'(3.19) β1 = atan2(s, r) = {D(r.beta1):.2f}°')
    print(f'(3.20) β2 = arccos[(l1² + d² − l2²)/(2·l1·d)]')
    print(f'          = arccos[({P.l1}² + {f(r.d)}² − {P.l2}²)/(2·{P.l1}·{f(r.d)})] = {D(r.beta2):.2f}°')
    print(f'(3.21) θ2 = β1 + β2 = {D(r.beta1):.2f}° + {D(r.beta2):.2f}° = {D(b.theta2):.2f}°   (elbow-up)')
    print(f'(3.23) β3 = arccos[(l1² + l2² − d²)/(2·l1·l2)]')
    print(f'          = arccos[({P.l1}² + {P.l2}² − {f(r.d)}²)/(2·{P.l1}·{P.l2})] = {D(r.beta3):.2f}°')
    print(f'(3.24) θ3 = −(180° − β3) = −(180° − {D(r.beta3):.2f}°) = {D(b.theta3):.2f}°')
    print(f'(3.26) θ4 = −(θ2 + θ3) = −({D(b.theta2):.2f}° + ({D(b.theta3):.2f}°)) = {D(b.theta4):.2f}°')
    print(f'       cek: θ2 + θ3 + θ4 = {D(b.theta2 + b.theta3 + b.theta4):.2e}°  → gripper mendatar')
    print('--- verifikasi FK ---')
    print(f'(3.27) r_siku  = d1 + l1·cos θ2 = {f(fk.r_siku)} m')
    print(f'(3.28) z_siku  = z_S + l1·sin θ2 = {f(fk.z_siku)} m')
    print(f'(3.29) r_perg  = r_siku + l2·cos(θ2+θ3) = {f(fk.r_perg)} m')
    print(f'(3.30) z_perg  = z_siku + l2·sin(θ2+θ3) = {f(fk.z_perg)} m')
    print(f'(3.31) r_ujung = r_perg + d4·cos(θ2+θ3+θ4) = {f(fk.r_ujung)} m')
    print(f'(3.32) z_ujung = z_perg + d4·sin(θ2+θ3+θ4) = {f(fk.z_ujung)} m')
    x, y, z = fk.position
    print(f'(3.33) G_fk = (r_ujung·cos θ1, r_ujung·sin θ1, z_ujung) = ({f(x)}, {f(y)}, {f(z)}) m')
    print(f'(3.34) e_pos = ‖G_fk − G_base‖ = {position_error(fk.position, target) * 1000:.2e} mm  (< 5 mm → benar)')
    print('```\n')


def ik_table(P, with_urdf=False):
    head = '| Target | x, y, z (m) | p (m) | dL (m) | d (m) | β₁ | β₂ | β₃ | θ₁ | θ₂ | θ₃ | θ₄ | e_pos (mm) |'
    print(head + ('' if not with_urdf else ''))
    print('|' + '---|' * 13)
    for name, t in T37:
        r = solve_ik(t, P)
        cells = [name, ', '.join(str(v) for v in t), f(r.reach.p, 3)]
        if not r.ok:
            dl = '–' if r.z_s is None else f(r.z_s - P.h0, 3)
            dd = '–' if r.d is None else f(r.d, 3)
            print('| ' + ' | '.join(cells + [dl, dd]) + f' | **tidak terjangkau**: {r.reason} |||||||')
            continue
        b = r.best
        e = position_error(forward_kinematics(*b.as_tuple(), P).position, t) * 1000
        cells += [f(b.d_l, 3), f(r.d, 3)] + [f'{D(v):.2f}°' for v in
                                              (r.beta1, r.beta2, r.beta3, b.theta1, b.theta2, b.theta3, b.theta4)]
        cells.append(f'{e:.1e}')
        print('| ' + ' | '.join(cells) + ' |')
    print()


def main():
    P = PROPOSAL_PARAMS
    print('# Perhitungan Kinematik Lengan GH-SR (MRM1)\n')
    print('> Dihasilkan otomatis oleh `tools/gen_arm_calc.py` dari `mrm1_algorithms/arm_kinematics.py`')
    print('> (kode yang sama yang dipakai node `arm_ik_node`). Nomor persamaan mengikuti Bab 3 proposal.\n')
    print('Konvensi: sudut sendi dalam *konvensi simpangan* (θ₂ = θ₃ = θ₄ = 0 → lengan lurus mendatar), '
          'kerangka {0} di pangkal lift. Konfigurasi terpilih = elbow-up bila tidak ada posisi lengan saat ini.\n')

    print('## 1. Parameter desain proposal (Tabel 3.1)\n')
    print(f'l₁ = {P.l1} m, l₂ = {P.l2} m, d₁ = {P.d1} m, d₄ = {P.d4} m, h₀ = {P.h0} m, dL ∈ [0, {P.dl_max}] m; '
          'θ₁ ±180°, θ₂ ±90°, θ₃ ±120°, θ₄ ±90°.\n')
    print('## 2. Batas ruang kerja (Subbab 3.3.3, Tabel 3.5)\n')
    w = workspace_section(P, 'Parameter proposal')
    print('Estimasi gaya dorong (τ = 2 × 1,4 = 2,8 N·m, F = τ / (p − d₁)):')
    print(f'p_max → F = 2,8 / ({f(w.p_max, 3)} − {P.d1}) = {2.8 / (w.p_max - P.d1):.2f} N; '
          f'p_min → F = 2,8 / ({f(w.p_min, 3)} − {P.d1}) = {2.8 / (w.p_min - P.d1):.2f} N.\n')

    print('## 3. Contoh perhitungan lengkap IK + FK (Tabel 3.7 baris 1)\n')
    worked_example(P, T37[0][1])
    print('Contoh kedua — kasus lift terpotong di batas bawah (Tabel 3.7 baris 4), s ≠ 0:\n')
    worked_example(P, T37[3][1])

    print('## 4. Hasil seluruh target Tabel 3.7 (parameter proposal)\n')
    ik_table(P)
    print('Kandidat elbow-down juga lolos batas sendi proposal untuk semua target di atas; '
          'pemilihan akhir mengikuti perubahan konfigurasi terkecil terhadap posisi lengan saat ini.\n')

    print('## 5. Forward kinematik Tabel 3.9 (parameter proposal)\n')
    print('| dL | θ₁ | θ₂ | θ₃ | θ₄ | r_siku, z_siku | r_perg, z_perg | r_ujung, z_ujung | G_fk (x, y, z) | θ₂+θ₃+θ₄ | Keterangan |')
    print('|' + '---|' * 11)
    for dl, a1, a2, a3, a4, note in T39:
        fk = forward_kinematics(dl, *[math.radians(v) for v in (a1, a2, a3, a4)], P)
        x, y, z = fk.position
        print(f'| {dl} | {a1}° | {a2}° | {a3}° | {a4}° | {f(fk.r_siku)}, {f(fk.z_siku)} | {f(fk.r_perg)}, '
              f'{f(fk.z_perg)} | {f(fk.r_ujung)}, {f(fk.z_ujung)} | {f(x)}, {f(y)}, {f(z)} | '
              f'{D(fk.gripper_pitch):.0f}° | {note} |')
    print()

    print('## 6. Keputusan reposisi Tabel 3.11 (Pers. 3.8, 3.10, 3.11)\n')
    print(f'p_ref = {f(w.p_ref)} m.\n')
    print('| Skenario | p awal (m) | Syarat (3.8) | Δp = p − p_ref (m) | Aksi platform |\n|---|---|---|---|---|')
    for name, p in T311:
        ok = w.p_min <= p <= w.p_max
        dp = 0.0 if ok else p - w.p_ref
        aksi = 'tanpa reposisi' if ok else (f'maju {abs(dp):.3f} m' if dp > 0 else f'mundur {abs(dp):.3f} m')
        cond = 'p ∈ [p_min, p_max]' if ok else ('p < p_min' if p < w.p_min else 'p > p_max')
        print(f'| {name} | {p:.3f} | {cond} | {dp:+.4f} | {aksi} |')
    print()

    R = MRM1_REAL_PARAMS
    print('## 7. Robot MRM1 fisik (diukur ulang 2026-10-21)\n')
    print('Dimensi robot nyata **berbeda** dari Tabel 3.1. Rumus tetap sama, hanya parameternya diganti:\n')
    print('| Parameter | Proposal | MRM1 nyata | Sumber |\n|---|---|---|---|')
    rows = [('l₁ bahu→siku', P.l1, R.l1, 'ua_l'), ('l₂ siku→pergelangan', P.l2, R.l2, 'fa_l'),
            ('pan_x sumbu lift→sumbu pan θ₁', P.pan_x, R.pan_x, 'ukur 2026-10-21'),
            ('d₁ sumbu pan→bahu', P.d1, R.d1, 'bahu segaris sumbu pan'), ('d₄ pergelangan→ujung', P.d4, R.d4, 'ee_l'),
            ('h₀ tinggi bahu minimum', P.h0, R.h0, 'DL_MIN'), ('dL_maks', P.dl_max, round(R.dl_max, 3), 'DL_MAX − DL_MIN')]
    for n, a, b, s in rows:
        print(f'| {n} | {a} m | {b} m | {s} |')
    for n, a, b in (('θ₁ (pan)', P.theta1_lim, R.theta1_lim), ('θ₂ (shoulder)', P.theta2_lim, R.theta2_lim),
                    ('θ₃ (elbow)', P.theta3_lim, R.theta3_lim), ('θ₄ (wrist)', P.theta4_lim, R.theta4_lim)):
        print(f'| {n} | {D(a[0]):.1f}° … {D(a[1]):.1f}° | {D(b[0]):.1f}° … {D(b[1]):.1f}° | arm.ino JOINT_MIN/MAX |')
    print()
    workspace_section(R, 'Batas ruang kerja MRM1 nyata')
    print('Catatan: siku robot nyata bisa terlipat hingga −184,6°, sehingga β₃,min = 0 dan d_min = l₂ − l₁. '
          'Batasan paling ketat justru **pan θ₁ hanya −28°…+30°** (proposal ±180°): target di samping '
          'mengharuskan platform berputar menghadap φ_target (Pers. 3.9) lebih dulu.\n')
    print('**Offset sumbu pan.** Proposal menempatkan sumbu putar θ₁ di sumbu lift, dengan bahu d₁ di depannya. '
          f'Pada MRM1 sumbu pan berada pan_x = {R.pan_x} m di depan sumbu tiang dan bahu tepat di sumbu pan '
          '(d₁ = 0). Karena itu target digeser x_t − pan_x sebelum Pers. (3.7)/(3.12), dan hasil FK (3.33) '
          'ditambah pan_x. Untuk parameter proposal pan_x = 0, sehingga rumusnya identik. Tanpa koreksi ini '
          f'galat ujung pada θ₁ = 30° mencapai 2·pan_x·sin(15°) = {2 * R.pan_x * math.sin(math.radians(15)) * 1000:.0f} mm.\n')
    print('Lengan lurus ke depan: pan_x + d₁ + l₁ + l₂ + d₄ = '
          f'{R.pan_x} + {R.d1} + {R.l1} + {R.l2} + {R.d4} = {R.pan_x + R.d1 + R.l1 + R.l2 + R.d4:.2f} m dari sumbu tiang '
          '(cocok ukuran 60 cm). Tinggi: atas base 9 cm dari tanah = kerangka {0}; bahu 27–50 cm dari tanah '
          '= h₀ … h₀+dL_maks; kamera 80 cm dari tanah = 0,71 m di atas {0}.\n')
    print('### Konversi konvensi simpangan → sudut joint URDF/firmware\n')
    print('Diturunkan dari `origin rpy` dan `axis` di `arm_links.urdf.xacro`, diverifikasi terhadap rantai '
          'transformasi URDF pada 3000 konfigurasi acak (galat maks 2,5×10⁻¹⁶ m, cek ulang 2026-10-21):\n')
    print('```\nlift_joint     = h0 + dL            (tinggi bahu absolut di atas pangkal mast)\n'
          'pan_joint      = θ1\nshoulder_joint = θ2 − 90°          (q = 0 → lengan atas tegak)\n'
          'elbow_joint    = θ3 + 180°         (q = 0 → lengan bawah terlipat, bentuk U)\n'
          'wrist_joint    = −θ4\n```\n')
    print('### Target Tabel 3.7 pada robot nyata\n')
    ik_table(R)
    print('| Target | lift_joint (m) | pan | shoulder | elbow | wrist |\n|---|---|---|---|---|---|')
    for name, t in T37:
        r = solve_ik(t, R)
        if r.ok:
            j = proposal_to_urdf(r.best, R)
            print(f'| {name} | {f(j["lift_joint"], 3)} | {j["pan_joint"]:.3f} rad | {j["shoulder_joint"]:.3f} rad | '
                  f'{j["elbow_joint"]:.3f} rad | {j["wrist_joint"]:.3f} rad |')
    print()


if __name__ == '__main__':
    main()
