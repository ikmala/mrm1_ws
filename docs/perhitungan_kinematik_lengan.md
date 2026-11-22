# Perhitungan Kinematik Lengan GH-SR (MRM1)

> Dihasilkan otomatis oleh `tools/gen_arm_calc.py` dari `mrm1_algorithms/arm_kinematics.py`
> (kode yang sama yang dipakai node `arm_ik_node`). Nomor persamaan mengikuti Bab 3 proposal.

Konvensi: sudut sendi dalam *konvensi simpangan* (θ₂ = θ₃ = θ₄ = 0 → lengan lurus mendatar), kerangka {0} di pangkal lift. Konfigurasi terpilih = elbow-up bila tidak ada posisi lengan saat ini.

## 1. Parameter desain proposal (Tabel 3.1)

l₁ = 0.255 m, l₂ = 0.3 m, d₁ = 0.075 m, d₄ = 0.1 m, h₀ = 0.25 m, dL ∈ [0, 0.48] m; θ₁ ±180°, θ₂ ±90°, θ₃ ±120°, θ₄ ±90°.

## 2. Batas ruang kerja (Subbab 3.3.3, Tabel 3.5)

### Parameter proposal

| Besaran | Pers. | Substitusi | Hasil |
|---|---|---|---|
| β₃,min | (3.1) | 180° − 120.0° | 60.00° |
| d_min | (3.2) | √(0.255² + 0.3² − 2·0.255·0.3·cos 60.0°) | 0.2802 m |
| d_max | (3.3) | 0.255 + 0.3 | 0.5550 m |
| p_min | (3.4) | 0.075 + 0.2802 + 0.1 | 0.4552 m |
| p_max | (3.5) | 0.075 + 0.5550 + 0.1 | 0.7300 m |
| p_ref | (3.10) | (0.4552 + 0.7300) / 2 | 0.5926 m |

Estimasi gaya dorong (τ = 2 × 1,4 = 2,8 N·m, F = τ / (p − d₁)):
p_max → F = 2,8 / (0.730 − 0.075) = 4.27 N; p_min → F = 2,8 / (0.455 − 0.075) = 7.36 N.

## 3. Contoh perhitungan lengkap IK + FK (Tabel 3.7 baris 1)

Target G_base = (0.465, 0.07, 0.307) m.

```
(3.7)  p  = √(x_t² + y_t²) = √(0.465² + 0.07²) = 0.4702 m
(3.8)  0.4552 ≤ 0.4702 ≤ 0.7300  → terjangkau, tanpa reposisi
(3.12) θ1 = atan2(0.07, 0.465) = 8.56°
(3.13) dL = clamp(z_t − h0, 0, dL_maks) = clamp(0.307 − 0.25, 0, 0.48) = 0.0570 m
(3.14) z_S = h0 + dL = 0.25 + 0.0570 = 0.3070 m
(3.15) r  = p − d1 − d4 = 0.4702 − 0.075 − 0.1 = 0.2952 m
(3.16) s  = z_t − z_S = 0.307 − 0.3070 = 0.0000 m
(3.17) d  = √(r² + s²) = 0.2952 m
(3.18) 0.2802 ≤ 0.2952 ≤ 0.5550  → memenuhi
(3.19) β1 = atan2(s, r) = 0.00°
(3.20) β2 = arccos[(l1² + d² − l2²)/(2·l1·d)]
          = arccos[(0.255² + 0.2952² − 0.3²)/(2·0.255·0.2952)] = 65.60°
(3.21) θ2 = β1 + β2 = 0.00° + 65.60° = 65.60°   (elbow-up)
(3.23) β3 = arccos[(l1² + l2² − d²)/(2·l1·l2)]
          = arccos[(0.255² + 0.3² − 0.2952²)/(2·0.255·0.3)] = 63.67°
(3.24) θ3 = −(180° − β3) = −(180° − 63.67°) = -116.33°
(3.26) θ4 = −(θ2 + θ3) = −(65.60° + (-116.33°)) = 50.72°
       cek: θ2 + θ3 + θ4 = 0.00e+00°  → gripper mendatar
--- verifikasi FK ---
(3.27) r_siku  = d1 + l1·cos θ2 = 0.1803 m
(3.28) z_siku  = z_S + l1·sin θ2 = 0.5392 m
(3.29) r_perg  = r_siku + l2·cos(θ2+θ3) = 0.3702 m
(3.30) z_perg  = z_siku + l2·sin(θ2+θ3) = 0.3070 m
(3.31) r_ujung = r_perg + d4·cos(θ2+θ3+θ4) = 0.4702 m
(3.32) z_ujung = z_perg + d4·sin(θ2+θ3+θ4) = 0.3070 m
(3.33) G_fk = (r_ujung·cos θ1, r_ujung·sin θ1, z_ujung) = (0.4650, 0.0700, 0.3070) m
(3.34) e_pos = ‖G_fk − G_base‖ = 1.67e-13 mm  (< 5 mm → benar)
```

Contoh kedua — kasus lift terpotong di batas bawah (Tabel 3.7 baris 4), s ≠ 0:

Target G_base = (0.5, 0.0, 0.227) m.

```
(3.7)  p  = √(x_t² + y_t²) = √(0.5² + 0.0²) = 0.5000 m
(3.8)  0.4552 ≤ 0.5000 ≤ 0.7300  → terjangkau, tanpa reposisi
(3.12) θ1 = atan2(0.0, 0.5) = 0.00°
(3.13) dL = clamp(z_t − h0, 0, dL_maks) = clamp(0.227 − 0.25, 0, 0.48) = 0.0000 m
(3.14) z_S = h0 + dL = 0.25 + 0.0000 = 0.2500 m
(3.15) r  = p − d1 − d4 = 0.5000 − 0.075 − 0.1 = 0.3250 m
(3.16) s  = z_t − z_S = 0.227 − 0.2500 = -0.0230 m
(3.17) d  = √(r² + s²) = 0.3258 m
(3.18) 0.2802 ≤ 0.3258 ≤ 0.5550  → memenuhi
(3.19) β1 = atan2(s, r) = -4.05°
(3.20) β2 = arccos[(l1² + d² − l2²)/(2·l1·d)]
          = arccos[(0.255² + 0.3258² − 0.3²)/(2·0.255·0.3258)] = 60.75°
(3.21) θ2 = β1 + β2 = -4.05° + 60.75° = 56.71°   (elbow-up)
(3.23) β3 = arccos[(l1² + l2² − d²)/(2·l1·l2)]
          = arccos[(0.255² + 0.3² − 0.3258²)/(2·0.255·0.3)] = 71.37°
(3.24) θ3 = −(180° − β3) = −(180° − 71.37°) = -108.63°
(3.26) θ4 = −(θ2 + θ3) = −(56.71° + (-108.63°)) = 51.92°
       cek: θ2 + θ3 + θ4 = 0.00e+00°  → gripper mendatar
--- verifikasi FK ---
(3.27) r_siku  = d1 + l1·cos θ2 = 0.2150 m
(3.28) z_siku  = z_S + l1·sin θ2 = 0.4631 m
(3.29) r_perg  = r_siku + l2·cos(θ2+θ3) = 0.4000 m
(3.30) z_perg  = z_siku + l2·sin(θ2+θ3) = 0.2270 m
(3.31) r_ujung = r_perg + d4·cos(θ2+θ3+θ4) = 0.5000 m
(3.32) z_ujung = z_perg + d4·sin(θ2+θ3+θ4) = 0.2270 m
(3.33) G_fk = (r_ujung·cos θ1, r_ujung·sin θ1, z_ujung) = (0.5000, 0.0000, 0.2270) m
(3.34) e_pos = ‖G_fk − G_base‖ = 0.00e+00 mm  (< 5 mm → benar)
```

## 4. Hasil seluruh target Tabel 3.7 (parameter proposal)

| Target | x, y, z (m) | p (m) | dL (m) | d (m) | β₁ | β₂ | β₃ | θ₁ | θ₂ | θ₃ | θ₄ | e_pos (mm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Dekat, batas minimum | 0.465, 0.07, 0.307 | 0.470 | 0.057 | 0.295 | 0.00° | 65.60° | 63.67° | 8.56° | 65.60° | -116.33° | 50.72° | 1.7e-13 |
| Kanan, menengah | 0.525, -0.3, 0.413 | 0.605 | 0.163 | 0.430 | 0.00° | 43.24° | 101.15° | -29.74° | 43.24° | -78.85° | 35.61° | 5.6e-14 |
| Kiri, jauh | 0.431, 0.433, 0.404 | 0.611 | 0.154 | 0.436 | 0.00° | 42.06° | 103.23° | 45.13° | 42.06° | -76.77° | 34.71° | 2.3e-13 |
| Rendah, depan | 0.5, 0.0, 0.227 | 0.500 | 0.000 | 0.326 | -4.05° | 60.75° | 71.37° | 0.00° | 56.71° | -108.63° | 51.92° | 0.0e+00 |
| Jauh, lengan terbentang | 0.613, 0.0, 0.427 | 0.613 | 0.177 | 0.438 | 0.00° | 41.67° | 103.92° | 0.00° | 41.67° | -76.08° | 34.41° | 1.6e-13 |
| Kiri jauh, ekstrem | 0.24, 0.394, 0.378 | 0.461 | 0.128 | 0.286 | 0.00° | 67.02° | 61.49° | 58.65° | 67.02° | -118.51° | 51.49° | 2.8e-14 |
| Kanan jauh, ekstrem | 0.24, -0.56, 0.332 | 0.609 | 0.082 | 0.434 | 0.00° | 42.38° | 102.67° | -66.80° | 42.38° | -77.33° | 34.95° | 6.2e-14 |
| Menengah, acak | 0.613, 0.223, 0.426 | 0.652 | 0.176 | 0.477 | 0.00° | 33.56° | 118.41° | 19.99° | 33.56° | -61.59° | 28.03° | 1.7e-13 |

Kandidat elbow-down juga lolos batas sendi proposal untuk semua target di atas; pemilihan akhir mengikuti perubahan konfigurasi terkecil terhadap posisi lengan saat ini.

## 5. Forward kinematik Tabel 3.9 (parameter proposal)

| dL | θ₁ | θ₂ | θ₃ | θ₄ | r_siku, z_siku | r_perg, z_perg | r_ujung, z_ujung | G_fk (x, y, z) | θ₂+θ₃+θ₄ | Keterangan |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0° | 0° | 0° | 0° | 0.3300, 0.2500 | 0.6300, 0.2500 | 0.7300, 0.2500 | 0.7300, 0.0000, 0.2500 | 0° | Posisi nol (kalibrasi) |
| 0.45 | 180° | 90° | 120° | 90° | 0.0750, 0.9550 | -0.1848, 0.8050 | -0.1348, 0.7184 | 0.1348, -0.0000, 0.7184 | 300° | Sudut ekstrem positif |
| 0.05 | -180° | -90° | -120° | -90° | 0.0750, 0.0450 | -0.1848, 0.1950 | -0.1348, 0.2816 | 0.1348, 0.0000, 0.2816 | -300° | Sudut ekstrem negatif |
| 0.35 | 45° | -60° | 85° | 30° | 0.2025, 0.3792 | 0.4744, 0.5059 | 0.5317, 0.5879 | 0.3760, 0.3760, 0.5879 | 55° | Kuadran kiri |
| 0.15 | -45° | -30° | 115° | -45° | 0.2958, 0.2725 | 0.3220, 0.5714 | 0.3986, 0.6356 | 0.2818, -0.2818, 0.6356 | 40° | Kuadran kanan |
| 0 | 0° | 5° | 0° | 0° | 0.3290, 0.2722 | 0.6279, 0.2984 | 0.7275, 0.3071 | 0.7275, 0.0000, 0.3071 | 5° | Lift minimum |
| 0.48 | 0° | -90° | 120° | 90° | 0.0750, 0.4750 | 0.3348, 0.6250 | 0.2848, 0.7116 | 0.2848, 0.0000, 0.7116 | 120° | Lift maksimum + terlipat |
| 0.3 | 60° | -50° | 70° | 0° | 0.2389, 0.3547 | 0.5208, 0.4573 | 0.6148, 0.4915 | 0.3074, 0.5324, 0.4915 | 20° | Konfigurasi menengah |

## 6. Keputusan reposisi Tabel 3.11 (Pers. 3.8, 3.10, 3.11)

p_ref = 0.5926 m.

| Skenario | p awal (m) | Syarat (3.8) | Δp = p − p_ref (m) | Aksi platform |
|---|---|---|---|---|
| Terlalu dekat, perlu mundur | 0.316 | p < p_min | -0.2766 | mundur 0.277 m |
| Batas bawah, perlu mundur | 0.447 | p < p_min | -0.1456 | mundur 0.146 m |
| Menengah, langsung terjangkau | 0.608 | p ∈ [p_min, p_max] | +0.0000 | tanpa reposisi |
| Sangat dekat, perlu mundur | 0.226 | p < p_min | -0.3666 | mundur 0.367 m |
| Jauh, perlu maju | 0.922 | p > p_max | +0.3294 | maju 0.329 m |
| Sangat jauh kanan | 1.237 | p > p_max | +0.6444 | maju 0.644 m |
| Jauh lurus depan | 1.000 | p > p_max | +0.4074 | maju 0.407 m |
| Jauh kiri | 1.170 | p > p_max | +0.5774 | maju 0.577 m |

## 7. Robot MRM1 fisik (diukur ulang 2026-10-21)

Dimensi robot nyata **berbeda** dari Tabel 3.1. Rumus tetap sama, hanya parameternya diganti:

| Parameter | Proposal | MRM1 nyata | Sumber |
|---|---|---|---|
| l₁ bahu→siku | 0.255 m | 0.2 m | ua_l |
| l₂ siku→pergelangan | 0.3 m | 0.25 m | fa_l |
| pan_x sumbu lift→sumbu pan θ₁ | 0.0 m | 0.05 m | ukur 2026-10-21 |
| d₁ sumbu pan→bahu | 0.075 m | 0.0 m | bahu segaris sumbu pan |
| d₄ pergelangan→ujung | 0.1 m | 0.1 m | ee_l |
| h₀ tinggi bahu minimum | 0.25 m | 0.18 m | DL_MIN |
| dL_maks | 0.48 m | 0.23 m | DL_MAX − DL_MIN |
| θ₁ (pan) | -180.0° … 180.0° | -28.1° … 30.4° | arm.ino JOINT_MIN/MAX |
| θ₂ (shoulder) | -90.0° … 90.0° | -12.6° … 110.1° | arm.ino JOINT_MIN/MAX |
| θ₃ (elbow) | -120.0° … 120.0° | -184.6° … 9.1° | arm.ino JOINT_MIN/MAX |
| θ₄ (wrist) | -90.0° … 90.0° | -107.1° … 107.1° | arm.ino JOINT_MIN/MAX |

### Batas ruang kerja MRM1 nyata

| Besaran | Pers. | Substitusi | Hasil |
|---|---|---|---|
| β₃,min | (3.1) | 180° − 184.6° | 0.00° |
| d_min | (3.2) | √(0.2² + 0.25² − 2·0.2·0.25·cos 0.0°) | 0.0500 m |
| d_max | (3.3) | 0.2 + 0.25 | 0.4500 m |
| p_min | (3.4) | 0.0 + 0.0500 + 0.1 | 0.1500 m |
| p_max | (3.5) | 0.0 + 0.4500 + 0.1 | 0.5500 m |
| p_ref | (3.10) | (0.1500 + 0.5500) / 2 | 0.3500 m |

Catatan: siku robot nyata bisa terlipat hingga −184,6°, sehingga β₃,min = 0 dan d_min = l₂ − l₁. Batasan paling ketat justru **pan θ₁ hanya −28°…+30°** (proposal ±180°): target di samping mengharuskan platform berputar menghadap φ_target (Pers. 3.9) lebih dulu.

**Offset sumbu pan.** Proposal menempatkan sumbu putar θ₁ di sumbu lift, dengan bahu d₁ di depannya. Pada MRM1 sumbu pan berada pan_x = 0.05 m di depan sumbu tiang dan bahu tepat di sumbu pan (d₁ = 0). Karena itu target digeser x_t − pan_x sebelum Pers. (3.7)/(3.12), dan hasil FK (3.33) ditambah pan_x. Untuk parameter proposal pan_x = 0, sehingga rumusnya identik. Tanpa koreksi ini galat ujung pada θ₁ = 30° mencapai 2·pan_x·sin(15°) = 26 mm.

Lengan lurus ke depan: pan_x + d₁ + l₁ + l₂ + d₄ = 0.05 + 0.0 + 0.2 + 0.25 + 0.1 = 0.60 m dari sumbu tiang (cocok ukuran 60 cm). Tinggi: atas base 9 cm dari tanah = kerangka {0}; bahu 27–50 cm dari tanah = h₀ … h₀+dL_maks; kamera 80 cm dari tanah = 0,71 m di atas {0}.

### Konversi konvensi simpangan → sudut joint URDF/firmware

Diturunkan dari `origin rpy` dan `axis` di `arm_links.urdf.xacro`, diverifikasi terhadap rantai transformasi URDF pada 3000 konfigurasi acak (galat maks 2,5×10⁻¹⁶ m, cek ulang 2026-10-21):

```
lift_joint     = h0 + dL            (tinggi bahu absolut di atas pangkal mast)
pan_joint      = θ1
shoulder_joint = θ2 − 90°          (q = 0 → lengan atas tegak)
elbow_joint    = θ3 + 180°         (q = 0 → lengan bawah terlipat, bentuk U)
wrist_joint    = −θ4
```

### Target Tabel 3.7 pada robot nyata

| Target | x, y, z (m) | p (m) | dL (m) | d (m) | β₁ | β₂ | β₃ | θ₁ | θ₂ | θ₃ | θ₄ | e_pos (mm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Dekat, batas minimum | 0.465, 0.07, 0.307 | 0.421 | 0.127 | 0.321 | 0.00° | 51.18° | 90.26° | 9.57° | 51.18° | -89.74° | 38.56° | 5.7e-14 |
| Kanan, menengah | 0.525, -0.3, 0.413 | 0.562 | – | – | **tidak terjangkau**: p=0.562 m di luar [p_min, p_max]; reposisi maju 0.212 m |||||||
| Kiri, jauh | 0.431, 0.433, 0.404 | 0.577 | – | – | **tidak terjangkau**: p=0.577 m di luar [p_min, p_max]; reposisi maju 0.227 m |||||||
| Rendah, depan | 0.5, 0.0, 0.227 | 0.450 | 0.047 | 0.350 | 0.00° | 44.42° | 101.54° | 0.00° | 44.42° | -78.46° | 34.05° | 7.9e-14 |
| Jauh, lengan terbentang | 0.613, 0.0, 0.427 | 0.563 | – | – | **tidak terjangkau**: p=0.563 m di luar [p_min, p_max]; reposisi maju 0.213 m |||||||
| Kiri jauh, ekstrem | 0.24, 0.394, 0.378 | 0.437 | 0.198 | 0.337 | **tidak terjangkau**: semua kandidat melanggar batas sendi (elbow-up: theta1; elbow-down: theta1,theta2,theta3); putar platform ke phi_target=64.3 deg |||||||
| Kanan jauh, ekstrem | 0.24, -0.56, 0.332 | 0.591 | – | – | **tidak terjangkau**: p=0.591 m di luar [p_min, p_max]; reposisi maju 0.241 m |||||||
| Menengah, acak | 0.613, 0.223, 0.426 | 0.606 | – | – | **tidak terjangkau**: p=0.606 m di luar [p_min, p_max]; reposisi maju 0.256 m |||||||

| Target | lift_joint (m) | pan | shoulder | elbow | wrist |
|---|---|---|---|---|---|
| Dekat, batas minimum | 0.307 | 0.167 rad | -0.677 rad | 1.575 rad | -0.673 rad |
| Rendah, depan | 0.227 | 0.000 rad | -0.796 rad | 1.772 rad | -0.594 rad |

