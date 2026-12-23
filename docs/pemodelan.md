# Pemodelan Awal: Robot Differential-Drive dengan Wheel Slip

Dokumen ini berisi model robot, model slip, trajektori referensi, dan batasan model yang dipakai pada proyek *Trajectory Tracking of a Differential-Drive Mobile Robot under Wheel Slip* (EL4033 Robotics).

Robot dimodelkan sebagai unicycle dengan kecepatan roda yang berkurang akibat slip. Nilai slip tidak diketahui oleh kontroler, sehingga slip berperan sebagai gangguan.

## Daftar Isi

1. [Notasi dan parameter](#1-notasi-dan-parameter)
2. [Asumsi](#2-asumsi)
3. [Model kinematik ideal](#3-model-kinematik-ideal)
4. [Model wheel slip](#4-model-wheel-slip)
5. [Pengaruh slip](#5-pengaruh-slip)
6. [Trajektori referensi](#6-trajektori-referensi)
7. [Error tracking dan tujuan kontrol](#7-error-tracking-dan-tujuan-kontrol)
8. [Simulasi model](#8-simulasi-model)
9. [Limitation](#9-limitation)
10. [Referensi](#10-referensi)

## 1. Notasi dan Parameter

| Simbol | Arti | Nilai |
| --- | --- | --- |
| $x, y$ | Posisi titik tengah poros roda (m) | – |
| $\theta$ | Arah hadap robot (rad) | – |
| $v, \omega$ | Kecepatan linear dan sudut yang sebenarnya | – |
| $v_c, \omega_c$ | Kecepatan yang diperintahkan kontroler | – |
| $\omega_R, \omega_L$ | Kecepatan putar roda kanan dan kiri (rad/s) | – |
| $i_R, i_L$ | Rasio slip roda kanan dan kiri | 0 sampai 0.30 |
| $r$ | Radius roda | 0.05 m |
| $b$ | Jarak antar roda | 0.30 m |
| $\omega_{max}$ | Batas kecepatan roda | 15 rad/s |
| $T_s$ | Waktu sampling | 0.02 s |

Parameter robot dipilih untuk mewakili robot dalam ruangan berukuran kecil, bukan hasil pengukuran robot tertentu.

## 2. Asumsi

1. Lantai datar, serta badan robot dan roda kaku ($r$ dan $b$ konstan).
2. Kecepatan roda langsung mengikuti perintah, sehingga dinamika motor tidak dimodelkan.
3. Slip hanya terjadi searah putaran roda. Slip ke samping diabaikan.
4. Pose robot terukur tanpa noise.
5. Nilai slip tidak diketahui oleh kontroler dan memenuhi $0 \le i < 1$.

## 3. Model Kinematik Ideal

Tanpa slip, rata-rata kecepatan kedua roda membuat robot maju, sedangkan selisihnya membuat robot berbelok:

```math
v = \frac{r(\omega_R + \omega_L)}{2}, \qquad \omega = \frac{r(\omega_R - \omega_L)}{b}
```

Gerak robot mengikuti model unicycle:

```math
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \omega
```

Robot tidak dapat bergerak langsung ke samping (kendala nonholonomik):

```math
\dot{x}\sin\theta - \dot{y}\cos\theta = 0
```

Perintah kontroler diubah menjadi kecepatan roda:

```math
\omega_R = \frac{1}{r}\left(v_c + \frac{b\,\omega_c}{2}\right), \qquad \omega_L = \frac{1}{r}\left(v_c - \frac{b\,\omega_c}{2}\right)
```

## 4. Model Wheel Slip

Rasio slip adalah bagian kecepatan putar roda yang tidak menghasilkan gerak [1], [2]. Nilai 0 berarti tanpa slip, sedangkan nilai mendekati 1 berarti roda hampir hanya berputar di tempat:

```math
i_R = \frac{r\omega_R - v_R}{r\omega_R}, \qquad i_L = \frac{r\omega_L - v_L}{r\omega_L}
```

Dengan $v_R$ dan $v_L$ adalah kecepatan roda terhadap lantai, kecepatan robot menjadi:

```math
v = \frac{r\left[\omega_R(1-i_R) + \omega_L(1-i_L)\right]}{2}, \qquad \omega = \frac{r\left[\omega_R(1-i_R) - \omega_L(1-i_L)\right]}{b}
```

Hubungan antara kecepatan yang diperintahkan dan yang sebenarnya terjadi:

```math
\begin{bmatrix} v \\ \omega \end{bmatrix} = G \begin{bmatrix} v_c \\ \omega_c \end{bmatrix}, \qquad G = \begin{bmatrix} 1-s & -\dfrac{bd}{2} \\ -\dfrac{2d}{b} & 1-s \end{bmatrix}
```

dengan slip rata-rata $s$ dan setengah selisih slip $d$:

```math
s = \frac{i_R + i_L}{2}, \qquad d = \frac{i_R - i_L}{2}
```

Slip rata-rata mengurangi kecepatan robot. Sementara itu, selisih slip membuat robot berbelok walaupun hanya diperintah maju.

Determinan matriks $G$ adalah:

```math
\det G = (1-s)^2 - d^2 = (1-i_R)(1-i_L) > 0
```

Karena $G$ selalu punya invers, efek slip secara teori dapat dikompensasi selama roda belum mencapai batas kecepatannya.

## 5. Pengaruh Slip

Contoh untuk $v_c = 0.30$ m/s dan $\omega_c = 0.30$ rad/s (lingkaran radius 1 m):

| $i_R$ | $i_L$ | $v$ (m/s) | $\omega$ (rad/s) | Radius lintasan (m) |
| --- | --- | --- | --- | --- |
| 0 | 0 | 0.300 | 0.300 | 1.00 |
| 0.10 | 0.10 | 0.270 | 0.270 | 1.00 |
| 0.10 | 0 | 0.283 | 0.185 | 1.53 |
| 0.20 | 0 | 0.266 | 0.070 | 3.79 |

Slip yang sama di kedua roda hanya memperlambat robot. Slip yang tidak sama juga mengubah radius lintasan, sehingga robot keluar dari jalur.

## 6. Trajektori Referensi

Lingkaran, dengan $R = 1.0$ m, $\Omega_c = 0.30$ rad/s, dan periode 20.9 s:

```math
x_r = R\sin(\Omega_c t), \qquad y_r = R\left[1 - \cos(\Omega_c t)\right]
```

Angka 8, dengan $A = 1.5$ m, $B = 0.75$ m, $\Omega_8 = 0.20$ rad/s, dan periode 31.4 s:

```math
x_r = A\sin(\Omega_8 t), \qquad y_r = B\sin(2\Omega_8 t)
```

Arah hadap dan kecepatan referensi dihitung dari turunannya:

```math
\theta_r = \mathrm{atan2}(\dot{y}_r, \dot{x}_r), \qquad v_r = \sqrt{\dot{x}_r^2 + \dot{y}_r^2}, \qquad \omega_r = \frac{\dot{x}_r\ddot{y}_r - \dot{y}_r\ddot{x}_r}{\dot{x}_r^2 + \dot{y}_r^2}
```

Tanpa slip, kecepatan roda terbesar yang dibutuhkan adalah 6.9 rad/s untuk lingkaran dan 8.5 rad/s untuk angka 8, masih di bawah batas 15 rad/s.

## 7. Error Tracking dan Tujuan Kontrol

Error dinyatakan dalam kerangka robot [3]:

```math
\begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} x_r - x \\ y_r - y \\ \theta_r - \theta \end{bmatrix}
```

Dinamika error:

```math
\begin{aligned} \dot{e}_x &= \omega e_y - v + v_r\cos e_\theta \\ \dot{e}_y &= -\omega e_x + v_r\sin e_\theta \\ \dot{e}_\theta &= \omega_r - \omega \end{aligned}
```

Tujuan kontroler adalah mencari $v_c$ dan $\omega_c$ yang membuat $e_x$, $e_y$, dan $e_\theta$ sekecil mungkin walaupun slip tidak diketahui, dengan batas kecepatan roda:

```math
|\omega_R| \le \omega_{max}, \qquad |\omega_L| \le \omega_{max}
```

## 8. Simulasi Model

Pada setiap langkah simulasi:

1. Kontroler menerima pose dan referensi, lalu mengeluarkan $v_c$ dan $\omega_c$.
2. Perintah diubah menjadi kecepatan roda, kemudian dibatasi pada $\pm\omega_{max}$.
3. Kecepatan roda dikurangi oleh slip untuk mendapat $v$ dan $\omega$ yang sebenarnya.
4. Pose diperbarui dengan solusi eksak model unicycle untuk $v$ dan $\omega$ konstan selama $T_s$.

Skenario slip, dengan $T$ adalah periode trajektori:

| Skenario | $i_R$ | $i_L$ |
| --- | --- | --- |
| S0, tanpa slip | 0 | 0 |
| S1, slip sama | 0.10 | 0.10 |
| S2, slip tidak sama | 0.20 | 0 |
| S3, area licin | 0.20 saat $T/3 \le t \le 2T/3$, selain itu 0 | 0 |
| S4, slip acak | Acak 0 sampai 0.30, berubah tiap 1 s | Acak 0 sampai 0.30, berubah tiap 1 s |

Setiap simulasi berjalan selama $2T$ dengan 10 random seed. Posisi awal diberi offset acak sampai ±0.10 m untuk $x$ dan $y$, serta ±0.17 rad untuk $\theta$.

## 9. Limitation

| Batasan | Dampak pada hasil |
| --- | --- |
| Slip ke samping diabaikan | Robot nyata dapat bergeser keluar jalur saat berbelok. Pergeseran ini tidak dapat dilawan langsung karena robot tidak bisa bergerak ke samping. |
| Slip ditentukan sebagai skenario, bukan dihitung dari gaya gesek | Pada robot nyata, slip bergantung pada jenis lantai, beban, dan percepatan. Pada model ini, menambah kecepatan roda tidak menambah slip, sehingga kompensasi slip terlihat lebih mudah. |
| Rumus slip hanya untuk roda yang berputar maju dan mendorong robot | Kondisi pengereman, roda terkunci, dan $i < 0$ tidak terwakili. |
| Slip berubah secara tiba-tiba (S3 dan S4) | Pada lantai nyata perubahan slip biasanya lebih bertahap. |
| Slip maksimum yang diuji 0.30 | Hasil tidak dapat dipakai untuk lantai yang sangat licin. Saat $i$ mendekati 1, $\det G$ mendekati 0 dan kompensasi tidak mungkin dilakukan. |
| Dinamika motor dan massa robot diabaikan | Kecepatan roda dapat berubah seketika. Robot nyata merespons lebih lambat, terutama saat kecepatan atau percepatan tinggi. |
| Pose terukur sempurna dan tanpa delay | Pada robot nyata terdapat noise dan delay sensor. Selain itu, odometri roda ikut salah saat slip, sehingga dibutuhkan sensor lain seperti kamera atau LiDAR. |
| Parameter robot diasumsikan | Nilai $r$, $b$, dan $\omega_{max}$ belum divalidasi dengan robot nyata. |
| Hanya dua trajektori yang halus dengan $v_r > 0$ | Belokan tajam, berhenti, mundur, dan rintangan belum diuji. |
| Belum ada validasi eksperimen | Semua hasil berasal dari simulasi, sehingga kinerja pada robot nyata dapat lebih buruk. |

Pengembangan selanjutnya dapat menambahkan slip ke samping, noise sensor, dan dinamika motor, kemudian memvalidasi model dengan data robot nyata.

## 10. Referensi

[1] T. B. Burghi, J. G. Iossaqui, dan J. F. Camino, "Kinematic control design for wheeled mobile robots with longitudinal and lateral slip," [arXiv:2105.06501](https://arxiv.org/abs/2105.06501), 2021.

[2] M. Cui, D. Sun, W. Liu, M. Zhao, dan X. Liao, "Adaptive tracking and obstacle avoidance control for mobile robots with unknown sliding," *Int. J. Advanced Robotic Systems*, vol. 9, no. 5, 2012, [doi:10.5772/52077](https://journals.sagepub.com/doi/10.5772/52077).

[3] Y. Kanayama, Y. Kimura, F. Miyazaki, dan T. Noguchi, "A stable tracking control method for an autonomous mobile robot," *Proc. IEEE ICRA*, 1990, hlm. 384–389, [tersedia di NPS](https://calhoun.nps.edu/handle/10945/40155).
