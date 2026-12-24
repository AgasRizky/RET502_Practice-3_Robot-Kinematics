# Teori Kinematika Differential Drive

## 1. Pendahuluan

Robot differential drive merupakan robot bergerak yang menggunakan dua roda penggerak utama, yaitu roda kiri (*left wheel*) dan roda kanan (*right wheel*). Pergerakan robot dikendalikan dengan mengatur kecepatan rotasi kedua roda tersebut.

Perbedaan kecepatan antara roda kiri dan kanan memungkinkan robot bergerak lurus, berbelok, maupun berputar pada porosnya sendiri.

## 2. Forward Kinematics

Forward kinematics digunakan untuk menghitung kecepatan linear dan kecepatan sudut robot berdasarkan kecepatan roda kiri dan kanan.

Kecepatan linear robot dihitung menggunakan persamaan:

$$
v = \frac{v_r + v_l}{2}
$$

Kecepatan sudut robot dihitung menggunakan persamaan:

$$
\omega = \frac{v_r - v_l}{L}
$$

Keterangan:
- $v$ = kecepatan linear robot (m/s).
- $\omega$ = kecepatan sudut robot (rad/s).
- $v_r$ = kecepatan linear roda kanan (m/s).
- $v_l$ = kecepatan linear roda kiri (m/s).
- $L$ = jarak antara roda kiri dan kanan atau *wheel base* (m).

## 3. Inverse Kinematics

Inverse kinematics digunakan untuk menentukan kecepatan masing-masing roda berdasarkan kecepatan linear dan kecepatan sudut yang diinginkan robot.

Kecepatan roda kanan:

$$
v_r = v + \frac{\omega L}{2}
$$

Kecepatan roda kiri:

$$
v_l = v - \frac{\omega L}{2}
$$

Persamaan tersebut memungkinkan sistem kontrol mengubah perintah gerak robot menjadi kecepatan masing-masing roda.

## 4. Integrasi Pose

Integrasi pose digunakan untuk memperkirakan perubahan posisi dan orientasi robot berdasarkan kecepatan linear, kecepatan sudut, dan interval waktu.

Dengan metode Euler, posisi robot diperbarui menggunakan persamaan:

$$
x_{new} = x + v\cos(\theta)\Delta t
$$

$$
y_{new} = y + v\sin(\theta)\Delta t
$$

Orientasi robot diperbarui menggunakan:

$$
\theta_{new} = \theta + \omega\Delta t
$$

Nilai orientasi kemudian dinormalisasi ke rentang $[-\pi,\pi]$.

Keterangan:
- $x,y$ = posisi robot pada koordinat global (m).
- $\theta$ = orientasi robot (rad).
- $\Delta t$ = interval waktu (s).

## 5. Wheel Velocity Saturation

Wheel velocity saturation merupakan proses pembatasan kecepatan roda agar tidak melebihi nilai maksimum yang telah ditentukan.

Apabila salah satu kecepatan roda melebihi batas maksimum, kedua kecepatan roda akan disesuaikan menggunakan faktor skala yang sama. Dengan demikian, perbandingan kecepatan antara kedua roda tetap dipertahankan.

Metode ini membantu menjaga arah gerak robot tanpa mengubah rasio kecepatan roda yang diminta.

## 6. Encoder-Based Odometry

Odometry merupakan metode untuk memperkirakan posisi dan orientasi robot berdasarkan perubahan pergerakan roda.

Pada robot differential drive, perubahan sudut roda kiri dan kanan digunakan untuk menghitung jarak tempuh masing-masing roda:

$$
d_l = r\Delta\phi_l
$$

$$
d_r = r\Delta\phi_r
$$

Jarak perpindahan bagian tengah robot dihitung dengan:

$$
\Delta s = \frac{d_r+d_l}{2}
$$

Perubahan orientasi robot dihitung menggunakan:

$$
\Delta\theta = \frac{d_r-d_l}{L}
$$

Keterangan:
- $r$ = jari-jari roda (m).
- $\Delta\phi_l$ = perubahan sudut roda kiri (rad).
- $\Delta\phi_r$ = perubahan sudut roda kanan (rad).
- $d_l,d_r$ = jarak tempuh roda kiri dan kanan (m).
- $\Delta s$ = perpindahan bagian tengah robot (m).

Implementasi odometry pada proyek ini menggunakan integrasi lintasan berdasarkan perubahan sudut roda untuk memperkirakan pose robot.

## 7. Odometry dari Encoder Ticks

Encoder menghasilkan nilai pulsa atau *ticks* yang menunjukkan perubahan putaran roda. Nilai tersebut dapat dikonversi menjadi perubahan sudut roda menggunakan persamaan:

$$
\Delta\phi = \frac{2\pi\Delta N}{N_{rev}}
$$

Keterangan:
- $\Delta N$ = perubahan jumlah encoder ticks.
- $N_{rev}$ = jumlah ticks untuk satu putaran roda.
- $\Delta\phi$ = perubahan sudut roda (rad).

Setelah dikonversi, perubahan sudut roda kiri dan kanan digunakan sebagai masukan untuk perhitungan encoder-based odometry.

## 8. Pengujian dan Validasi

Pengujian dilakukan menggunakan Pytest untuk memverifikasi fungsi forward kinematics, inverse kinematics, integrasi pose, wheel velocity saturation, dan encoder-based odometry.

Selain itu, Ruff digunakan untuk memeriksa kualitas serta konsistensi kode Python. GitHub Actions digunakan untuk menjalankan pemeriksaan kode dan pengujian secara otomatis melalui proses Continuous Integration (CI).
