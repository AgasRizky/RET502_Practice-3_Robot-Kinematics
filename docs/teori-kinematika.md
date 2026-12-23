# Teori Kinematika Differential Drive

## 1. Kecepatan Linear
Kecepatan linear robot merupakan rata-rata kecepatan linear roda kiri dan kanan:

$$v = \frac{v_{\text{left}} + v_{\text{right}}}{2}$$

## 2. Kecepatan Sudut
Kecepatan sudut robot bergantung pada selisih kecepatan roda dibagi jarak antar roda (`wheel_base`):

$$\omega = \frac{v_{\text{right}} - v_{\text{left}}}{L}$$

## 3. Integrasi Pose
Integrasi pose memperkirakan posisi dan orientasi baru setelah interval waktu $\Delta t$:

$$x_{\text{new}} = x + v \cos(\theta)\,\Delta t$$
$$y_{\text{new}} = y + v \sin(\theta)\,\Delta t$$
$$\theta_{\text{new}} = \operatorname{atan2}(\sin(\theta + \omega\,\Delta t), \cos(\theta + \omega\,\Delta t))$$

Orientasi dinormalisasi ke rentang $[-\pi, \pi]$.

## 4. Pengujian
Pengujian dilakukan menggunakan `pytest` untuk memverifikasi perhitungan kinematika dan `ruff` untuk memeriksa kualitas serta konsistensi kode Python.
