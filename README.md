# Self-Balancing Robot
Sistem robot pendulum terbalik dua roda berbasis ESP32 dan sensor IMU MPU6050 dengan kendali keseimbangan real-time.

### Kelompok 20
Haikal Ramadhana Safari (5024241055)

---

## 1. Latar Belakang & Tujuan

### 1.1 Latar Belakang
Sistem pendulum terbalik dua roda (*two-wheeled inverted pendulum* atau *self-balancing mobile robot*) merupakan salah satu model klasik yang sangat penting dalam bidang teori kendali, robotika, dan mekatronika. Secara alami, sistem ini bersifat tidak stabil (*inherently unstable*), non-linear, dan memiliki derajat kebebasan yang lebih besar daripada jumlah aktuatornya (*underactuated system*). Gaya gravitasi akan selalu menarik pusat massa robot ke bawah jika tidak ada intervensi kontrol yang cepat, presisi, dan adaptif pada kedua rodanya.

Tantangan utama pada sistem ini terletak pada pemeliharaan keseimbangan vertikal (sudut kemiringan mendekati nol derajat) sembari melakukan pergerakan translasi. Masalah ketidakseimbangan ini sering kali diperparah oleh adanya gangguan eksternal (*disturbance*), keterbatasan torsi motor, gesekan, serta keterlambatan pembacaan sensor (*sensor latency* seperti IMU/gyroscope dan accelerometer). Tanpa algoritma kontrol yang mumpuni—seperti PID, LQR, atau kendali berbasis estimasi status (*state estimation*)—robot akan langsung jatuh dalam hitungan detik.

Pengembangan sistem keseimbangan dua roda ini tidak hanya krusial untuk penelitian akademis, tetapi juga menjadi fondasi teknologi bagi berbagai aplikasi dunia nyata, mulai dari kendaraan personal (*personal transporters* seperti Segway), robot pemandu logistik, hingga robot beroda berkaki (*wheeled-legged robots*) yang dituntut mampu bernavigasi lincah di medan sempit dan dinamis.

### 1.2 Tujuan
Tujuan utama dari perancangan dan pengujian sistem pendulum terbalik dua roda ini adalah:
1. **Mengatasi Ketidakseimbangan Sistem:** Merancang, mengimplementasikan, dan menala (*tuning*) algoritma kendali yang mampu menjaga stabilitas posisi tegak (*self-balancing*) robot secara konsisten.
2. **Pencapaian Target Performa Pergerakan:**
   - **Jarak Tempuh:** Robot mampu bergerak maju secara stabil menempuh jarak target minimal **[Isi Target Jarak, misal: 5 meter]** tanpa kehilangan keseimbangan atau terjatuh.
   - **Kecepatan Berjalan Maju:** Robot mampu melaju ke depan dengan kecepatan konstan/terkontrol sebesar **[Isi Target Kecepatan, misal: 0.5 m/s s.d 1.0 m/s]** dengan osilasi sudut kemiringan yang minimal.
3. **Robustness & Responsivitas:** Memastikan sistem dapat kembali ke titik keseimbangan setelah berakselerasi maju, melakukan pengereman, atau saat menghadapi gangguan permukaan jalan tanpa mengalami kegagalan mekanis (*falling over*).

---

## 2. Spesifikasi Hardware & Harga komponen (BOM)

### 2.1 Spesifikasi Perangkat Keras
- **Mikrokontroler:** ESP32 DevKit V1 (Dual-Core 32-bit Xtensa LX6 hingga 240 MHz, Wi-Fi/Bluetooth terintegrasi, logika 3.3V) sebagai pusat komputasi algoritma kendali keseimbangan dan pembacaan sensor.
- **Sensor IMU:** Modul MPU6050 (6-axis: 3-axis Gyroscope dan 3-axis Accelerometer, antarmuka I2C) untuk mendeteksi sudut kemiringan (*pitch*) dan kecepatan sudut robot secara *real-time*.
- **Motor Driver:** Modul Motor Driver L298N Dual H-Bridge (PCB berwarna merah, tegangan logika 5V, tegangan penggerak motor 5V–35V, arus puncak 2A per kanal) untuk mengendalikan arah putaran dan kecepatan PWM kedua motor DC.
- **Aktuator (Motor DC & Roda):** 2 buah Motor DC Gearbox Kuning (Motor TT, rasio gear 1:48, tegangan kerja 3V–6V DC) yang dilengkapi masing-masing dengan roda karet berdiameter 65 mm.
- **Sistem Catu Daya & Regulasi Tegangan:**
  - Baterai Li-Ion 18650 (3.7V nominal per sel, dirangkai 2 sel seri menjadi 7.4V nominal / 8.4V penuh).
  - Battery Holder 18650 2-Slot dengan sakelar (*switch*) ON/OFF terintegrasi.
  - Modul Step-Down DC-DC Buck Converter LM2596 dengan indikator LED (menurunkan tegangan baterai 7.4V menjadi 5V stabil untuk menyuplai mikrokontroler dan sensor).
- **Material Sasis & Mekanik:** Sasis bertingkat (berbahan akrilik / PLA 3D-print / papan PVC) dilengkapi tiang penyangga (*spacer*), mur-baut, serta kabel jumper dan kabel daya.

### 2.2 Harga Komponen

| No | Kategori Komponen | Nama & Spesifikasi Komponen Aktual | Jumlah | Harga Satuan (Rp) | Subtotal (Rp) |
| :-: | :--- | :--- | :-: | --: | --: |
| 1 | Mikrokontroler | ESP32 DevKit V1 (30/38 Pin, Wi-Fi + Bluetooth) | 1 unit | Rp 55.000 | Rp 55.000 |
| 2 | Sensor IMU | Modul Sensor MPU6050 (6-DOF Accelerometer + Gyroscope) | 1 unit | Rp 22.000 | Rp 22.000 |
| 3 | Motor Driver | Modul Driver Motor L298N Dual H-Bridge (PCB Merah) | 1 unit | Rp 24.000 | Rp 24.000 |
| 4 | Motor DC & Roda | Motor DC Gearbox TT Kuning + Roda Karet 65mm | 2 set | Rp 16.000 | Rp 32.000 |
| 5 | Baterai | Baterai Li-Ion 18650 (3.7V Rechargeable) | 2 buah | Rp 25.000 | Rp 50.000 |
| 6 | Dudukan Baterai | Battery Holder 18650 (2-Slot Seri dengan Switch ON/OFF) | 1 unit | Rp 10.000 | Rp 10.000 |
| 7 | Regulator Tegangan | Modul Step-Down DC-DC Buck Converter LM2596 (Indikator LED) | 1 unit | Rp 13.000 | Rp 13.000 |
| 8 | Material Sasis & Mekanik | Sasis Bertingkat (Akrilik / 3D Print), Spacer, Mur-Baut, Kabel Jumper | 1 paket | Rp 35.000 | Rp 35.000 |
| **Total** | **Total Biaya Riil Keseluruhan** | | | | **Rp 241.000** |


### Pinout Robot
| Modul / Komponen | Pin / Terminal Modul | Terhubung Ke | Fungsi / Keterangan |
| :--- | :--- | :--- | :--- |
| **MPU-6050 (Lantai 3)** | `VCC` | Output LM2596 / 3.3V–5V sesuai modul | Catu daya sensor IMU |
| **MPU-6050 (Lantai 3)** | `GND` | `GND` bersama (*common ground*) | Referensi ground I2C & daya |
| **MPU-6050 (Lantai 3)** | `SDA` | `GPIO 21` (ESP32) | Data I2C (`Wire.begin(21, 22)`) |
| **MPU-6050 (Lantai 3)** | `SCL` | `GPIO 22` (ESP32) | Clock I2C (`Wire.begin(21, 22)`) |
| **L298N - Motor 1 (Kiri)** | `ENA` | Pin PWM ESP32 (mis. `GPIO 27`) | Kontrol kecepatan PWM Motor 1 |
| **L298N - Motor 1 (Kiri)** | `IN1`, `IN2` | Pin GPIO ESP32 (mis. `GPIO 25`, `GPIO 26`) | Kontrol arah maju/mundur Motor 1 |
| **L298N - Motor 1 (Kiri)** | `OUT1`, `OUT2` | Terminal Motor DC TT Kiri | Daya output H-bridge Motor 1 |
| **L298N - Motor 2 (Kanan)** | `ENB` | Pin PWM ESP32 (mis. `GPIO 12` — *strapping*) | Kontrol kecepatan PWM Motor 2 |
| **L298N - Motor 2 (Kanan)** | `IN3`, `IN4` | Pin GPIO ESP32 (mis. `GPIO 33`, `GPIO 14`) | Kontrol arah maju/mundur Motor 2 |
| **L298N - Motor 2 (Kanan)** | `OUT3`, `OUT4` | Terminal Motor DC TT Kanan | Daya output H-bridge Motor 2 |
| **Daya & *Buck Converter*** | `12V / VMS` (L298N) & `IN+` (LM2596) | Kutub `+` Baterai 2S (Lantai 1) | Sumber daya utama |
| **Daya & *Buck Converter*** | `GND` (L298N, LM2596, ESP32, MPU) | Kutub `-` Baterai 2S | *Common ground* seluruh sistem |
