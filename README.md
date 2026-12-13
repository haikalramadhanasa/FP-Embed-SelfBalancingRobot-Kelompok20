# Self-Balancing Robot
Sistem robot pendulum terbalik dua roda berbasis ESP32 dan sensor IMU MPU6050 dengan kendali keseimbangan real-time.

### Kelompok 20
- Haikal Ramadhana Safari (5024241055)
- Rayyan Fathanza (5024241056)
- Khalil Gibral Al Azhar (5024241100)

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

## arsitektur sistem

### Block Diagram

```mermaid
flowchart LR
    subgraph L1["Lantai 1: Daya & Aktuator"]
        BAT["Baterai 2S"]
        M1["Motor TT Kiri"]
        M2["Motor TT Kanan"]
    end

    subgraph L2["Lantai 2: Kontrol & Driver"]
        ESP["ESP32"]
        L298["L298N"]
    end

    subgraph L3["Lantai 3: Sensor & Buck"]
        BUCK["LM2596"]
        MPU["MPU-6050"]
    end

    PAD["Xbox Controller\n(Bluepad32)"] -.->|"BLE"| ESP
    MPU -->|"I2C (SDA=21, SCL=22)"| ESP
    ESP -->|"PWM & Arah"| L298
    L298 -->|"OUT1/OUT2"| M1
    L298 -->|"OUT3/OUT4"| M2

    BAT -->|"V_BAT"| L298
    BAT -->|"V_BAT"| BUCK
    BUCK -->|"Tegangan Logika"| ESP
    BUCK -->|"Daya Sensor"| MPU
```

### Wiring Diagram
![Skematik Wiring Self-Balancing Robot 3-Tier](assets/WiringDiagram.png)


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

## 2. Implementasi Metode (Inti Teknis)

### 2.1 Data Akuisisi & Filtering (MPU-6050)

Sensor **MPU-6050** (alamat I2C `0x68`, terhubung ke `SDA = GPIO 21` dan `SCL = GPIO 22`) menyediakan data mentah *accelerometer* (percepatan linear pada sumbu X, Y, Z) dan *gyroscope* (kecepatan sudut rotasi pada sumbu X, Y, Z). Masing-masing sumber data memiliki kelemahan jika dipakai sendirian pada robot 2WD:

* **Accelerometer:** Akurat dalam jangka panjang untuk menentukan arah gravitasi (sudut statis), tetapi sangat rentan terhadap *high-frequency noise* akibat getaran motor DC TT, benturan lantai, dan percepatan horizontal saat robot bergerak maju/mundur.
* **Gyroscope:** Responsif dan halus dalam jangka pendek serta tidak terpengaruh langsung oleh percepatan linear sesaat, tetapi mengalami *drift* (akumulasi kesalahan sudut) seiring waktu akibat integrasi kecepatan sudut dan *bias* sensor.

Untuk menggabungkan keduanya secara ringan dan cepat di loop kontrol ESP32, digunakan **Complementary Filter** dengan langkah waktu terukur (`dt` dalam detik dari selisih `micros()`):

1. **Kalibrasi Bias Gyroscope Saat Startup:** Saat robot ditahan diam tegak pada awal menyala, sejumlah sampel pembacaan *gyroscope* dirata-ratakan untuk mengestimasi *offset* awal (`gyroBiasX`, `gyroBiasY`) sebelum dikonversi ke derajat per detik (`deg/s`).
2. **Estimasi Sudut dari Accelerometer:** Sudut kemiringan dihitung dari komponen percepatan gravitasi menggunakan fungsi trigonometri (`atan2`, dikonversi dari radian ke derajat).
3. **Penggabungan Complementary Filter:**
   $$\theta_k = \alpha \cdot (\theta_{k-1} + \omega_{\text{gyro}} \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{acc}}$$
   dengan:
   * $\theta_k$ : estimasi sudut kemiringan terkini (derajat, pada sumbu utama yang sesuai orientasi *chassis* di lantai 3).
   * $\omega_{\text{gyro}}$ : kecepatan sudut *gyroscope* setelah dikurangi *bias* (deg/s).
   * $\Delta t$ : selang waktu antar iterasi loop kontrol (detik).
   * $\alpha$ : bobot *filter* (misalnya `0.985`), sehingga *gyroscope* mendominasi respons cepat jangka pendek dan *accelerometer* mengoreksi *drift* jangka panjang secara bertahap.

---

### 2.2 Sistem Kontrol (PID) & Strategi Gerak

Sistem kendali utama menggunakan algoritma **PID (Proportional–Integral–Derivative)** untuk menghitung sinyal koreksi keseimbangan berdasarkan selisih antara sudut aktual robot dan target sudut keseimbangan (*setpoint*):

$$e(t) = \theta_{\text{setpoint}}(t) - \theta_{\text{aktual}}(t)$$

$$u_{\text{PID}}(t) = K_p \, e(t) + K_i \int e(\tau)\,d\tau + K_d \, \frac{de(t)}{dt}$$

Dalam implementasi diskrit pada loop mikrokontroler dengan interval $\Delta t$:

* **Proportional ($K_p$):** Memberikan respons langsung sebanding dengan besar kemiringan robot. Nilai terlalu kecil membuat robot lambat menahan jatuh; nilai terlalu besar memicu osilasi cepat.
* **Integral ($K_i$):** Mengakumulasi *error* sisa dari waktu ke waktu untuk membantu mengatasi *offset* kecil yang persisten (seperti ketidakseimbangan pusat massa atau *trim* ringan). Dibatasi (*clamping* / *anti-windup*) agar tidak memicu lonjakan saat robot rebah.
* **Derivative ($K_d$):** Menghitung laju perubahan *error* terhadap waktu ($\Delta \text{error} / \Delta t$) sebagai peredam (*damping*) agar robot tidak melampaui titik tegak (*overshoot*) atau bergetar liar saat mendekati keseimbangan.

#### Penanganan Karakteristik Hardware & Gerak
* **Setpoint Sudut Keseimbangan (`setpointDeg`):** Dikalibrasi sesuai posisi tegak seimbang aktual robot saat dirakit (tidak selalu tepat `0.0°` karena posisi dudukan sensor/bodi). Saat robot dikendalikan maju atau mundur menggunakan controller Xbox (`Bluepad32`), `setpointDeg` digeser secara halus (*slew-rate limited*) dalam batas kecil agar robot melaju sambil tetap menjaga keseimbangan, bukan sekadar menyuntikkan PWM mentah.
* **Kompensasi Deadzone Motor & Batas Aman (*Fall Cutoff*):** Output kontrol disesuaikan dengan batas bawah PWM agar motor TT melewati friksi awal saat diperlukan, sementara jika kemiringan melewati batas sudut aman (misalnya `±35°`–`±40°`), output motor dihentikan (`0`) sebagai pengaman saat robot roboh.
* **Diferensial Belok:** Perintah belok diterapkan sebagai *offset* berlawanan arah (`+diffCmd` pada satu sisi motor dan `-diffCmd` pada sisi lainnya) di atas output keseimbangan agar arah hadap berubah tanpa mengabaikan stabilitas kemiringan.

#### Proses Tuning & Parameter Akhir
1. **Verifikasi Arah & Kalibrasi `setpointDeg`:** Pastikan sumbu sudut dan polaritas putaran motor mengoreksi arah jatuh, lalu tentukan nilai `setpointDeg` saat robot berdiri tegak setimbang.
2. **Tuning Bertahap (`P` → `D` → `I`):** Mulai dengan $K_i = 0$, naikkan $K_p$ hingga robot mulai bereaksi menahan jatuh, tambahkan $K_d$ untuk meredam ayunan bolak-balik, lalu tambahkan $K_i$ kecil bila diperlukan.
3. **Parameter Akhir Hasil Kalibrasi:**

| Parameter | Nilai / Keterangan di Kode | Catatan Kalibrasi |
| :--- | :--- | :--- |
| `setpointDeg` *(netral)* | `[Isi nilai sudut tegak hasil uji, mis. 0.0°]` | Disesuaikan dengan posisi tegak aktual *chassis* |
| `kp` | `[Isi nilai Kp akhir, mis. 18.0]` | Disesuaikan dengan berat *chassis* & tegangan baterai 2S |
| `ki` | `[Isi nilai Ki akhir, mis. 0.0 / nilai kecil]` | Dibatasi *anti-windup* agar aman saat roboh |
| `kd` | `[Isi nilai Kd akhir, mis. 0.8]` | Disesuaikan untuk meredam *overshoot* & getaran |
| `FALL_ANGLE_LIMIT` | `[Isi batas sudut, mis. 40.0°]` | *Kill-switch* otomatis saat robot rebah |
| Filter / Loop Rate | Complementary Filter ($\alpha \approx 0.985$), loop $\sim 200\text{ Hz}$ | Menyeimbangkan respons cepat & reduksi *noise* |

## Kesimpulan dan dokumentasi
Robot self balancing yang kelompok kami kerjakan dapat menyeimbangkan badannya sendiri dengan noise serta getaran yang lumayan konsisten. Disamping itu, robot juga memiliki deteksi sudut yang kurang konsisten sehingga sering lebih condong ke arah tertentu.
### Video dokumentasi robot
[![video](https://img.youtube.com/vi/lYJKnT8_9k4/hqdefault.jpg)](https://www.youtube.com/shorts/lYJKnT8_9k4)
