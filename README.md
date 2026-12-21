# Piggyback ECU — Arduino Mega 2560 (Honda CBR150R K45A)

<p align="center">
  <img src="./docs/cbr150r_k45a.png" alt="Honda CBR150R K45A" width="320" />
</p>

Firmware dan panduan perangkat keras **Piggyback ECU bahan bakar & pengapian** dengan **upshift quickshifter** tanpa kopling berbasis **Arduino Mega 2560 (ATmega2560, 5 V, 16 MHz)** untuk **Honda CBR150R K45A** (1 silinder, 4-tak PGM-FI, koil induktif 12 V, injektor impedansi tinggi).

![Skema Wiring Lengkap Piggyback ECU Arduino Mega 2560](./docs/wiring_lengkap.jpg)

## Fitur Utama

- **Kendali Bahan Bakar & Pengapian Berbasis Hardware Timer:** Menggunakan interupsi eksternal (`D2`/`INT4`, `D3`/`INT5`) + **Timer1** (0,5 µs/tick, *instant passthrough + tail extension* tanpa *phase lag*) dan **Timer3** (4 µs/tick, *passthrough* < 1500 RPM anti-*kickback*), sehingga pemotongan injektor dan koil 100% kebal terhadap jeda I2C LCD/microSD/EEPROM.
- **4 Mode Berkendara dengan Map RPM Terpisah:** `ECO`, `STR` (Street), `SPT` (Sport), dan `RCE` (Race). Persentase bahan bakar dan *offset* pengapian diskalakan halus mengikuti RPM langsung menggunakan kurva terpisah per mode yang dibaca dari file **`rpm_map.csv`** di kartu microSD (hingga 16 titik RPM per mode).
- **Upshift Quickshifter DIY:** Mendukung microswitch ke GND pada `A7` dengan debounce 20 ms, jendela cut 40–100 ms (`qsCutMs`), syarat `RPM > 3500` & `TPS > 15%` (nonaktif di mode `ECO`), serta *post-shift lockout* 350 ms.
- **Penyimpanan EEPROM Tervalidasi:** Pengaturan 4 mode & `qsCutMs` disimpan di EEPROM lengkap dengan *magic byte*, versi, dan *XOR checksum* (otomatis memuat default jika EEPROM kosong/korup).
- **LCD Kokpit 16x2 I2C Bebas Kedip:** Menampilkan mode aktif, RPM, TPS, nilai fuel/spark aktif (terskala RPM), status O2 (`L`/`S`/`R`), indikator peringatan ECT/aki (`!`), serta mode edit langsung lewat tombol `D6–D8`.
- **microSD CSV Logger (10 Hz):** Mencatat `piggyback.csv` (otomatis menulis header CSV, *flush* tiap 2 detik) + skrip analisis Python (`tools/analyze_logs.py`).
- **USB Serial CLI (115200 baud):** Perintah `DUMP`, `SET`, `SETQS`, `RELOAD`, `SAVE`, dan `HELP`.
- **Hardware Watchdog (500 ms):** Menjaga sistem tetap pulih otomatis jika terjadi *hang*, dengan output `D4`/`D5` selalu `LOW` saat reset.

## Mode Berkendara & Batas Pengaman

| Mode | Kode LCD | Fuel Puncak | Spark Puncak | Quickshifter | Karakter Map RPM Default (`rpm_map.csv`) |
|---|---|---:|---:|---|---|
| **ECO** | `ECO` | `0%` | `-2°` | Nonaktif | Konservatif (`fuel` 0→80%, `spark` 0→100%→50%) |
| **STREET** | `STR` | `+6%` | `0°` | Aktif | Harian halus (`fuel` 0→100%, `spark` 0→100%→0% @12k) |
| **SPORT** | `SPT` | `+10%` | `+1°` | Aktif | Responsif di RPM menengah (`fuel` 0→100%, `spark` 0→100%→0% @12k) |
| **RACE** | `RCE` | `+13%` | `+2°` | Aktif | Agresif penuh di 8000 RPM (`fuel` 10→100%, `spark` 0→100%→0% @12k) |

**Batas Pengaman Keras (*Hard Clamps*):**
- Bahan bakar: `0% .. +35%` (mode `ECO` `0%` meneruskan pulsa standar tanpa pemotongan; batas buka keras 30 ms anti-*hydrolock*).
- Pengapian: `-4° .. +3°` dengan dwell induktif aman ~3,0 ms (3,6 ms saat aki < 11 V, maks. `period/3`), *passthrough* di bawah 1500 RPM, filter EMI > 13.600 RPM, dan *advance* otomatis nol jika sensor ECT bermasalah.
- Quickshifter cut: `40 .. 100 ms` (default `65 ms`).
- Ganti mode hanya diizinkan saat **TPS < 10% atau RPM < 2500**.

## Struktur Proyek

```text
piggyback/
├── platformio.ini          # Konfigurasi PlatformIO (target: megaatmega2560)
├── include/
│   └── config.h            # Definisi pin, konstanta kalibrasi, batas aman & map default
├── src/
│   └── main.cpp            # Firmware utama piggyback ECU
├── rpm_map.csv             # Template tabel skala RPM 4-mode (salin ke root microSD)
├── tools/
│   └── analyze_logs.py     # Skrip Python analisis log berkendara piggyback.csv
└── docs/
    ├── WIRING.md                 # Panduan pengkabelan lengkap, BOM, uji meja & troubleshooting
    ├── cbr150r_k45a.png          # Foto motor target Honda CBR150R K45A
    ├── wiring_lengkap.jpg        # Skema wiring lengkap Arduino Mega 2560
    ├── ecu_injector_pc817.jpg    # Ilustrasi identifikasi kabel injektor & isolasi PC817
    ├── driver_output_detail.svg  # Skema detail driver injektor (D4) & koil (D5) + pinout TO-220
    └── sensor_taps_qs_detail.svg # Skema detail tap sensor (A0-A6), quickshifter (A7) & tombol (D6-D9)
```

## Build & Upload (PlatformIO)

1. Pastikan [PlatformIO](https://platformio.org/) terpasang.
2. Hubungkan Arduino Mega 2560 melalui USB, lalu jalankan:

```bash
# Kompilasi firmware
pio run -e megaatmega2560

# Upload ke Arduino Mega 2560
pio run -e megaatmega2560 -t upload

# Buka Serial Monitor / CLI (115200 baud)
pio device monitor -b 115200
```

## Mengubah Map RPM (`rpm_map.csv`)

Salin [rpm_map.csv](./rpm_map.csv) ke root kartu microSD (FAT32). Jika belum ada, firmware akan otomatis membuatkan file template default saat boot.

Format setiap baris: `mode,rpm,fuel_scale,spark_scale` (`ECO`/`STR`/`SPT`/`RCE`, skala `0..100%`, 2–16 titik RPM menaik per mode):

```csv
mode,rpm,fuel_scale,spark_scale
STR,2000,0,0
STR,4000,35,20
STR,6000,65,55
STR,8000,85,85
STR,10000,100,100
STR,11500,100,50
STR,12000,100,0
```

Setelah mengedit kartu microSD, pasang kembali dan reboot Mega 2560 atau kirim perintah `RELOAD` lewat Serial CLI (saat RPM/TPS rendah).

### Cara Kerja Perhitungan Fuel & Spark terhadap `rpm_map.csv`

Nilai `Fuel Puncak` dan `Spark Puncak` pada tiap mode bukan nilai tetap di semua putaran mesin, melainkan dikalikan secara halus (interpolasi linear) dengan persentase skala di `rpm_map.csv`:

```text
Fuel efektif  = fuelPct_mode     × (fuel_scale_RPM  / 100)
Spark efektif = sparkOffset_mode × (spark_scale_RPM / 100)
```

Contoh pada mode **RACE (`RCE`)** dengan setelan bawaan puncak **`+13%` fuel** dan **`+2°` spark**:

| RPM | `fuel_scale` | Fuel Aktual | `spark_scale` | Spark Aktual |
|---:|---:|---:|---:|---:|
| 2000 | 10% | **+1,3%** | 0% | **0,0°** |
| 4000 | 65% | **+8,5%** | 50% | **+1,0°** |
| 6000 | 90% | **+11,7%** | 85% | **+1,7°** |
| 8000–10000 | 100% | **+13,0%** *(puncak)* | 100% | **+2,0°** *(puncak)* |
| 11500 *(redline)* | 100% | **+13,0%** | 70% | **+1,4°** *(taper redline)* |
| 12000 *(limiter)* | 100% | **+13,0%** | 0% | **0,0°** *(aman di limiter)* |

> **Catatan:** `+13%` dan `+2°` hanya **nilai puncak default** untuk mode `RCE`. Nilai puncak tiap mode dapat dinaikkan/diturunkan sesuai batas pengaman keras (**Fuel `0..+35%`**, **Spark `-4°..+3°`**) melalui tombol `D6–D8` (Edit Mode) atau perintah Serial CLI `SET <mode> <fuel> <spark>` lalu `SAVE` — kurva di `rpm_map.csv` akan otomatis menskalakan dari nilai puncak baru tersebut.

## Perintah Serial CLI (115200 baud)

| Perintah | Fungsi |
|---|---|
| `DUMP` | Menampilkan profil 4 mode, `qsCutMs`, sensor langsung, nilai efektif RPM, dan isi 4 map RPM |
| `SET <mode> <fuelPct> <sparkDeg>` | Mengubah target fuel & spark mode (`0=ECO`, `1=STR`, `2=SPT`, `3=RCE`) |
| `SETQS <cutMs>` | Mengatur durasi cut quickshifter (`40..100` ms) |
| `RELOAD` | Memuat ulang `rpm_map.csv` dari kartu microSD tanpa reboot |
| `SAVE` | Menyimpan pengaturan mode & `qsCutMs` ke EEPROM |
| `HELP` | Menampilkan daftar perintah |

## Analisis Log Berkendara

Firmware mencatat `piggyback.csv` (10 Hz, *flush* tiap 2 detik) dengan 13 kolom:
`ms,mode,rpm,tps,o2_v,ect_v,vbatt,fuel_pct,spark_deg,qs_active,inj_in_us,inj_out_us,fault`
(`fault`: bit 0 = gangguan sensor ECT, bit 1 = aki rendah < 11,0 V).

Gunakan [tools/analyze_logs.py](./tools/analyze_logs.py) (membutuhkan `pandas` dan `numpy`) untuk menganalisis log dari kartu microSD (tetap kompatibel dengan log lama 10 kolom):

```bash
python tools/analyze_logs.py piggyback.csv
python tools/analyze_logs.py piggyback.csv --mode RCE
python tools/analyze_logs.py piggyback.csv --out ringkasan.txt
```

Skrip ini menghasilkan:
- Deteksi sesi berkendara otomatis (jeda > 5 detik / *power-cycle*) dan penyaringan baris korup.
- Ringkasan per mode (durasi, maks. RPM, distribusi O2 L/S/R, jumlah kejadian *lean*, *decel* mengecualikan *quickshifter cut*, dan rekomendasi `fuelPct`).
- Rincian **per mode × rentang RPM** yang sejajar dengan titik `rpm_map.csv` (`<=2000` hingga `>12000` RPM, mencakup redline `11.500` & limiter `12.000` RPM), termasuk persentase pemanjangan pulsa injektor (`stretch%`) dan *peak duty cycle*.
- Diagnostik kesehatan kelistrikan & sensor (aki min/rata-rata/maks, fault ECT, kejadian quickshifter, dan anomali pulsa injektor).

## Pengkabelan & Kebutuhan Perangkat Keras

Lihat panduan lengkap, pemetaan pin `D2–D53`/`A0–A7`, dan Daftar Komponen (BOM) di **[docs/WIRING.md](./docs/WIRING.md)**.

> **Peringatan Keselamatan:** Uji seluruh rangkaian, polaritas optocoupler PC817, serta output driver injektor (`D4`) dan koil (`D5`) di meja uji (*bench test*) menggunakan osiloskop/LED sebelum disambungkan ke sepeda motor. Kesalahan pemasangan kabel pada koil pengapian atau injektor dapat merusak komponen kelistrikan maupun mesin.
