# Panduan Pengkabelan - Piggyback ECU Arduino Mega 2560 (ATmega2560)

<p align="center">
  <img src="./cbr150r_k45a.png" alt="Honda CBR150R K45A" width="280" />
</p>

Target: **Honda CBR150R K45A** (1 silinder, 4-tak PGM-FI, sistem kelistrikan 12 V, koil pengapian induktif, injektor impedansi tinggi).

> **Peringatan Keselamatan:** Seluruh jalur ground (sisi daya driver, sensor, modul SD, LCD) terhubung ke negatif aki melalui konsep **Star-Ground** (satu titik temu) dan proteksi sekering utama. Lakukan **uji meja (*bench test*)** sebelum menghubungkan ke motor.

---

## Kebutuhan Perangkat Keras

### Ringkasan Sistem & Batas Operasi
- **Target MCU:** Arduino Mega 2560 (ATmega2560, logika 5 V, 16 MHz, 256 KB flash, 8 KB SRAM, 4 KB EEPROM).
- **Kendaraan:** Honda CBR150R K45A (1 silinder, 4-tak PGM-FI, sistem 12 V, koil pengapian induktif, injektor impedansi tinggi, **redline 11.500 RPM**, **limiter standar 12.000 RPM**).
- **Mode berkendara:** `ECO` (bahan bakar 0%, pengapian -2°, QS nonaktif), `STREET` (+6%, 0°), `SPORT` (+10%, +1°), `RACE` (+13%, +2°); quickshifter aktif pada `STREET`/`SPORT`/`RACE`; tiap mode memiliki kurva map RPM terpisah (`rpm_map.csv`).
- **Batas pengaman keras (*hard clamp*):** bahan bakar `0..+35%`, pengapian `-4..+3°`, `qsCutMs` `40..100 ms`.
- **Proteksi Hardware Timer & Anti-Kickback:** pemotongan injektor (`D4`) memakai **Timer1** (0,5 µs/tick, *instant passthrough + tail extension*, batas keras 30 ms), dan dwell/percikan koil (`D5`) memakai **Timer3** (4 µs/tick, *passthrough* langsung di bawah 1500 RPM, filter *glitch* > 13.600 RPM, batas dwell darurat 8 ms).
- **Kunci keamanan ganti mode:** hanya diizinkan saat `TPS < 10%` atau `RPM < 2500`.
- Tanpa auto-blipper dan tanpa aktuator throttle.

### Daftar Komponen (BOM)

| Kategori | Komponen | Jumlah | Fungsi / Keterangan |
|---|---|---|---|
| **Kontroler & Daya** | Arduino Mega 2560 (ATmega2560, 5 V, 16 MHz) | 1 | Unit pengendali utama piggyback ECU |
| | Buck converter / regulator 12 V → 5 V (otomotif) + sekering 3–5 A | 1 | Catu daya stabil Mega 2560, LCD, dan modul microSD dari aki 12–14,4 V |
| **Isolasi Input ECU** | Optocoupler **PC817** | 2 | Isolasi pemicu injektor (`D2` / PC817 #1) & pemicu koil (`D3` / PC817 #2) |
| | Resistor **1,8 kΩ** (1/4 W, rentang 1,5–2,2 kΩ) | 2 | Pembatas arus LED PC817 (~6–7 mA pada 12–14,4 V) |
| | Resistor beban dummy **100–220 Ω** (2–5 W) *(opsional)* | 1 | Mencegah lampu MIL/Check Engine jika ECU mendeteksi open-circuit injektor |
| **Driver Output** | MOSFET N-Channel logic-level **IRLZ44N** (TO-220) | 1 | Driver low-side injektor bahan bakar (`D4`) |
| | IGBT pengapian otomotif **ISL9V3040P3** (TO-220) + heatsink terisolasi | 1 | Driver low-side primer koil pengapian (`D5`, clamp internal ~400 V) |
| | Resistor gate **220 Ω** (1/4 W) | 1 | Resistor seri gate MOSFET IRLZ44N (`D4`) |
| | Resistor gate **330 Ω** (1/4 W) | 1 | Resistor seri gate IGBT ISL9V3040P3 (`D5`) |
| | Resistor pull-down **10 kΩ** (1/4 W) | 2 | Pull-down gate ke GND untuk IRLZ44N & ISL9V3040P3 (aman saat reset) |
| | Dioda flyback **1N4007** atau **TVS >= 100 V** | 1 | Clamp tegangan induktif paralel kumparan injektor (jangan pakai 1N5819 40 V) |
| **Penyimpanan** | Modul Kartu **microSD** (SPI 5 V + level shifter onboard) | 1 | Pembaca `rpm_map.csv` & logger `piggyback.csv` (hardware SPI `D50–D53`, maks. 4 MHz) |
| | Kartu **microSD** (format FAT32) | 1 | Media penyimpanan map RPM & log berkendara |
| **Kokpit & Kontrol** | LCD Karakter **16x2 I2C** (backpack **PCF8574**, alamat `0x27`/`0x3F`) | 1 | Tampilan kokpit (`D20` SDA, `D21` SCL) + kabel *shielded* 4-inti & konektor IP67 |
| | Sakelar stang kiri **22 mm momentary** (2-kabel ke GND) | 1 | Sakelar ganti mode berkendara (`D9`) |
| | Tombol tekan **momentary** (*push button*) | 3 | Tombol tuning `UP` (`D6`), `DOWN` (`D7`), `MODE/SAVE` (`D8`) |
| | Microswitch **quickshifter upshift** (2-kabel ke GND) | 1 | Sensor pemicu quickshifter DIY (`A7`) |
| **Filter & Pembagi Sensor** | Resistor **1 kΩ** (1/4 W) | 1 | Resistor seri proteksi tap sensor TPS (`A0`) |
| | Resistor **10 kΩ** (1/4 W) | 3 | Seri tap O2 (`A2`), seri tap ECT (`A3`), dan pull-up eksternal quickshifter (`A7`) |
| | Resistor **100 kΩ** (1/4 W) | 1 | Resistor atas pembagi tegangan aki (`A6`) |
| | Resistor **22 kΩ** (1/4 W) | 1 | Resistor bawah pembagi tegangan aki (`A6`) |
| | Kapasitor keramik/film **100 nF** | 5 | Filter noise RC pada `A0` (TPS), `A2` (O2), `A3` (ECT), `A6` (VBAT), dan `A7` (QS) |

---

## 1. Pemetaan Pin & Skema Lengkap

![Skema Wiring Lengkap Piggyback ECU Arduino Mega 2560](./wiring_lengkap.jpg)

Keterangan: **I** = input, **O** = output, **SD** = microSD SPI.

| Pin | Nama | Arah | Sinyal | Sumber / Tujuan | Proteksi / Catatan |
|---|---|---|---|---|---|
| D2 (`INT4`) | `PIN_INT0` | I (INPUT_PULLUP) | Pemicu ground injektor ECU standar | Sisi ECU (terisolasi) | Diisolasi melalui **PC817 #1** |
| D3 (`INT5`) | `PIN_INT1` | I (INPUT_PULLUP) | Pemicu koil pengapian ECU standar | Sisi ECU (terisolasi) | Diisolasi melalui **PC817 #2** |
| D4 | `PIN_FUEL_OUT` | O (aktif HIGH) | Driver low-side injektor bahan bakar (IRLZ44N) | Rangkaian injektor | Resistor gate 220 Ω, pull-down 10 kΩ ke GND, dioda 1N4007/TVS paralel injektor |
| D5 | `PIN_IGN_OUT` | O (aktif HIGH) | Driver low-side koil pengapian (IGBT ISL9V3040P3) | Primer koil | Resistor gate 330 Ω, pull-down 10 kΩ ke GND (clamp internal ~400 V) |
| D6 | `PIN_BTN_UP` | I (INPUT_PULLUP) | Tombol tuning UP | Sakelar ke GND (aktif LOW) | Debounce software 20 ms |
| D7 | `PIN_BTN_DOWN` | I (INPUT_PULLUP) | Tombol tuning DOWN | Sakelar ke GND (aktif LOW) | Debounce software 20 ms |
| D8 | `PIN_BTN_MODE` | I (INPUT_PULLUP) | Tombol MODE/SAVE | Sakelar ke GND (aktif LOW) | Tekan singkat pilih target edit; tahan 2 detik simpan ke EEPROM |
| D9 | `PIN_MODE_SWITCH` | I (INPUT_PULLUP) | Sakelar mode berkendara 22 mm stang kiri (momentary) | Sakelar ke GND | Debounce 20 ms; tekan singkat ganti mode, tahan 2 detik → `STR` |
| D53 | `PIN_SD_CS` | O | Chip select microSD | Modul microSD | Hardware SPI SS/CS |
| D51 | `PIN_SD_MOSI` | O | SPI MOSI | Modul microSD | Hardware SPI MOSI |
| D50 | `PIN_SD_MISO` | I | SPI MISO | Modul microSD | Hardware SPI MISO |
| D52 | `PIN_SD_SCK` | O | SPI SCK | Modul microSD | Hardware SPI SCK (maks. 4 MHz) |
| A0 | `PIN_TPS` | I (analog) | Sinyal TPS standar K45A (0–5 V) | Tap sinyal sensor | Resistor seri 1 kΩ + kapasitor 100 nF ke GND |
| A2 | `PIN_O2` | I (analog) | Sinyal sensor O2 narrowband K45A (0–1 V) | Tap sinyal sensor | Resistor seri 10 kΩ + kapasitor 100 nF ke GND |
| A3 | `PIN_ECT` | I (analog) | Sinyal sensor suhu cairan pendingin (ECT) K45A (0–5 V) | Tap sinyal sensor | Resistor seri 10 kΩ + kapasitor 100 nF ke GND |
| D20 | `PIN_LCD_SDA` | I/O (I2C SDA) | Data I2C untuk LCD kokpit 16x2 | Backpack PCF8574 | Kabel berpelindung (*shielded*) 4-inti |
| D21 | `PIN_LCD_SCL` | I/O (I2C SCL) | Clock I2C untuk LCD kokpit 16x2 | Backpack PCF8574 | Kabel berpelindung (*shielded*) 4-inti |
| A6 | `PIN_VBAT` | I (analog) | Pembagi tegangan aki 12 V (kontak ON) | Pembagi 100 kΩ atas / 22 kΩ bawah | Kapasitor 100 nF ke GND |
| A7 | `PIN_QS` | I (analog, ambang < 512) | Sensor quickshifter upshift DIY | Microswitch ke GND | Pull-up eksternal 10 kΩ ke 5 V + kapasitor filter noise 100 nF |

---

## 2. Catu Daya & Manajemen Ground (*Star-Ground*)

Keluhan paling umum pada proyek ECU motor adalah Arduino reset mendadak atau LCD/microSD *hang* akibat *noise* pengapian. Terapkan aturan berikut:
1. **Catu Daya 5 V:** Ambil `+12 V Kontak ON` melalui sekering 3–5 A ke **buck converter 12 V → 5 V** (minimal 2 A) untuk menyuplai pin `5V` Mega 2560, LCD 16x2, dan modul microSD. Hindari menyuplai `Vin` langsung dari 14,4 V saat beban LCD+SD aktif (regulator linear onboard mudah panas).
2. **Pemisahan Ground Daya vs Ground Sinyal (*Star-Ground*):**
   - **Ground Daya (arus besar):** Kaki **Source IRLZ44N** dan **Emitter ISL9V3040P3** ditarik dengan kabel tebal tersendiri langsung ke **negatif aki / rangka utama**.
   - **Ground Sinyal (bersih):** GND Mega 2560, kapasitor filter sensor `100 nF`, PC817 Pin 3, LCD, microSD, dan tombol disatukan dan bertemu dengan Ground Daya di **satu titik temu** (*star-ground*) dekat negatif aki.

---

## 3. Isolasi Optocoupler (PC817 #1 / PC817 #2) & Cara Identifikasi Kabel

![Identifikasi Pemicu Ground Injektor ECU & Isolasi PC817 ke Mega 2560 (D2)](./ecu_injector_pc817.jpg)

Keluaran ECU standar memiliki *noise* tinggi, pulsa cepat, dan lonjakan tegangan. Kedua pemicu dimasukkan lewat **PC817** agar Mega 2560 terisolasi secara optik.

### Cara Identifikasi Kabel Pemicu di Motor (Multimeter)
1. **Injektor (soket 2-pin di throttle body):**
   - Cabut soket injektor, kontak **ON** (mesin mati), ukur tiap pin sisi *harness* terhadap negatif aki:
   - Pin terbaca **~12 V** = `+12 V Kontak ON`.
   - Pin terbaca **~0 V** = **Pemicu ground injektor ECU** *(hubungkan ke Pin 2 PC817 #1)*.
   - *Verifikasi starter:* sambungkan `+12 V → 1,8 kΩ → LED (+) → LED (-) → pin pemicu`; saat di-starter LED akan berkedip cepat.
2. **Koil Pengapian (2 kabel primer koil):**
   - Cabut soket primer koil, kontak **ON** (mesin mati):
   - Pin terbaca **~12 V** = `+12 V Kontak ON`.
   - Pin terbaca **~0 V** = **Pemicu primer koil ECU** *(hubungkan ke Pin 2 PC817 #2)*.

### Penyambungan PC817 #1 & #2
- **PC817 #1 (Injektor → `D2`):** `+12 V Kontak ON` → `1,8 kΩ` → Pin 1 (Anoda); Pin 2 (Katoda) → pemicu injektor ECU. Pin 4 (Kolektor) → `D2` (`INPUT_PULLUP`); Pin 3 (Emitor) → `GND`.
- **PC817 #2 (Koil → `D3`):** `+12 V Kontak ON` → `1,8 kΩ` → Pin 1 (Anoda); Pin 2 (Katoda) → pemicu koil ECU. Pin 4 (Kolektor) → `D3` (`INPUT_PULLUP`); Pin 3 (Emitor) → `GND`.
- Jaga arus LED di **5–8 mA** (`1,5–2,2 kΩ` pada 12–14,4 V; jangan gunakan `330 Ω` di 12 V).
- *(Catatan MIL)* Jika lampu *Check Engine* menyala karena kabel injektor ECU diputus, pasang resistor beban dummy `100–220 Ω (2–5 W)` paralel antara `+12 V` dan pemicu injektor sisi ECU.

---

## 4. Driver Output Daya: Injektor (`D4`) & Koil Pengapian (`D5`)

![Detail Rangkaian Driver Output Injektor D4 & Koil Pengapian D5](./driver_output_detail.svg)

### Driver Injektor (`D4` → IRLZ44N)
- Gate (Pin 1) → `220 Ω` → `D4`; Gate → `10 kΩ` → `GND` (menjaga MOSFET tetap OFF saat reset).
- Drain (Pin 2) → sisi ground kumparan injektor; Source (Pin 3) → **GND Daya**.
- Pasang dioda flyback **`1N4007`** atau **TVS >= 100 V** **paralel dengan kumparan injektor** (Katoda ke `+12 V`, Anoda ke Drain). Jangan gunakan `1N5819` (40 V).
- Firmware memakai mode ***instant passthrough + tail extension***: `D4` langsung `HIGH` seketika saat `D2` turun `LOW` (0 µs *phase lag*), lalu diperpanjang tepat sebesar `t_extra` menggunakan **Hardware Timer1** (0,5 µs/tick, kebal terhadap *blocking* LCD/SD/EEPROM) dengan batas keras 30 ms untuk mencegah *hydrolock*.

### Driver Koil Pengapian (`D5` → ISL9V3040P3 IGBT)
- Gate (Pin 1) → `330 Ω` → `D5`; Gate → `10 kΩ` → `GND`.
- Collector (Pin 2) → sisi ground primer koil; Emitter (Pin 3) → **GND Daya**.
- **Jangan pasang dioda biasa paralel koil primer** karena akan memotong tegangan balik dan melemahkan percikan busi — **ISL9V3040P3** sudah memiliki clamp internal ~400 V.
- Jika memakai heatsink, wajib gunakan isolator (*mica/silpad* + *bushing*) karena tab logam belakang terhubung ke **Collector**!
- Di bawah **1500 RPM** (saat starter/idle), `D5` berjalan dalam mode ***passthrough* langsung** dari ECU standar dengan batas dwell darurat 8 ms (anti-*kickback* saat starter). Di atas 1500 RPM, dwell (~3,0 ms nominal, otomatis 3,6 ms saat aki < 11 V, maks. `period/3`) dan momen percikan dijadwalkan oleh **Hardware Timer3** (4 µs/tick), serta *spark advance* otomatis dinonaktifkan jika sensor ECT bermasalah.

---

## 5. Tap Sensor Analog (`A0–A6`), Quickshifter (`A7`) & Tombol (`D6–D9`)

![Detail Rangkaian Tap Sensor Analog A0-A6, Quickshifter A7 & Tombol D6-D9](./sensor_taps_qs_detail.svg)

### Tap Sensor Standar (dengan Filter RC)
- **TPS (`A0`, 0–5 V):** Cari kabel sinyal pada soket TPS 3-pin yang tegangannya berubah mulus dari ~0,5 V (gas tutup) ke ~4,5 V (gas penuh) saat kontak ON. Hubungkan: sinyal TPS → `1 kΩ` → `A0`; `A0` → `100 nF` → `GND`.
- **O2 Narrowband (`A2`, 0–1 V):** Sinyal O2 → `10 kΩ` → `A2`; `A2` → `100 nF` → `GND`. (`< 0,45 V` = Lean `L`, `> 0,60 V` = Rich `R`, antaranya = Stoikiometri `S`).
- **ECT (`A3`, 0–5 V):** Sinyal ECT → `10 kΩ` → `A3`; `A3` → `100 nF` → `GND`. Firmware mendeteksi *open/short* sensor sebagai fault (`!` di LCD & bit 0 di log).
- **Aki / VBAT (`A6`):** `+12 V Kontak ON` → `100 kΩ` → `A6`; `A6` → `22 kΩ` → `GND`; `A6` → `100 nF` → `GND`. Faktor pembagi = `(100 + 22) / 22 = 5,545` (12,0 V → ~2,16 V pada `A6`).

### Sensor Quickshifter Upshift DIY (`A7`)
- Microswitch 2-kabel ke `GND`; pull-up eksternal `10 kΩ` dari `A7` ke `+5 V`; kapasitor `100 nF` dari `A7` ke `GND`.
- Memicu cut pengapian (`D5` ditahan `LOW` selama `qsCutMs`) bila `ADC < 512` stabil 20 ms, `qsArmed == true`, `RPM > 3500`, `TPS > 15%`, dan mode ≠ `ECO`. Setelah cut, lockout 350 ms dan sakelar wajib dilepas (`> 512`) sebelum aktif lagi.

### Tombol Tuning (`D6–D8`) & Sakelar Mode Stang 22 mm (`D9`)
- Keempat sakelar bertipe *momentary* 2-kabel ke `GND` (aktif `LOW`, menggunakan `INPUT_PULLUP` internal dan debounce software 20 ms):
  - `D6` (`UP`) / `D7` (`DOWN`): ubah nilai saat Edit Mode.
  - `D8` (`MODE/SAVE`): tekan singkat pilih target edit (`>FUEL` → `>SPARK` → `>QSCUT` → normal); tahan ≥ 2 detik simpan ke EEPROM.
  - `D9` (stang kiri): tekan singkat ganti mode (`ECO → STR → SPT → RCE`); tahan ≥ 2 detik langsung kembali ke `STR` *(hanya saat TPS < 10% atau RPM < 2500)*.

---

## 6. Modul Kartu microSD (SPI: `D50–D53`) & LCD Kokpit I2C (`D20–D21`)

### Modul microSD (Hardware SPI, maks. 4 MHz)
- `CS → D53`, `MOSI → D51`, `MISO → D50`, `SCK → D52`, `VCC → 5V`, `GND → GND`.
- **`rpm_map.csv`:** dibaca saat boot (4 mode terpisah, format `mode,rpm,fuel_scale,spark_scale`, maks. 16 titik RPM menaik per mode, skala `0..100%`). Otomatis dibuatkan template jika belum ada; dapat dimuat ulang lewat CLI `RELOAD`.
- **`piggyback.csv`:** log 10 Hz (*flush* tiap 2 detik) dengan 13 kolom: `ms,mode,rpm,tps,o2_v,ect_v,vbatt,fuel_pct,spark_deg,qs_active,inj_in_us,inj_out_us,fault`.

### LCD Kokpit 16x2 I2C (PCF8574)
- Alamat `0x27` (atau `0x3F`), `SDA → D20`, `SCL → D21`, kabel *shielded* 4-inti, konektor IP67.
- Diperbarui ~5 Hz tanpa `clear()` agar bebas kedip.

---

## 7. Checklist Uji Meja (*Bench Test*) & Pemasangan Awal

Sebelum menyalakan mesin, verifikasi urutan berikut:
1. **Cek daya & reset:** Nyalakan 5 V (tanpa menghubungkan injektor/koil dulu). Pastikan tegangan `5V` stabil (4,9–5,1 V), LCD menyala, dan pin `D4` serta `D5` terbaca **0 V (`LOW`)**.
2. **Cek input optocoupler:** Ukur `D2` dan `D3` — keduanya harus terbaca **~5 V (`HIGH`)** saat tidak ada sinyal masuk.
3. **Cek Serial CLI (`115200 baud`):** Kirim `DUMP` dan pastikan:
   - `rpmMap` menunjukkan `[SD]` (jika kartu microSD terpasang).
   - `sdLog=ON` dan `rows=` terus bertambah ~10 baris/detik.
   - `Vbat` sesuai tegangan aki aktual.
4. **Cek TPS & Tombol:** Putar grip gas (kontak ON, mesin mati) — pastikan nilai `T` di LCD bergerak mulus dari `0%` ke `100%`. Uji `D9` (ganti mode), `D8/D6/D7` (edit & simpan), dan tekan microswitch quickshifter.
5. **Uji starter aman:** Sambungkan driver `D4`/`D5`, pastikan mode di **`ECO`** (`0%` fuel), lalu starter sebentar dan pantau RPM di LCD/CLI serta cek suhu IRLZ44N dan ISL9V3040P3 tidak panas berlebih.

---

## 8. Troubleshooting Cepat

| Gejala | Kemungkinan Penyebab | Solusi |
|---|---|---|
| LCD menyala tapi kotak kosong / gelap | Kontras PCF8574 belum disetel atau alamat I2C bukan `0x27` | Putar trimpot biru di belakang PCF8574; cek alamat `0x3F` di `config.h` |
| `sdLog=OFF` di CLI `DUMP` | Kartu bukan FAT32, pin SPI tertukar, atau suplai 5 V drop | Format kartu FAT32, cek `D50–D53`, pastikan buck converter cukup arus |
| `RPM` selalu `0` saat starter | Polaritas PC817 #2 terbalik atau resistor LED terlalu besar | Cek Pin 1–2 PC817 #2, pastikan resistor `1,8 kΩ`, cek denyut `LOW` di `D3` |
| Lampu MIL / Check Engine menyala | ECU mendeteksi beban injektor terputus | Pasang resistor dummy `100–220 Ω (2–5 W)` paralel di sisi ECU injektor |
| Mega 2560 sering reset saat gas dibuka | *Noise* pengapian masuk ke ground sinyal / kabel LCD terlalu dekat koil | Pisahkan **GND Daya** dan **GND Sinyal** (*star-ground*), jauhkan kabel koil dari Mega 2560 |

---

## 9. Anggaran Memori (ATmega2560)
- **8 KB SRAM, 256 KB flash, 4 KB EEPROM.**
- RAM terpakai ~1,7 KB (~21% dari 8 KB, termasuk 4 tabel map RPM di RAM).
- Flash terpakai ~24 KB (~9% dari 256 KB).
- Dikompilasi dengan `-Os -ffunction-sections -fdata-sections -Wl,--gc-sections`; tanpa alokasi memori dinamis.
