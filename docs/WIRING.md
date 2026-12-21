# Panduan Pengkabelan - Piggyback ECU Arduino Mega 2560 (ATmega2560)
Target: Honda CBR150R K45A (1 silinder, 4-tak PGM-FI, sistem kelistrikan 12 V,
koil pengapian induktif, injektor impedansi tinggi).
Seluruh jalur ground (sisi ECU, sensor, modul SD, LCD) dijadikan satu dengan
negatif aki melalui sekering utama.

## Kebutuhan Perangkat Keras

### Ringkasan Sistem & Batas Operasi
- **Target MCU:** Arduino Mega 2560 (ATmega2560, logika 5 V, 16 MHz).
- **Kendaraan:** Honda CBR150R K45A (1 silinder, 4-tak PGM-FI, sistem 12 V,
  koil pengapian induktif, injektor impedansi tinggi).
- **Mode berkendara:** ECO (bahan bakar 0%, pengapian -2°, QS nonaktif),
  STREET (+6%, 0°), SPORT (+10%, +1°), RACE (+13%, +2°); pemotongan
  quickshifter aktif pada STREET/SPORT/RACE; tiap mode memiliki kurva map RPM
  sendiri (`rpm_map.csv`).
- **Batas pengaman keras (hard clamp):** bahan bakar 0..100 %, pengapian
  -4..+3°, `qsCutMs` 40..100 ms.
- **Kunci keamanan ganti mode:** hanya diizinkan saat TPS < 10% atau RPM < 2500.
- Tanpa auto-blipper dan tanpa aktuator throttle.

### Daftar Komponen (BOM)

| Kategori | Komponen | Jumlah | Fungsi / Keterangan |
|---|---|---|---|
| **Kontroler & Daya** | Arduino Mega 2560 (ATmega2560, 5 V, 16 MHz) | 1 | Unit pengendali utama piggyback ECU |
| | Buck converter / regulator 12 V → 5 V (otomotif) + sekering utama | 1 | Catu daya stabil Mega 2560, LCD, dan modul microSD dari aki 12–14,4 V |
| **Isolasi Input ECU** | Optocoupler **PC817** | 2 | Isolasi pemicu injektor (`D2` / PC817 #1) & pemicu koil (`D3` / PC817 #2) |
| | Resistor **1,8 kΩ** (1/4 W, rentang 1,5–2,2 kΩ) | 2 | Pembatas arus LED PC817 (~6–7 mA pada 12–14,4 V) |
| | Resistor beban dummy **100–220 Ω** (2–5 W) *(opsional)* | 1 | Mencegah lampu MIL/Check Engine jika ECU mendeteksi open-circuit injektor |
| **Driver Output** | MOSFET N-Channel logic-level **IRLZ44N** | 1 | Driver low-side injektor bahan bakar (`D4`) |
| | IGBT pengapian otomotif **ISL9V3040P3** | 1 | Driver low-side primer koil pengapian (`D5`, clamp internal ~400 V) |
| | Resistor gate **220 Ω** (1/4 W) | 1 | Resistor seri gate MOSFET IRLZ44N (`D4`) |
| | Resistor gate **330 Ω** (1/4 W) | 1 | Resistor seri gate IGBT ISL9V3040P3 (`D5`) |
| | Resistor pull-down **10 kΩ** (1/4 W) | 2 | Pull-down gate ke GND untuk IRLZ44N & ISL9V3040P3 (aman saat reset) |
| | Dioda flyback **1N4007** atau **TVS >= 100 V** | 1 | Clamp tegangan induktif paralel kumparan injektor (jangan pakai 1N5819 40 V) |
| **Penyimpanan** | Modul Kartu **microSD** (SPI 5 V + level shifter onboard) | 1 | Pembaca `rpm_map.csv` & logger `piggyback.csv` (hardware SPI `D50–D53`, maks. 4 MHz) |
| | Kartu **microSD** (format FAT32) | 1 | Media penyimpanan map RPM & log berkendara |
| **Kokpit & Kontrol** | LCD Karakter **16x2 I2C** (backpack **PCF8574**, alamat `0x27`/`0x3F`) | 1 | Tampilan kokpit (`D20` SDA, `D21` SCL) + kabel *shielded* 4-inti & konektor IP67 |
| | Sakelar stang kiri **22 mm momentary** (2-kabel ke GND) | 1 | Sakelar ganti mode berkendara (`D9`) |
| | Tombol tekan **momentary** (push button) | 3 | Tombol tuning `UP` (`D6`), `DOWN` (`D7`), `MODE/SAVE` (`D8`) |
| | Microswitch **quickshifter upshift** (2-kabel ke GND) | 1 | Sensor pemicu quickshifter DIY (`A7`) |
| **Filter & Pembagi Sensor** | Resistor **1 kΩ** (1/4 W) | 1 | Resistor seri proteksi tap sensor TPS (`A0`) |
| | Resistor **10 kΩ** (1/4 W) | 3 | Seri tap O2 (`A2`), seri tap ECT (`A3`), dan pull-up eksternal quickshifter (`A7`) |
| | Resistor **100 kΩ** (1/4 W) | 1 | Resistor atas pembagi tegangan aki (`A6`) |
| | Resistor **22 kΩ** (1/4 W) | 1 | Resistor bawah pembagi tegangan aki (`A6`) |
| | Kapasitor keramik/film **100 nF** | 5 | Filter noise RC pada `A0` (TPS), `A2` (O2), `A3` (ECT), `A6` (VBAT), dan `A7` (QS) |

## 1. Pemetaan Pin

![Skema Wiring Lengkap Piggyback ECU Arduino Mega 2560](./wiring_lengkap.jpg)

> **Catatan pemasangan dioda pada driver output:**
> - **Injektor (`D4` / IRLZ44N):** pasang dioda `1N4007` (atau TVS >= 100 V) **paralel dengan kumparan injektor** (katoda ke `+12 V`, anoda ke kaki *Drain* MOSFET), bukan ke GND.
> - **Koil pengapian (`D5` / ISL9V3040P3):** jangan pasang dioda biasa paralel koil primer karena dapat melemahkan percikan busi; **ISL9V3040P3** sudah memiliki clamp internal ~400 V.

Keterangan: **I** = input, **O** = output, **SD** = microSD SPI.

| Pin | Nama | Arah | Sinyal | Sumber / Tujuan | Proteksi / Catatan |
|---|---|---|---|---|---|
| D2 (`INT4`) | `PIN_INT0` | I (INPUT_PULLUP) | Pemicu ground injektor ECU standar | Sisi ECU (terisolasi) | Diisolasi melalui **PC817 #1** |
| D3 (`INT5`) | `PIN_INT1` | I (INPUT_PULLUP) | Pemicu koil pengapian ECU standar | Sisi ECU (terisolasi) | Diisolasi melalui **PC817 #2** |
| D4 | `PIN_FUEL_OUT` | O (aktif HIGH) | Driver low-side injektor bahan bakar (IRLZ44N) | Rangkaian injektor | Resistor gate 220 ohm, pull-down gate 10 kohm ke GND, clamp flyback 1N4007/TVS paralel injektor |
| D5 | `PIN_IGN_OUT` | O (aktif HIGH) | Driver low-side koil pengapian (IGBT ISL9V3040P3) | Primer koil | Resistor gate 330 ohm, pull-down gate 10 kohm ke GND |
| D6 | `PIN_BTN_UP` | I (INPUT_PULLUP) | Tombol tuning UP | Sakelar ke GND (aktif LOW) | Debounce software 20 ms |
| D7 | `PIN_BTN_DOWN` | I (INPUT_PULLUP) | Tombol tuning DOWN | Sakelar ke GND (aktif LOW) | Debounce software 20 ms |
| D8 | `PIN_BTN_MODE` | I (INPUT_PULLUP) | Tombol MODE/SAVE | Sakelar ke GND (aktif LOW) | Tekan singkat ganti parameter edit; tahan 2 detik simpan ke EEPROM |
| D9 | `PIN_MODE_SWITCH` | I (INPUT_PULLUP) | Sakelar mode berkendara 22 mm stang kiri (momentary) | Sakelar ke GND | Debounce (20 ms); tekan singkat ganti mode, tahan 2 detik -> STREET |
| D53 | `PIN_SD_CS` | O | Chip select microSD | Modul microSD | Hardware SPI SS/CS |
| D51 | `PIN_SD_MOSI` | O | SPI MOSI | Modul microSD | Hardware SPI MOSI |
| D50 | `PIN_SD_MISO` | I | SPI MISO | Modul microSD | Hardware SPI MISO |
| D52 | `PIN_SD_SCK` | O | SPI SCK | Modul microSD | Hardware SPI SCK (maks. 4 MHz untuk kartu ini) |
| A0 | `PIN_TPS` | I (analog) | Sinyal TPS standar K45A (0-5 V) | Tap sinyal sensor | Resistor seri 1 kohm + kapasitor 100 nF ke GND |
| A2 | `PIN_O2` | I (analog) | Sinyal sensor O2 narrowband standar K45A (0-1 V) | Tap sinyal sensor | Resistor seri 10 kohm + kapasitor 100 nF ke GND |
| A3 | `PIN_ECT` | I (analog) | Sinyal sensor suhu cairan pendingin (ECT) K45A (0-5 V) | Tap sinyal sensor | Resistor seri 10 kohm + kapasitor 100 nF ke GND |
| D20 | `PIN_LCD_SDA` | I/O (I2C SDA) | Data I2C untuk LCD kokpit 16x2 | Backpack PCF8574 | Kabel berpelindung (shielded) 4-inti |
| D21 | `PIN_LCD_SCL` | I/O (I2C SCL) | Clock I2C untuk LCD kokpit 16x2 | Backpack PCF8574 | Kabel berpelindung (shielded) 4-inti |
| A6 | `PIN_VBAT` | I (analog) | Pembagi tegangan aki 12 V (kontak ON) | Pembagi 100 kohm atas / 22 kohm bawah | Kapasitor 100 nF ke GND |
| A7 | `PIN_QS` | I (analog, ambang < 512) | Sensor quickshifter upshift DIY | Microswitch ke GND | Pull-up eksternal 10 kohm ke 5 V + kapasitor filter noise 100 nF |

## 2. Isolasi Optocoupler (PC817 #1 / PC817 #2)

![Identifikasi Pemicu Ground Injektor ECU & Isolasi PC817 ke Mega 2560 (D2)](./ecu_injector_pc817.jpg)

Keluaran ECU standar memiliki noise tinggi, pulsa cepat, dan tegangan lonjakan
yang berbahaya bagi mikrokontroler. Sinyal dimasukkan melalui optocoupler PC817
agar Mega 2560 hanya melihat sisi fototransistor yang terisolasi.

### PC817 #1 - Pemicu injektor bahan bakar (D2)
- Sisi ECU: suplai 12 V kontak ON -> resistor 1,8 kohm -> anoda LED PC817 #1;
  katoda LED PC817 #1 -> jalur pemicu low-side injektor ECU standar.
- Kolektor PC817 #1 -> D2 (`INPUT_PULLUP`), emitor -> GND (terbaca LOW saat
  ECU standar mengaktifkan injektor).

### PC817 #2 - Pemicu koil pengapian (D3)
- Sisi ECU: suplai 12 V kontak ON -> resistor 1,8 kohm -> anoda LED PC817 #2;
  katoda LED PC817 #2 -> jalur pemicu koil pengapian ECU standar.
- Kolektor PC817 #2 -> D3 (`INPUT_PULLUP`), emitor -> GND.

Jaga arus LED di kisaran 5-8 mA (1,5 kohm - 2,2 kohm pada 12-14,4 V; jangan
gunakan 330 ohm pada 12 V karena arusnya melebihi 35 mA).

## 3. Driver Injektor Bahan Bakar (D4)
Injektor impedansi tinggi dikendalikan melalui sisi ground (aktif HIGH pada D4).
- Gate IRLZ44N -> 220 ohm -> D4; gate -> 10 kohm -> GND (pull-down memastikan
  MOSFET tetap OFF saat mikrokontroler reset).
- Pasang clamp flyback (1N4007 atau TVS dua arah dengan rating >= 100 V)
  paralel dengan kumparan injektor (jangan gunakan 1N5819 yang hanya 40 V).
- Firmware menskalakan `fuelPct` mode aktif mengikuti RPM langsung (0% pada
  <=2000 RPM hingga 100% pada >=10000 RPM) dan menghitung durasi pulsa D4:
  `t_cmd = t_in * (10000 + fuelPct * scalePct) / 10000` (mode ECO 0% atau saat
  idle meneruskan lebar pulsa standar tanpa perubahan).

## 4. Driver Koil Pengapian (D5)
- Gate IGBT ISL9V3040P3 -> 330 ohm -> D5; gate -> 10 kohm -> GND (pull-down
  memastikan koil tetap OFF saat reset; D5 aktif HIGH untuk mengisi koil,
  transisi HIGH-ke-LOW memicu percikan busi).
- Firmware menjadwalkan waktu dwell induktif yang aman (~3,0 ms nominal,
  dibatasi maks. `period/3` pada RPM tinggi) yang berakhir tepat pada waktu
  pengapian terhitung, dengan `sparkOffset` mode diskalakan halus mengikuti
  RPM langsung (0% pada <=2000 RPM, 100% pada 10000 RPM, turun ke 50% pada
  >=11000 RPM).
- ISL9V3040P3 sudah memiliki clamp internal kolektor-emitor ~400 V.

## 5. Sakelar Mode Berkendara 22 mm Stang Kiri (D9)
Sakelar 2-kabel ke GND (pin 1 -> GND, pin 2 -> D9). Firmware mensyaratkan
kondisi LOW stabil (debounce 20 ms) sebelum dianggap ditekan.

## 6. Tombol Tuning (D6 UP, D7 DOWN, D8 MODE/SAVE)
Setiap tombol menggunakan pull-up 10 kohm ke 5 V (atau `INPUT_PULLUP` internal)
dengan kaki lainnya ke GND (momentary, ditekan = GND). Firmware melakukan
debounce secara software.

## 7. Modul Kartu microSD (SPI: CS=D53, MOSI=D51, MISO=D50, SCK=D52)
- CS modul -> D53 (aktif LOW).
- Bus SPI dibatasi maksimal 4 MHz agar akses FAT32 stabil (firmware menggunakan
  `SD_SCK_MHZ(4)`).
- Logger membuka `piggyback.csv` dalam mode append, menulis header CSV otomatis
  jika file baru, mencatat 1 baris tiap 100 ms, dan memanggil `flush()` tiap
  2000 ms.
- **Tabel skala RPM per mode (`rpm_map.csv`)**: saat boot, firmware membaca file
  `rpm_map.csv` di root kartu microSD dengan format
  `mode,rpm,fuel_scale,spark_scale` (`ECO`, `STR`, `SPT`, `RCE`; masing-masing
  hingga 16 titik RPM menaik, skala `0..100%`). Tiap mode berkendara memiliki
  kurva map sendiri. Jika file belum ada, firmware otomatis membuatkan template
  4-mode default; jika salah satu mode tidak ada/tidak valid, hanya mode
  tersebut yang aman kembali ke map default bawaan. File dapat dimuat ulang
  tanpa reboot lewat perintah Serial CLI `RELOAD` (saat RPM/TPS rendah).

## 8. Tap Pembagi Tegangan Sensor
### TPS (A0) - 0-5 V
Sinyal TPS K45A -> 1 kohm -> A0; A0 -> 100 nF -> GND. Rentang 0 V (gas tertutup)
hingga 5 V (gas penuh).

### O2 Narrowband (A2) - 0-1 V
Sinyal sensor O2 -> 10 kohm -> A2; A2 -> 100 nF -> GND.
< 0,45 V = kering/lean (L), > 0,60 V = basah/rich (R), di antaranya = ideal/stoikiometri (S).

### ECT (A3) - 0-5 V
Sinyal sensor ECT -> 10 kohm -> A3; A3 -> 100 nF -> GND.

### Aki / Battery (A6) - Pembagi Tegangan
Aki 12 V (kontak ON) -> 100 kohm -> A6; A6 -> 22 kohm -> GND; A6 -> 100 nF -> GND.
Firmware mengonversi nilai ADC menggunakan faktor pembagi:
(100 kohm + 22 kohm) / 22 kohm = 5,545.

## 9. Sensor Quickshifter Upshift DIY (A7)
Microswitch 2-kabel ke GND; pull-up eksternal 10 kohm dari A7 ke 5 V;
kapasitor 100 nF dari A7 ke GND.
Firmware menganggap sensor aktif saat nilai ADC < 512.
Pemotongan pengapian hanya terjadi bila sakelar stabil (debounce 20 ms),
`qsArmed == true`, RPM > 3500, TPS > 15%, dan mode aktif bukan ECO.
Setelah jendela cut (`qsCutMs`), diberlakukan lockout pasca-perpindahan 350 ms
dan sakelar harus dilepas (> 512) sebelum aktif kembali.

## 10. LCD Kokpit 16x2 I2C (PCF8574)
LCD karakter 16x2 dengan backpack PCF8574; alamat I2C 0x27 (atau 0x3F).
SDA -> D20, SCL -> D21 (hardware I2C). Gunakan kabel berpelindung (shielded)
4-inti (VCC/GND, SDA, SCL, GND) dan konektor tahan air IP67.
LCD diperbarui pada ~5 Hz dengan menimpa baris menggunakan `setCursor()` dan
spasi pengisi (tidak pernah memanggil `clear()` di dalam `loop()` agar bebas kedip).

## 11. Anggaran Memori (ATmega2560)
8 KB SRAM, 256 KB flash, 4 KB EEPROM.
- RAM: ~1,4 KB terpakai (~17% dari 8 KB).
- Flash: ~23,0 KB terpakai (~9% dari 256 KB).
Dikompilasi dengan `-Os -ffunction-sections -fdata-sections -Wl,--gc-sections`;
tanpa alokasi memori dinamis.
