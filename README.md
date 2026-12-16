# APRS TX untuk Raspberry Pi Zero 2 W + Pluto+ SDR

Skrip Python ringan berbasis CLI (tanpa GUI / GNU Radio) untuk memancarkan paket **APRS (AFSK 1200 baud, AX.25, NBFM)** pada **144,390 MHz** (APRS Indonesia / IARU Region 3) menggunakan **Raspberry Pi Zero 2 W (ARM64, RAM 512 MB)** dan **Pluto+ SDR (AD9363/AD9361)** via USB OTG (`ip:192.168.2.1`).

## Fitur Utama

- **Ringan untuk Pi Zero 2 W:** Audio AFSK 48 kHz (40 sampel/bit) → *polyphase upsampling* 12× ke **576 kSPS** (memenuhi batas minimum `pyadi-iio` ≥ 521 kSPS, hanya ~4–6 MB RAM).
- **Protokol AX.25 UI penuh:** Alamat 7-byte + SSID + *digipeater path* (`WIDE1-1,WIDE2-1`), Control `0x03`, PID `0xF0`, format posisi APRS `!DDMM.mmN/DDDMM.mmE>Komentar`, FCS CRC-16/X.25 (`0x8408`), *LSB-first bit-stuffing*, *preamble/postamble* `0x7E`, dan NRZI kontinu-fasa + pre-emphasis opsional.
- **Anti-swap Pluto+ 2R2T (`ad9361`):** Koneksi persisten dan pengisian kanal ganda `[iq, iq]` (dengan `TX2` di-mute `-89.75 dB`) untuk mencegah bug tukar kanal TX1↔TX2 pada mode 2R2T.
- **Pengaman LNA TX eksternal:** Default `--gain -25 dB` dan proteksi lunak untuk menolak gain `> -10 dB` kecuali flag `--allow-high-gain` diberikan.
- **Mode uji bawaan:** `--dry-run --wav` untuk verifikasi decode offline (Direwolf) dan `--test-tone 3` untuk uji nada FM 1 kHz di HT.

## Peringatan RF Wajib

```text
[Pi Zero 2 W] --(USB OTG / 192.168.2.1)--> [Pluto+ SDR (TX1)]
     --> [BPF 144 MHz opsional] --> [LNA TX Eksternal]
     --> [LPF VHF <=155 MHz / BPF 144-148 MHz (WAJIB)] --> [Antena 2m / Dummy Load 50Ω]
```

- **WAJIB pasang LPF VHF / BPF 144 MHz:** Pada 144 MHz, keluaran AD9363 menyerupai gelombang persegi dengan harmonisa ke-3 kuat di **433,170 MHz** dan ke-5 di **721,950 MHz**.
- **Mulai dari gain rendah (`-30` s/d `-25 dB`)** saat memakai LNA TX eksternal agar tidak saturasi atau merusak input LNA.
- Selalu gunakan **dummy load 50 Ω** saat pengujian meja dan gunakan Callsign amatir resmi (IAR/ORARI) saat memancar *over-the-air*.

## Instalasi di Raspberry Pi OS Lite (ARM64)

```bash
sudo apt update
sudo apt install -y \
  libiio0 libiio-utils libad9361-0 \
  python3-libiio python3-numpy python3-scipy \
  python3-venv python3-pip

python3 -m venv --system-site-packages ~/aprs-venv
source ~/aprs-venv/bin/activate
pip install --no-deps pyadi-iio
```

## Cek / Unlock Frekuensi Pluto+ (144 MHz)

```bash
iio_attr -u ip:192.168.2.1 -c ad9361-phy altvoltage1 frequency_available
```

Jika batas bawah masih `325000000`, lakukan *unlock* via SSH (`ssh root@192.168.2.1`, password default `analog`):

```bash
fw_setenv attr_name compatible
fw_setenv attr_val ad9361
fw_setenv compatible ad9361
fw_setenv mode 2r2t
reboot
```

## Penggunaan

```bash
source ~/aprs-venv/bin/activate

# 1. Uji offline tanpa RF (simpan ke WAV untuk cek via Direwolf)
python3 aprs_pluto_tx.py --dry-run --wav test_aprs.wav

# 2. Uji nada FM 1 kHz selama 3 detik di 144.390 MHz
python3 aprs_pluto_tx.py --freq 144390000 --gain -25 --test-tone 3

# 3. Beacon APRS tiap 10 detik sekali (default)
python3 aprs_pluto_tx.py \
  --callsign YD0XXX --ssid 9 \
  --lat -6.2088 --lon 106.8456 \
  --comment "Pluto+ SDR PiZero2W APRS" \
  --gain -25

# 4. Kirim 1 paket saja (--interval 0) atau interval 3 menit (--interval 180)
python3 aprs_pluto_tx.py --callsign YD0XXX --ssid 9 --gain -20 --interval 180 --count 0
```
