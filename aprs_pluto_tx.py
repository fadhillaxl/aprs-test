#!/usr/bin/env python3
"""
APRS TX (AFSK 1200 baud, AX.25, NBFM) untuk Raspberry Pi Zero 2 W + Pluto+ SDR
===============================================================================
Pendekatan ringan berbasis CLI/Python (tanpa GUI / GNU Radio) menggunakan:
  - pyadi-iio (libiio)
  - NumPy & SciPy

Contoh penggunaan:
  1. Uji offline (simpan audio AFSK ke WAV tanpa TX RF):
     python3 aprs_pluto_tx.py --dry-run --wav test_aprs.wav

  2. Kirim 1 paket APRS (TX gain aman awal -30 dB untuk LNA eksternal):
     python3 aprs_pluto_tx.py --callsign YD0XXX --ssid 9 --lat -6.2088 --lon 106.8456 \
         --comment "Pluto+ SDR APRS Test" --gain -30

  3. Beacon berkala setiap 180 detik (maksimal 5 paket):
     python3 aprs_pluto_tx.py --gain -25 --interval 180 --count 5

PERINGATAN RF:
  - WAJIB pasang Band-Pass Filter (BPF 144 MHz) / Low-Pass Filter (LPF VHF)
    dan antena 2m / dummy load 50 Ohm sebelum TX!
  - Mulai dari TX gain rendah (-30 dB) saat memakai LNA TX eksternal.
"""

import argparse
import math
import struct
import sys
import time
import wave
from typing import List, Tuple

# =============================================================================
# KONFIGURASI DEFAULT (Silakan ubah sesuai stasiun Anda)
# =============================================================================
DEFAULT_CALLSIGN = "YD0XXX"       # Ganti dengan Callsign ORARI/Amatir Anda
DEFAULT_SSID = 9                  # 0=Fixed, 7=HT, 9=Mobile, 10=IGate, 11=Balon
DEFAULT_DEST = "APZ001"           # Destination TOCALL eksperimental APRS
DEFAULT_DIGI_PATH = "WIDE1-1,WIDE2-1"

DEFAULT_LATITUDE = -6.2088        # Derajat desimal (+ Utara/N, - Selatan/S)
DEFAULT_LONGITUDE = 106.8456      # Derajat desimal (+ Timur/E, - Barat/W)
DEFAULT_SYMBOL_TABLE = "/"        # "/" = Primary table, "\\" = Alternate table
DEFAULT_SYMBOL_CODE = ">"         # ">" = Mobil, "-" = Rumah/QTH, "[" = Jogger, "n" = Node
DEFAULT_COMMENT = "Pluto+ SDR PiZero2W APRS"

# Parameter RF & Pluto+ SDR
DEFAULT_PLUTO_URI = "ip:192.168.2.1"
DEFAULT_TX_FREQ_HZ = 144_390_000  # 144.390 MHz (APRS Indonesia / IARU Region 3)
DEFAULT_TX_GAIN_DB = -25.0        # Gain awal AMAN untuk LNA TX eksternal (-89.75 s/d 0 dB)
DEFAULT_INTERVAL_SEC = 10.0       # Interval TX default: 10 detik sekali (0 = kirim sekali)
DEFAULT_COUNT = 0                 # 0 = terus-menerus hingga Ctrl+C

# Parameter DSP / Modulasi (Ringan untuk CPU Pi Zero 2 W)
AUDIO_SAMPLE_RATE = 48_000        # 48 kHz -> tepat 40 sampel per bit pada 1200 baud
UPSAMPLE_FACTOR = 12              # 48 kHz * 12 = 576 kHz (di atas batas min 521 kHz pyadi-iio)
SDR_SAMPLE_RATE = AUDIO_SAMPLE_RATE * UPSAMPLE_FACTOR  # 576_000 Hz
TX_RF_BANDWIDTH_HZ = 200_000      # 200 kHz (batas minimum filter analog RF AD936x)

BAUD_RATE = 1200
MARK_FREQ_HZ = 1200.0             # Bell 202 Mark
SPACE_FREQ_HZ = 2200.0            # Bell 202 Space
MAX_FM_DEV_HZ = 3000.0            # Deviasi puncak NBFM 3.0 kHz (optimal APRS 2m)

PREAMBLE_FLAGS = 50               # 50 flag 0x7E (~333 ms TXDELAY untuk lock squelch/PLL)
POSTAMBLE_FLAGS = 12              # 12 flag 0x7E (~80 ms TXTAIL)
ENABLE_PREEMPHASIS = True         # +3.3 dB twist (membantu decode di radio HT FM)

DAC_SCALE = float(2**14)          # 16384 (-6 dBFS): skala standar yang disarankan pyadi-iio
TX_CHUNK_SIZE = 32_768            # ~56.9 ms/chunk @ 576 kSPS (hemat RAM & hindari limit DMA)


# =============================================================================
# BAGIAN 1: ENCODER PROTOKOL AX.25 & FORMAT PAYLOAD APRS (Pure Python)
# =============================================================================

def format_aprs_lat(lat_deg: float) -> str:
    """Konversi lintang desimal ke format APRS DDMM.mmN/S."""
    if not (-90.0 <= lat_deg <= 90.0):
        raise ValueError(f"Latitude di luar rentang [-90, 90]: {lat_deg}")
    hemi = "N" if lat_deg >= 0 else "S"
    val = abs(lat_deg)
    deg = int(val)
    minutes = round((val - deg) * 60.0, 2)
    if minutes >= 60.0:
        deg += 1
        minutes = 0.0
    return f"{deg:02d}{minutes:05.2f}{hemi}"


def format_aprs_lon(lon_deg: float) -> str:
    """Konversi bujur desimal ke format APRS DDDMM.mmE/W."""
    if not (-180.0 <= lon_deg <= 180.0):
        raise ValueError(f"Longitude di luar rentang [-180, 180]: {lon_deg}")
    hemi = "E" if lon_deg >= 0 else "W"
    val = abs(lon_deg)
    deg = int(val)
    minutes = round((val - deg) * 60.0, 2)
    if minutes >= 60.0:
        deg += 1
        minutes = 0.0
    return f"{deg:03d}{minutes:05.2f}{hemi}"


def build_aprs_position_info(
    lat: float,
    lon: float,
    symbol_table: str = "/",
    symbol_code: str = ">",
    comment: str = "",
) -> bytes:
    """Membuat Information Field APRS (Uncompressed Position Report tanpa timestamp)."""
    if len(symbol_table) != 1 or symbol_table not in ("/", "\\"):
        raise ValueError("symbol_table harus '/' (primary) atau '\\' (alternate)")
    if len(symbol_code) != 1:
        raise ValueError("symbol_code harus tepat 1 karakter ASCII")

    lat_str = format_aprs_lat(lat)
    lon_str = format_aprs_lon(lon)
    # '!' = Position without timestamp (no APRS messaging)
    payload = f"!{lat_str}{symbol_table}{lon_str}{symbol_code}{comment}"
    return payload.encode("ascii", errors="replace")


def parse_callsign_ssid(text: str) -> Tuple[str, int]:
    """Memisahkan string 'WIDE1-1' atau 'YD0XXX-9' menjadi (callsign, ssid)."""
    parts = text.strip().upper().split("-")
    call = parts[0]
    ssid = int(parts[1]) if len(parts) > 1 else 0
    if not (1 <= len(call) <= 6):
        raise ValueError(f"Callsign harus 1-6 karakter: '{call}'")
    if not (0 <= ssid <= 15):
        raise ValueError(f"SSID harus 0-15: {ssid}")
    return call, ssid


def encode_ax25_address(
    callsign: str,
    ssid: int = 0,
    is_last: bool = False,
    c_bit: bool = False,
) -> bytes:
    """Encode satu alamat AX.25 (7 byte): 6 byte callsign << 1 + 1 byte SSID."""
    call = callsign.upper().ljust(6)[:6]
    addr = bytearray((ord(ch) << 1) & 0xFE for ch in call)
    # Bit 7: C/H bit | Bit 6-5: 11 (reserved) | Bit 4-1: SSID | Bit 0: extension (1=last)
    ssid_byte = 0x60 | ((ssid & 0x0F) << 1)
    if c_bit:
        ssid_byte |= 0x80
    if is_last:
        ssid_byte |= 0x01
    addr.append(ssid_byte)
    return bytes(addr)


def crc16_x25(data: bytes) -> int:
    """Hitung FCS CRC-16-CCITT (X.25 / HDLC, polinomial reflected 0x8408)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc ^ 0xFFFF


def build_ax25_ui_frame(
    src_call: str,
    src_ssid: int,
    dest_call: str,
    digi_path: List[Tuple[str, int]],
    info: bytes,
) -> bytes:
    """Merakit frame AX.25 UI lengkap (Address + Control 0x03 + PID 0xF0 + Info + FCS)."""
    frame = bytearray()
    has_digis = len(digi_path) > 0

    # 1. Destination (C-bit = 1 untuk UI command frame AX.25 v2.0)
    frame.extend(encode_ax25_address(dest_call, 0, is_last=False, c_bit=True))

    # 2. Source
    frame.extend(encode_ax25_address(src_call, src_ssid, is_last=(not has_digis), c_bit=False))

    # 3. Digipeater path (opsional, misal WIDE1-1, WIDE2-1)
    for idx, (d_call, d_ssid) in enumerate(digi_path):
        is_last = (idx == len(digi_path) - 1)
        frame.extend(encode_ax25_address(d_call, d_ssid, is_last=is_last, c_bit=False))

    # 4. Control (UI Frame = 0x03) & PID (No Layer 3 = 0xF0)
    frame.append(0x03)
    frame.append(0xF0)

    # 5. Information Field (APRS payload)
    frame.extend(info)

    # 6. FCS CRC-16 (dikirim little-endian: LSB byte dulu, lalu MSB byte)
    fcs = crc16_x25(bytes(frame))
    frame.extend(struct.pack("<H", fcs))
    return bytes(frame)


def ax25_frame_to_bitstream(
    frame: bytes,
    preamble_flags: int = PREAMBLE_FLAGS,
    postamble_flags: int = POSTAMBLE_FLAGS,
) -> List[int]:
    """
    Mengonversi frame AX.25 menjadi bitstream HDLC siap NRZI:
      - Flag pembuka (0x7E) TANPA bit-stuffing
      - Byte frame dikirim LSB-first DENGAN bit-stuffing (sisip 0 setelah lima '1')
      - Flag penutup (0x7E) TANPA bit-stuffing
    """
    flag_bits = [(0x7E >> i) & 1 for i in range(8)]  # [0, 1, 1, 1, 1, 1, 1, 0]
    bits: List[int] = []

    # Preamble flags (TXDELAY)
    for _ in range(preamble_flags):
        bits.extend(flag_bits)

    # Frame payload + FCS (LSB-first + bit-stuffing)
    ones_count = 0
    for byte in frame:
        for i in range(8):
            bit = (byte >> i) & 1
            bits.append(bit)
            if bit == 1:
                ones_count += 1
                if ones_count == 5:
                    bits.append(0)  # Bit-stuffing
                    ones_count = 0
            else:
                ones_count = 0

    # Postamble flags (TXTAIL)
    for _ in range(postamble_flags):
        bits.extend(flag_bits)

    return bits


def nrzi_encode(bits: List[int]) -> List[int]:
    """
    NRZI Encoding untuk AX.25 / Bell 202:
      - Bit 0 -> ubah state (toggle antara Mark 1200 Hz dan Space 2200 Hz)
      - Bit 1 -> pertahankan state saat ini
    Return: list state (0 = Mark, 1 = Space)
    """
    state = 0
    nrzi = []
    for bit in bits:
        if bit == 0:
            state ^= 1
        nrzi.append(state)
    return nrzi


# =============================================================================
# BAGIAN 2: MODULATOR AFSK 1200 BAUD & NBFM IQ (NumPy & SciPy)
# =============================================================================

def generate_afsk_audio(
    nrzi_states: List[int],
    audio_fs: int = AUDIO_SAMPLE_RATE,
    enable_preemphasis: bool = ENABLE_PREEMPHASIS,
):
    """Menghasilkan sinyal audio AFSK 1200 baud kontinu-fasa pada 48 kHz."""
    import numpy as np
    from scipy.signal import butter, sosfilt

    samples_per_bit = audio_fs // BAUD_RATE  # 48000 / 1200 = tepat 40 sampel/bit
    states = np.asarray(nrzi_states, dtype=np.int8)

    # Petakan state ke frekuensi: 0 -> 1200 Hz (Mark), 1 -> 2200 Hz (Space)
    freqs_per_bit = np.where(states == 0, MARK_FREQ_HZ, SPACE_FREQ_HZ)
    freq_samples = np.repeat(freqs_per_bit, samples_per_bit)

    # Integrasi fasa kontinu agar bebas klik/splatter di batas bit
    phase = 2.0 * np.pi * np.cumsum(freq_samples, dtype=np.float64) / audio_fs
    audio = np.sin(phase).astype(np.float32)

    # Opsional: pre-emphasis halus (~+3.3 dB pada 2200 Hz vs 1200 Hz)
    # untuk mengompensasi de-emphasis pada penerima HT FM
    if enable_preemphasis:
        alpha = 0.85
        audio = np.append(audio[0], audio[1:] - alpha * audio[:-1]).astype(np.float32)

    # Low-pass filter 3.0 kHz agar harmonisa audio tidak melebarkan kanal NBFM
    sos = butter(4, 3000.0, btype="low", fs=audio_fs, output="sos")
    audio = sosfilt(sos, audio).astype(np.float32)

    # Normalisasi puncak ke [-1.0, +1.0]
    peak = float(np.max(np.abs(audio)))
    if peak > 0.0:
        audio /= peak

    return audio


def save_wav(filepath: str, audio, audio_fs: int = AUDIO_SAMPLE_RATE) -> None:
    """Simpan audio AFSK 16-bit mono WAV untuk uji decode offline (Direwolf/multimon-ng)."""
    import numpy as np

    pcm16 = np.clip(audio * 30000.0, -32767, 32767).astype("<i2")
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(audio_fs)
        wf.writeframes(pcm16.tobytes())


def modulate_nbfm_iq(
    audio,
    upsample_factor: int = UPSAMPLE_FACTOR,
    sdr_fs: int = SDR_SAMPLE_RATE,
    max_dev_hz: float = MAX_FM_DEV_HZ,
    dac_scale: float = DAC_SCALE,
):
    """
    Upsampling audio 48 kHz -> 576 kHz (12x) lalu modulasi Narrowband FM (IQ baseband).
    Menambahkan cosine ramp-in/ramp-out 5 ms dan padding nol agar carrier bersih.
    """
    import numpy as np
    from scipy.signal import resample_poly

    # Polyphase upsampling 12x (cepat, hemat RAM, sekaligus filter anti-imaging)
    audio_up = resample_poly(audio, up=upsample_factor, down=1).astype(np.float64)

    # Tambahkan carrier diam (silence audio) 15 ms di awal dan akhir untuk transisi PA/squelch
    guard_samples = int(0.015 * sdr_fs)
    audio_padded = np.concatenate([
        np.zeros(guard_samples, dtype=np.float64),
        audio_up,
        np.zeros(guard_samples, dtype=np.float64),
    ])

    # Modulasi FM: s(t) = exp(j * 2*pi*df/fs * sum(m[n]))
    kf = 2.0 * np.pi * max_dev_hz / float(sdr_fs)
    fm_phase = np.cumsum(audio_padded) * kf
    iq = np.exp(1j * fm_phase).astype(np.complex64)

    # Cosine ramp-in & ramp-out 5 ms agar tidak ada key-click spektral saat TX on/off
    ramp_len = int(0.005 * sdr_fs)
    if ramp_len > 0 and len(iq) > 2 * ramp_len:
        t_ramp = np.linspace(0.0, np.pi, ramp_len, dtype=np.float32)
        ramp_up = 0.5 * (1.0 - np.cos(t_ramp))
        ramp_down = 0.5 * (1.0 + np.cos(t_ramp))
        iq[:ramp_len] *= ramp_up
        iq[-ramp_len:] *= ramp_down

    # Skala amplitudo ke level DAC PlutoSDR (2^14 = 16384 -> -6 dBFS)
    iq *= np.float32(dac_scale)

    # Tambahkan nol di awal (20 ms) & akhir (350 ms) agar:
    # 1. DAC mulai dan berhenti bersih di 0+0j
    # 2. Buffer cyclic punya jeda diam 350 ms di akhir supaya tepat 1 paket terkirim
    #    sebelum TX di-mute & buffer dihancurkan.
    lead_zeros = np.zeros(int(0.020 * sdr_fs), dtype=np.complex64)
    active_len = len(lead_zeros) + len(iq)
    tail_zeros = np.zeros(int(0.350 * sdr_fs), dtype=np.complex64)
    full_iq = np.concatenate([lead_zeros, iq, tail_zeros])

    # Bulatkan panjang total ke kelipatan 1024 sampel untuk alignment DMA AD936x
    rem = len(full_iq) % 1024
    if rem != 0:
        full_iq = np.concatenate([full_iq, np.zeros(1024 - rem, dtype=np.complex64)])

    return full_iq, active_len / float(sdr_fs)


# =============================================================================
# BAGIAN 3: TRANSMITTER PLUTO+ SDR (pyadi-iio)
# =============================================================================

class PlutoTransmitter:
    """
    Sesi TX persisten untuk Pluto+ SDR (mendukung otomatis mode 2R2T AD9361 & 1R1T).
    - Membuka koneksi & mengatur LO/SR/FIR HANYA SEKALI (tidak reconnect tiap beacon).
    - Pada Pluto+ 2R2T, mengisi kedua kanal DMA [iq, iq] sambil me-mute TX2 (-89.75 dB)
      untuk mencegah bug swap TX1<->TX2 (selang-seling ganjil/genap) pada bus CMOS AD9361.
    """

    def __init__(
        self,
        uri: str = DEFAULT_PLUTO_URI,
        freq_hz: int = DEFAULT_TX_FREQ_HZ,
        sample_rate: int = SDR_SAMPLE_RATE,
        rf_bw_hz: int = TX_RF_BANDWIDTH_HZ,
        tx_gain_db: float = DEFAULT_TX_GAIN_DB,
        allow_high_gain: bool = False,
    ) -> None:
        if not (-89.75 <= tx_gain_db <= 0.0):
            raise ValueError(f"tx_hardwaregain_chan0 harus antara -89.75 dan 0.0 dB (diberikan: {tx_gain_db})")
        if tx_gain_db > -10.0 and not allow_high_gain:
            raise ValueError(
                f"PERINGATAN KEAMANAN LNA: tx_gain_db={tx_gain_db} dB terlalu tinggi (> -10 dB) "
                "dan berisiko menyaturasi/merusak LNA TX eksternal! "
                "Turunkan gain (misal -30 s/d -15 dB), atau tambahkan flag --allow-high-gain jika benar-benar yakin."
            )
        self.uri = uri
        self.freq_hz = int(freq_hz)
        self.sample_rate = int(sample_rate)
        self.rf_bw_hz = int(rf_bw_hz)
        self.tx_gain_db = float(tx_gain_db)
        self.sdr = None
        self.is_2r2t = False
        self.actual_sr = float(sample_rate)

    def __enter__(self):
        import adi

        print(f"[Pluto+] Menghubungkan ke {self.uri} ...")
        # Deteksi otomatis apakah Pluto+ berjalan di mode 2R2T (ad9361, 2 kanal TX)
        try:
            sdr = adi.ad9361(uri=self.uri)
            dac_chan_ids = [ch.id for ch in sdr._txdac.channels]
            if "voltage2" in dac_chan_ids and "voltage3" in dac_chan_ids:
                self.sdr = sdr
                self.is_2r2t = True
            else:
                self.sdr = adi.Pluto(uri=self.uri)
                self.is_2r2t = False
        except Exception:
            self.sdr = adi.Pluto(uri=self.uri)
            self.is_2r2t = False

        # Mute semua kanal TX terlebih dahulu
        self.sdr.tx_hardwaregain_chan0 = -89.75
        if self.is_2r2t:
            self.sdr.tx_hardwaregain_chan1 = -89.75
            self.sdr.tx_enabled_channels = [0, 1]
        else:
            self.sdr.tx_enabled_channels = [0]

        # Set Sample Rate & RF Bandwidth (cukup 1x di awal sesi)
        self.sdr.sample_rate = self.sample_rate
        self.sdr.tx_rf_bandwidth = self.rf_bw_hz

        # Set Frekuensi TX LO
        try:
            self.sdr.tx_lo = self.freq_hz
        except Exception as exc:
            raise RuntimeError(
                f"Gagal menyetel TX LO ke {self.freq_hz / 1e6:.3f} MHz ({exc}). "
                "Kemungkinan Pluto+ masih terkunci di batas bawah 325 MHz! "
                "Lakukan unlock AD9361 via SSH terlebih dahulu."
            ) from exc

        self.sdr.tx_cyclic_buffer = True
        self.actual_sr = float(self.sdr.sample_rate)
        mode_str = "2R2T (anti-swap TX1+TX2, TX2 muted)" if self.is_2r2t else "1R1T (TX1)"
        print(
            f"[Pluto+] Siap TX [{mode_str}] | LO: {self.sdr.tx_lo / 1e6:.6f} MHz | "
            f"SR: {self.actual_sr / 1e3:.1f} kSPS | Gain: {self.tx_gain_db:.2f} dB"
        )
        return self

    def send_burst(self, iq_samples, duration_sec: float, label: str = "paket") -> None:
        """Memancarkan 1 burst cyclic lalu segera mute & bersihkan buffer."""
        tx_payload = [iq_samples, iq_samples] if self.is_2r2t else iq_samples
        try:
            self.sdr.tx_destroy_buffer()
        except Exception:
            pass

        try:
            self.sdr.tx_cyclic_buffer = True
            self.sdr.tx_hardwaregain_chan0 = self.tx_gain_db
            if self.is_2r2t:
                self.sdr.tx_hardwaregain_chan1 = -89.75
            print(f"[Pluto+] Memancarkan {label} ({duration_sec:.2f} detik) ...")
            self.sdr.tx(tx_payload)
            time.sleep(duration_sec)
            print("[Pluto+] Transmisi selesai.")
        finally:
            try:
                self.sdr.tx_hardwaregain_chan0 = -89.75
                if self.is_2r2t:
                    self.sdr.tx_hardwaregain_chan1 = -89.75
                self.sdr.tx_destroy_buffer()
            except Exception:
                pass

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.sdr is not None:
            try:
                self.sdr.tx_hardwaregain_chan0 = -89.75
                if self.is_2r2t:
                    self.sdr.tx_hardwaregain_chan1 = -89.75
                self.sdr.tx_destroy_buffer()
            except Exception:
                pass


def transmit_test_tone(
    duration_sec: float = 3.0,
    tone_hz: float = 1000.0,
    uri: str = DEFAULT_PLUTO_URI,
    freq_hz: int = DEFAULT_TX_FREQ_HZ,
    sample_rate: int = SDR_SAMPLE_RATE,
    rf_bw_hz: int = TX_RF_BANDWIDTH_HZ,
    tx_gain_db: float = DEFAULT_TX_GAIN_DB,
    max_dev_hz: float = MAX_FM_DEV_HZ,
    allow_high_gain: bool = False,
) -> None:
    """Kirim nada uji FM 1 kHz kontinu (cyclic) untuk memverifikasi jalur RF & HT."""
    import numpy as np

    n_samples = int(sample_rate // 10)
    t = np.arange(n_samples, dtype=np.float64) / float(sample_rate)
    audio = np.sin(2.0 * np.pi * tone_hz * t)
    phase = np.cumsum(audio) * (2.0 * np.pi * max_dev_hz / float(sample_rate))
    iq = (np.exp(1j * phase) * DAC_SCALE).astype(np.complex64)

    with PlutoTransmitter(
        uri=uri,
        freq_hz=freq_hz,
        sample_rate=sample_rate,
        rf_bw_hz=rf_bw_hz,
        tx_gain_db=tx_gain_db,
        allow_high_gain=allow_high_gain,
    ) as tx:
        tx.send_burst(iq, duration_sec=duration_sec, label=f"nada uji FM {tone_hz:.0f} Hz")


# =============================================================================
# BAGIAN 4: CLI ENTRY POINT
# =============================================================================

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="APRS TX (AFSK 1200 baud, AX.25, NBFM) untuk Pi Zero 2 W + Pluto+ SDR"
    )
    parser.add_argument("--callsign", default=DEFAULT_CALLSIGN, help=f"Callsign pengirim (default: {DEFAULT_CALLSIGN})")
    parser.add_argument("--ssid", type=int, default=DEFAULT_SSID, help=f"SSID pengirim 0-15 (default: {DEFAULT_SSID})")
    parser.add_argument("--dest", default=DEFAULT_DEST, help=f"Destination TOCALL (default: {DEFAULT_DEST})")
    parser.add_argument("--path", default=DEFAULT_DIGI_PATH, help=f"Digipeater path dipisah koma (default: {DEFAULT_DIGI_PATH})")
    parser.add_argument("--lat", type=float, default=DEFAULT_LATITUDE, help=f"Latitude desimal (default: {DEFAULT_LATITUDE})")
    parser.add_argument("--lon", type=float, default=DEFAULT_LONGITUDE, help=f"Longitude desimal (default: {DEFAULT_LONGITUDE})")
    parser.add_argument("--sym-table", default=DEFAULT_SYMBOL_TABLE, help="Symbol table '/' atau '\\'")
    parser.add_argument("--sym-code", default=DEFAULT_SYMBOL_CODE, help=f"Symbol code 1 karakter (default: '{DEFAULT_SYMBOL_CODE}')")
    parser.add_argument("--comment", default=DEFAULT_COMMENT, help="Teks komentar APRS")

    parser.add_argument("--uri", default=DEFAULT_PLUTO_URI, help=f"URI libiio Pluto+ (default: {DEFAULT_PLUTO_URI})")
    parser.add_argument("--freq", type=int, default=DEFAULT_TX_FREQ_HZ, help=f"Frekuensi TX Hz (default: {DEFAULT_TX_FREQ_HZ})")
    parser.add_argument("--gain", type=float, default=DEFAULT_TX_GAIN_DB, help=f"tx_hardwaregain_chan0 dB (default: {DEFAULT_TX_GAIN_DB})")
    parser.add_argument("--dev", type=float, default=MAX_FM_DEV_HZ, help=f"Deviasi FM puncak Hz (default: {MAX_FM_DEV_HZ})")
    parser.add_argument("--no-preemphasis", action="store_true", help="Nonaktifkan pre-emphasis audio AFSK")
    parser.add_argument("--allow-high-gain", action="store_true", help="Izinkan gain > -10 dB (hati-hati overdrive LNA!)")

    parser.add_argument("--interval", type=float, default=DEFAULT_INTERVAL_SEC, help=f"Interval beacon detik (default: {DEFAULT_INTERVAL_SEC}, 0 = kirim sekali)")
    parser.add_argument("--count", type=int, default=DEFAULT_COUNT, help=f"Jumlah paket dikirim jika --interval > 0 (default: {DEFAULT_COUNT} = tak terbatas)")
    parser.add_argument("--wav", default="", help="Simpan audio AFSK 48 kHz ke file WAV untuk uji decode offline")
    parser.add_argument("--dry-run", action="store_true", help="Hanya buat frame/audio/IQ tanpa TX ke Pluto+ SDR")
    parser.add_argument("--test-tone", type=float, default=0.0, help="Kirim nada uji FM 1 kHz selama N detik (misal --test-tone 3)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    # Mode nada uji FM kontinu (untuk cek cepat jalur TX & HT)
    if args.test_tone > 0:
        transmit_test_tone(
            duration_sec=args.test_tone,
            uri=args.uri,
            freq_hz=args.freq,
            sample_rate=SDR_SAMPLE_RATE,
            rf_bw_hz=TX_RF_BANDWIDTH_HZ,
            tx_gain_db=args.gain,
            max_dev_hz=args.dev,
            allow_high_gain=args.allow_high_gain,
        )
        return 0

    # Parse digipeater path
    digi_path: List[Tuple[str, int]] = []
    if args.path.strip():
        for hop in args.path.split(","):
            hop = hop.strip()
            if hop:
                digi_path.append(parse_callsign_ssid(hop))

    src_call, _ = parse_callsign_ssid(args.callsign)
    dest_call, _ = parse_callsign_ssid(args.dest)

    # 1. Rakit payload APRS & frame AX.25
    info = build_aprs_position_info(
        lat=args.lat,
        lon=args.lon,
        symbol_table=args.sym_table,
        symbol_code=args.sym_code,
        comment=args.comment,
    )
    frame = build_ax25_ui_frame(
        src_call=src_call,
        src_ssid=args.ssid,
        dest_call=dest_call,
        digi_path=digi_path,
        info=info,
    )
    bits = ax25_frame_to_bitstream(frame)
    nrzi = nrzi_encode(bits)

    path_str = ",".join(f"{c}-{s}" if s else c for c, s in digi_path)
    src_str = f"{src_call}-{args.ssid}" if args.ssid else src_call
    print(f"[APRS] Paket : {src_str}>{dest_call}" + (f",{path_str}" if path_str else "") + f":{info.decode('ascii')}")
    print(f"[AX.25] Frame: {len(frame)} byte | Bitstream HDLC: {len(bits)} bit (~{len(bits)/BAUD_RATE:.2f} s)")

    # 2. Generate Audio AFSK 1200 baud (48 kHz)
    audio = generate_afsk_audio(nrzi, enable_preemphasis=(not args.no_preemphasis))

    if args.wav:
        save_wav(args.wav, audio)
        print(f"[WAV] Audio AFSK disimpan ke: {args.wav}")

    if args.dry_run:
        print("[DRY-RUN] Selesai tanpa transmisi RF ke Pluto+ SDR.")
        return 0

    # 3. Modulasi NBFM IQ (576 kHz)
    t_dsp = time.monotonic()
    iq, active_sec = modulate_nbfm_iq(audio, max_dev_hz=args.dev)
    print(
        f"[DSP] IQ NBFM siap: {len(iq):,} sampel @ {SDR_SAMPLE_RATE/1e3:.0f} kSPS "
        f"({iq.nbytes / 1e6:.2f} MB, aktif {active_sec:.2f} s) dalam {(time.monotonic() - t_dsp)*1000:.0f} ms"
    )

    # 4. Transmisi ke Pluto+ SDR (koneksi persisten agar bebas reconnect & swap kanal 2R2T)
    sent = 0
    try:
        with PlutoTransmitter(
            uri=args.uri,
            freq_hz=args.freq,
            sample_rate=SDR_SAMPLE_RATE,
            rf_bw_hz=TX_RF_BANDWIDTH_HZ,
            tx_gain_db=args.gain,
            allow_high_gain=args.allow_high_gain,
        ) as tx:
            total_buf_sec = len(iq) / tx.actual_sr
            tail_margin = min(0.18, max(0.05, (total_buf_sec - active_sec) * 0.5))
            tx_wait_sec = active_sec + tail_margin

            while True:
                cycle_start = time.monotonic()
                sent += 1
                if args.interval > 0:
                    print(f"\n--- Beacon #{sent} ({time.strftime('%Y-%m-%d %H:%M:%S')}) ---")

                tx.send_burst(iq, duration_sec=tx_wait_sec, label="paket APRS")

                if args.interval <= 0 or (args.count > 0 and sent >= args.count):
                    break

                wait_sec = max(0.0, args.interval - (time.monotonic() - cycle_start))
                print(f"[BEACON] Menunggu {wait_sec:.1f} detik (siklus {args.interval:.0f} s) ... Tekan Ctrl+C untuk berhenti.")
                time.sleep(wait_sec)
    except KeyboardInterrupt:
        print("\n[INFO] Dihentikan oleh pengguna (Ctrl+C).")

    return 0


if __name__ == "__main__":
    sys.exit(main())
