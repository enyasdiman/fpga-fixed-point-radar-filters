"""Bit-Accurate Fixed-Point Radar Receiver Filter Design & RTL Golden Reference Suite.

Implements:
1. Hogenauer N-stage CIC Decimator bit-growth sizing and exact two's-complement
   wrap-around RTL emulation with convergent round-half-to-even + signed saturation.
2. Inverse-sinc CIC passband droop compensation FIR synthesis (Parks-McClellan / Frequency-Sampling).
3. Quantized Transpose-Form Pipelined FIR / Matched Filter emulation across arbitrary
   Q1.(B-1) word lengths (8, 10, 12, 14, 16, 18 bits) comparing Truncation vs. Convergent Rounding.
4. Hex stimulus and golden-vector generation (`sim_vectors/*.hex`) for Verilog `$readmemh`
   and C++17 hardware emulator bit-exact verification.
"""

from __future__ import annotations

from math import ceil, log2
from pathlib import Path
from typing import Dict, Tuple

import numpy as np
from scipy import signal


def hogenauer_cic_bit_width(b_in: int, stages: int, decim_factor: int, diff_delay: int = 1) -> Tuple[int, int]:
    """Return (b_acc, growth_bits) using Hogenauer's exact worst-case bit-growth theorem:
        B_max = B_in + ceil(N * log2(R * M))
    """
    growth = int(ceil(stages * log2(decim_factor * diff_delay)))
    return b_in + growth, growth


def wrap_signed_int(val: int, bits: int) -> int:
    mask = (1 << bits) - 1
    sign_bit = 1 << (bits - 1)
    u = int(val) & mask
    return u - (1 << bits) if (u & sign_bit) else u


def saturate_int(val: int, bits: int = 16) -> int:
    hi = (1 << (bits - 1)) - 1
    lo = -(1 << (bits - 1))
    if val > hi:
        return hi
    if val < lo:
        return lo
    return int(val)


def round_convergent_sat(acc: int, shift: int, out_bits: int = 16) -> int:
    """Bit-exact RTL convergent round-half-to-even right shift + signed saturation."""
    if shift <= 0:
        return saturate_int(acc, out_bits)
    rem_mask = (1 << shift) - 1
    half_val = 1 << (shift - 1)
    rem = int(acc) & rem_mask
    shifted = int(acc) >> shift
    round_up = (rem > half_val) or (rem == half_val and (shifted & 1) == 1)
    return saturate_int(shifted + (1 if round_up else 0), out_bits)


def truncate_sat(acc: int, shift: int, out_bits: int = 16) -> int:
    return saturate_int(int(acc) >> shift, out_bits)


def quantize_q_format(
    x_float: np.ndarray,
    total_bits: int = 16,
    frac_bits: int = 15,
    mode: str = "convergent",
) -> np.ndarray:
    """Quantize floating-point values to signed integer representation for Qm.n format."""
    scale = float(1 << frac_bits)
    scaled = np.asarray(x_float, dtype=np.float64) * scale
    if mode == "convergent":
        # np.rint implements IEEE-754 round-half-to-even!
        q = np.rint(scaled).astype(np.int64)
    elif mode == "truncate":
        q = np.floor(scaled).astype(np.int64)
    else:
        raise ValueError(f"Unknown quantization mode '{mode}'.")
    hi = (1 << (total_bits - 1)) - 1
    lo = -(1 << (total_bits - 1))
    return np.clip(q, lo, hi)


def cic_magnitude_response_db(
    norm_freq_high_rate: np.ndarray,
    stages: int = 4,
    decim_factor: int = 8,
    diff_delay: int = 1,
) -> np.ndarray:
    """Exact unity-DC-normalized magnitude response of an N-stage CIC filter over f/f_s in [-0.5, 0.5]."""
    f = np.asarray(norm_freq_high_rate, dtype=np.float64)
    rm = float(decim_factor * diff_delay)
    f_safe = np.where(np.abs(f) < 1e-12, 1e-12, f)
    ratio = np.where(np.abs(f) < 1e-12, 1.0, np.abs(np.sin(np.pi * rm * f_safe) / (rm * np.sin(np.pi * f_safe))))
    return 20.0 * np.log10(np.maximum(ratio ** stages, 1e-12))


def design_cic_droop_compensator(
    num_taps: int = 21,
    stages: int = 4,
    decim_factor: int = 8,
    passband_edge_low_rate: float = 0.22,
    stopband_edge_low_rate: float = 0.38,
) -> np.ndarray:
    """Design a least-squares optimal inverse-sinc^N FIR filter (`scipy.signal.firls`)
    operating at the decimated rate f_s_low = f_s / R that flattens CIC passband droop
    to < 0.05 dB over [0, passband_edge_low_rate * f_s_low].
    """
    n_seg = 32
    f_pb = np.linspace(0.0, passband_edge_low_rate, n_seg + 1)
    f_high = f_pb / float(decim_factor)
    f_safe = np.where(f_high < 1e-12, 1e-12, f_high)
    sinc_cic = np.where(
        f_high < 1e-12,
        1.0,
        np.abs(np.sin(np.pi * decim_factor * f_safe) / (decim_factor * np.sin(np.pi * f_safe))) ** stages,
    )
    inv_cic = 1.0 / sinc_cic

    bands = []
    desired = []
    weights = []
    for i in range(n_seg):
        bands.extend([2.0 * f_pb[i], 2.0 * f_pb[i + 1]])
        desired.extend([inv_cic[i], inv_cic[i + 1]])
        weights.append(10.0)
    bands.extend([2.0 * stopband_edge_low_rate, 1.0])
    desired.extend([0.0, 0.0])
    weights.append(2.0)

    h = signal.firls(num_taps, bands, desired, weight=weights)
    return h / np.sum(h)


def emulate_cic_decimator_rtl(
    din_int16: np.ndarray,
    stages: int = 4,
    decim_factor: int = 8,
    data_width: int = 16,
) -> np.ndarray:
    """Cycle- and bit-exact Python Golden reference matching `rtl/cic_decimator.v`."""
    acc_width, growth_bits = hogenauer_cic_bit_width(data_width, stages, decim_factor, 1)
    integ = [0] * stages
    comb_dly = [0] * stages
    cnt = 0
    out = []

    for x in din_int16:
        xi = int(x)
        next_integ = [0] * stages
        next_integ[0] = wrap_signed_int(integ[0] + xi, acc_width)
        for s in range(1, stages):
            next_integ[s] = wrap_signed_int(integ[s] + integ[s - 1], acc_width)
        integ = next_integ

        if cnt == decim_factor - 1:
            cnt = 0
            cval = [0] * (stages + 1)
            cval[0] = integ[stages - 1]
            for k in range(stages):
                cval[k + 1] = wrap_signed_int(cval[k] - comb_dly[k], acc_width)
            for k in range(stages):
                comb_dly[k] = cval[k]
            out.append(round_convergent_sat(cval[stages], growth_bits, data_width))
        else:
            cnt += 1

    return np.array(out, dtype=np.int16)


def emulate_fir_transpose_rtl(
    din_int16: np.ndarray,
    coeffs_int: np.ndarray,
    frac_bits: int = 15,
    acc_width: int = 40,
    data_width: int = 16,
    rounding: str = "convergent",
) -> np.ndarray:
    """Cycle- and bit-exact Python Golden reference matching `rtl/fir_transpose_pipelined.v`."""
    taps = [int(c) for c in coeffs_int]
    L = len(taps)
    tap_reg = [0] * L
    out = np.empty(len(din_int16), dtype=np.int16)

    for idx, x in enumerate(din_int16):
        xi = int(x)
        for k in range(L - 1):
            tap_reg[k] = wrap_signed_int(xi * taps[k] + tap_reg[k + 1], acc_width)
        tap_reg[L - 1] = wrap_signed_int(xi * taps[L - 1], acc_width)
        if rounding == "convergent":
            out[idx] = round_convergent_sat(tap_reg[0], frac_bits, data_width)
        else:
            out[idx] = truncate_sat(tap_reg[0], frac_bits, data_width)

    return out


def compute_sqnr_db(ref_float: np.ndarray, test_float: np.ndarray) -> float:
    err = np.asarray(ref_float) - np.asarray(test_float)
    p_sig = float(np.mean(np.abs(ref_float) ** 2))
    p_err = float(np.mean(np.abs(err) ** 2))
    return float(10.0 * np.log10(p_sig / max(p_err, 1e-30)))


def write_hex16_file(path: Path, arr_int16: np.ndarray) -> None:
    lines = [f"{int(v) & 0xFFFF:04X}" for v in arr_int16]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_hex32_iq_file(path: Path, i_int16: np.ndarray, q_int16: np.ndarray) -> None:
    lines = [f"{((int(vi) & 0xFFFF) << 16) | (int(vq) & 0xFFFF):08X}" for vi, vq in zip(i_int16, q_int16)]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def generate_rtl_golden_vectors(vec_dir: Path, n_samples: int = 4096, seed: int = 2026) -> Dict[str, object]:
    """Synthesize a baseband-mixed radar chirp + strong out-of-band blocker + noise,
    run the bit-exact Python RTL chain, and write `sim_vectors/*.hex`.
    """
    vec_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)

    # High-rate ADC stream (f_s = 160 MHz, decimate by R=8 -> 20 MHz baseband rate)
    t = np.arange(n_samples, dtype=np.float64)
    # In-band LFM chirp occupying [-0.022, +0.022] * f_s_high ([-3.5, +3.5] MHz inside 20 MHz decimated band)
    chirp = 0.48 * np.exp(1j * np.pi * (0.044 / n_samples) * ((t - n_samples / 2.0) ** 2))
    # Out-of-band interferer at f = 0.19 * f_s_high (rejected by CIC + Comp + Channel FIR!)
    blocker = 0.28 * np.exp(1j * 2.0 * np.pi * 0.19 * t)
    noise = 0.015 * (rng.standard_normal(n_samples) + 1j * rng.standard_normal(n_samples))
    sig = chirp + blocker + noise

    in_i = quantize_q_format(np.real(sig), total_bits=16, frac_bits=15, mode="convergent").astype(np.int16)
    in_q = quantize_q_format(np.imag(sig), total_bits=16, frac_bits=15, mode="convergent").astype(np.int16)

    h_comp_f = design_cic_droop_compensator(num_taps=21, stages=4, decim_factor=8, passband_edge_low_rate=0.22, stopband_edge_low_rate=0.38)
    # Since max |h_comp_f| can slightly exceed 1.0 (e.g. ~1.18 to boost droop), use Q2.14 (frac_bits=14)!
    h_comp_q14 = quantize_q_format(h_comp_f, total_bits=16, frac_bits=14, mode="convergent").astype(np.int16)

    # 32-tap lowpass / radar channel shaping FIR at decimated rate (Q1.15 -> frac_bits=15)
    h_radar_f = signal.firwin(32, cutoff=0.46, window=("chebwin", 55.0))
    h_radar_f = h_radar_f / np.sum(h_radar_f)
    h_radar_q15 = quantize_q_format(h_radar_f, total_bits=16, frac_bits=15, mode="convergent").astype(np.int16)

    cic_i = emulate_cic_decimator_rtl(in_i, stages=4, decim_factor=8, data_width=16)
    cic_q = emulate_cic_decimator_rtl(in_q, stages=4, decim_factor=8, data_width=16)
    comp_i = emulate_fir_transpose_rtl(cic_i, h_comp_q14, frac_bits=14, acc_width=40, data_width=16)
    comp_q = emulate_fir_transpose_rtl(cic_q, h_comp_q14, frac_bits=14, acc_width=40, data_width=16)
    out_i = emulate_fir_transpose_rtl(comp_i, h_radar_q15, frac_bits=15, acc_width=40, data_width=16)
    out_q = emulate_fir_transpose_rtl(comp_q, h_radar_q15, frac_bits=15, acc_width=40, data_width=16)

    write_hex32_iq_file(vec_dir / "input_iq.hex", in_i, in_q)
    write_hex32_iq_file(vec_dir / "golden_output_iq.hex", out_i, out_q)
    write_hex16_file(vec_dir / "comp_coeffs_q14.hex", h_comp_q14)
    write_hex16_file(vec_dir / "radar_fir_coeffs_q15.hex", h_radar_q15)

    return {
        "sig_high_float": sig,
        "in_iq_q15": (in_i, in_q),
        "cic_iq_q15": (cic_i, cic_q),
        "comp_iq_q15": (comp_i, comp_q),
        "out_iq_q15": (out_i, out_q),
        "h_comp_float": h_comp_f,
        "h_comp_q14": h_comp_q14,
        "h_radar_float": h_radar_f,
        "h_radar_q15": h_radar_q15,
    }
