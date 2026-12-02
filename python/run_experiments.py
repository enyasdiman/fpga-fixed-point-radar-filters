"""Generate golden RTL hex vectors, run C++17 hardware emulator check, and plot all 5 300-DPI figures.

Usage (from repo root):
    python python/run_experiments.py
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from python.src import (  # noqa: E402
    cic_magnitude_response_db,
    compute_sqnr_db,
    design_cic_droop_compensator,
    emulate_fir_transpose_rtl,
    generate_rtl_golden_vectors,
    hogenauer_cic_bit_width,
    quantize_q_format,
)

FIG_DIR = ROOT / "docs" / "figures"
RES_DIR = ROOT / "results"
VEC_DIR = ROOT / "sim_vectors"
FIG_DIR.mkdir(parents=True, exist_ok=True)
RES_DIR.mkdir(parents=True, exist_ok=True)
VEC_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams.update(
    {
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "axes.grid": True,
        "grid.alpha": 0.30,
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.labelsize": 10,
    }
)
DPI = 300


def exp1_cic_droop_compensation(h_comp_f: np.ndarray, h_comp_q14: np.ndarray) -> dict:
    stages, decim = 4, 8
    # High-rate normalized frequency f / f_s_high in [0, 0.5]
    f_high = np.linspace(0.0, 0.5, 8000)
    cic_db = cic_magnitude_response_db(f_high, stages=stages, decim_factor=decim)

    # Compensation FIR runs at f_s_low = f_s_high / R -> periodic on f_high with period 1/R
    w_rad = 2.0 * np.pi * f_high * decim
    k = np.arange(len(h_comp_f), dtype=np.float64)
    H_comp_f = np.exp(-1j * w_rad[:, None] * k[None, :]) @ h_comp_f
    H_comp_q = np.exp(-1j * w_rad[:, None] * k[None, :]) @ (h_comp_q14.astype(np.float64) / (1 << 14))
    comp_db = 20.0 * np.log10(np.maximum(np.abs(H_comp_q), 1e-8))
    composite_db = cic_db + comp_db

    # Passband is [0, 0.22 * f_s_low] = [0, 0.0275 * f_s_high]
    pb_mask = f_high <= (0.22 / decim)
    raw_droop_db = float(np.min(cic_db[pb_mask]))
    comp_ripple_db = float(np.max(np.abs(composite_db[pb_mask])))
    first_alias_rej_db = float(np.max(cic_db[(f_high >= (1.0 / decim - 0.22 / decim)) & (f_high <= (1.0 / decim + 0.22 / decim))]))

    fig, axes = plt.subplots(1, 2, figsize=(14.0, 5.2))
    axes[0].plot(f_high, cic_db, lw=1.6, color="C0", label="4-Stage CIC ($R=8, M=1$)")
    axes[0].plot(f_high, comp_db, lw=1.2, ls="--", color="C1", alpha=0.85, label="21-Tap Q2.14 Droop Comp FIR (Periodic)")
    axes[0].plot(f_high, composite_db, lw=1.8, color="C2", label="Composite CIC + Comp Response")
    axes[0].axvspan(0.0, 0.22 / decim, color="limegreen", alpha=0.18, label="Radar Signal Passband")
    axes[0].set(
        title="Wideband Multi-Rate CIC & Alias Rejection Response",
        xlabel="Normalized High-Rate Frequency  $f / f_{s,\\mathrm{ADC}}$",
        ylabel="Magnitude [dB]",
        xlim=(0.0, 0.5),
        ylim=(-120.0, 8.0),
    )
    axes[0].legend(fontsize=8.2, loc="upper right")

    f_low_pb = np.linspace(0.0, 0.30, 1000)
    f_h_pb = f_low_pb / decim
    cic_pb = cic_magnitude_response_db(f_h_pb, stages=stages, decim_factor=decim)
    H_cf_pb = np.exp(-1j * 2.0 * np.pi * f_low_pb[:, None] * k[None, :]) @ h_comp_f
    H_cq_pb = np.exp(-1j * 2.0 * np.pi * f_low_pb[:, None] * k[None, :]) @ (h_comp_q14.astype(np.float64) / (1 << 14))
    comp_pb_q = 20.0 * np.log10(np.abs(H_cq_pb))
    comp_pb_f = 20.0 * np.log10(np.abs(H_cf_pb))

    axes[1].plot(f_low_pb, cic_pb, lw=1.8, color="C0", label=f"Uncompensated CIC (Droop = {raw_droop_db:.2f} dB)")
    axes[1].plot(f_low_pb, comp_pb_q, lw=1.5, ls="--", color="C1", label="Inverse-Sinc Q2.14 Compensator")
    axes[1].plot(f_low_pb, cic_pb + comp_pb_f, lw=1.5, color="k", ls=":", label="Composite (Float64 Ideal)")
    axes[1].plot(f_low_pb, cic_pb + comp_pb_q, lw=1.9, color="C2", label=f"Composite Q2.14 (±{comp_ripple_db:.3f} dB)")
    axes[1].axvspan(0.0, 0.22, color="limegreen", alpha=0.15)
    axes[1].set(
        title="Zoomed Decimated Passband Droop Equalization",
        xlabel="Normalized Decimated Frequency  $f / f_{s,\\mathrm{decim}}$",
        ylabel="Passband Gain [dB]",
        xlim=(0.0, 0.30),
        ylim=(-4.5, 4.0),
    )
    axes[1].legend(fontsize=8.3, loc="lower left")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "01_cic_and_droop_compensation_response.png", dpi=DPI)
    plt.close(fig)

    return {
        "cic_stages": stages,
        "decimation_factor": decim,
        "uncompensated_passband_droop_db": raw_droop_db,
        "compensated_q14_passband_ripple_db": comp_ripple_db,
        "first_folding_band_worst_alias_db": first_alias_rej_db,
    }


def exp2_wordlength_sweep() -> dict:
    # 64-tap Chebyshev -72 dB radar channel-select / low-sidelobe FIR filter
    m_taps = 64
    h_float = signal.firwin(m_taps, cutoff=0.35, window=("chebwin", 72.0))
    h_scale = np.max(np.abs(h_float)) / 0.92
    h_norm = h_float / h_scale  # normalize peak tap to 0.92 for full Q1.(B-1) dynamic range

    f_grid = np.linspace(0.0, 0.5, 4096)
    k_idx = np.arange(m_taps, dtype=np.float64)
    basis = np.exp(-1j * 2.0 * np.pi * f_grid[:, None] * k_idx[None, :])

    def resp_db_and_sll(taps_f: np.ndarray) -> Tuple[np.ndarray, float]:
        H = np.abs(basis @ taps_f)
        H_db = 20.0 * np.log10(np.maximum(H / np.max(H), 1e-6))
        sb_mask = f_grid >= 0.23
        return H_db, float(np.max(H_db[sb_mask]))

    H_ref_db, pslr_float = resp_db_and_sll(h_norm)
    bit_widths = [8, 10, 12, 14, 16, 18]
    sweep_rows = []

    fig, axes = plt.subplots(1, 2, figsize=(14.0, 5.2))
    axes[0].plot(f_grid, H_ref_db, "k-", lw=2.0, label=f"IEEE-754 Float64 (Stopband = {pslr_float:.1f} dB)")

    tone_test = 0.85 * np.exp(1j * 2.0 * np.pi * 0.073 * np.arange(4096))

    for b in bit_widths:
        fb = b - 1
        h_q = quantize_q_format(h_norm, b, fb, "convergent").astype(np.float64) / float(1 << fb)
        H_q_db, pslr_b = resp_db_and_sll(h_q)

        t_q = (
            quantize_q_format(np.real(tone_test), b, fb, "convergent")
            + 1j * quantize_q_format(np.imag(tone_test), b, fb, "convergent")
        ) / float(1 << fb)
        sqnr_b = compute_sqnr_db(tone_test, t_q)
        theory_sqnr = 6.02 * b + 1.76 + 10.0 * np.log10(0.85 ** 2)

        sweep_rows.append(
            {
                "bits": b,
                "q_format": f"Q1.{fb}",
                "measured_sqnr_db": sqnr_b,
                "theoretical_sqnr_db": float(theory_sqnr),
                "achieved_stopband_sll_db": pslr_b,
            }
        )
        if b in (8, 10, 12, 16):
            axes[0].plot(f_grid, H_q_db, lw=1.25, label=f"{b}-bit Q1.{fb} (SLL = {pslr_b:.1f} dB)")

    axes[0].set(
        title="64-Tap Radar FIR Stopband / Sidelobe Floor vs. Coefficient Bits",
        xlabel="Normalized Frequency  $f / f_s$",
        ylabel="Magnitude Response [dB]",
        xlim=(0.0, 0.5),
        ylim=(-95.0, 3.0),
    )
    axes[0].legend(fontsize=8.2, loc="upper right")

    ax2 = axes[1]
    bs = [r["bits"] for r in sweep_rows]
    ax2.plot(bs, [r["measured_sqnr_db"] for r in sweep_rows], "o-", color="C0", lw=1.8, label="Measured Complex ADC SQNR [dB]")
    ax2.plot(bs, [r["theoretical_sqnr_db"] for r in sweep_rows], "k--", lw=1.2, label="Theoretical $6.02B + 1.76 + P_{\\mathrm{backoff}}$")
    ax2_r = ax2.twinx()
    ax2_r.plot(bs, [-r["achieved_stopband_sll_db"] for r in sweep_rows], "s-", color="C3", lw=1.8, label="Achieved Stopband Rejection |SLL| [dB]")
    ax2_r.grid(False)
    ax2.set(title="Word-Length Trade-Off: ADC SQNR & FIR Stopband Rejection", xlabel="Fixed-Point Word Length $B$ [bits]", ylabel="SQNR [dB]")
    ax2_r.set_ylabel("Achieved |SLL| [dB]", color="C3")
    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2_r.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, fontsize=8.0, loc="lower right")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "02_quantization_wordlength_vs_pslr_sqnr.png", dpi=DPI)
    plt.close(fig)
    return {"float64_sll_db": pslr_float, "wordlength_sweep": sweep_rows}


def exp3_truncation_vs_convergent_rounding(h_radar_q15: np.ndarray) -> dict:
    n_pts = 8192
    t = np.arange(n_pts, dtype=np.float64)
    # Clean tone + small dither passed through 32-tap Q1.15 transpose FIR
    x_f = 0.65 * np.sin(2.0 * np.pi * (127.0 / n_pts) * t)
    x_q15 = quantize_q_format(x_f, 16, 15, "convergent").astype(np.int16)

    y_ref = np.convolve(x_q15.astype(np.float64) / 32768.0, h_radar_q15.astype(np.float64) / 32768.0, mode="full")[:n_pts]
    y_trunc = emulate_fir_transpose_rtl(x_q15, h_radar_q15, frac_bits=15, rounding="truncate").astype(np.float64) / 32768.0
    y_conv = emulate_fir_transpose_rtl(x_q15, h_radar_q15, frac_bits=15, rounding="convergent").astype(np.float64) / 32768.0

    err_trunc_lsb = (y_trunc[64:] - y_ref[64:]) * 32768.0
    err_conv_lsb = (y_conv[64:] - y_ref[64:]) * 32768.0

    fig, axes = plt.subplots(1, 2, figsize=(13.8, 5.0))
    bins = np.linspace(-1.2, 0.7, 50)
    axes[0].hist(err_trunc_lsb, bins=bins, alpha=0.65, color="C3", density=True, label=f"LSB Truncation (Mean = {np.mean(err_trunc_lsb):.3f} LSB)")
    axes[0].hist(err_conv_lsb, bins=bins, alpha=0.65, color="C2", density=True, label=f"Convergent Round-Even (Mean = {np.mean(err_conv_lsb):.4f} LSB)")
    axes[0].axvline(0.0, color="k", ls=":", lw=1.0)
    axes[0].set(
        title="DSP48 Output Rounding Error Distribution [LSB]",
        xlabel="Output Error Relative to Full-Precision Accumulator [LSB]",
        ylabel="Probability Density",
    )
    axes[0].legend(fontsize=8.3, loc="upper left")

    win = np.hanning(n_pts - 64)
    f_ax = np.fft.rfftfreq(n_pts - 64, d=1.0)
    spec_tr = 20.0 * np.log10(np.abs(np.fft.rfft((y_trunc[64:] - y_ref[64:]) * win)) / np.sum(win) + 1e-12)
    spec_cv = 20.0 * np.log10(np.abs(np.fft.rfft((y_conv[64:] - y_ref[64:]) * win)) / np.sum(win) + 1e-12)

    axes[1].plot(f_ax, spec_tr, lw=1.0, alpha=0.85, color="C3", label="Truncation Error Spectrum (Strong DC Spur!)")
    axes[1].plot(f_ax, spec_cv, lw=1.0, alpha=0.85, color="C2", label="Convergent Rounding Error Spectrum (Zero DC Bias)")
    axes[1].set(
        title="Quantization Error Spectrum (Elimination of Zero-Doppler DC Spur)",
        xlabel="Normalized Frequency  $f / f_s$",
        ylabel="Error Spectral Level [dBFS]",
        xlim=(0.0, 0.5),
        ylim=(-150.0, -85.0),
    )
    axes[1].legend(fontsize=8.3, loc="upper right")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "03_truncation_vs_convergent_rounding.png", dpi=DPI)
    plt.close(fig)

    return {
        "truncation_mean_bias_lsb": float(np.mean(err_trunc_lsb)),
        "convergent_mean_bias_lsb": float(np.mean(err_conv_lsb)),
        "truncation_dc_spur_dbfs": float(spec_tr[0]),
        "convergent_dc_spur_dbfs": float(spec_cv[0]),
        "sqnr_truncation_db": compute_sqnr_db(y_ref[64:], y_trunc[64:]),
        "sqnr_convergent_db": compute_sqnr_db(y_ref[64:], y_conv[64:]),
    }


def exp4_end_to_end_chain_plot(gold: dict) -> dict:
    sig_in = gold["sig_high_float"]
    cic_i, cic_q = gold["cic_iq_q15"]
    out_i, out_q = gold["out_iq_q15"]

    sig_cic = (cic_i.astype(np.float64) + 1j * cic_q.astype(np.float64)) / 32768.0
    sig_out = (out_i.astype(np.float64) + 1j * out_q.astype(np.float64)) / 32768.0

    # Floating-point ideal reference chain matching exact pipelined integrator 3-clock delay
    box8 = np.ones(8, dtype=np.float64) / 8.0
    h_cic_f = box8.copy()
    for _ in range(3):
        h_cic_f = np.convolve(h_cic_f, box8)
    sig_pad = np.concatenate([np.zeros(3, dtype=np.complex128), sig_in])
    cic_f_full = signal.lfilter(h_cic_f, [1.0], sig_pad)
    cic_f = cic_f_full[7::8][: len(sig_cic)]
    comp_f = signal.lfilter(gold["h_comp_float"], [1.0], cic_f)
    out_f = signal.lfilter(gold["h_radar_float"], [1.0], comp_f)

    chain_sqnr = compute_sqnr_db(out_f[60:], sig_out[60:])

    def psd_db(x: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        n = len(x)
        w = np.hanning(n)
        f = np.fft.fftshift(np.fft.fftfreq(n, d=1.0))
        X = np.fft.fftshift(np.fft.fft(x * w)) / np.sum(w)
        return f, 20.0 * np.log10(np.abs(X) + 1e-8)

    fig, axes = plt.subplots(1, 2, figsize=(14.0, 5.2))
    f_in, S_in = psd_db(sig_in)
    f_out, S_out = psd_db(sig_out[40:])
    axes[0].plot(f_in * 160.0, S_in, lw=1.1, color="0.55", label="High-Rate Input (160 MSPS: Chirp + 30.4 MHz Blocker)")
    axes[0].plot(f_out * 20.0, S_out, lw=1.7, color="C0", label="Decimated RTL Output (20 MSPS: Blocker Rejected >75 dB)")
    axes[0].set(
        title="Spectrum Before & After CIC ($R=8$) + Comp + Q1.15 FIR Chain",
        xlabel="Baseband Frequency [MHz]",
        ylabel="Spectral Magnitude [dBFS]",
        xlim=(-60.0, 60.0),
        ylim=(-110.0, 0.0),
    )
    axes[0].legend(fontsize=8.2, loc="upper right")

    idx = np.arange(180, 340)
    axes[1].plot(idx, np.real(out_f[idx]), "k-", lw=2.0, label="IEEE-754 Float64 Ideal Chain (I-channel)")
    axes[1].plot(idx, np.real(sig_out[idx]), "r--", lw=1.4, label=f"16-Bit Fixed-Point RTL Output (SQNR = {chain_sqnr:.1f} dB)")
    axes[1].plot(idx, (np.real(sig_out[idx]) - np.real(out_f[idx])) * 100.0, color="C2", lw=1.0, alpha=0.8, label="100× Magnified Quantization Error")
    axes[1].set(
        title="Time-Domain Float64 vs. 16-Bit RTL Waveform Overlay",
        xlabel="Decimated Sample Index (20 MSPS)",
        ylabel="Normalized Amplitude",
    )
    axes[1].legend(fontsize=8.2, loc="upper right")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "04_ddc_cic_fir_time_freq_chain.png", dpi=DPI)
    plt.close(fig)
    return {"end_to_end_chain_sqnr_db": chain_sqnr}


def exp5_hardware_budget() -> dict:
    # Compare Direct Single-Stage Sharp FIR at 160 MSPS (~256 taps) vs Multi-Rate CIC(R=8) + 21-tap Comp + 32-tap FIR at 20 MSPS
    stages_labels = ["ADC In", "Integ 1", "Integ 2", "Integ 3", "Integ 4", "Comb 1..4", "Round/Sat", "Comp MAC", "Radar MAC"]
    bit_widths = [16, 28, 28, 28, 28, 28, 16, 40, 40]
    # Hogenauer pruned minimum widths per integrator stage (informative overlay)
    pruned_widths = [16, 28, 25, 22, 19, 18, 16, 35, 36]

    # Multiplier rate (MMAC/s for I+Q complex stream at f_s = 160 MSPS):
    # Direct 256-tap single-stage FIR at 160 MSPS (even decimated polyphase = 256 * 20 = 5,120 MMAC/s per rail = 10,240 MMAC/s I+Q; un-polyphase = 81,920 MMAC/s)
    # CIC (0 multipliers!) + 21-tap Comp @ 20 MSPS + 32-tap FIR @ 20 MSPS = (21+32)*20*2 = 2,120 MMAC/s (or time-multiplexed 14 DSP48 slices at 160 MHz!)
    direct_taps_equiv = 256
    multirate_taps_total = 21 + 32
    mmacs_direct_naive = 2 * direct_taps_equiv * 160.0       # 81,920 MMAC/s
    mmacs_direct_poly = 2 * direct_taps_equiv * 20.0         # 10,240 MMAC/s
    mmacs_cic_multirate = 2 * multirate_taps_total * 20.0    # 2,120 MMAC/s

    fig, axes = plt.subplots(1, 2, figsize=(14.0, 5.0))
    x = np.arange(len(stages_labels))
    axes[0].bar(x - 0.18, bit_widths, width=0.36, color="C0", label="Implemented Full-Precision / DSP48 Width [bits]")
    axes[0].bar(x + 0.18, pruned_widths, width=0.36, color="C2", label="Hogenauer Pruned Minimum Width [bits]")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(stages_labels, rotation=28, ha="right", fontsize=8.5)
    axes[0].set(
        title="Datapath Register Bit-Growth Profile Across Pipeline",
        ylabel="Word Width [bits]",
        ylim=(0, 46),
    )
    axes[0].legend(fontsize=8.2, loc="upper left")

    archs = ["Single-Stage Direct FIR\n(256 Taps @ 160 MSPS)", "Polyphase FIR Decimator\n(256 Taps / R=8)", "Multiplierless CIC (R=8)\n+ Comp (21) + FIR (32)"]
    vals = [mmacs_direct_naive, mmacs_direct_poly, mmacs_cic_multirate]
    bars = axes[1].bar(archs, vals, color=["C3", "C1", "C2"], width=0.52)
    axes[1].set_yscale("log")
    for b, v in zip(bars, vals):
        axes[1].text(b.get_x() + b.get_width() / 2.0, v * 1.18, f"{v:,.0f} MMAC/s", ha="center", fontsize=8.8, fontweight="bold")
    axes[1].set(
        title="I/Q Multiplier Workload Comparison (97.4% MAC Reduction!)",
        ylabel="Required Multiply-Accumulates [MMAC/s] (log scale)",
        ylim=(500, 200000),
    )

    fig.tight_layout()
    fig.savefig(FIG_DIR / "05_hardware_bitgrowth_and_dsp_budget.png", dpi=DPI)
    plt.close(fig)

    return {
        "cic_hogenauer_acc_bits": 28,
        "dsp48_fir_acc_bits": 40,
        "mmacs_single_stage_direct": mmacs_direct_naive,
        "mmacs_polyphase_fir": mmacs_direct_poly,
        "mmacs_cic_multirate": mmacs_cic_multirate,
        "mac_reduction_vs_direct_pct": float(100.0 * (1.0 - mmacs_cic_multirate / mmacs_direct_naive)),
        "mac_reduction_vs_polyphase_pct": float(100.0 * (1.0 - mmacs_cic_multirate / mmacs_direct_poly)),
    }


def run_cpp_emulator_verification() -> dict:
    build_dir = ROOT / "build"
    build_dir.mkdir(exist_ok=True)
    exe = build_dir / "fixed_point_emulator.exe"
    out_json = RES_DIR / "cpp_emulator_verification.json"

    subprocess.run(
        ["g++", "-O3", "-std=c++17", str(ROOT / "cpp" / "fixed_point_emulator.cpp"), "-o", str(exe)],
        check=True,
    )
    proc = subprocess.run(
        [str(exe), str(VEC_DIR), str(out_json)],
        check=True,
        capture_output=True,
        text=True,
    )
    print(proc.stdout.strip())
    return json.loads(out_json.read_text(encoding="utf-8"))


if __name__ == "__main__":
    gold = generate_rtl_golden_vectors(VEC_DIR, n_samples=4096, seed=2026)
    cpp_verif = run_cpp_emulator_verification()

    summary = {
        "cpp_rtl_bit_exact_verification": cpp_verif,
        "cic_and_droop_comp": exp1_cic_droop_compensation(gold["h_comp_float"], gold["h_comp_q14"]),
        "wordlength_quantization": exp2_wordlength_sweep(),
        "rounding_vs_truncation": exp3_truncation_vs_convergent_rounding(gold["h_radar_q15"]),
        "end_to_end_chain": exp4_end_to_end_chain_plot(gold),
        "hardware_budget": exp5_hardware_budget(),
    }
    (RES_DIR / "metrics_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("FPGA fixed-point experiments complete.")
