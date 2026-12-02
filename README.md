# FPGA Fixed-Point Radar Receiver Filters (Verilog RTL, C++17 & Python)

Hardware-accurate **Fixed-Point Digital Receiver Filter Chain** for radar IF/baseband streams, implemented in **synthesizable Verilog-2001 RTL**, a **cycle- and bit-accurate C++17 hardware emulator**, and a **Python Golden Design & Quantization Suite**:
- **4-Stage Hogenauer CIC Decimator ($R=8, M=1$):** Multiplierless decimation with exact 28-bit two's-complement wrap-around safety (`B_acc = 16 + 4*log2(8) = 28 bits`).
- **21-Tap Q2.14 Inverse-Sinc Droop Compensation FIR:** Least-squares optimal (`firls`) passband equalizer reducing CIC droop from **`-2.76 dB` down to `±0.013 dB`**.
- **Transpose-Form Pipelined Q1.15 Radar FIR / Matched Filter:** High-$F_{\max}$ Xilinx DSP48E1/E2 cascade architecture with **Convergent Round-Half-to-Even** (eliminating `-0.5 LSB` truncation DC bias spurs by **`69.6 dB`**) and signed saturation.
- **0-LSB Bit-Exact Verification:** Verified across `4,096` complex ADC samples (`512` decimated I/Q outputs) with **`0 LSB` discrepancy** between Python Golden vectors and the C++17 RTL emulator, plus self-checking Verilog testbench (`tb_radar_chain_top.v`) and Xilinx Vivado synthesis script (`fpga/run_vivado_synth.tcl`).

> 🇹🇷 Detailed Turkish Technical Report: [`docs/TECHNICAL_REPORT_TR.md`](docs/TECHNICAL_REPORT_TR.md)

![CIC and Droop Compensation](docs/figures/01_cic_and_droop_compensation_response.png)

*Left: Wideband alias folding rejection of the 4-stage CIC ($R=8$) + periodic Q2.14 compensator. Right: Passband droop flattened from `-2.76 dB` to **`±0.013 dB`** across the radar chirp bandwidth.*

---

## Hardware Pipeline Architecture & Hogenauer Sizing

```mermaid
flowchart LR
    ADC["16-Bit I/Q Stream (160 MSPS, Q1.15)"] --> CIC["4-Stage Hogenauer CIC (28-Bit Modulo Wrap, R=8)"]
    CIC --> RND1["Convergent Round >>12 & Sat16 (20 MSPS)"]
    RND1 --> COMP["21-Tap Transpose FIR Droop Comp (Q2.14, 40-Bit DSP48)"]
    COMP --> FIR["32-Tap Transpose Pipelined Radar FIR (Q1.15, 40-Bit DSP48)"]
    FIR --> OUT["Clean Baseband Radar I/Q (80.1 dB Chain SQNR)"]
```

For an $N$-stage CIC decimator with rate-change factor $R$, differential delay $M$, and $B_{\mathrm{in}}$-bit signed two's-complement input, Hogenauer's theorem guarantees **exact comb unwrapping despite internal integrator wrap-around** if and only if every stage carries at least:

$$B_{\mathrm{acc}} = B_{\mathrm{in}} + \left\lceil N \log_2(R M) \right\rceil = 16 + 4 \log_2(8) = \mathbf{28\text{ bits}}$$

---

## Quantitative Fixed-Point & Hardware Benchmarks

### 1. Word-Length Sweep: ADC SQNR & 64-Tap Radar FIR Stopband Floor

| Word Length | Q-Format | Measured Complex SQNR [dB] | Theoretical SQNR [dB] | Achieved FIR Stopband SLL [dB] |
| :---: | :---: | ---: | ---: | ---: |
| **8-bit** | `Q1.7` | 48.51 | 48.51 | −38.46 dB *(quantization limited)* |
| **10-bit** | `Q1.9` | 60.47 | 60.55 | −49.68 dB |
| **12-bit** | `Q1.11` | 72.56 | 72.59 | −59.80 dB |
| **14-bit** | `Q1.13` | 84.40 | 84.63 | −73.88 dB |
| **16-bit** | `Q1.15` | **97.21** | 96.67 | **−82.33 dB** *(near Float64 −84.2 dB)* |
| **18-bit** | `Q1.17` | 108.67 | 108.71 | −83.16 dB |

![Wordlength Quantization](docs/figures/02_quantization_wordlength_vs_pslr_sqnr.png)

### 2. DSP48 Output Truncation vs. Convergent Round-Half-to-Even (`Q1.15`)

| Rounding Strategy | Mean Bias [LSB] | Zero-Doppler DC Spur [dBFS] | Output SQNR [dB] | Radar Impact |
| :--- | ---: | ---: | ---: | :--- |
| **Naive LSB Truncation** | −0.4997 LSB | −96.33 dBFS | 88.33 dB | Injects false zero-Doppler DC target! |
| **Convergent Round-Even** | **−0.00015 LSB** | **−165.91 dBFS** (**`-69.6 dB`**) | **94.41 dB** (`+6.1 dB`) | Zero bias; clean clutter notch floor |

![Truncation vs Convergent Rounding](docs/figures/03_truncation_vs_convergent_rounding.png)

### 3. End-to-End Hardware Chain & Multiplier Savings (`160 MSPS -> 20 MSPS`)

* **Bit-Exact Agreement:** `0 LSB` maximum error (`0 / 512` mismatched I/Q samples) between Python Golden Reference and C++17 RTL Emulator (`sim_vectors/golden_output_iq.hex`).
* **End-to-End 16-Bit Chain SQNR vs. IEEE-754 Float64:** **`80.13 dB`**.
* **Multiplier Workload Reduction:** Replaces an equivalent `81,920 MMAC/s` single-stage direct FIR (`10,240 MMAC/s` polyphase) with **`2,120 MMAC/s`** (**`97.4%` MAC reduction** vs. direct, **`79.3%`** vs. polyphase).

![End-to-End Chain](docs/figures/04_ddc_cic_fir_time_freq_chain.png)
![Hardware Budget](docs/figures/05_hardware_bitgrowth_and_dsp_budget.png)

---

## Repository Structure

```text
rtl/
  cic_decimator.v               # Parameterized Hogenauer CIC decimator (Verilog-2001)
  fir_transpose_pipelined.v     # DSP48-friendly Transpose-Form Pipelined FIR + Round-Even
  radar_ddc_filter_chain_top.v  # Streaming I/Q top-level pipeline
tb/
  tb_radar_chain_top.v          # Self-checking Verilog testbench against golden hex vectors
fpga/
  run_vivado_synth.tcl          # Xilinx Vivado Artix-7 synthesis & 250 MHz timing script
cpp/
  fixed_point_emulator.cpp      # Cycle- & bit-accurate C++17 hardware emulator
python/
  src/fixed_point_dsp.py        # Golden designer, firls compensator & hex generator
  run_experiments.py            # Generates vectors, runs C++ check & creates 5 300-DPI plots
sim_vectors/                    # Generated Q1.15 / Q2.14 hex stimulus & golden outputs
tests/
  test_fixed_point_filters.py   # Python unittest verification suite
```

## Quickstart

```bash
pip install -r requirements.txt
python python/run_experiments.py        # Generates hex vectors, compiles/runs C++17 check & figures
python -m unittest discover -s tests -v # 4/4 bit-exact & spectral flatness tests

# Optional Vivado Batch Synthesis:
# vivado -mode batch -source fpga/run_vivado_synth.tcl
```

## License
MIT
