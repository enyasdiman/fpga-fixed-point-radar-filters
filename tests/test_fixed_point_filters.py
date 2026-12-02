"""Unit tests for FPGA Fixed-Point Radar DDC/CIC/FIR Filter Suite."""

import json
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from python.src import (  # noqa: E402
    cic_magnitude_response_db,
    compute_sqnr_db,
    design_cic_droop_compensator,
    hogenauer_cic_bit_width,
    quantize_q_format,
)


class FixedPointRadarFilterTests(unittest.TestCase):
    def test_hogenauer_bit_growth_formula(self):
        b_acc, growth = hogenauer_cic_bit_width(b_in=16, stages=4, decim_factor=8, diff_delay=1)
        self.assertEqual(growth, 12)
        self.assertEqual(b_acc, 28)

    def test_cic_droop_compensation_flatness(self):
        h_comp = design_cic_droop_compensator(num_taps=21, stages=4, decim_factor=8, passband_edge_low_rate=0.22)
        f_low = np.linspace(0.0, 0.22, 400)
        cic_db = cic_magnitude_response_db(f_low / 8.0, stages=4, decim_factor=8)
        H_c = np.exp(-1j * 2.0 * np.pi * f_low[:, None] * np.arange(len(h_comp))[None, :]) @ h_comp
        comp_db = 20.0 * np.log10(np.abs(H_c))
        ripple = float(np.max(np.abs(cic_db + comp_db)))
        self.assertLess(ripple, 0.15)

    def test_q15_sqnr_exceeds_85db(self):
        t = np.arange(4096, dtype=np.float64)
        s = 0.85 * np.exp(1j * 2.0 * np.pi * 0.061 * t)
        sq = (
            quantize_q_format(np.real(s), 16, 15, "convergent")
            + 1j * quantize_q_format(np.imag(s), 16, 15, "convergent")
        ) / 32768.0
        self.assertGreater(compute_sqnr_db(s, sq), 88.0)

    def test_zero_lsb_cpp_vs_python_emulator_agreement(self):
        verif_path = ROOT / "results" / "cpp_emulator_verification.json"
        self.assertTrue(verif_path.exists(), "Run python/run_experiments.py before unit tests.")
        data = json.loads(verif_path.read_text(encoding="utf-8"))
        self.assertEqual(data["max_lsb_error_vs_python_golden"], 0)
        self.assertEqual(data["mismatched_samples"], 0)


if __name__ == "__main__":
    unittest.main()
