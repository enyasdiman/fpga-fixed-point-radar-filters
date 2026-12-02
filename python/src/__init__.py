"""FPGA Fixed-Point Radar Receiver Filter Design & RTL Verification Package."""

from .fixed_point_dsp import (
    cic_magnitude_response_db,
    compute_sqnr_db,
    design_cic_droop_compensator,
    emulate_cic_decimator_rtl,
    emulate_fir_transpose_rtl,
    generate_rtl_golden_vectors,
    hogenauer_cic_bit_width,
    quantize_q_format,
    round_convergent_sat,
    saturate_int,
    truncate_sat,
    wrap_signed_int,
)

__all__ = [
    "hogenauer_cic_bit_width",
    "wrap_signed_int",
    "saturate_int",
    "round_convergent_sat",
    "truncate_sat",
    "quantize_q_format",
    "cic_magnitude_response_db",
    "design_cic_droop_compensator",
    "emulate_cic_decimator_rtl",
    "emulate_fir_transpose_rtl",
    "compute_sqnr_db",
    "generate_rtl_golden_vectors",
]
