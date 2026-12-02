// ============================================================================
// Module: radar_ddc_filter_chain_top
// Description: Streaming Fixed-Point I/Q Radar Receiver Filter Chain:
//              4-Stage CIC Decimator (R=8) -> 21-Tap Inverse-Sinc Droop
//              Compensation FIR -> 32-Tap Transpose Pipelined Radar Filter.
// ============================================================================
`timescale 1ns / 1ps

module radar_ddc_filter_chain_top #(
    parameter integer DATA_WIDTH  = 16,
    parameter integer COMP_TAPS   = 21,
    parameter integer RADAR_TAPS  = 32,
    parameter         COMP_HEX    = "sim_vectors/comp_coeffs_q14.hex",
    parameter         RADAR_HEX   = "sim_vectors/radar_fir_coeffs_q15.hex"
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         s_axis_tvalid,
    input  wire signed [DATA_WIDTH-1:0] s_axis_tdata_i,
    input  wire signed [DATA_WIDTH-1:0] s_axis_tdata_q,
    output wire                         m_axis_tvalid,
    output wire signed [DATA_WIDTH-1:0] m_axis_tdata_i,
    output wire signed [DATA_WIDTH-1:0] m_axis_tdata_q
);

    wire                         cic_valid_i, cic_valid_q;
    wire signed [DATA_WIDTH-1:0] cic_data_i,  cic_data_q;
    wire                         comp_valid_i, comp_valid_q;
    wire signed [DATA_WIDTH-1:0] comp_data_i,  comp_data_q;
    wire                         out_valid_q;

    // Stage 1: 4-Stage Hogenauer CIC Decimator (R = 8, 28-bit internal registers)
    cic_decimator #(
        .DATA_WIDTH(DATA_WIDTH), .STAGES(4), .DECIM_FACTOR(8), .GROWTH_BITS(12)
    ) u_cic_i (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tdata(s_axis_tdata_i),
        .m_axis_tvalid(cic_valid_i),   .m_axis_tdata(cic_data_i)
    );

    cic_decimator #(
        .DATA_WIDTH(DATA_WIDTH), .STAGES(4), .DECIM_FACTOR(8), .GROWTH_BITS(12)
    ) u_cic_q (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tdata(s_axis_tdata_q),
        .m_axis_tvalid(cic_valid_q),   .m_axis_tdata(cic_data_q)
    );

    // Stage 2: CIC Passband Droop Compensation FIR (Q2.14 coefficients -> FRAC_BITS=14)
    fir_transpose_pipelined #(
        .TAP_COUNT(COMP_TAPS), .DATA_WIDTH(DATA_WIDTH), .COEFF_WIDTH(16),
        .FRAC_BITS(14), .ACC_WIDTH(40), .COEFF_FILE(COMP_HEX)
    ) u_comp_i (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(cic_valid_i),  .s_axis_tdata(cic_data_i),
        .m_axis_tvalid(comp_valid_i), .m_axis_tdata(comp_data_i)
    );

    fir_transpose_pipelined #(
        .TAP_COUNT(COMP_TAPS), .DATA_WIDTH(DATA_WIDTH), .COEFF_WIDTH(16),
        .FRAC_BITS(14), .ACC_WIDTH(40), .COEFF_FILE(COMP_HEX)
    ) u_comp_q (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(cic_valid_q),  .s_axis_tdata(cic_data_q),
        .m_axis_tvalid(comp_valid_q), .m_axis_tdata(comp_data_q)
    );

    // Stage 3: Transpose-Form Pipelined Radar Channel / Matched Filter (Q1.15 -> FRAC_BITS=15)
    fir_transpose_pipelined #(
        .TAP_COUNT(RADAR_TAPS), .DATA_WIDTH(DATA_WIDTH), .COEFF_WIDTH(16),
        .FRAC_BITS(15), .ACC_WIDTH(40), .COEFF_FILE(RADAR_HEX)
    ) u_fir_i (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(comp_valid_i), .s_axis_tdata(comp_data_i),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tdata(m_axis_tdata_i)
    );

    fir_transpose_pipelined #(
        .TAP_COUNT(RADAR_TAPS), .DATA_WIDTH(DATA_WIDTH), .COEFF_WIDTH(16),
        .FRAC_BITS(15), .ACC_WIDTH(40), .COEFF_FILE(RADAR_HEX)
    ) u_fir_q (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(comp_valid_q), .s_axis_tdata(comp_data_q),
        .m_axis_tvalid(out_valid_q),  .m_axis_tdata(m_axis_tdata_q)
    );

endmodule
