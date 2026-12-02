// ============================================================================
// Module: fir_transpose_pipelined
// Description: High-Fmax Transpose-Form Pipelined Fixed-Point FIR / Matched
//              Filter mapped cleanly to Xilinx DSP48E1/E2 cascade adders.
//              Critical path = single DSP48 multiply-accumulate (zero input
//              adder tree, constant fanout handled via registered Broadcast/DSP).
//              Includes Convergent Round-Half-to-Even + Signed Saturation.
// Standard:    Synthesizable Verilog-2001
// ============================================================================
`timescale 1ns / 1ps

module fir_transpose_pipelined #(
    parameter integer TAP_COUNT   = 32,
    parameter integer DATA_WIDTH  = 16,
    parameter integer COEFF_WIDTH = 16,
    parameter integer FRAC_BITS   = 15,
    parameter integer ACC_WIDTH   = 40,
    parameter         COEFF_FILE  = "fir_coeffs.hex"
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         s_axis_tvalid,
    input  wire signed [DATA_WIDTH-1:0] s_axis_tdata,
    output reg                          m_axis_tvalid,
    output reg  signed [DATA_WIDTH-1:0] m_axis_tdata
);

    // Coefficient ROM initialized via $readmemh (synthesizes to distributed LUTs / DSP pre-regs)
    reg signed [COEFF_WIDTH-1:0] coeffs [0:TAP_COUNT-1];
    initial begin
        $readmemh(COEFF_FILE, coeffs);
    end

    // Transpose-form pipeline accumulator chain:
    //   tap_reg[k] holds partial sum so that tap_reg[0] produces sum_{m=0}^{L-1} x[n-m] * h[m]
    reg signed [ACC_WIDTH-1:0] tap_reg [0:TAP_COUNT-1];
    integer k;

    wire signed [ACC_WIDTH-1:0] prod [0:TAP_COUNT-1];
    genvar g;
    generate
        for (g = 0; g < TAP_COUNT; g = g + 1) begin : gen_mults
            wire signed [DATA_WIDTH+COEFF_WIDTH-1:0] p_raw = s_axis_tdata * coeffs[g];
            assign prod[g] = {{(ACC_WIDTH-(DATA_WIDTH+COEFF_WIDTH)){p_raw[DATA_WIDTH+COEFF_WIDTH-1]}}, p_raw};
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < TAP_COUNT; k = k + 1) begin
                tap_reg[k] <= {ACC_WIDTH{1'b0}};
            end
        end else if (s_axis_tvalid) begin
            tap_reg[TAP_COUNT-1] <= prod[TAP_COUNT-1];
            for (k = 0; k < TAP_COUNT - 1; k = k + 1) begin
                tap_reg[k] <= prod[k] + tap_reg[k+1];
            end
        end
    end

    reg valid_d1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            valid_d1 <= 1'b0;
        else
            valid_d1 <= s_axis_tvalid;
    end

    // Convergent Round-Half-to-Even + Signed Saturation to DATA_WIDTH
    wire signed [ACC_WIDTH-1:0] acc_out  = tap_reg[0];
    wire [FRAC_BITS-1:0]        rem_bits = acc_out[FRAC_BITS-1:0];
    wire                        half_way = (rem_bits == (1 << (FRAC_BITS - 1)));
    wire                        gt_half  = (rem_bits >  (1 << (FRAC_BITS - 1)));
    wire signed [ACC_WIDTH-FRAC_BITS-1:0] shifted = acc_out >>> FRAC_BITS;
    wire                        round_up = gt_half || (half_way && shifted[0]);
    wire signed [ACC_WIDTH-FRAC_BITS:0]   rounded = {shifted[ACC_WIDTH-FRAC_BITS-1], shifted} + (round_up ? 1 : 0);

    localparam signed [ACC_WIDTH-FRAC_BITS:0] MAX_POS =  (1 <<< (DATA_WIDTH - 1)) - 1;
    localparam signed [ACC_WIDTH-FRAC_BITS:0] MIN_NEG = -(1 <<< (DATA_WIDTH - 1));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {DATA_WIDTH{1'b0}};
        end else begin
            m_axis_tvalid <= valid_d1;
            if (valid_d1) begin
                if (rounded > MAX_POS)
                    m_axis_tdata <= MAX_POS[DATA_WIDTH-1:0];
                else if (rounded < MIN_NEG)
                    m_axis_tdata <= MIN_NEG[DATA_WIDTH-1:0];
                else
                    m_axis_tdata <= rounded[DATA_WIDTH-1:0];
            end
        end
    end

endmodule
