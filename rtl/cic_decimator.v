// ============================================================================
// Module: cic_decimator
// Description: Parameterized N-Stage Hogenauer CIC Decimation Filter (M=1)
//              with AXI-Stream-style valid handshake, guaranteed wrap-around
//              safety, convergent round-half-to-even, and output saturation.
// Standard:    Synthesizable Verilog-2001 (Xilinx Artix-7 / UltraScale+ ready)
// ============================================================================
`timescale 1ns / 1ps

module cic_decimator #(
    parameter integer DATA_WIDTH   = 16,
    parameter integer STAGES       = 4,
    parameter integer DECIM_FACTOR = 8,
    parameter integer GROWTH_BITS  = 12,  // STAGES * clog2(DECIM_FACTOR) = 4 * 3
    parameter integer ACC_WIDTH    = DATA_WIDTH + GROWTH_BITS
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         s_axis_tvalid,
    input  wire signed [DATA_WIDTH-1:0] s_axis_tdata,
    output reg                          m_axis_tvalid,
    output reg  signed [DATA_WIDTH-1:0] m_axis_tdata
);

    // ------------------------------------------------------------------------
    // 1. High-Rate Integrator Section (Two's-Complement Modulo 2^ACC_WIDTH)
    // ------------------------------------------------------------------------
    reg signed [ACC_WIDTH-1:0] integ [0:STAGES-1];
    integer i;

    wire signed [ACC_WIDTH-1:0] din_ext = {{(ACC_WIDTH-DATA_WIDTH){s_axis_tdata[DATA_WIDTH-1]}}, s_axis_tdata};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < STAGES; i = i + 1) begin
                integ[i] <= {ACC_WIDTH{1'b0}};
            end
        end else if (s_axis_tvalid) begin
            integ[0] <= integ[0] + din_ext;
            for (i = 1; i < STAGES; i = i + 1) begin
                integ[i] <= integ[i] + integ[i-1];
            end
        end
    end

    // ------------------------------------------------------------------------
    // 2. Rate-Change Downsampler (1-of-R Strobe)
    // ------------------------------------------------------------------------
    reg [15:0] decim_cnt;
    reg        comb_ce;
    reg signed [ACC_WIDTH-1:0] ds_sample;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            decim_cnt <= 16'd0;
            comb_ce   <= 1'b0;
            ds_sample <= {ACC_WIDTH{1'b0}};
        end else begin
            comb_ce <= 1'b0;
            if (s_axis_tvalid) begin
                if (decim_cnt == DECIM_FACTOR - 1) begin
                    decim_cnt <= 16'd0;
                    comb_ce   <= 1'b1;
                    // Capture post-update integrator output for current sample
                    ds_sample <= integ[STAGES-1] + ((STAGES == 1) ? din_ext : integ[STAGES-2]);
                end else begin
                    decim_cnt <= decim_cnt + 16'd1;
                end
            end
        end
    end

    // Note: To ensure exact cycle-clean pipelining for arbitrary STAGES,
    // sample integ[STAGES-1] one cycle after decim_cnt wraps:
    reg decim_fire_d1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            decim_fire_d1 <= 1'b0;
        else
            decim_fire_d1 <= (s_axis_tvalid && (decim_cnt == DECIM_FACTOR - 1));
    end

    // ------------------------------------------------------------------------
    // 3. Low-Rate Comb Section (Differential Delay M = 1)
    // ------------------------------------------------------------------------
    reg signed [ACC_WIDTH-1:0] comb_dly [0:STAGES-1];
    reg signed [ACC_WIDTH-1:0] comb_val [0:STAGES];
    integer k;

    always @(*) begin
        comb_val[0] = integ[STAGES-1];
        for (k = 0; k < STAGES; k = k + 1) begin
            comb_val[k+1] = comb_val[k] - comb_dly[k];
        end
    end

    // Convergent round-half-to-even from ACC_WIDTH down by GROWTH_BITS
    wire signed [ACC_WIDTH-1:0] raw_out  = comb_val[STAGES];
    wire [GROWTH_BITS-1:0]      rem_bits = raw_out[GROWTH_BITS-1:0];
    wire                        half_way = (rem_bits == (1 << (GROWTH_BITS - 1)));
    wire                        gt_half  = (rem_bits >  (1 << (GROWTH_BITS - 1)));
    wire signed [ACC_WIDTH-GROWTH_BITS-1:0] shifted = raw_out >>> GROWTH_BITS;
    wire                        round_up = gt_half || (half_way && shifted[0]);
    wire signed [ACC_WIDTH-GROWTH_BITS:0]   rounded = {shifted[ACC_WIDTH-GROWTH_BITS-1], shifted} + (round_up ? 1 : 0);

    localparam signed [ACC_WIDTH-GROWTH_BITS:0] MAX_POS =  (1 <<< (DATA_WIDTH - 1)) - 1;
    localparam signed [ACC_WIDTH-GROWTH_BITS:0] MIN_NEG = -(1 <<< (DATA_WIDTH - 1));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < STAGES; k = k + 1) begin
                comb_dly[k] <= {ACC_WIDTH{1'b0}};
            end
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {DATA_WIDTH{1'b0}};
        end else begin
            m_axis_tvalid <= 1'b0;
            if (decim_fire_d1) begin
                for (k = 0; k < STAGES; k = k + 1) begin
                    comb_dly[k] <= comb_val[k];
                end
                m_axis_tvalid <= 1'b1;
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
