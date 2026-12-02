// ============================================================================
// Self-Checking Testbench: tb_radar_chain_top
// Reads Golden I/Q stimulus (`sim_vectors/input_iq.hex`) and verifies exact
// bit-for-bit equality against C++17 / Python Golden Model (`golden_output_iq.hex`).
// ============================================================================
`timescale 1ns / 1ps

module tb_radar_chain_top;

    localparam integer N_IN  = 4096;
    localparam integer N_OUT = N_IN / 8;

    reg         clk = 1'b0;
    reg         rst_n = 1'b0;
    reg         s_valid = 1'b0;
    reg  signed [15:0] s_i = 16'sd0;
    reg  signed [15:0] s_q = 16'sd0;
    wire        m_valid;
    wire signed [15:0] m_i, m_q;

    always #2.5 clk = ~clk; // 200 MHz ADC clock

    reg [31:0] stim_mem   [0:N_IN-1];
    reg [31:0] golden_mem [0:N_OUT-1];

    radar_ddc_filter_chain_top dut (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(s_valid),
        .s_axis_tdata_i(s_i), .s_axis_tdata_q(s_q),
        .m_axis_tvalid(m_valid),
        .m_axis_tdata_i(m_i), .m_axis_tdata_q(m_q)
    );

    integer idx_in, idx_out, err_cnt;
    reg signed [15:0] exp_i, exp_q;

    initial begin
        $readmemh("sim_vectors/input_iq.hex", stim_mem);
        $readmemh("sim_vectors/golden_output_iq.hex", golden_mem);
        idx_out = 0;
        err_cnt = 0;

        #25 rst_n = 1'b1;
        @(posedge clk);

        for (idx_in = 0; idx_in < N_IN; idx_in = idx_in + 1) begin
            s_valid <= 1'b1;
            s_i     <= stim_mem[idx_in][31:16];
            s_q     <= stim_mem[idx_in][15:0];
            @(posedge clk);
        end
        s_valid <= 1'b0;

        repeat (64) @(posedge clk);

        if (idx_out == N_OUT && err_cnt == 0)
            $display("PASS: All %0d decimated I/Q samples matched golden model with 0 LSB error!", idx_out);
        else
            $display("FAIL: Checked %0d/%0d samples, errors = %0d", idx_out, N_OUT, err_cnt);
        $finish;
    end

    always @(posedge clk) begin
        if (rst_n && m_valid) begin
            exp_i = golden_mem[idx_out][31:16];
            exp_q = golden_mem[idx_out][15:0];
            if (m_i !== exp_i || m_q !== exp_q) begin
                $display("MISMATCH at out[%0d]: got (%0d, %0d) expected (%0d, %0d)",
                         idx_out, m_i, m_q, exp_i, exp_q);
                err_cnt = err_cnt + 1;
            end
            idx_out = idx_out + 1;
        end
    end

endmodule
