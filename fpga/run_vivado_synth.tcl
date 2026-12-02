# =============================================================================
# Xilinx Vivado Non-Project Batch Synthesis & Timing Report Script
# Usage: vivado -mode batch -source fpga/run_vivado_synth.tcl
# Target: Xilinx Artix-7 (xc7a100tfgg484-2) @ 250 MHz ADC Sample Clock
# =============================================================================
set part_name "xc7a100tfgg484-2"
set out_dir   "./build_vivado"
file mkdir $out_dir

read_verilog [glob ./rtl/*.v]

synth_design -top radar_ddc_filter_chain_top -part $part_name -flatten_hierarchy rebuilt

# Constrain streaming radar IF/ADC clock to 250 MHz (4.0 ns period)
create_clock -period 4.000 -name clk [get_ports clk]

opt_design
report_utilization -file "$out_dir/utilization_synth.rpt"
report_timing_summary -delay_type max -max_paths 10 -file "$out_dir/timing_synth.rpt"

puts "Vivado synthesis complete. Reports saved to $out_dir/"
