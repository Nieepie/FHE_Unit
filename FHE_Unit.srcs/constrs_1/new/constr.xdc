create_clock -period 6.000 -name sys_clk [get_ports clk_i]
set_input_delay -clock sys_clk 0.5 [all_inputs]
set_output_delay -clock sys_clk 0.5 [all_outputs]