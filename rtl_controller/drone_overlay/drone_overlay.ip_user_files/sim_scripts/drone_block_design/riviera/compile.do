transcript off
onbreak {quit -force}
onerror {quit -force}
transcript on

vlib work
vlib riviera/xilinx_vip
vlib riviera/xpm
vlib riviera/axi_infrastructure_v1_1_0
vlib riviera/axi_vip_v1_1_22
vlib riviera/processing_system7_vip_v1_0_24
vlib riviera/xil_defaultlib
vlib riviera/proc_sys_reset_v5_0_17
vlib riviera/xbip_utils_v3_0_15
vlib riviera/axi_utils_v2_0_11
vlib riviera/xbip_pipe_v3_0_11
vlib riviera/xbip_dsp48_wrapper_v3_0_7
vlib riviera/mult_gen_v12_0_24
vlib riviera/floating_point_v7_1_21
vlib riviera/xlconstant_v1_1_10
vlib riviera/generic_baseblocks_v2_1_2
vlib riviera/fifo_generator_v13_2_14
vlib riviera/axi_data_fifo_v2_1_36
vlib riviera/axi_register_slice_v2_1_36
vlib riviera/axi_protocol_converter_v2_1_37
vlib riviera/axi_clock_converter_v2_1_35
vlib riviera/blk_mem_gen_v8_4_12
vlib riviera/axi_dwidth_converter_v2_1_37

vmap xilinx_vip riviera/xilinx_vip
vmap xpm riviera/xpm
vmap axi_infrastructure_v1_1_0 riviera/axi_infrastructure_v1_1_0
vmap axi_vip_v1_1_22 riviera/axi_vip_v1_1_22
vmap processing_system7_vip_v1_0_24 riviera/processing_system7_vip_v1_0_24
vmap xil_defaultlib riviera/xil_defaultlib
vmap proc_sys_reset_v5_0_17 riviera/proc_sys_reset_v5_0_17
vmap xbip_utils_v3_0_15 riviera/xbip_utils_v3_0_15
vmap axi_utils_v2_0_11 riviera/axi_utils_v2_0_11
vmap xbip_pipe_v3_0_11 riviera/xbip_pipe_v3_0_11
vmap xbip_dsp48_wrapper_v3_0_7 riviera/xbip_dsp48_wrapper_v3_0_7
vmap mult_gen_v12_0_24 riviera/mult_gen_v12_0_24
vmap floating_point_v7_1_21 riviera/floating_point_v7_1_21
vmap xlconstant_v1_1_10 riviera/xlconstant_v1_1_10
vmap generic_baseblocks_v2_1_2 riviera/generic_baseblocks_v2_1_2
vmap fifo_generator_v13_2_14 riviera/fifo_generator_v13_2_14
vmap axi_data_fifo_v2_1_36 riviera/axi_data_fifo_v2_1_36
vmap axi_register_slice_v2_1_36 riviera/axi_register_slice_v2_1_36
vmap axi_protocol_converter_v2_1_37 riviera/axi_protocol_converter_v2_1_37
vmap axi_clock_converter_v2_1_35 riviera/axi_clock_converter_v2_1_35
vmap blk_mem_gen_v8_4_12 riviera/blk_mem_gen_v8_4_12
vmap axi_dwidth_converter_v2_1_37 riviera/axi_dwidth_converter_v2_1_37

vlog -work xilinx_vip  -incr "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi4stream_vip_axi4streampc.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi_vip_axi4pc.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/xil_common_vip_pkg.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi4stream_vip_pkg.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi_vip_pkg.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi4stream_vip_if.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/axi_vip_if.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/clk_vip_if.sv" \
"/tools/xilinx/2025.2/data/xilinx_vip/hdl/rst_vip_if.sv" \

vlog -work xpm  -incr "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"/tools/xilinx/2025.2/data/ip/xpm/xpm_cdc/hdl/xpm_cdc.sv" \
"/tools/xilinx/2025.2/data/ip/xpm/xpm_memory/hdl/xpm_memory.sv" \

vcom -work xpm -93  -incr \
"/tools/xilinx/2025.2/data/ip/xpm/xpm_VCOMP.vhd" \

vlog -work axi_infrastructure_v1_1_0  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl/axi_infrastructure_v1_1_vl_rfs.v" \

vlog -work axi_vip_v1_1_22  -incr "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/b16a/hdl/axi_vip_v1_1_vl_rfs.sv" \

vlog -work processing_system7_vip_v1_0_24  -incr "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl/processing_system7_vip_v1_0_vl_rfs.sv" \

vlog -work xil_defaultlib  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../bd/drone_block_design/ip/drone_block_design_processing_system7_0_0/sim/drone_block_design_processing_system7_0_0.v" \

vcom -work proc_sys_reset_v5_0_17 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9438/hdl/proc_sys_reset_v5_0_vh_rfs.vhd" \

vcom -work xil_defaultlib -93  -incr \
"../../../bd/drone_block_design/ip/drone_block_design_rst_ps7_0_100M_2/sim/drone_block_design_rst_ps7_0_100M_2.vhd" \

vcom -work xbip_utils_v3_0_15 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/xbip_utils_v3_0_vh_rfs.vhd" \

vcom -work axi_utils_v2_0_11 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/axi_utils_v2_0_vh_rfs.vhd" \

vcom -work xbip_pipe_v3_0_11 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/xbip_pipe_v3_0_vh_rfs.vhd" \

vcom -work xbip_dsp48_wrapper_v3_0_7 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/xbip_dsp48_wrapper_v3_0_vh_rfs.vhd" \

vcom -work mult_gen_v12_0_24 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/mult_gen_v12_0_vh_rfs.vhd" \

vcom -work floating_point_v7_1_21 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/hdl/floating_point_v7_1_vh_rfs.vhd" \

vcom -work xil_defaultlib -93  -incr \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip/sim/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_faddfsub_32ns_32ns_32_5_full_dsp_1_ip/sim/sensor_fusion_faddfsub_32ns_32ns_32_5_full_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fcmp_32ns_32ns_1_2_no_dsp_1_ip/sim/sensor_fusion_fcmp_32ns_32ns_1_2_no_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fdiv_32ns_32ns_32_16_no_dsp_1_ip/sim/sensor_fusion_fdiv_32ns_32ns_32_16_no_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fmul_32ns_32ns_32_4_max_dsp_1_ip/sim/sensor_fusion_fmul_32ns_32ns_32_4_max_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fpext_32ns_64_2_no_dsp_1_ip/sim/sensor_fusion_fpext_32ns_64_2_no_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_frsqrt_32ns_32ns_32_11_full_dsp_1_ip/sim/sensor_fusion_frsqrt_32ns_32ns_32_11_full_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fsqrt_32ns_32ns_32_16_no_dsp_1_ip/sim/sensor_fusion_fsqrt_32ns_32ns_32_16_no_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_fsub_32ns_32ns_32_5_full_dsp_1_ip/sim/sensor_fusion_fsub_32ns_32ns_32_5_full_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_sitofp_32s_32_6_no_dsp_1_ip/sim/sensor_fusion_sitofp_32s_32_6_no_dsp_1_ip.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/hdl/ip/sensor_fusion_uitofp_32ns_32_6_no_dsp_1_ip/sim/sensor_fusion_uitofp_32ns_32_6_no_dsp_1_ip.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_atan2_cordic_float_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_atan2_generic_float_Pipeline_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_atan2_generic_float_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_bitselect_1ns_32ns_5ns_1_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_bitselect_1ns_40ns_6ns_1_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_bitselect_1ns_55ns_6ns_1_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_ctlz_30_30_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_ctlz_32_32_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_ctlz_40_40_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_ctlz_55_55_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fadd_32ns_32ns_32_5_full_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_faddfsub_32ns_32ns_32_5_full_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fcmp_32ns_32ns_1_2_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fdiv_32ns_32ns_32_16_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_flow_control_loop_pipe_sequential_init.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fmul_32ns_32ns_32_4_max_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fpext_32ns_64_2_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_frsqrt_32ns_32ns_32_11_full_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fsqrt_32ns_32ns_32_16_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_fsub_32ns_32ns_32_5_full_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_generic_asin_float_Pipeline_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_generic_asin_float_Pipeline_1_cordic_apfixed_circ_table_arctan_128_ROM_AUTO_1R.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_generic_asin_float_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_mul_15ns_15ns_30_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_mul_15ns_15s_30_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_mul_23s_22ns_45_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_mul_30s_29ns_58_2_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_mul_80s_24ns_80_5_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_AP_RAM_AUTO_1R1W.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_invS_RAM_AUTO_1R1W.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_120_1_VITIS_LOOP_122_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_139_5.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_238_1_VITIS_LOOP_240_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_254_4_VITIS_LOOP_256_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_270_7.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_280_8_VITIS_LOOP_282_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_294_11.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_308_13.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_Pipeline_VITIS_LOOP_337_18.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_ekf_vector_update_S_RAM_AUTO_1R1W.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_reset_cov_6x6.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_reset_cov_6x6_G_reset_RAM_AUTO_1R1W.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_reset_cov_6x6_Pipeline_VITIS_LOOP_120_1_VITIS_LOOP_122_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_reset_cov_6x6_Pipeline_VITIS_LOOP_139_5.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_p_anonymous_namespace_reset_cov_6x6_Pipeline_VITIS_LOOP_160_1_VITIS_LOOP_162_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_regslice_both.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_Pipeline_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_Pipeline_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_s.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_s_ref_4oPi_table_100_ROM_1P_LUTRAM_1R.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_s_second_order_float_sin_cos_K0_ROM_1P_LUTRAM_1R.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_s_second_order_float_sin_cos_K1_ROM_1P_LUTRAM_1R.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sin_or_cos_float_s_second_order_float_sin_cos_K2_ROM_1P_LUTRAM_1R.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sitofp_32s_32_6_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Outline_VITIS_LOOP_137_4.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_11.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_13.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_16.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_18.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_48_110.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_22.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_24.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_27.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_29.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_53_211.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_90_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_90_15.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_120_1_VITIS_LOOP_122_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_139_5.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_353_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_353_112.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_353_114.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_356_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_356_213.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_356_215.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_423_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_452_2.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_468_3_VITIS_LOOP_470_4.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_489_5.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_536_6.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_540_7.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_600_8.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_Pipeline_VITIS_LOOP_604_9.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_six_state_mekf_W_skew_RAM_AUTO_1R1W.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_7_2_32_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_7_2_32_1_1_x.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_9_2_32_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_9_3_32_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_11_4_55_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_13_3_32_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_17_3_1_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_sparsemux_33_4_1_1_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion_uitofp_32ns_32_6_no_dsp_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c2d0/hdl/vhdl/sensor_fusion.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_sensor_fusion_0_0/sim/drone_block_design_sensor_fusion_0_0.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller_mul_20s_32s_48_2_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller_mul_21s_32s_48_2_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller_mul_32s_32s_48_2_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller_mul_33s_24ns_48_2_1.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller_regslice_both.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/c8fc/hdl/vhdl/pid_controller.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_pid_controller_0_0/sim/drone_block_design_pid_controller_0_0.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9b84/hdl/vhdl/mixer_module_regslice_both.vhd" \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9b84/hdl/vhdl/mixer_module.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_mixer_module_0_0/sim/drone_block_design_mixer_module_0_0.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_util_ds_buf_0_0/util_ds_buf.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_util_ds_buf_0_0/sim/drone_block_design_util_ds_buf_0_0.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_util_ds_buf_1_0/sim/drone_block_design_util_ds_buf_1_0.vhd" \

vlog -work xlconstant_v1_1_10  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/a165/hdl/xlconstant_v1_1_vl_rfs.v" \

vlog -work xil_defaultlib  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../bd/drone_block_design/ip/drone_block_design_xlconstant_0_0/sim/drone_block_design_xlconstant_0_0.v" \
"../../../bd/drone_block_design/ip/drone_block_design_xlconstant_1_0/sim/drone_block_design_xlconstant_1_0.v" \

vcom -work xil_defaultlib -93  -incr \
"../../../bd/drone_block_design/ipshared/95a7/5de9/i2c_master.vhd" \
"../../../bd/drone_block_design/ipshared/95a7/3190/imu.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_imu_0_0/sim/drone_block_design_imu_0_0.vhd" \
"../../../bd/drone_block_design/ipshared/b602/d0e1/motor_controller.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_motor_controller_0_1/sim/drone_block_design_motor_controller_0_1.vhd" \
"../../../bd/drone_block_design/ipshared/5107/b257/control_manager.vhd" \
"../../../bd/drone_block_design/ip/drone_block_design_control_manager_0_0/sim/drone_block_design_control_manager_0_0.vhd" \

vlog -work generic_baseblocks_v2_1_2  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/0c28/hdl/generic_baseblocks_v2_1_vl_rfs.v" \

vlog -work fifo_generator_v13_2_14  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/d654/simulation/fifo_generator_vlog_beh.v" \

vcom -work fifo_generator_v13_2_14 -93  -incr \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/d654/hdl/fifo_generator_v13_2_rfs.vhd" \

vlog -work fifo_generator_v13_2_14  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/d654/hdl/fifo_generator_v13_2_rfs.v" \

vlog -work axi_data_fifo_v2_1_36  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/fb46/hdl/axi_data_fifo_v2_1_vl_rfs.v" \

vlog -work axi_register_slice_v2_1_36  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/bc4b/hdl/axi_register_slice_v2_1_vl_rfs.v" \

vlog -work axi_protocol_converter_v2_1_37  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/d98a/hdl/axi_protocol_converter_v2_1_vl_rfs.v" \

vlog -work axi_clock_converter_v2_1_35  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/e059/hdl/axi_clock_converter_v2_1_vl_rfs.v" \

vlog -work blk_mem_gen_v8_4_12  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/42f3/simulation/blk_mem_gen_v8_4.v" \

vlog -work axi_dwidth_converter_v2_1_37  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/21f8/hdl/axi_dwidth_converter_v2_1_vl_rfs.v" \

vlog -work xil_defaultlib  -incr -v2k5 "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/ec67/hdl" "+incdir+../../../../drone_overlay.gen/sources_1/bd/drone_block_design/ipshared/9a25/hdl" "+incdir+../../../../../../../../../../tools/xilinx/2025.2/data/rsb/busdef" "+incdir+/tools/xilinx/2025.2/data/xilinx_vip/include" -l xilinx_vip -l xpm -l axi_infrastructure_v1_1_0 -l axi_vip_v1_1_22 -l processing_system7_vip_v1_0_24 -l xil_defaultlib -l proc_sys_reset_v5_0_17 -l xbip_utils_v3_0_15 -l axi_utils_v2_0_11 -l xbip_pipe_v3_0_11 -l xbip_dsp48_wrapper_v3_0_7 -l mult_gen_v12_0_24 -l floating_point_v7_1_21 -l xlconstant_v1_1_10 -l generic_baseblocks_v2_1_2 -l fifo_generator_v13_2_14 -l axi_data_fifo_v2_1_36 -l axi_register_slice_v2_1_36 -l axi_protocol_converter_v2_1_37 -l axi_clock_converter_v2_1_35 -l blk_mem_gen_v8_4_12 -l axi_dwidth_converter_v2_1_37 \
"../../../bd/drone_block_design/ip/drone_block_design_axi_mem_intercon_imp_auto_us_0/sim/drone_block_design_axi_mem_intercon_imp_auto_us_0.v" \

vcom -work xil_defaultlib -93  -incr \
"../../../bd/drone_block_design/sim/drone_block_design.vhd" \

vlog -work xil_defaultlib \
"glbl.v"

