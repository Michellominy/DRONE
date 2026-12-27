--Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
--Copyright 2022-2025 Advanced Micro Devices, Inc. All Rights Reserved.
----------------------------------------------------------------------------------
--Tool Version: Vivado v.2025.2 (lin64) Build 6299465 Fri Nov 14 12:34:56 MST 2025
--Date        : Sun Dec 27 00:06:23 2026
--Host        : xilinx-Standard-PC-Q35-ICH9-2009 running 64-bit Ubuntu 24.04.5 LTS
--Command     : generate_target drone_block_design.bd
--Design      : drone_block_design
--Purpose     : IP block netlist
----------------------------------------------------------------------------------
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
library UNISIM;
use UNISIM.VCOMPONENTS.ALL;
entity flight_controller_imp_M8VBTD is
  port (
    S_AXI_ACLK : in STD_LOGIC;
    S_AXI_ARESETN : in STD_LOGIC;
    S_AXI_araddr : in STD_LOGIC;
    S_AXI_arready : out STD_LOGIC;
    S_AXI_arvalid : in STD_LOGIC;
    S_AXI_awaddr : in STD_LOGIC;
    S_AXI_awready : out STD_LOGIC;
    S_AXI_awvalid : in STD_LOGIC;
    S_AXI_bready : in STD_LOGIC;
    S_AXI_bresp : out STD_LOGIC;
    S_AXI_bvalid : out STD_LOGIC;
    S_AXI_rdata : out STD_LOGIC;
    S_AXI_rready : in STD_LOGIC;
    S_AXI_rresp : out STD_LOGIC;
    S_AXI_rvalid : out STD_LOGIC;
    S_AXI_wdata : in STD_LOGIC;
    S_AXI_wready : out STD_LOGIC;
    S_AXI_wstrb : in STD_LOGIC;
    S_AXI_wvalid : in STD_LOGIC;
    imu_int_0 : in STD_LOGIC;
    imu_scl : inout STD_LOGIC_VECTOR ( 0 to 0 );
    imu_sda : inout STD_LOGIC_VECTOR ( 0 to 0 );
    motor_pins_0 : out STD_LOGIC_VECTOR ( 3 downto 0 )
  );
end flight_controller_imp_M8VBTD;

architecture STRUCTURE of flight_controller_imp_M8VBTD is
  component drone_block_design_sensor_fusion_0_0 is
  port (
    ap_clk : in STD_LOGIC;
    ap_rst_n : in STD_LOGIC;
    ap_done : out STD_LOGIC;
    ap_idle : out STD_LOGIC;
    ap_ready : out STD_LOGIC;
    ap_start : in STD_LOGIC;
    imu_in_TDATA : in STD_LOGIC_VECTOR ( 255 downto 0 );
    imu_in_TKEEP : in STD_LOGIC_VECTOR ( 31 downto 0 );
    imu_in_TLAST : in STD_LOGIC_VECTOR ( 0 to 0 );
    imu_in_TREADY : out STD_LOGIC;
    imu_in_TSTRB : in STD_LOGIC_VECTOR ( 31 downto 0 );
    imu_in_TVALID : in STD_LOGIC;
    fusion_out_TDATA : out STD_LOGIC_VECTOR ( 127 downto 0 );
    fusion_out_TKEEP : out STD_LOGIC_VECTOR ( 15 downto 0 );
    fusion_out_TLAST : out STD_LOGIC_VECTOR ( 0 to 0 );
    fusion_out_TREADY : in STD_LOGIC;
    fusion_out_TSTRB : out STD_LOGIC_VECTOR ( 15 downto 0 );
    fusion_out_TVALID : out STD_LOGIC;
    roll : out STD_LOGIC_VECTOR ( 31 downto 0 );
    pitch : out STD_LOGIC_VECTOR ( 31 downto 0 );
    yaw : out STD_LOGIC_VECTOR ( 31 downto 0 );
    dt : out STD_LOGIC_VECTOR ( 31 downto 0 )
  );
  end component drone_block_design_sensor_fusion_0_0;
  component drone_block_design_pid_controller_0_0 is
  port (
    ap_clk : in STD_LOGIC;
    ap_rst_n : in STD_LOGIC;
    ap_done : out STD_LOGIC;
    ap_idle : out STD_LOGIC;
    ap_ready : out STD_LOGIC;
    ap_start : in STD_LOGIC;
    sensor_in_TDATA : in STD_LOGIC_VECTOR ( 127 downto 0 );
    sensor_in_TKEEP : in STD_LOGIC_VECTOR ( 15 downto 0 );
    sensor_in_TLAST : in STD_LOGIC_VECTOR ( 0 to 0 );
    sensor_in_TREADY : out STD_LOGIC;
    sensor_in_TSTRB : in STD_LOGIC_VECTOR ( 15 downto 0 );
    sensor_in_TVALID : in STD_LOGIC;
    correction_out_TDATA : out STD_LOGIC_VECTOR ( 127 downto 0 );
    correction_out_TKEEP : out STD_LOGIC_VECTOR ( 15 downto 0 );
    correction_out_TLAST : out STD_LOGIC_VECTOR ( 0 to 0 );
    correction_out_TREADY : in STD_LOGIC;
    correction_out_TSTRB : out STD_LOGIC_VECTOR ( 15 downto 0 );
    correction_out_TVALID : out STD_LOGIC;
    setpoint_roll : in STD_LOGIC_VECTOR ( 31 downto 0 );
    setpoint_pitch : in STD_LOGIC_VECTOR ( 31 downto 0 );
    setpoint_yaw : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_roll : in STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_roll : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_roll : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_pitch : in STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_pitch : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_pitch : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_yaw : in STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_yaw : in STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_yaw : in STD_LOGIC_VECTOR ( 31 downto 0 );
    reset_states : in STD_LOGIC
  );
  end component drone_block_design_pid_controller_0_0;
  component drone_block_design_mixer_module_0_0 is
  port (
    ap_clk : in STD_LOGIC;
    ap_rst_n : in STD_LOGIC;
    ap_done : out STD_LOGIC;
    ap_idle : out STD_LOGIC;
    ap_ready : out STD_LOGIC;
    ap_start : in STD_LOGIC;
    correction_in_TDATA : in STD_LOGIC_VECTOR ( 127 downto 0 );
    correction_in_TKEEP : in STD_LOGIC_VECTOR ( 15 downto 0 );
    correction_in_TLAST : in STD_LOGIC_VECTOR ( 0 to 0 );
    correction_in_TREADY : out STD_LOGIC;
    correction_in_TSTRB : in STD_LOGIC_VECTOR ( 15 downto 0 );
    correction_in_TVALID : in STD_LOGIC;
    motor_out_TDATA : out STD_LOGIC_VECTOR ( 127 downto 0 );
    motor_out_TKEEP : out STD_LOGIC_VECTOR ( 15 downto 0 );
    motor_out_TLAST : out STD_LOGIC_VECTOR ( 0 to 0 );
    motor_out_TREADY : in STD_LOGIC;
    motor_out_TSTRB : out STD_LOGIC_VECTOR ( 15 downto 0 );
    motor_out_TVALID : out STD_LOGIC;
    adj_throttle_m1 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m2 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m3 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m4 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_1 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_2 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_3 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_4 : out STD_LOGIC_VECTOR ( 31 downto 0 )
  );
  end component drone_block_design_mixer_module_0_0;
  component drone_block_design_util_ds_buf_0_0 is
  port (
    IOBUF_IO_T : in STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_I : in STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_O : out STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_IO : inout STD_LOGIC_VECTOR ( 0 to 0 )
  );
  end component drone_block_design_util_ds_buf_0_0;
  component drone_block_design_util_ds_buf_1_0 is
  port (
    IOBUF_IO_T : in STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_I : in STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_O : out STD_LOGIC_VECTOR ( 0 to 0 );
    IOBUF_IO_IO : inout STD_LOGIC_VECTOR ( 0 to 0 )
  );
  end component drone_block_design_util_ds_buf_1_0;
  component drone_block_design_xlconstant_0_0 is
  port (
    dout : out STD_LOGIC_VECTOR ( 0 to 0 )
  );
  end component drone_block_design_xlconstant_0_0;
  component drone_block_design_xlconstant_1_0 is
  port (
    dout : out STD_LOGIC_VECTOR ( 0 to 0 )
  );
  end component drone_block_design_xlconstant_1_0;
  component drone_block_design_imu_0_0 is
  port (
    clk : in STD_LOGIC;
    reset_n : in STD_LOGIC;
    imu_int : in STD_LOGIC;
    scl_i : in STD_LOGIC;
    scl_t : out STD_LOGIC;
    sda_i : in STD_LOGIC;
    sda_t : out STD_LOGIC;
    m_axis_tdata : out STD_LOGIC_VECTOR ( 255 downto 0 );
    m_axis_tvalid : out STD_LOGIC;
    m_axis_tready : in STD_LOGIC;
    m_axis_tlast : out STD_LOGIC;
    m_axis_tkeep : out STD_LOGIC_VECTOR ( 31 downto 0 );
    m_axis_tstrb : out STD_LOGIC_VECTOR ( 31 downto 0 );
    start_init : in STD_LOGIC;
    ready : out STD_LOGIC
  );
  end component drone_block_design_imu_0_0;
  component drone_block_design_motor_controller_0_1 is
  port (
    clk : in STD_LOGIC;
    rst : in STD_LOGIC;
    s_axis_tdata : in STD_LOGIC_VECTOR ( 127 downto 0 );
    s_axis_tvalid : in STD_LOGIC;
    s_axis_tready : out STD_LOGIC;
    start_init : in STD_LOGIC;
    ready : out STD_LOGIC;
    e_stop : in STD_LOGIC;
    motor_pins : out STD_LOGIC_VECTOR ( 3 downto 0 )
  );
  end component drone_block_design_motor_controller_0_1;
  component drone_block_design_control_manager_0_0 is
  port (
    S_AXI_ACLK : in STD_LOGIC;
    S_AXI_ARESETN : in STD_LOGIC;
    S_AXI_AWADDR : in STD_LOGIC_VECTOR ( 6 downto 0 );
    S_AXI_AWVALID : in STD_LOGIC;
    S_AXI_AWREADY : out STD_LOGIC;
    S_AXI_WDATA : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_WSTRB : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_WVALID : in STD_LOGIC;
    S_AXI_WREADY : out STD_LOGIC;
    S_AXI_BRESP : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_BVALID : out STD_LOGIC;
    S_AXI_BREADY : in STD_LOGIC;
    S_AXI_ARADDR : in STD_LOGIC_VECTOR ( 6 downto 0 );
    S_AXI_ARVALID : in STD_LOGIC;
    S_AXI_ARREADY : out STD_LOGIC;
    S_AXI_RDATA : out STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_RRESP : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_RVALID : out STD_LOGIC;
    S_AXI_RREADY : in STD_LOGIC;
    fusion_ap_start : out STD_LOGIC;
    pid_ap_start : out STD_LOGIC;
    mixer_ap_start : out STD_LOGIC;
    imu_start_init : out STD_LOGIC;
    pca_start_init : out STD_LOGIC;
    imu_ready : in STD_LOGIC;
    pca_ready : in STD_LOGIC;
    setpoint_roll : out STD_LOGIC_VECTOR ( 31 downto 0 );
    setpoint_pitch : out STD_LOGIC_VECTOR ( 31 downto 0 );
    setpoint_yaw : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_roll : out STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_roll : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_roll : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_pitch : out STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_pitch : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_pitch : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kp_yaw : out STD_LOGIC_VECTOR ( 31 downto 0 );
    ki_yaw : out STD_LOGIC_VECTOR ( 31 downto 0 );
    kd_yaw : out STD_LOGIC_VECTOR ( 31 downto 0 );
    pitch : in STD_LOGIC_VECTOR ( 31 downto 0 );
    roll : in STD_LOGIC_VECTOR ( 31 downto 0 );
    yaw : in STD_LOGIC_VECTOR ( 31 downto 0 );
    dt : in STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_1 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_2 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_3 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    motor_4 : in STD_LOGIC_VECTOR ( 31 downto 0 );
    reset_states : out STD_LOGIC;
    adj_throttle_m1 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m2 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m3 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    adj_throttle_m4 : out STD_LOGIC_VECTOR ( 31 downto 0 );
    e_stop_out : out STD_LOGIC
  );
  end component drone_block_design_control_manager_0_0;
  signal \^s_axi_bresp\ : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal \^s_axi_rdata\ : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal \^s_axi_rresp\ : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal control_manager_0_adj_throttle_m1 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_adj_throttle_m2 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_adj_throttle_m3 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_adj_throttle_m4 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_e_stop_out : STD_LOGIC;
  signal control_manager_0_fusion_ap_start : STD_LOGIC;
  signal control_manager_0_imu_start_init : STD_LOGIC;
  signal control_manager_0_kd_pitch : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_kd_roll : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_kd_yaw : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_ki_pitch : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_ki_roll : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_ki_yaw : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_kp_pitch : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_kp_roll : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_kp_yaw : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_mixer_ap_start : STD_LOGIC;
  signal control_manager_0_pca_start_init : STD_LOGIC;
  signal control_manager_0_pid_ap_start : STD_LOGIC;
  signal control_manager_0_reset_states : STD_LOGIC;
  signal control_manager_0_setpoint_pitch : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_setpoint_roll : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal control_manager_0_setpoint_yaw : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal imu_0_m_axis_TDATA : STD_LOGIC_VECTOR ( 255 downto 0 );
  signal imu_0_m_axis_TKEEP : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal imu_0_m_axis_TLAST : STD_LOGIC;
  signal imu_0_m_axis_TREADY : STD_LOGIC;
  signal imu_0_m_axis_TSTRB : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal imu_0_m_axis_TVALID : STD_LOGIC;
  signal imu_0_ready : STD_LOGIC;
  signal imu_0_scl_t : STD_LOGIC;
  signal imu_0_sda_t : STD_LOGIC;
  signal mixer_module_0_motor_1 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal mixer_module_0_motor_2 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal mixer_module_0_motor_3 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal mixer_module_0_motor_4 : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal mixer_module_0_motor_out_TDATA : STD_LOGIC_VECTOR ( 127 downto 0 );
  signal mixer_module_0_motor_out_TREADY : STD_LOGIC;
  signal mixer_module_0_motor_out_TVALID : STD_LOGIC;
  signal motor_controller_0_ready : STD_LOGIC;
  signal pid_controller_0_correction_out_TDATA : STD_LOGIC_VECTOR ( 127 downto 0 );
  signal pid_controller_0_correction_out_TKEEP : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal pid_controller_0_correction_out_TLAST : STD_LOGIC_VECTOR ( 0 to 0 );
  signal pid_controller_0_correction_out_TREADY : STD_LOGIC;
  signal pid_controller_0_correction_out_TSTRB : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal pid_controller_0_correction_out_TVALID : STD_LOGIC;
  signal sensor_fusion_0_dt : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal sensor_fusion_0_fusion_out_TDATA : STD_LOGIC_VECTOR ( 127 downto 0 );
  signal sensor_fusion_0_fusion_out_TKEEP : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal sensor_fusion_0_fusion_out_TLAST : STD_LOGIC_VECTOR ( 0 to 0 );
  signal sensor_fusion_0_fusion_out_TREADY : STD_LOGIC;
  signal sensor_fusion_0_fusion_out_TSTRB : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal sensor_fusion_0_fusion_out_TVALID : STD_LOGIC;
  signal sensor_fusion_0_pitch : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal sensor_fusion_0_roll : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal sensor_fusion_0_yaw : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal util_ds_buf_0_IOBUF_IO_O : STD_LOGIC_VECTOR ( 0 to 0 );
  signal util_ds_buf_1_IOBUF_IO_O : STD_LOGIC_VECTOR ( 0 to 0 );
  signal xlconstant_0_dout : STD_LOGIC_VECTOR ( 0 to 0 );
  signal xlconstant_1_dout : STD_LOGIC_VECTOR ( 0 to 0 );
  signal NLW_mixer_module_0_ap_done_UNCONNECTED : STD_LOGIC;
  signal NLW_mixer_module_0_ap_idle_UNCONNECTED : STD_LOGIC;
  signal NLW_mixer_module_0_ap_ready_UNCONNECTED : STD_LOGIC;
  signal NLW_mixer_module_0_motor_out_TKEEP_UNCONNECTED : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal NLW_mixer_module_0_motor_out_TLAST_UNCONNECTED : STD_LOGIC_VECTOR ( 0 to 0 );
  signal NLW_mixer_module_0_motor_out_TSTRB_UNCONNECTED : STD_LOGIC_VECTOR ( 15 downto 0 );
  signal NLW_pid_controller_0_ap_done_UNCONNECTED : STD_LOGIC;
  signal NLW_pid_controller_0_ap_idle_UNCONNECTED : STD_LOGIC;
  signal NLW_pid_controller_0_ap_ready_UNCONNECTED : STD_LOGIC;
  signal NLW_sensor_fusion_0_ap_done_UNCONNECTED : STD_LOGIC;
  signal NLW_sensor_fusion_0_ap_idle_UNCONNECTED : STD_LOGIC;
  signal NLW_sensor_fusion_0_ap_ready_UNCONNECTED : STD_LOGIC;
begin
  S_AXI_bresp <= \^s_axi_bresp\(0);
  S_AXI_rdata <= \^s_axi_rdata\(0);
  S_AXI_rresp <= \^s_axi_rresp\(0);
control_manager_0: component drone_block_design_control_manager_0_0
     port map (
      S_AXI_ACLK => S_AXI_ACLK,
      S_AXI_ARADDR(6) => S_AXI_araddr,
      S_AXI_ARADDR(5) => S_AXI_araddr,
      S_AXI_ARADDR(4) => S_AXI_araddr,
      S_AXI_ARADDR(3) => S_AXI_araddr,
      S_AXI_ARADDR(2) => S_AXI_araddr,
      S_AXI_ARADDR(1) => S_AXI_araddr,
      S_AXI_ARADDR(0) => S_AXI_araddr,
      S_AXI_ARESETN => S_AXI_ARESETN,
      S_AXI_ARREADY => S_AXI_arready,
      S_AXI_ARVALID => S_AXI_arvalid,
      S_AXI_AWADDR(6) => S_AXI_awaddr,
      S_AXI_AWADDR(5) => S_AXI_awaddr,
      S_AXI_AWADDR(4) => S_AXI_awaddr,
      S_AXI_AWADDR(3) => S_AXI_awaddr,
      S_AXI_AWADDR(2) => S_AXI_awaddr,
      S_AXI_AWADDR(1) => S_AXI_awaddr,
      S_AXI_AWADDR(0) => S_AXI_awaddr,
      S_AXI_AWREADY => S_AXI_awready,
      S_AXI_AWVALID => S_AXI_awvalid,
      S_AXI_BREADY => S_AXI_bready,
      S_AXI_BRESP(1 downto 0) => \^s_axi_bresp\(1 downto 0),
      S_AXI_BVALID => S_AXI_bvalid,
      S_AXI_RDATA(31 downto 0) => \^s_axi_rdata\(31 downto 0),
      S_AXI_RREADY => S_AXI_rready,
      S_AXI_RRESP(1 downto 0) => \^s_axi_rresp\(1 downto 0),
      S_AXI_RVALID => S_AXI_rvalid,
      S_AXI_WDATA(31) => S_AXI_wdata,
      S_AXI_WDATA(30) => S_AXI_wdata,
      S_AXI_WDATA(29) => S_AXI_wdata,
      S_AXI_WDATA(28) => S_AXI_wdata,
      S_AXI_WDATA(27) => S_AXI_wdata,
      S_AXI_WDATA(26) => S_AXI_wdata,
      S_AXI_WDATA(25) => S_AXI_wdata,
      S_AXI_WDATA(24) => S_AXI_wdata,
      S_AXI_WDATA(23) => S_AXI_wdata,
      S_AXI_WDATA(22) => S_AXI_wdata,
      S_AXI_WDATA(21) => S_AXI_wdata,
      S_AXI_WDATA(20) => S_AXI_wdata,
      S_AXI_WDATA(19) => S_AXI_wdata,
      S_AXI_WDATA(18) => S_AXI_wdata,
      S_AXI_WDATA(17) => S_AXI_wdata,
      S_AXI_WDATA(16) => S_AXI_wdata,
      S_AXI_WDATA(15) => S_AXI_wdata,
      S_AXI_WDATA(14) => S_AXI_wdata,
      S_AXI_WDATA(13) => S_AXI_wdata,
      S_AXI_WDATA(12) => S_AXI_wdata,
      S_AXI_WDATA(11) => S_AXI_wdata,
      S_AXI_WDATA(10) => S_AXI_wdata,
      S_AXI_WDATA(9) => S_AXI_wdata,
      S_AXI_WDATA(8) => S_AXI_wdata,
      S_AXI_WDATA(7) => S_AXI_wdata,
      S_AXI_WDATA(6) => S_AXI_wdata,
      S_AXI_WDATA(5) => S_AXI_wdata,
      S_AXI_WDATA(4) => S_AXI_wdata,
      S_AXI_WDATA(3) => S_AXI_wdata,
      S_AXI_WDATA(2) => S_AXI_wdata,
      S_AXI_WDATA(1) => S_AXI_wdata,
      S_AXI_WDATA(0) => S_AXI_wdata,
      S_AXI_WREADY => S_AXI_wready,
      S_AXI_WSTRB(3) => S_AXI_wstrb,
      S_AXI_WSTRB(2) => S_AXI_wstrb,
      S_AXI_WSTRB(1) => S_AXI_wstrb,
      S_AXI_WSTRB(0) => S_AXI_wstrb,
      S_AXI_WVALID => S_AXI_wvalid,
      adj_throttle_m1(31 downto 0) => control_manager_0_adj_throttle_m1(31 downto 0),
      adj_throttle_m2(31 downto 0) => control_manager_0_adj_throttle_m2(31 downto 0),
      adj_throttle_m3(31 downto 0) => control_manager_0_adj_throttle_m3(31 downto 0),
      adj_throttle_m4(31 downto 0) => control_manager_0_adj_throttle_m4(31 downto 0),
      dt(31 downto 0) => sensor_fusion_0_dt(31 downto 0),
      e_stop_out => control_manager_0_e_stop_out,
      fusion_ap_start => control_manager_0_fusion_ap_start,
      imu_ready => imu_0_ready,
      imu_start_init => control_manager_0_imu_start_init,
      kd_pitch(31 downto 0) => control_manager_0_kd_pitch(31 downto 0),
      kd_roll(31 downto 0) => control_manager_0_kd_roll(31 downto 0),
      kd_yaw(31 downto 0) => control_manager_0_kd_yaw(31 downto 0),
      ki_pitch(31 downto 0) => control_manager_0_ki_pitch(31 downto 0),
      ki_roll(31 downto 0) => control_manager_0_ki_roll(31 downto 0),
      ki_yaw(31 downto 0) => control_manager_0_ki_yaw(31 downto 0),
      kp_pitch(31 downto 0) => control_manager_0_kp_pitch(31 downto 0),
      kp_roll(31 downto 0) => control_manager_0_kp_roll(31 downto 0),
      kp_yaw(31 downto 0) => control_manager_0_kp_yaw(31 downto 0),
      mixer_ap_start => control_manager_0_mixer_ap_start,
      motor_1(31 downto 0) => mixer_module_0_motor_1(31 downto 0),
      motor_2(31 downto 0) => mixer_module_0_motor_2(31 downto 0),
      motor_3(31 downto 0) => mixer_module_0_motor_3(31 downto 0),
      motor_4(31 downto 0) => mixer_module_0_motor_4(31 downto 0),
      pca_ready => motor_controller_0_ready,
      pca_start_init => control_manager_0_pca_start_init,
      pid_ap_start => control_manager_0_pid_ap_start,
      pitch(31 downto 0) => sensor_fusion_0_pitch(31 downto 0),
      reset_states => control_manager_0_reset_states,
      roll(31 downto 0) => sensor_fusion_0_roll(31 downto 0),
      setpoint_pitch(31 downto 0) => control_manager_0_setpoint_pitch(31 downto 0),
      setpoint_roll(31 downto 0) => control_manager_0_setpoint_roll(31 downto 0),
      setpoint_yaw(31 downto 0) => control_manager_0_setpoint_yaw(31 downto 0),
      yaw(31 downto 0) => sensor_fusion_0_yaw(31 downto 0)
    );
imu_0: component drone_block_design_imu_0_0
     port map (
      clk => S_AXI_ACLK,
      imu_int => imu_int_0,
      m_axis_tdata(255 downto 0) => imu_0_m_axis_TDATA(255 downto 0),
      m_axis_tkeep(31 downto 0) => imu_0_m_axis_TKEEP(31 downto 0),
      m_axis_tlast => imu_0_m_axis_TLAST,
      m_axis_tready => imu_0_m_axis_TREADY,
      m_axis_tstrb(31 downto 0) => imu_0_m_axis_TSTRB(31 downto 0),
      m_axis_tvalid => imu_0_m_axis_TVALID,
      ready => imu_0_ready,
      reset_n => S_AXI_ARESETN,
      scl_i => util_ds_buf_0_IOBUF_IO_O(0),
      scl_t => imu_0_scl_t,
      sda_i => util_ds_buf_1_IOBUF_IO_O(0),
      sda_t => imu_0_sda_t,
      start_init => control_manager_0_imu_start_init
    );
mixer_module_0: component drone_block_design_mixer_module_0_0
     port map (
      adj_throttle_m1(31 downto 0) => control_manager_0_adj_throttle_m1(31 downto 0),
      adj_throttle_m2(31 downto 0) => control_manager_0_adj_throttle_m2(31 downto 0),
      adj_throttle_m3(31 downto 0) => control_manager_0_adj_throttle_m3(31 downto 0),
      adj_throttle_m4(31 downto 0) => control_manager_0_adj_throttle_m4(31 downto 0),
      ap_clk => S_AXI_ACLK,
      ap_done => NLW_mixer_module_0_ap_done_UNCONNECTED,
      ap_idle => NLW_mixer_module_0_ap_idle_UNCONNECTED,
      ap_ready => NLW_mixer_module_0_ap_ready_UNCONNECTED,
      ap_rst_n => S_AXI_ARESETN,
      ap_start => control_manager_0_mixer_ap_start,
      correction_in_TDATA(127 downto 0) => pid_controller_0_correction_out_TDATA(127 downto 0),
      correction_in_TKEEP(15 downto 0) => pid_controller_0_correction_out_TKEEP(15 downto 0),
      correction_in_TLAST(0) => pid_controller_0_correction_out_TLAST(0),
      correction_in_TREADY => pid_controller_0_correction_out_TREADY,
      correction_in_TSTRB(15 downto 0) => pid_controller_0_correction_out_TSTRB(15 downto 0),
      correction_in_TVALID => pid_controller_0_correction_out_TVALID,
      motor_1(31 downto 0) => mixer_module_0_motor_1(31 downto 0),
      motor_2(31 downto 0) => mixer_module_0_motor_2(31 downto 0),
      motor_3(31 downto 0) => mixer_module_0_motor_3(31 downto 0),
      motor_4(31 downto 0) => mixer_module_0_motor_4(31 downto 0),
      motor_out_TDATA(127 downto 0) => mixer_module_0_motor_out_TDATA(127 downto 0),
      motor_out_TKEEP(15 downto 0) => NLW_mixer_module_0_motor_out_TKEEP_UNCONNECTED(15 downto 0),
      motor_out_TLAST(0) => NLW_mixer_module_0_motor_out_TLAST_UNCONNECTED(0),
      motor_out_TREADY => mixer_module_0_motor_out_TREADY,
      motor_out_TSTRB(15 downto 0) => NLW_mixer_module_0_motor_out_TSTRB_UNCONNECTED(15 downto 0),
      motor_out_TVALID => mixer_module_0_motor_out_TVALID
    );
motor_controller_0: component drone_block_design_motor_controller_0_1
     port map (
      clk => S_AXI_ACLK,
      e_stop => control_manager_0_e_stop_out,
      motor_pins(3 downto 0) => motor_pins_0(3 downto 0),
      ready => motor_controller_0_ready,
      rst => S_AXI_ARESETN,
      s_axis_tdata(127 downto 0) => mixer_module_0_motor_out_TDATA(127 downto 0),
      s_axis_tready => mixer_module_0_motor_out_TREADY,
      s_axis_tvalid => mixer_module_0_motor_out_TVALID,
      start_init => control_manager_0_pca_start_init
    );
pid_controller_0: component drone_block_design_pid_controller_0_0
     port map (
      ap_clk => S_AXI_ACLK,
      ap_done => NLW_pid_controller_0_ap_done_UNCONNECTED,
      ap_idle => NLW_pid_controller_0_ap_idle_UNCONNECTED,
      ap_ready => NLW_pid_controller_0_ap_ready_UNCONNECTED,
      ap_rst_n => S_AXI_ARESETN,
      ap_start => control_manager_0_pid_ap_start,
      correction_out_TDATA(127 downto 0) => pid_controller_0_correction_out_TDATA(127 downto 0),
      correction_out_TKEEP(15 downto 0) => pid_controller_0_correction_out_TKEEP(15 downto 0),
      correction_out_TLAST(0) => pid_controller_0_correction_out_TLAST(0),
      correction_out_TREADY => pid_controller_0_correction_out_TREADY,
      correction_out_TSTRB(15 downto 0) => pid_controller_0_correction_out_TSTRB(15 downto 0),
      correction_out_TVALID => pid_controller_0_correction_out_TVALID,
      kd_pitch(31 downto 0) => control_manager_0_kd_pitch(31 downto 0),
      kd_roll(31 downto 0) => control_manager_0_kd_roll(31 downto 0),
      kd_yaw(31 downto 0) => control_manager_0_kd_yaw(31 downto 0),
      ki_pitch(31 downto 0) => control_manager_0_ki_pitch(31 downto 0),
      ki_roll(31 downto 0) => control_manager_0_ki_roll(31 downto 0),
      ki_yaw(31 downto 0) => control_manager_0_ki_yaw(31 downto 0),
      kp_pitch(31 downto 0) => control_manager_0_kp_pitch(31 downto 0),
      kp_roll(31 downto 0) => control_manager_0_kp_roll(31 downto 0),
      kp_yaw(31 downto 0) => control_manager_0_kp_yaw(31 downto 0),
      reset_states => control_manager_0_reset_states,
      sensor_in_TDATA(127 downto 0) => sensor_fusion_0_fusion_out_TDATA(127 downto 0),
      sensor_in_TKEEP(15 downto 0) => sensor_fusion_0_fusion_out_TKEEP(15 downto 0),
      sensor_in_TLAST(0) => sensor_fusion_0_fusion_out_TLAST(0),
      sensor_in_TREADY => sensor_fusion_0_fusion_out_TREADY,
      sensor_in_TSTRB(15 downto 0) => sensor_fusion_0_fusion_out_TSTRB(15 downto 0),
      sensor_in_TVALID => sensor_fusion_0_fusion_out_TVALID,
      setpoint_pitch(31 downto 0) => control_manager_0_setpoint_pitch(31 downto 0),
      setpoint_roll(31 downto 0) => control_manager_0_setpoint_roll(31 downto 0),
      setpoint_yaw(31 downto 0) => control_manager_0_setpoint_yaw(31 downto 0)
    );
sensor_fusion_0: component drone_block_design_sensor_fusion_0_0
     port map (
      ap_clk => S_AXI_ACLK,
      ap_done => NLW_sensor_fusion_0_ap_done_UNCONNECTED,
      ap_idle => NLW_sensor_fusion_0_ap_idle_UNCONNECTED,
      ap_ready => NLW_sensor_fusion_0_ap_ready_UNCONNECTED,
      ap_rst_n => S_AXI_ARESETN,
      ap_start => control_manager_0_fusion_ap_start,
      dt(31 downto 0) => sensor_fusion_0_dt(31 downto 0),
      fusion_out_TDATA(127 downto 0) => sensor_fusion_0_fusion_out_TDATA(127 downto 0),
      fusion_out_TKEEP(15 downto 0) => sensor_fusion_0_fusion_out_TKEEP(15 downto 0),
      fusion_out_TLAST(0) => sensor_fusion_0_fusion_out_TLAST(0),
      fusion_out_TREADY => sensor_fusion_0_fusion_out_TREADY,
      fusion_out_TSTRB(15 downto 0) => sensor_fusion_0_fusion_out_TSTRB(15 downto 0),
      fusion_out_TVALID => sensor_fusion_0_fusion_out_TVALID,
      imu_in_TDATA(255 downto 0) => imu_0_m_axis_TDATA(255 downto 0),
      imu_in_TKEEP(31 downto 0) => imu_0_m_axis_TKEEP(31 downto 0),
      imu_in_TLAST(0) => imu_0_m_axis_TLAST,
      imu_in_TREADY => imu_0_m_axis_TREADY,
      imu_in_TSTRB(31 downto 0) => imu_0_m_axis_TSTRB(31 downto 0),
      imu_in_TVALID => imu_0_m_axis_TVALID,
      pitch(31 downto 0) => sensor_fusion_0_pitch(31 downto 0),
      roll(31 downto 0) => sensor_fusion_0_roll(31 downto 0),
      yaw(31 downto 0) => sensor_fusion_0_yaw(31 downto 0)
    );
util_ds_buf_0: component drone_block_design_util_ds_buf_0_0
     port map (
      IOBUF_IO_I(0) => xlconstant_1_dout(0),
      IOBUF_IO_IO(0) => imu_scl(0),
      IOBUF_IO_O(0) => util_ds_buf_0_IOBUF_IO_O(0),
      IOBUF_IO_T(0) => imu_0_scl_t
    );
util_ds_buf_1: component drone_block_design_util_ds_buf_1_0
     port map (
      IOBUF_IO_I(0) => xlconstant_0_dout(0),
      IOBUF_IO_IO(0) => imu_sda(0),
      IOBUF_IO_O(0) => util_ds_buf_1_IOBUF_IO_O(0),
      IOBUF_IO_T(0) => imu_0_sda_t
    );
xlconstant_0: component drone_block_design_xlconstant_0_0
     port map (
      dout(0) => xlconstant_0_dout(0)
    );
xlconstant_1: component drone_block_design_xlconstant_1_0
     port map (
      dout(0) => xlconstant_1_dout(0)
    );
end STRUCTURE;
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
library UNISIM;
use UNISIM.VCOMPONENTS.ALL;
entity s00_couplers_imp_1QUQC6S is
  port (
    M_ACLK : in STD_LOGIC;
    M_ARESETN : in STD_LOGIC;
    M_AXI_araddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M_AXI_arburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_arcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_arlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_arlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_arprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_arqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_arready : in STD_LOGIC;
    M_AXI_arsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_arvalid : out STD_LOGIC;
    M_AXI_awaddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M_AXI_awburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_awcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_awlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_awlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_awprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_awqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_awready : in STD_LOGIC;
    M_AXI_awsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_awvalid : out STD_LOGIC;
    M_AXI_bready : out STD_LOGIC;
    M_AXI_bresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_bvalid : in STD_LOGIC;
    M_AXI_rdata : in STD_LOGIC_VECTOR ( 63 downto 0 );
    M_AXI_rlast : in STD_LOGIC;
    M_AXI_rready : out STD_LOGIC;
    M_AXI_rresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_rvalid : in STD_LOGIC;
    M_AXI_wdata : out STD_LOGIC_VECTOR ( 63 downto 0 );
    M_AXI_wlast : out STD_LOGIC;
    M_AXI_wready : in STD_LOGIC;
    M_AXI_wstrb : out STD_LOGIC_VECTOR ( 7 downto 0 );
    M_AXI_wvalid : out STD_LOGIC;
    S_ACLK : in STD_LOGIC;
    S_ARESETN : in STD_LOGIC;
    S_AXI_araddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_arburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_arcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_arid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    S_AXI_arlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_arlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_arprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_arqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_arready : out STD_LOGIC;
    S_AXI_arsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_arvalid : in STD_LOGIC;
    S_AXI_awaddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_awburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_awcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_awid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    S_AXI_awlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_awlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_awprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_awqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_awready : out STD_LOGIC;
    S_AXI_awsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_awvalid : in STD_LOGIC;
    S_AXI_bid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    S_AXI_bready : in STD_LOGIC;
    S_AXI_bresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_bvalid : out STD_LOGIC;
    S_AXI_rdata : out STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_rid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    S_AXI_rlast : out STD_LOGIC;
    S_AXI_rready : in STD_LOGIC;
    S_AXI_rresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_rvalid : out STD_LOGIC;
    S_AXI_wdata : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_wlast : in STD_LOGIC;
    S_AXI_wready : out STD_LOGIC;
    S_AXI_wstrb : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_wvalid : in STD_LOGIC
  );
end s00_couplers_imp_1QUQC6S;

architecture STRUCTURE of s00_couplers_imp_1QUQC6S is
  component drone_block_design_axi_mem_intercon_imp_auto_us_0 is
  port (
    s_axi_aclk : in STD_LOGIC;
    s_axi_aresetn : in STD_LOGIC;
    s_axi_awid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_awaddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_awlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_awsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    s_axi_awburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_awlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_awcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_awprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    s_axi_awqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_awvalid : in STD_LOGIC;
    s_axi_awready : out STD_LOGIC;
    s_axi_wdata : in STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_wstrb : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_wlast : in STD_LOGIC;
    s_axi_wvalid : in STD_LOGIC;
    s_axi_wready : out STD_LOGIC;
    s_axi_bid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_bresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_bvalid : out STD_LOGIC;
    s_axi_bready : in STD_LOGIC;
    s_axi_arid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_araddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_arlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_arsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    s_axi_arburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_arlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_arcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_arprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    s_axi_arqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    s_axi_arvalid : in STD_LOGIC;
    s_axi_arready : out STD_LOGIC;
    s_axi_rid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    s_axi_rdata : out STD_LOGIC_VECTOR ( 31 downto 0 );
    s_axi_rresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    s_axi_rlast : out STD_LOGIC;
    s_axi_rvalid : out STD_LOGIC;
    s_axi_rready : in STD_LOGIC;
    m_axi_awaddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    m_axi_awlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_awsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    m_axi_awburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_awlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_awcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_awprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    m_axi_awqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_awvalid : out STD_LOGIC;
    m_axi_awready : in STD_LOGIC;
    m_axi_wdata : out STD_LOGIC_VECTOR ( 63 downto 0 );
    m_axi_wstrb : out STD_LOGIC_VECTOR ( 7 downto 0 );
    m_axi_wlast : out STD_LOGIC;
    m_axi_wvalid : out STD_LOGIC;
    m_axi_wready : in STD_LOGIC;
    m_axi_bresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_bvalid : in STD_LOGIC;
    m_axi_bready : out STD_LOGIC;
    m_axi_araddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    m_axi_arlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_arsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    m_axi_arburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_arlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_arcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_arprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    m_axi_arqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    m_axi_arvalid : out STD_LOGIC;
    m_axi_arready : in STD_LOGIC;
    m_axi_rdata : in STD_LOGIC_VECTOR ( 63 downto 0 );
    m_axi_rresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    m_axi_rlast : in STD_LOGIC;
    m_axi_rvalid : in STD_LOGIC;
    m_axi_rready : out STD_LOGIC
  );
  end component drone_block_design_axi_mem_intercon_imp_auto_us_0;
begin
auto_us: component drone_block_design_axi_mem_intercon_imp_auto_us_0
     port map (
      m_axi_araddr(31 downto 0) => M_AXI_araddr(31 downto 0),
      m_axi_arburst(1 downto 0) => M_AXI_arburst(1 downto 0),
      m_axi_arcache(3 downto 0) => M_AXI_arcache(3 downto 0),
      m_axi_arlen(3 downto 0) => M_AXI_arlen(3 downto 0),
      m_axi_arlock(1 downto 0) => M_AXI_arlock(1 downto 0),
      m_axi_arprot(2 downto 0) => M_AXI_arprot(2 downto 0),
      m_axi_arqos(3 downto 0) => M_AXI_arqos(3 downto 0),
      m_axi_arready => M_AXI_arready,
      m_axi_arsize(2 downto 0) => M_AXI_arsize(2 downto 0),
      m_axi_arvalid => M_AXI_arvalid,
      m_axi_awaddr(31 downto 0) => M_AXI_awaddr(31 downto 0),
      m_axi_awburst(1 downto 0) => M_AXI_awburst(1 downto 0),
      m_axi_awcache(3 downto 0) => M_AXI_awcache(3 downto 0),
      m_axi_awlen(3 downto 0) => M_AXI_awlen(3 downto 0),
      m_axi_awlock(1 downto 0) => M_AXI_awlock(1 downto 0),
      m_axi_awprot(2 downto 0) => M_AXI_awprot(2 downto 0),
      m_axi_awqos(3 downto 0) => M_AXI_awqos(3 downto 0),
      m_axi_awready => M_AXI_awready,
      m_axi_awsize(2 downto 0) => M_AXI_awsize(2 downto 0),
      m_axi_awvalid => M_AXI_awvalid,
      m_axi_bready => M_AXI_bready,
      m_axi_bresp(1 downto 0) => M_AXI_bresp(1 downto 0),
      m_axi_bvalid => M_AXI_bvalid,
      m_axi_rdata(63 downto 0) => M_AXI_rdata(63 downto 0),
      m_axi_rlast => M_AXI_rlast,
      m_axi_rready => M_AXI_rready,
      m_axi_rresp(1 downto 0) => M_AXI_rresp(1 downto 0),
      m_axi_rvalid => M_AXI_rvalid,
      m_axi_wdata(63 downto 0) => M_AXI_wdata(63 downto 0),
      m_axi_wlast => M_AXI_wlast,
      m_axi_wready => M_AXI_wready,
      m_axi_wstrb(7 downto 0) => M_AXI_wstrb(7 downto 0),
      m_axi_wvalid => M_AXI_wvalid,
      s_axi_aclk => S_ACLK,
      s_axi_araddr(31 downto 0) => S_AXI_araddr(31 downto 0),
      s_axi_arburst(1 downto 0) => S_AXI_arburst(1 downto 0),
      s_axi_arcache(3 downto 0) => S_AXI_arcache(3 downto 0),
      s_axi_aresetn => S_ARESETN,
      s_axi_arid(11 downto 0) => S_AXI_arid(11 downto 0),
      s_axi_arlen(3 downto 0) => S_AXI_arlen(3 downto 0),
      s_axi_arlock(1 downto 0) => S_AXI_arlock(1 downto 0),
      s_axi_arprot(2 downto 0) => S_AXI_arprot(2 downto 0),
      s_axi_arqos(3 downto 0) => S_AXI_arqos(3 downto 0),
      s_axi_arready => S_AXI_arready,
      s_axi_arsize(2 downto 0) => S_AXI_arsize(2 downto 0),
      s_axi_arvalid => S_AXI_arvalid,
      s_axi_awaddr(31 downto 0) => S_AXI_awaddr(31 downto 0),
      s_axi_awburst(1 downto 0) => S_AXI_awburst(1 downto 0),
      s_axi_awcache(3 downto 0) => S_AXI_awcache(3 downto 0),
      s_axi_awid(11 downto 0) => S_AXI_awid(11 downto 0),
      s_axi_awlen(3 downto 0) => S_AXI_awlen(3 downto 0),
      s_axi_awlock(1 downto 0) => S_AXI_awlock(1 downto 0),
      s_axi_awprot(2 downto 0) => S_AXI_awprot(2 downto 0),
      s_axi_awqos(3 downto 0) => S_AXI_awqos(3 downto 0),
      s_axi_awready => S_AXI_awready,
      s_axi_awsize(2 downto 0) => S_AXI_awsize(2 downto 0),
      s_axi_awvalid => S_AXI_awvalid,
      s_axi_bid(11 downto 0) => S_AXI_bid(11 downto 0),
      s_axi_bready => S_AXI_bready,
      s_axi_bresp(1 downto 0) => S_AXI_bresp(1 downto 0),
      s_axi_bvalid => S_AXI_bvalid,
      s_axi_rdata(31 downto 0) => S_AXI_rdata(31 downto 0),
      s_axi_rid(11 downto 0) => S_AXI_rid(11 downto 0),
      s_axi_rlast => S_AXI_rlast,
      s_axi_rready => S_AXI_rready,
      s_axi_rresp(1 downto 0) => S_AXI_rresp(1 downto 0),
      s_axi_rvalid => S_AXI_rvalid,
      s_axi_wdata(31 downto 0) => S_AXI_wdata(31 downto 0),
      s_axi_wlast => S_AXI_wlast,
      s_axi_wready => S_AXI_wready,
      s_axi_wstrb(3 downto 0) => S_AXI_wstrb(3 downto 0),
      s_axi_wvalid => S_AXI_wvalid
    );
end STRUCTURE;
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
library UNISIM;
use UNISIM.VCOMPONENTS.ALL;
entity drone_block_design_axi_mem_intercon_0 is
  port (
    ACLK : in STD_LOGIC;
    ARESETN : in STD_LOGIC;
    M00_ACLK : in STD_LOGIC;
    M00_ARESETN : in STD_LOGIC;
    M00_AXI_araddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M00_AXI_arburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_arcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_arlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_arlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_arprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M00_AXI_arqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_arready : in STD_LOGIC;
    M00_AXI_arsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M00_AXI_arvalid : out STD_LOGIC;
    M00_AXI_awaddr : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M00_AXI_awburst : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_awcache : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_awlen : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_awlock : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_awprot : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M00_AXI_awqos : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M00_AXI_awready : in STD_LOGIC;
    M00_AXI_awsize : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M00_AXI_awvalid : out STD_LOGIC;
    M00_AXI_bready : out STD_LOGIC;
    M00_AXI_bresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_bvalid : in STD_LOGIC;
    M00_AXI_rdata : in STD_LOGIC_VECTOR ( 63 downto 0 );
    M00_AXI_rlast : in STD_LOGIC;
    M00_AXI_rready : out STD_LOGIC;
    M00_AXI_rresp : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M00_AXI_rvalid : in STD_LOGIC;
    M00_AXI_wdata : out STD_LOGIC_VECTOR ( 63 downto 0 );
    M00_AXI_wlast : out STD_LOGIC;
    M00_AXI_wready : in STD_LOGIC;
    M00_AXI_wstrb : out STD_LOGIC_VECTOR ( 7 downto 0 );
    M00_AXI_wvalid : out STD_LOGIC;
    M01_ACLK : in STD_LOGIC;
    M01_ARESETN : in STD_LOGIC;
    M02_ACLK : in STD_LOGIC;
    M02_ARESETN : in STD_LOGIC;
    S00_ACLK : in STD_LOGIC;
    S00_ARESETN : in STD_LOGIC;
    S00_AXI_araddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S00_AXI_arburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_arcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_arid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    S00_AXI_arlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_arlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_arprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S00_AXI_arqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_arready : out STD_LOGIC;
    S00_AXI_arsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S00_AXI_arvalid : in STD_LOGIC;
    S00_AXI_awaddr : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S00_AXI_awburst : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_awcache : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_awid : in STD_LOGIC_VECTOR ( 11 downto 0 );
    S00_AXI_awlen : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_awlock : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_awprot : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S00_AXI_awqos : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_awready : out STD_LOGIC;
    S00_AXI_awsize : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S00_AXI_awvalid : in STD_LOGIC;
    S00_AXI_bid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    S00_AXI_bready : in STD_LOGIC;
    S00_AXI_bresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_bvalid : out STD_LOGIC;
    S00_AXI_rdata : out STD_LOGIC_VECTOR ( 31 downto 0 );
    S00_AXI_rid : out STD_LOGIC_VECTOR ( 11 downto 0 );
    S00_AXI_rlast : out STD_LOGIC;
    S00_AXI_rready : in STD_LOGIC;
    S00_AXI_rresp : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S00_AXI_rvalid : out STD_LOGIC;
    S00_AXI_wdata : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S00_AXI_wlast : in STD_LOGIC;
    S00_AXI_wready : out STD_LOGIC;
    S00_AXI_wstrb : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S00_AXI_wvalid : in STD_LOGIC
  );
end drone_block_design_axi_mem_intercon_0;

architecture STRUCTURE of drone_block_design_axi_mem_intercon_0 is
begin
s00_couplers: entity work.s00_couplers_imp_1QUQC6S
     port map (
      M_ACLK => M00_ACLK,
      M_ARESETN => M00_ARESETN,
      M_AXI_araddr(31 downto 0) => M00_AXI_araddr(31 downto 0),
      M_AXI_arburst(1 downto 0) => M00_AXI_arburst(1 downto 0),
      M_AXI_arcache(3 downto 0) => M00_AXI_arcache(3 downto 0),
      M_AXI_arlen(3 downto 0) => M00_AXI_arlen(3 downto 0),
      M_AXI_arlock(1 downto 0) => M00_AXI_arlock(1 downto 0),
      M_AXI_arprot(2 downto 0) => M00_AXI_arprot(2 downto 0),
      M_AXI_arqos(3 downto 0) => M00_AXI_arqos(3 downto 0),
      M_AXI_arready => M00_AXI_arready,
      M_AXI_arsize(2 downto 0) => M00_AXI_arsize(2 downto 0),
      M_AXI_arvalid => M00_AXI_arvalid,
      M_AXI_awaddr(31 downto 0) => M00_AXI_awaddr(31 downto 0),
      M_AXI_awburst(1 downto 0) => M00_AXI_awburst(1 downto 0),
      M_AXI_awcache(3 downto 0) => M00_AXI_awcache(3 downto 0),
      M_AXI_awlen(3 downto 0) => M00_AXI_awlen(3 downto 0),
      M_AXI_awlock(1 downto 0) => M00_AXI_awlock(1 downto 0),
      M_AXI_awprot(2 downto 0) => M00_AXI_awprot(2 downto 0),
      M_AXI_awqos(3 downto 0) => M00_AXI_awqos(3 downto 0),
      M_AXI_awready => M00_AXI_awready,
      M_AXI_awsize(2 downto 0) => M00_AXI_awsize(2 downto 0),
      M_AXI_awvalid => M00_AXI_awvalid,
      M_AXI_bready => M00_AXI_bready,
      M_AXI_bresp(1 downto 0) => M00_AXI_bresp(1 downto 0),
      M_AXI_bvalid => M00_AXI_bvalid,
      M_AXI_rdata(63 downto 0) => M00_AXI_rdata(63 downto 0),
      M_AXI_rlast => M00_AXI_rlast,
      M_AXI_rready => M00_AXI_rready,
      M_AXI_rresp(1 downto 0) => M00_AXI_rresp(1 downto 0),
      M_AXI_rvalid => M00_AXI_rvalid,
      M_AXI_wdata(63 downto 0) => M00_AXI_wdata(63 downto 0),
      M_AXI_wlast => M00_AXI_wlast,
      M_AXI_wready => M00_AXI_wready,
      M_AXI_wstrb(7 downto 0) => M00_AXI_wstrb(7 downto 0),
      M_AXI_wvalid => M00_AXI_wvalid,
      S_ACLK => S00_ACLK,
      S_ARESETN => S00_ARESETN,
      S_AXI_araddr(31 downto 0) => S00_AXI_araddr(31 downto 0),
      S_AXI_arburst(1 downto 0) => S00_AXI_arburst(1 downto 0),
      S_AXI_arcache(3 downto 0) => S00_AXI_arcache(3 downto 0),
      S_AXI_arid(11 downto 0) => S00_AXI_arid(11 downto 0),
      S_AXI_arlen(3 downto 0) => S00_AXI_arlen(3 downto 0),
      S_AXI_arlock(1 downto 0) => S00_AXI_arlock(1 downto 0),
      S_AXI_arprot(2 downto 0) => S00_AXI_arprot(2 downto 0),
      S_AXI_arqos(3 downto 0) => S00_AXI_arqos(3 downto 0),
      S_AXI_arready => S00_AXI_arready,
      S_AXI_arsize(2 downto 0) => S00_AXI_arsize(2 downto 0),
      S_AXI_arvalid => S00_AXI_arvalid,
      S_AXI_awaddr(31 downto 0) => S00_AXI_awaddr(31 downto 0),
      S_AXI_awburst(1 downto 0) => S00_AXI_awburst(1 downto 0),
      S_AXI_awcache(3 downto 0) => S00_AXI_awcache(3 downto 0),
      S_AXI_awid(11 downto 0) => S00_AXI_awid(11 downto 0),
      S_AXI_awlen(3 downto 0) => S00_AXI_awlen(3 downto 0),
      S_AXI_awlock(1 downto 0) => S00_AXI_awlock(1 downto 0),
      S_AXI_awprot(2 downto 0) => S00_AXI_awprot(2 downto 0),
      S_AXI_awqos(3 downto 0) => S00_AXI_awqos(3 downto 0),
      S_AXI_awready => S00_AXI_awready,
      S_AXI_awsize(2 downto 0) => S00_AXI_awsize(2 downto 0),
      S_AXI_awvalid => S00_AXI_awvalid,
      S_AXI_bid(11 downto 0) => S00_AXI_bid(11 downto 0),
      S_AXI_bready => S00_AXI_bready,
      S_AXI_bresp(1 downto 0) => S00_AXI_bresp(1 downto 0),
      S_AXI_bvalid => S00_AXI_bvalid,
      S_AXI_rdata(31 downto 0) => S00_AXI_rdata(31 downto 0),
      S_AXI_rid(11 downto 0) => S00_AXI_rid(11 downto 0),
      S_AXI_rlast => S00_AXI_rlast,
      S_AXI_rready => S00_AXI_rready,
      S_AXI_rresp(1 downto 0) => S00_AXI_rresp(1 downto 0),
      S_AXI_rvalid => S00_AXI_rvalid,
      S_AXI_wdata(31 downto 0) => S00_AXI_wdata(31 downto 0),
      S_AXI_wlast => S00_AXI_wlast,
      S_AXI_wready => S00_AXI_wready,
      S_AXI_wstrb(3 downto 0) => S00_AXI_wstrb(3 downto 0),
      S_AXI_wvalid => S00_AXI_wvalid
    );
end STRUCTURE;
library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
library UNISIM;
use UNISIM.VCOMPONENTS.ALL;
entity drone_block_design is
  port (
    DDR_addr : inout STD_LOGIC_VECTOR ( 14 downto 0 );
    DDR_ba : inout STD_LOGIC_VECTOR ( 2 downto 0 );
    DDR_cas_n : inout STD_LOGIC;
    DDR_ck_n : inout STD_LOGIC;
    DDR_ck_p : inout STD_LOGIC;
    DDR_cke : inout STD_LOGIC;
    DDR_cs_n : inout STD_LOGIC;
    DDR_dm : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    DDR_dq : inout STD_LOGIC_VECTOR ( 31 downto 0 );
    DDR_dqs_n : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    DDR_dqs_p : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    DDR_odt : inout STD_LOGIC;
    DDR_ras_n : inout STD_LOGIC;
    DDR_reset_n : inout STD_LOGIC;
    DDR_we_n : inout STD_LOGIC;
    FIXED_IO_ddr_vrn : inout STD_LOGIC;
    FIXED_IO_ddr_vrp : inout STD_LOGIC;
    FIXED_IO_mio : inout STD_LOGIC_VECTOR ( 53 downto 0 );
    FIXED_IO_ps_clk : inout STD_LOGIC;
    FIXED_IO_ps_porb : inout STD_LOGIC;
    FIXED_IO_ps_srstb : inout STD_LOGIC;
    imu_int_0 : in STD_LOGIC;
    imu_scl : inout STD_LOGIC_VECTOR ( 0 to 0 );
    imu_sda : inout STD_LOGIC_VECTOR ( 0 to 0 );
    motor_pins_0 : out STD_LOGIC_VECTOR ( 3 downto 0 )
  );
  attribute CORE_GENERATION_INFO : string;
  attribute CORE_GENERATION_INFO of drone_block_design : entity is "drone_block_design,IP_Integrator,{x_ipVendor=xilinx.com,x_ipLibrary=BlockDiagram,x_ipName=drone_block_design,x_ipVersion=1.00.a,x_ipLanguage=VHDL,numBlks=16,numReposBlks=13,numNonXlnxBlks=3,numHierBlks=3,maxHierDepth=0,numSysgenBlks=0,numHlsBlks=3,numHdlrefBlks=0,numPkgbdBlks=0,bdsource=USER,da_axi4_cnt=37,da_clkrst_cnt=8,da_ps7_cnt=2,synth_mode=Hierarchical}";
  attribute HW_HANDOFF : string;
  attribute HW_HANDOFF of drone_block_design : entity is "drone_block_design.hwdef";
end drone_block_design;

architecture STRUCTURE of drone_block_design is
  component drone_block_design_processing_system7_0_0 is
  port (
    USB0_PORT_INDCTL : out STD_LOGIC_VECTOR ( 1 downto 0 );
    USB0_VBUS_PWRSELECT : out STD_LOGIC;
    USB0_VBUS_PWRFAULT : in STD_LOGIC;
    M_AXI_GP0_ARVALID : out STD_LOGIC;
    M_AXI_GP0_AWVALID : out STD_LOGIC;
    M_AXI_GP0_BREADY : out STD_LOGIC;
    M_AXI_GP0_RREADY : out STD_LOGIC;
    M_AXI_GP0_WLAST : out STD_LOGIC;
    M_AXI_GP0_WVALID : out STD_LOGIC;
    M_AXI_GP0_ARID : out STD_LOGIC_VECTOR ( 11 downto 0 );
    M_AXI_GP0_AWID : out STD_LOGIC_VECTOR ( 11 downto 0 );
    M_AXI_GP0_WID : out STD_LOGIC_VECTOR ( 11 downto 0 );
    M_AXI_GP0_ARBURST : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_ARLOCK : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_ARSIZE : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_GP0_AWBURST : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_AWLOCK : out STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_AWSIZE : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_GP0_ARPROT : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_GP0_AWPROT : out STD_LOGIC_VECTOR ( 2 downto 0 );
    M_AXI_GP0_ARADDR : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M_AXI_GP0_AWADDR : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M_AXI_GP0_WDATA : out STD_LOGIC_VECTOR ( 31 downto 0 );
    M_AXI_GP0_ARCACHE : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_ARLEN : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_ARQOS : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_AWCACHE : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_AWLEN : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_AWQOS : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_WSTRB : out STD_LOGIC_VECTOR ( 3 downto 0 );
    M_AXI_GP0_ACLK : in STD_LOGIC;
    M_AXI_GP0_ARREADY : in STD_LOGIC;
    M_AXI_GP0_AWREADY : in STD_LOGIC;
    M_AXI_GP0_BVALID : in STD_LOGIC;
    M_AXI_GP0_RLAST : in STD_LOGIC;
    M_AXI_GP0_RVALID : in STD_LOGIC;
    M_AXI_GP0_WREADY : in STD_LOGIC;
    M_AXI_GP0_BID : in STD_LOGIC_VECTOR ( 11 downto 0 );
    M_AXI_GP0_RID : in STD_LOGIC_VECTOR ( 11 downto 0 );
    M_AXI_GP0_BRESP : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_RRESP : in STD_LOGIC_VECTOR ( 1 downto 0 );
    M_AXI_GP0_RDATA : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_HP0_ARREADY : out STD_LOGIC;
    S_AXI_HP0_AWREADY : out STD_LOGIC;
    S_AXI_HP0_BVALID : out STD_LOGIC;
    S_AXI_HP0_RLAST : out STD_LOGIC;
    S_AXI_HP0_RVALID : out STD_LOGIC;
    S_AXI_HP0_WREADY : out STD_LOGIC;
    S_AXI_HP0_BRESP : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_RRESP : out STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_BID : out STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_RID : out STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_RDATA : out STD_LOGIC_VECTOR ( 63 downto 0 );
    S_AXI_HP0_RCOUNT : out STD_LOGIC_VECTOR ( 7 downto 0 );
    S_AXI_HP0_WCOUNT : out STD_LOGIC_VECTOR ( 7 downto 0 );
    S_AXI_HP0_RACOUNT : out STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_HP0_WACOUNT : out STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_ACLK : in STD_LOGIC;
    S_AXI_HP0_ARVALID : in STD_LOGIC;
    S_AXI_HP0_AWVALID : in STD_LOGIC;
    S_AXI_HP0_BREADY : in STD_LOGIC;
    S_AXI_HP0_RDISSUECAP1_EN : in STD_LOGIC;
    S_AXI_HP0_RREADY : in STD_LOGIC;
    S_AXI_HP0_WLAST : in STD_LOGIC;
    S_AXI_HP0_WRISSUECAP1_EN : in STD_LOGIC;
    S_AXI_HP0_WVALID : in STD_LOGIC;
    S_AXI_HP0_ARBURST : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_ARLOCK : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_ARSIZE : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_HP0_AWBURST : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_AWLOCK : in STD_LOGIC_VECTOR ( 1 downto 0 );
    S_AXI_HP0_AWSIZE : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_HP0_ARPROT : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_HP0_AWPROT : in STD_LOGIC_VECTOR ( 2 downto 0 );
    S_AXI_HP0_ARADDR : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_HP0_AWADDR : in STD_LOGIC_VECTOR ( 31 downto 0 );
    S_AXI_HP0_ARCACHE : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_ARLEN : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_ARQOS : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_AWCACHE : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_AWLEN : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_AWQOS : in STD_LOGIC_VECTOR ( 3 downto 0 );
    S_AXI_HP0_ARID : in STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_AWID : in STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_WID : in STD_LOGIC_VECTOR ( 5 downto 0 );
    S_AXI_HP0_WDATA : in STD_LOGIC_VECTOR ( 63 downto 0 );
    S_AXI_HP0_WSTRB : in STD_LOGIC_VECTOR ( 7 downto 0 );
    FCLK_CLK0 : out STD_LOGIC;
    FCLK_RESET0_N : out STD_LOGIC;
    MIO : inout STD_LOGIC_VECTOR ( 53 downto 0 );
    DDR_CAS_n : inout STD_LOGIC;
    DDR_CKE : inout STD_LOGIC;
    DDR_Clk_n : inout STD_LOGIC;
    DDR_Clk : inout STD_LOGIC;
    DDR_CS_n : inout STD_LOGIC;
    DDR_DRSTB : inout STD_LOGIC;
    DDR_ODT : inout STD_LOGIC;
    DDR_RAS_n : inout STD_LOGIC;
    DDR_WEB : inout STD_LOGIC;
    DDR_BankAddr : inout STD_LOGIC_VECTOR ( 2 downto 0 );
    DDR_Addr : inout STD_LOGIC_VECTOR ( 14 downto 0 );
    DDR_VRN : inout STD_LOGIC;
    DDR_VRP : inout STD_LOGIC;
    DDR_DM : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    DDR_DQ : inout STD_LOGIC_VECTOR ( 31 downto 0 );
    DDR_DQS_n : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    DDR_DQS : inout STD_LOGIC_VECTOR ( 3 downto 0 );
    PS_SRSTB : inout STD_LOGIC;
    PS_CLK : inout STD_LOGIC;
    PS_PORB : inout STD_LOGIC
  );
  end component drone_block_design_processing_system7_0_0;
  component drone_block_design_rst_ps7_0_100M_2 is
  port (
    slowest_sync_clk : in STD_LOGIC;
    ext_reset_in : in STD_LOGIC;
    aux_reset_in : in STD_LOGIC;
    mb_debug_sys_rst : in STD_LOGIC;
    dcm_locked : in STD_LOGIC;
    mb_reset : out STD_LOGIC;
    bus_struct_reset : out STD_LOGIC_VECTOR ( 0 to 0 );
    peripheral_reset : out STD_LOGIC_VECTOR ( 0 to 0 );
    interconnect_aresetn : out STD_LOGIC_VECTOR ( 0 to 0 );
    peripheral_aresetn : out STD_LOGIC_VECTOR ( 0 to 0 )
  );
  end component drone_block_design_rst_ps7_0_100M_2;
  signal axi_mem_intercon_M00_AXI_ARADDR : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARBURST : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARCACHE : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARLEN : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARLOCK : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARPROT : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARQOS : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARREADY : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_ARSIZE : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal axi_mem_intercon_M00_AXI_ARVALID : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_AWADDR : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWBURST : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWCACHE : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWLEN : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWLOCK : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWPROT : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWQOS : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWREADY : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_AWSIZE : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal axi_mem_intercon_M00_AXI_AWVALID : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_BREADY : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_BRESP : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_BVALID : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_RDATA : STD_LOGIC_VECTOR ( 63 downto 0 );
  signal axi_mem_intercon_M00_AXI_RLAST : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_RREADY : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_RRESP : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal axi_mem_intercon_M00_AXI_RVALID : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_WDATA : STD_LOGIC_VECTOR ( 63 downto 0 );
  signal axi_mem_intercon_M00_AXI_WLAST : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_WREADY : STD_LOGIC;
  signal axi_mem_intercon_M00_AXI_WSTRB : STD_LOGIC_VECTOR ( 7 downto 0 );
  signal axi_mem_intercon_M00_AXI_WVALID : STD_LOGIC;
  signal processing_system7_0_FCLK_CLK0 : STD_LOGIC;
  signal processing_system7_0_FCLK_RESET0_N : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_ARADDR : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARBURST : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARCACHE : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARID : STD_LOGIC_VECTOR ( 11 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARLEN : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARLOCK : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARPROT : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARQOS : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARREADY : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_ARSIZE : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal processing_system7_0_M_AXI_GP0_ARVALID : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_AWADDR : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWBURST : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWCACHE : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWID : STD_LOGIC_VECTOR ( 11 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWLEN : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWLOCK : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWPROT : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWQOS : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWREADY : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_AWSIZE : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal processing_system7_0_M_AXI_GP0_AWVALID : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_BID : STD_LOGIC_VECTOR ( 11 downto 0 );
  signal processing_system7_0_M_AXI_GP0_BREADY : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_BRESP : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_BVALID : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_RDATA : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal processing_system7_0_M_AXI_GP0_RID : STD_LOGIC_VECTOR ( 11 downto 0 );
  signal processing_system7_0_M_AXI_GP0_RLAST : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_RREADY : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_RRESP : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal processing_system7_0_M_AXI_GP0_RVALID : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_WDATA : STD_LOGIC_VECTOR ( 31 downto 0 );
  signal processing_system7_0_M_AXI_GP0_WLAST : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_WREADY : STD_LOGIC;
  signal processing_system7_0_M_AXI_GP0_WSTRB : STD_LOGIC_VECTOR ( 3 downto 0 );
  signal processing_system7_0_M_AXI_GP0_WVALID : STD_LOGIC;
  signal rst_ps7_0_100M_peripheral_aresetn : STD_LOGIC_VECTOR ( 0 to 0 );
  signal NLW_flight_controller_S_AXI_arready_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_awready_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_bresp_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_bvalid_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_rdata_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_rresp_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_rvalid_UNCONNECTED : STD_LOGIC;
  signal NLW_flight_controller_S_AXI_wready_UNCONNECTED : STD_LOGIC;
  signal NLW_processing_system7_0_USB0_VBUS_PWRSELECT_UNCONNECTED : STD_LOGIC;
  signal NLW_processing_system7_0_M_AXI_GP0_WID_UNCONNECTED : STD_LOGIC_VECTOR ( 11 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_BID_UNCONNECTED : STD_LOGIC_VECTOR ( 5 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_RACOUNT_UNCONNECTED : STD_LOGIC_VECTOR ( 2 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_RCOUNT_UNCONNECTED : STD_LOGIC_VECTOR ( 7 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_RID_UNCONNECTED : STD_LOGIC_VECTOR ( 5 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_WACOUNT_UNCONNECTED : STD_LOGIC_VECTOR ( 5 downto 0 );
  signal NLW_processing_system7_0_S_AXI_HP0_WCOUNT_UNCONNECTED : STD_LOGIC_VECTOR ( 7 downto 0 );
  signal NLW_processing_system7_0_USB0_PORT_INDCTL_UNCONNECTED : STD_LOGIC_VECTOR ( 1 downto 0 );
  signal NLW_rst_ps7_0_100M_mb_reset_UNCONNECTED : STD_LOGIC;
  signal NLW_rst_ps7_0_100M_bus_struct_reset_UNCONNECTED : STD_LOGIC_VECTOR ( 0 to 0 );
  signal NLW_rst_ps7_0_100M_interconnect_aresetn_UNCONNECTED : STD_LOGIC_VECTOR ( 0 to 0 );
  signal NLW_rst_ps7_0_100M_peripheral_reset_UNCONNECTED : STD_LOGIC_VECTOR ( 0 to 0 );
  attribute X_INTERFACE_INFO : string;
  attribute X_INTERFACE_INFO of DDR_cas_n : signal is "xilinx.com:interface:ddrx:1.0 DDR CAS_N";
  attribute X_INTERFACE_INFO of DDR_ck_n : signal is "xilinx.com:interface:ddrx:1.0 DDR CK_N";
  attribute X_INTERFACE_INFO of DDR_ck_p : signal is "xilinx.com:interface:ddrx:1.0 DDR CK_P";
  attribute X_INTERFACE_INFO of DDR_cke : signal is "xilinx.com:interface:ddrx:1.0 DDR CKE";
  attribute X_INTERFACE_INFO of DDR_cs_n : signal is "xilinx.com:interface:ddrx:1.0 DDR CS_N";
  attribute X_INTERFACE_INFO of DDR_odt : signal is "xilinx.com:interface:ddrx:1.0 DDR ODT";
  attribute X_INTERFACE_INFO of DDR_ras_n : signal is "xilinx.com:interface:ddrx:1.0 DDR RAS_N";
  attribute X_INTERFACE_INFO of DDR_reset_n : signal is "xilinx.com:interface:ddrx:1.0 DDR RESET_N";
  attribute X_INTERFACE_INFO of DDR_we_n : signal is "xilinx.com:interface:ddrx:1.0 DDR WE_N";
  attribute X_INTERFACE_INFO of FIXED_IO_ddr_vrn : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO DDR_VRN";
  attribute X_INTERFACE_MODE : string;
  attribute X_INTERFACE_MODE of FIXED_IO_ddr_vrn : signal is "Master";
  attribute X_INTERFACE_PARAMETER : string;
  attribute X_INTERFACE_PARAMETER of FIXED_IO_ddr_vrn : signal is "XIL_INTERFACENAME FIXED_IO, CAN_DEBUG false";
  attribute X_INTERFACE_INFO of FIXED_IO_ddr_vrp : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO DDR_VRP";
  attribute X_INTERFACE_INFO of FIXED_IO_ps_clk : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO PS_CLK";
  attribute X_INTERFACE_INFO of FIXED_IO_ps_porb : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO PS_PORB";
  attribute X_INTERFACE_INFO of FIXED_IO_ps_srstb : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO PS_SRSTB";
  attribute X_INTERFACE_INFO of DDR_addr : signal is "xilinx.com:interface:ddrx:1.0 DDR ADDR";
  attribute X_INTERFACE_MODE of DDR_addr : signal is "Master";
  attribute X_INTERFACE_PARAMETER of DDR_addr : signal is "XIL_INTERFACENAME DDR, AXI_ARBITRATION_SCHEME TDM, BURST_LENGTH 8, CAN_DEBUG false, CAS_LATENCY 11, CAS_WRITE_LATENCY 11, CS_ENABLED true, DATA_MASK_ENABLED true, DATA_WIDTH 8, MEMORY_TYPE COMPONENTS, MEM_ADDR_MAP ROW_COLUMN_BANK, SLOT Single, TIMEPERIOD_PS 1250";
  attribute X_INTERFACE_INFO of DDR_ba : signal is "xilinx.com:interface:ddrx:1.0 DDR BA";
  attribute X_INTERFACE_INFO of DDR_dm : signal is "xilinx.com:interface:ddrx:1.0 DDR DM";
  attribute X_INTERFACE_INFO of DDR_dq : signal is "xilinx.com:interface:ddrx:1.0 DDR DQ";
  attribute X_INTERFACE_INFO of DDR_dqs_n : signal is "xilinx.com:interface:ddrx:1.0 DDR DQS_N";
  attribute X_INTERFACE_INFO of DDR_dqs_p : signal is "xilinx.com:interface:ddrx:1.0 DDR DQS_P";
  attribute X_INTERFACE_INFO of FIXED_IO_mio : signal is "xilinx.com:display_processing_system7:fixedio:1.0 FIXED_IO MIO";
begin
axi_mem_intercon: entity work.drone_block_design_axi_mem_intercon_0
     port map (
      ACLK => processing_system7_0_FCLK_CLK0,
      ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      M00_ACLK => processing_system7_0_FCLK_CLK0,
      M00_ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      M00_AXI_araddr(31 downto 0) => axi_mem_intercon_M00_AXI_ARADDR(31 downto 0),
      M00_AXI_arburst(1 downto 0) => axi_mem_intercon_M00_AXI_ARBURST(1 downto 0),
      M00_AXI_arcache(3 downto 0) => axi_mem_intercon_M00_AXI_ARCACHE(3 downto 0),
      M00_AXI_arlen(3 downto 0) => axi_mem_intercon_M00_AXI_ARLEN(3 downto 0),
      M00_AXI_arlock(1 downto 0) => axi_mem_intercon_M00_AXI_ARLOCK(1 downto 0),
      M00_AXI_arprot(2 downto 0) => axi_mem_intercon_M00_AXI_ARPROT(2 downto 0),
      M00_AXI_arqos(3 downto 0) => axi_mem_intercon_M00_AXI_ARQOS(3 downto 0),
      M00_AXI_arready => axi_mem_intercon_M00_AXI_ARREADY,
      M00_AXI_arsize(2 downto 0) => axi_mem_intercon_M00_AXI_ARSIZE(2 downto 0),
      M00_AXI_arvalid => axi_mem_intercon_M00_AXI_ARVALID,
      M00_AXI_awaddr(31 downto 0) => axi_mem_intercon_M00_AXI_AWADDR(31 downto 0),
      M00_AXI_awburst(1 downto 0) => axi_mem_intercon_M00_AXI_AWBURST(1 downto 0),
      M00_AXI_awcache(3 downto 0) => axi_mem_intercon_M00_AXI_AWCACHE(3 downto 0),
      M00_AXI_awlen(3 downto 0) => axi_mem_intercon_M00_AXI_AWLEN(3 downto 0),
      M00_AXI_awlock(1 downto 0) => axi_mem_intercon_M00_AXI_AWLOCK(1 downto 0),
      M00_AXI_awprot(2 downto 0) => axi_mem_intercon_M00_AXI_AWPROT(2 downto 0),
      M00_AXI_awqos(3 downto 0) => axi_mem_intercon_M00_AXI_AWQOS(3 downto 0),
      M00_AXI_awready => axi_mem_intercon_M00_AXI_AWREADY,
      M00_AXI_awsize(2 downto 0) => axi_mem_intercon_M00_AXI_AWSIZE(2 downto 0),
      M00_AXI_awvalid => axi_mem_intercon_M00_AXI_AWVALID,
      M00_AXI_bready => axi_mem_intercon_M00_AXI_BREADY,
      M00_AXI_bresp(1 downto 0) => axi_mem_intercon_M00_AXI_BRESP(1 downto 0),
      M00_AXI_bvalid => axi_mem_intercon_M00_AXI_BVALID,
      M00_AXI_rdata(63 downto 0) => axi_mem_intercon_M00_AXI_RDATA(63 downto 0),
      M00_AXI_rlast => axi_mem_intercon_M00_AXI_RLAST,
      M00_AXI_rready => axi_mem_intercon_M00_AXI_RREADY,
      M00_AXI_rresp(1 downto 0) => axi_mem_intercon_M00_AXI_RRESP(1 downto 0),
      M00_AXI_rvalid => axi_mem_intercon_M00_AXI_RVALID,
      M00_AXI_wdata(63 downto 0) => axi_mem_intercon_M00_AXI_WDATA(63 downto 0),
      M00_AXI_wlast => axi_mem_intercon_M00_AXI_WLAST,
      M00_AXI_wready => axi_mem_intercon_M00_AXI_WREADY,
      M00_AXI_wstrb(7 downto 0) => axi_mem_intercon_M00_AXI_WSTRB(7 downto 0),
      M00_AXI_wvalid => axi_mem_intercon_M00_AXI_WVALID,
      M01_ACLK => processing_system7_0_FCLK_CLK0,
      M01_ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      M02_ACLK => processing_system7_0_FCLK_CLK0,
      M02_ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      S00_ACLK => processing_system7_0_FCLK_CLK0,
      S00_ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      S00_AXI_araddr(31 downto 0) => processing_system7_0_M_AXI_GP0_ARADDR(31 downto 0),
      S00_AXI_arburst(1 downto 0) => processing_system7_0_M_AXI_GP0_ARBURST(1 downto 0),
      S00_AXI_arcache(3 downto 0) => processing_system7_0_M_AXI_GP0_ARCACHE(3 downto 0),
      S00_AXI_arid(11 downto 0) => processing_system7_0_M_AXI_GP0_ARID(11 downto 0),
      S00_AXI_arlen(3 downto 0) => processing_system7_0_M_AXI_GP0_ARLEN(3 downto 0),
      S00_AXI_arlock(1 downto 0) => processing_system7_0_M_AXI_GP0_ARLOCK(1 downto 0),
      S00_AXI_arprot(2 downto 0) => processing_system7_0_M_AXI_GP0_ARPROT(2 downto 0),
      S00_AXI_arqos(3 downto 0) => processing_system7_0_M_AXI_GP0_ARQOS(3 downto 0),
      S00_AXI_arready => processing_system7_0_M_AXI_GP0_ARREADY,
      S00_AXI_arsize(2 downto 0) => processing_system7_0_M_AXI_GP0_ARSIZE(2 downto 0),
      S00_AXI_arvalid => processing_system7_0_M_AXI_GP0_ARVALID,
      S00_AXI_awaddr(31 downto 0) => processing_system7_0_M_AXI_GP0_AWADDR(31 downto 0),
      S00_AXI_awburst(1 downto 0) => processing_system7_0_M_AXI_GP0_AWBURST(1 downto 0),
      S00_AXI_awcache(3 downto 0) => processing_system7_0_M_AXI_GP0_AWCACHE(3 downto 0),
      S00_AXI_awid(11 downto 0) => processing_system7_0_M_AXI_GP0_AWID(11 downto 0),
      S00_AXI_awlen(3 downto 0) => processing_system7_0_M_AXI_GP0_AWLEN(3 downto 0),
      S00_AXI_awlock(1 downto 0) => processing_system7_0_M_AXI_GP0_AWLOCK(1 downto 0),
      S00_AXI_awprot(2 downto 0) => processing_system7_0_M_AXI_GP0_AWPROT(2 downto 0),
      S00_AXI_awqos(3 downto 0) => processing_system7_0_M_AXI_GP0_AWQOS(3 downto 0),
      S00_AXI_awready => processing_system7_0_M_AXI_GP0_AWREADY,
      S00_AXI_awsize(2 downto 0) => processing_system7_0_M_AXI_GP0_AWSIZE(2 downto 0),
      S00_AXI_awvalid => processing_system7_0_M_AXI_GP0_AWVALID,
      S00_AXI_bid(11 downto 0) => processing_system7_0_M_AXI_GP0_BID(11 downto 0),
      S00_AXI_bready => processing_system7_0_M_AXI_GP0_BREADY,
      S00_AXI_bresp(1 downto 0) => processing_system7_0_M_AXI_GP0_BRESP(1 downto 0),
      S00_AXI_bvalid => processing_system7_0_M_AXI_GP0_BVALID,
      S00_AXI_rdata(31 downto 0) => processing_system7_0_M_AXI_GP0_RDATA(31 downto 0),
      S00_AXI_rid(11 downto 0) => processing_system7_0_M_AXI_GP0_RID(11 downto 0),
      S00_AXI_rlast => processing_system7_0_M_AXI_GP0_RLAST,
      S00_AXI_rready => processing_system7_0_M_AXI_GP0_RREADY,
      S00_AXI_rresp(1 downto 0) => processing_system7_0_M_AXI_GP0_RRESP(1 downto 0),
      S00_AXI_rvalid => processing_system7_0_M_AXI_GP0_RVALID,
      S00_AXI_wdata(31 downto 0) => processing_system7_0_M_AXI_GP0_WDATA(31 downto 0),
      S00_AXI_wlast => processing_system7_0_M_AXI_GP0_WLAST,
      S00_AXI_wready => processing_system7_0_M_AXI_GP0_WREADY,
      S00_AXI_wstrb(3 downto 0) => processing_system7_0_M_AXI_GP0_WSTRB(3 downto 0),
      S00_AXI_wvalid => processing_system7_0_M_AXI_GP0_WVALID
    );
flight_controller: entity work.flight_controller_imp_M8VBTD
     port map (
      S_AXI_ACLK => processing_system7_0_FCLK_CLK0,
      S_AXI_ARESETN => rst_ps7_0_100M_peripheral_aresetn(0),
      S_AXI_araddr => '0',
      S_AXI_arready => NLW_flight_controller_S_AXI_arready_UNCONNECTED,
      S_AXI_arvalid => '0',
      S_AXI_awaddr => '0',
      S_AXI_awready => NLW_flight_controller_S_AXI_awready_UNCONNECTED,
      S_AXI_awvalid => '0',
      S_AXI_bready => '0',
      S_AXI_bresp => NLW_flight_controller_S_AXI_bresp_UNCONNECTED,
      S_AXI_bvalid => NLW_flight_controller_S_AXI_bvalid_UNCONNECTED,
      S_AXI_rdata => NLW_flight_controller_S_AXI_rdata_UNCONNECTED,
      S_AXI_rready => '0',
      S_AXI_rresp => NLW_flight_controller_S_AXI_rresp_UNCONNECTED,
      S_AXI_rvalid => NLW_flight_controller_S_AXI_rvalid_UNCONNECTED,
      S_AXI_wdata => '0',
      S_AXI_wready => NLW_flight_controller_S_AXI_wready_UNCONNECTED,
      S_AXI_wstrb => '1',
      S_AXI_wvalid => '0',
      imu_int_0 => imu_int_0,
      imu_scl(0) => imu_scl(0),
      imu_sda(0) => imu_sda(0),
      motor_pins_0(3 downto 0) => motor_pins_0(3 downto 0)
    );
processing_system7_0: component drone_block_design_processing_system7_0_0
     port map (
      DDR_Addr(14 downto 0) => DDR_addr(14 downto 0),
      DDR_BankAddr(2 downto 0) => DDR_ba(2 downto 0),
      DDR_CAS_n => DDR_cas_n,
      DDR_CKE => DDR_cke,
      DDR_CS_n => DDR_cs_n,
      DDR_Clk => DDR_ck_p,
      DDR_Clk_n => DDR_ck_n,
      DDR_DM(3 downto 0) => DDR_dm(3 downto 0),
      DDR_DQ(31 downto 0) => DDR_dq(31 downto 0),
      DDR_DQS(3 downto 0) => DDR_dqs_p(3 downto 0),
      DDR_DQS_n(3 downto 0) => DDR_dqs_n(3 downto 0),
      DDR_DRSTB => DDR_reset_n,
      DDR_ODT => DDR_odt,
      DDR_RAS_n => DDR_ras_n,
      DDR_VRN => FIXED_IO_ddr_vrn,
      DDR_VRP => FIXED_IO_ddr_vrp,
      DDR_WEB => DDR_we_n,
      FCLK_CLK0 => processing_system7_0_FCLK_CLK0,
      FCLK_RESET0_N => processing_system7_0_FCLK_RESET0_N,
      MIO(53 downto 0) => FIXED_IO_mio(53 downto 0),
      M_AXI_GP0_ACLK => processing_system7_0_FCLK_CLK0,
      M_AXI_GP0_ARADDR(31 downto 0) => processing_system7_0_M_AXI_GP0_ARADDR(31 downto 0),
      M_AXI_GP0_ARBURST(1 downto 0) => processing_system7_0_M_AXI_GP0_ARBURST(1 downto 0),
      M_AXI_GP0_ARCACHE(3 downto 0) => processing_system7_0_M_AXI_GP0_ARCACHE(3 downto 0),
      M_AXI_GP0_ARID(11 downto 0) => processing_system7_0_M_AXI_GP0_ARID(11 downto 0),
      M_AXI_GP0_ARLEN(3 downto 0) => processing_system7_0_M_AXI_GP0_ARLEN(3 downto 0),
      M_AXI_GP0_ARLOCK(1 downto 0) => processing_system7_0_M_AXI_GP0_ARLOCK(1 downto 0),
      M_AXI_GP0_ARPROT(2 downto 0) => processing_system7_0_M_AXI_GP0_ARPROT(2 downto 0),
      M_AXI_GP0_ARQOS(3 downto 0) => processing_system7_0_M_AXI_GP0_ARQOS(3 downto 0),
      M_AXI_GP0_ARREADY => processing_system7_0_M_AXI_GP0_ARREADY,
      M_AXI_GP0_ARSIZE(2 downto 0) => processing_system7_0_M_AXI_GP0_ARSIZE(2 downto 0),
      M_AXI_GP0_ARVALID => processing_system7_0_M_AXI_GP0_ARVALID,
      M_AXI_GP0_AWADDR(31 downto 0) => processing_system7_0_M_AXI_GP0_AWADDR(31 downto 0),
      M_AXI_GP0_AWBURST(1 downto 0) => processing_system7_0_M_AXI_GP0_AWBURST(1 downto 0),
      M_AXI_GP0_AWCACHE(3 downto 0) => processing_system7_0_M_AXI_GP0_AWCACHE(3 downto 0),
      M_AXI_GP0_AWID(11 downto 0) => processing_system7_0_M_AXI_GP0_AWID(11 downto 0),
      M_AXI_GP0_AWLEN(3 downto 0) => processing_system7_0_M_AXI_GP0_AWLEN(3 downto 0),
      M_AXI_GP0_AWLOCK(1 downto 0) => processing_system7_0_M_AXI_GP0_AWLOCK(1 downto 0),
      M_AXI_GP0_AWPROT(2 downto 0) => processing_system7_0_M_AXI_GP0_AWPROT(2 downto 0),
      M_AXI_GP0_AWQOS(3 downto 0) => processing_system7_0_M_AXI_GP0_AWQOS(3 downto 0),
      M_AXI_GP0_AWREADY => processing_system7_0_M_AXI_GP0_AWREADY,
      M_AXI_GP0_AWSIZE(2 downto 0) => processing_system7_0_M_AXI_GP0_AWSIZE(2 downto 0),
      M_AXI_GP0_AWVALID => processing_system7_0_M_AXI_GP0_AWVALID,
      M_AXI_GP0_BID(11 downto 0) => processing_system7_0_M_AXI_GP0_BID(11 downto 0),
      M_AXI_GP0_BREADY => processing_system7_0_M_AXI_GP0_BREADY,
      M_AXI_GP0_BRESP(1 downto 0) => processing_system7_0_M_AXI_GP0_BRESP(1 downto 0),
      M_AXI_GP0_BVALID => processing_system7_0_M_AXI_GP0_BVALID,
      M_AXI_GP0_RDATA(31 downto 0) => processing_system7_0_M_AXI_GP0_RDATA(31 downto 0),
      M_AXI_GP0_RID(11 downto 0) => processing_system7_0_M_AXI_GP0_RID(11 downto 0),
      M_AXI_GP0_RLAST => processing_system7_0_M_AXI_GP0_RLAST,
      M_AXI_GP0_RREADY => processing_system7_0_M_AXI_GP0_RREADY,
      M_AXI_GP0_RRESP(1 downto 0) => processing_system7_0_M_AXI_GP0_RRESP(1 downto 0),
      M_AXI_GP0_RVALID => processing_system7_0_M_AXI_GP0_RVALID,
      M_AXI_GP0_WDATA(31 downto 0) => processing_system7_0_M_AXI_GP0_WDATA(31 downto 0),
      M_AXI_GP0_WID(11 downto 0) => NLW_processing_system7_0_M_AXI_GP0_WID_UNCONNECTED(11 downto 0),
      M_AXI_GP0_WLAST => processing_system7_0_M_AXI_GP0_WLAST,
      M_AXI_GP0_WREADY => processing_system7_0_M_AXI_GP0_WREADY,
      M_AXI_GP0_WSTRB(3 downto 0) => processing_system7_0_M_AXI_GP0_WSTRB(3 downto 0),
      M_AXI_GP0_WVALID => processing_system7_0_M_AXI_GP0_WVALID,
      PS_CLK => FIXED_IO_ps_clk,
      PS_PORB => FIXED_IO_ps_porb,
      PS_SRSTB => FIXED_IO_ps_srstb,
      S_AXI_HP0_ACLK => processing_system7_0_FCLK_CLK0,
      S_AXI_HP0_ARADDR(31 downto 0) => axi_mem_intercon_M00_AXI_ARADDR(31 downto 0),
      S_AXI_HP0_ARBURST(1 downto 0) => axi_mem_intercon_M00_AXI_ARBURST(1 downto 0),
      S_AXI_HP0_ARCACHE(3 downto 0) => axi_mem_intercon_M00_AXI_ARCACHE(3 downto 0),
      S_AXI_HP0_ARID(5 downto 0) => B"000000",
      S_AXI_HP0_ARLEN(3 downto 0) => axi_mem_intercon_M00_AXI_ARLEN(3 downto 0),
      S_AXI_HP0_ARLOCK(1 downto 0) => axi_mem_intercon_M00_AXI_ARLOCK(1 downto 0),
      S_AXI_HP0_ARPROT(2 downto 0) => axi_mem_intercon_M00_AXI_ARPROT(2 downto 0),
      S_AXI_HP0_ARQOS(3 downto 0) => axi_mem_intercon_M00_AXI_ARQOS(3 downto 0),
      S_AXI_HP0_ARREADY => axi_mem_intercon_M00_AXI_ARREADY,
      S_AXI_HP0_ARSIZE(2 downto 0) => axi_mem_intercon_M00_AXI_ARSIZE(2 downto 0),
      S_AXI_HP0_ARVALID => axi_mem_intercon_M00_AXI_ARVALID,
      S_AXI_HP0_AWADDR(31 downto 0) => axi_mem_intercon_M00_AXI_AWADDR(31 downto 0),
      S_AXI_HP0_AWBURST(1 downto 0) => axi_mem_intercon_M00_AXI_AWBURST(1 downto 0),
      S_AXI_HP0_AWCACHE(3 downto 0) => axi_mem_intercon_M00_AXI_AWCACHE(3 downto 0),
      S_AXI_HP0_AWID(5 downto 0) => B"000000",
      S_AXI_HP0_AWLEN(3 downto 0) => axi_mem_intercon_M00_AXI_AWLEN(3 downto 0),
      S_AXI_HP0_AWLOCK(1 downto 0) => axi_mem_intercon_M00_AXI_AWLOCK(1 downto 0),
      S_AXI_HP0_AWPROT(2 downto 0) => axi_mem_intercon_M00_AXI_AWPROT(2 downto 0),
      S_AXI_HP0_AWQOS(3 downto 0) => axi_mem_intercon_M00_AXI_AWQOS(3 downto 0),
      S_AXI_HP0_AWREADY => axi_mem_intercon_M00_AXI_AWREADY,
      S_AXI_HP0_AWSIZE(2 downto 0) => axi_mem_intercon_M00_AXI_AWSIZE(2 downto 0),
      S_AXI_HP0_AWVALID => axi_mem_intercon_M00_AXI_AWVALID,
      S_AXI_HP0_BID(5 downto 0) => NLW_processing_system7_0_S_AXI_HP0_BID_UNCONNECTED(5 downto 0),
      S_AXI_HP0_BREADY => axi_mem_intercon_M00_AXI_BREADY,
      S_AXI_HP0_BRESP(1 downto 0) => axi_mem_intercon_M00_AXI_BRESP(1 downto 0),
      S_AXI_HP0_BVALID => axi_mem_intercon_M00_AXI_BVALID,
      S_AXI_HP0_RACOUNT(2 downto 0) => NLW_processing_system7_0_S_AXI_HP0_RACOUNT_UNCONNECTED(2 downto 0),
      S_AXI_HP0_RCOUNT(7 downto 0) => NLW_processing_system7_0_S_AXI_HP0_RCOUNT_UNCONNECTED(7 downto 0),
      S_AXI_HP0_RDATA(63 downto 0) => axi_mem_intercon_M00_AXI_RDATA(63 downto 0),
      S_AXI_HP0_RDISSUECAP1_EN => '0',
      S_AXI_HP0_RID(5 downto 0) => NLW_processing_system7_0_S_AXI_HP0_RID_UNCONNECTED(5 downto 0),
      S_AXI_HP0_RLAST => axi_mem_intercon_M00_AXI_RLAST,
      S_AXI_HP0_RREADY => axi_mem_intercon_M00_AXI_RREADY,
      S_AXI_HP0_RRESP(1 downto 0) => axi_mem_intercon_M00_AXI_RRESP(1 downto 0),
      S_AXI_HP0_RVALID => axi_mem_intercon_M00_AXI_RVALID,
      S_AXI_HP0_WACOUNT(5 downto 0) => NLW_processing_system7_0_S_AXI_HP0_WACOUNT_UNCONNECTED(5 downto 0),
      S_AXI_HP0_WCOUNT(7 downto 0) => NLW_processing_system7_0_S_AXI_HP0_WCOUNT_UNCONNECTED(7 downto 0),
      S_AXI_HP0_WDATA(63 downto 0) => axi_mem_intercon_M00_AXI_WDATA(63 downto 0),
      S_AXI_HP0_WID(5 downto 0) => B"000000",
      S_AXI_HP0_WLAST => axi_mem_intercon_M00_AXI_WLAST,
      S_AXI_HP0_WREADY => axi_mem_intercon_M00_AXI_WREADY,
      S_AXI_HP0_WRISSUECAP1_EN => '0',
      S_AXI_HP0_WSTRB(7 downto 0) => axi_mem_intercon_M00_AXI_WSTRB(7 downto 0),
      S_AXI_HP0_WVALID => axi_mem_intercon_M00_AXI_WVALID,
      USB0_PORT_INDCTL(1 downto 0) => NLW_processing_system7_0_USB0_PORT_INDCTL_UNCONNECTED(1 downto 0),
      USB0_VBUS_PWRFAULT => '0',
      USB0_VBUS_PWRSELECT => NLW_processing_system7_0_USB0_VBUS_PWRSELECT_UNCONNECTED
    );
rst_ps7_0_100M: component drone_block_design_rst_ps7_0_100M_2
     port map (
      aux_reset_in => '1',
      bus_struct_reset(0) => NLW_rst_ps7_0_100M_bus_struct_reset_UNCONNECTED(0),
      dcm_locked => '1',
      ext_reset_in => processing_system7_0_FCLK_RESET0_N,
      interconnect_aresetn(0) => NLW_rst_ps7_0_100M_interconnect_aresetn_UNCONNECTED(0),
      mb_debug_sys_rst => '0',
      mb_reset => NLW_rst_ps7_0_100M_mb_reset_UNCONNECTED,
      peripheral_aresetn(0) => rst_ps7_0_100M_peripheral_aresetn(0),
      peripheral_reset(0) => NLW_rst_ps7_0_100M_peripheral_reset_UNCONNECTED(0),
      slowest_sync_clk => processing_system7_0_FCLK_CLK0
    );
end STRUCTURE;
