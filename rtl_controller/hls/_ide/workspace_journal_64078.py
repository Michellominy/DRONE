# 2026-12-05T12:48:06.243568758
import vitis

client = vitis.create_client()
client.set_workspace(path="hls")

cfg = client.get_config_file(path="/home/xilinx/Documents/DRONE/fpga_controller/hls/sensor_fusion/hls_config.cfg")

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp"])

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp", "6-state_mekf.cpp"])

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp", "6-state_mekf.cpp", "common.cpp"])

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp", "6-state_mekf.cpp", "common.h"])

comp = client.get_component(name="sensor_fusion")
comp.run(operation="SYNTHESIS")

comp.run(operation="SYNTHESIS")

comp.run(operation="SYNTHESIS")

comp.run(operation="SYNTHESIS")

comp.run(operation="SYNTHESIS")

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp", "6-state_mekf.cpp", "common.h", "comp_filter.h"])

cfg.set_values(key="syn.file", values=["sensor_fusion.cpp", "sensor_fusion.h", "comp_filter.cpp", "6-state_mekf.cpp", "common.h", "comp_filter.h", "6-state_mekf.h"])

comp.run(operation="SYNTHESIS")

comp.run(operation="PACKAGE")

vitis.dispose()

