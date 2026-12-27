import time
import struct
from pynq import Overlay, allocate
import numpy as np
from rtl_controller.drone.utils import float_to_fixed_q16_16


class FlightController:
    REG_STATE        = 0x00 # 0=IDLE, 1=INIT, 2=RUNNING, 3=E_STOP
    REG_THROTTLE_1   = 0x04 # Reg 1
    REG_THROTTLE_2   = 0x08 # Reg 2
    REG_THROTTLE_3   = 0x0C # Reg 3
    REG_THROTTLE_4   = 0x10 # Reg 4
    
    REG_SP_ROLL      = 0x14 # Reg 5
    REG_SP_PITCH     = 0x18 # Reg 6
    REG_SP_YAW       = 0x1C # Reg 7
    
    REG_KP_ROLL      = 0x20 # Reg 8
    REG_KI_ROLL      = 0x24 # Reg 9
    REG_KD_ROLL      = 0x28 # Reg 10
    
    REG_KP_PITCH     = 0x2C # Reg 11
    REG_KI_PITCH     = 0x30 # Reg 12
    REG_KD_PITCH     = 0x34 # Reg 13
    
    REG_KP_YAW       = 0x38 # Reg 14
    REG_KI_YAW       = 0x3C # Reg 15
    REG_KD_YAW       = 0x40 # Reg 16
    
    REG_RESET_STATES = 0x44 # Reg 17
    
    # --- Read-Only Telemetry Registers ---
    REG_STATUS       = 0x48 # Reg 18: bit0 = sensors_ready
    REG_PITCH        = 0x4C # Reg 19
    REG_ROLL         = 0x50 # Reg 20
    REG_YAW          = 0x54 # Reg 21
    REG_MOTOR_1      = 0x58 # Reg 22
    REG_MOTOR_2      = 0x5C # Reg 23
    REG_MOTOR_3      = 0x60 # Reg 24
    REG_MOTOR_4      = 0x64 # Reg 25
    REG_DT           = 0x68 # Reg 26
    REG_VERSION      = 0x6C # Reg 27: 0 = PID block assumes 100 Hz, 1 = PID block uses the real rate

    # Rate at which the PID really runs (IMU output data rate)
    PID_RATE_HZ = 1125.0

    # State Constants
    STATE_IDLE    = 0
    STATE_INIT    = 1
    STATE_RUNNING = 2
    STATE_ESTOP   = 3

    def __init__(self):
        overlay_path = "/home/xilinx/jupyter_notebooks/comp_drone_base_wrapper.bit"
        print(f"Loading Overlay {overlay_path}")
        ol = Overlay(overlay_path)
        self.control = ol.flight_controller.control_manager_0
        print("Overlay Loaded")
        
        # Gains are given in real units (ki per second, kd per deg/s). Older bitstreams compute
        # the I and D terms as if they ran at 100 Hz, so compensate when talking to one of them.
        rate_error = 1.0 if self.control.read(self.REG_VERSION) == 1 else self.PID_RATE_HZ / 100.0
        self.ki_scale = 1.0 / rate_error
        self.kd_scale = rate_error
        print(f"PID gain scaling: ki x{self.ki_scale:.4f}, kd x{self.kd_scale:.4f}")
        
        self.set_state(self.STATE_IDLE)
        self.set_throttles(0.0, 0.0, 0.0, 0.0)

    def write_float(self, offset, float_val):
        self.control.write(offset, float_to_fixed_q16_16(float_val))
        
    def read_fixed(self, offset):
        """Reads a 32-bit Q16.16 fixed-point integer and converts it to a Python float."""
        int_val = self.control.read(offset)
        # Convert to signed 32-bit integer (Two's complement)
        if int_val >= (1 << 31):
            int_val -= (1 << 32)
        # Divide by 2^16 (65536.0) to get the float representation
        return int_val / 65536.0

    def set_state(self, state):
        self.control.write(self.REG_STATE, state)

    def sensors_ready(self):
        """Returns True if both IMU and PCA hardware report ready."""
        status_reg = self.control.read(self.REG_STATUS)
        return bool(status_reg & 0x01)

    def initialize_system(self):
        """Commands INIT and waits for hardware to report ready."""
        print("Starting Initialization...")
        self.set_state(self.STATE_INIT)
        
        while True:
            if self.sensors_ready():
                print("Hardware Ready. Init Done !!")
                break

    def set_throttles(self, t1, t2, t3, t4):
        self.write_float(self.REG_THROTTLE_1, t1)
        self.write_float(self.REG_THROTTLE_2, t2)
        self.write_float(self.REG_THROTTLE_3, t3)
        self.write_float(self.REG_THROTTLE_4, t4)

    def set_setpoints(self, roll, pitch, yaw):
        self.write_float(self.REG_SP_ROLL, roll)
        self.write_float(self.REG_SP_PITCH, pitch)
        self.write_float(self.REG_SP_YAW, yaw)

    def set_pid_roll(self, kp, ki, kd):
        self.write_float(self.REG_KP_ROLL, kp)
        self.write_float(self.REG_KI_ROLL, ki * self.ki_scale)
        self.write_float(self.REG_KD_ROLL, kd * self.kd_scale)
    
    def set_pid_pitch(self, kp, ki, kd):
        self.write_float(self.REG_KP_PITCH, kp)
        self.write_float(self.REG_KI_PITCH, ki * self.ki_scale)
        self.write_float(self.REG_KD_PITCH, kd * self.kd_scale)
    
    def set_pid_yaw(self, kp, ki, kd):
        self.write_float(self.REG_KP_YAW, kp)
        self.write_float(self.REG_KI_YAW, ki * self.ki_scale)
        self.write_float(self.REG_KD_YAW, kd * self.kd_scale)
    
    def reset_pid_states(self):
        """Pulses the manual reset register"""
        self.control.write(self.REG_RESET_STATES, 1)
        time.sleep(0.01) # Small delay to ensure FPGA catches it
        self.control.write(self.REG_RESET_STATES, 0)
    
    def start(self):
        self.set_state(self.STATE_RUNNING)
        
    def stop(self):        
        self.set_state(self.STATE_ESTOP)
        print("FAILSAFE ENGAGED")
    
    def get_imu_dt(self):
        return self.read_fixed(self.REG_DT)
         
    def get_euler_angles(self):
        pitch = self.read_fixed(self.REG_PITCH)
        roll = self.read_fixed(self.REG_ROLL)
        yaw = self.read_fixed(self.REG_YAW)
        return {"roll": roll, "pitch": pitch, "yaw": yaw}

    def get_motor_outputs(self):
        m1 = self.read_fixed(self.REG_MOTOR_1)
        m2 = self.read_fixed(self.REG_MOTOR_2)
        m3 = self.read_fixed(self.REG_MOTOR_3)
        m4 = self.read_fixed(self.REG_MOTOR_4)
        return {"m1": m1, "m2": m2, "m3": m3, "m4": m4}