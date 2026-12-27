
import json
from rtl_controller.drone.flight_controller import FlightController
from rtl_controller.drone.tuning import SPSATuner, AdaptiveMotorTuner
from common.zeroMQManager import zeroMQServer
import logging
import time

# initial_gains = {'kp_roll': 0.005, 'ki_roll': 0.0, 'kd_roll': 0.0, 
#                  'kp_pitch': 0.005, 'ki_pitch': 0.0001, 'kd_pitch': 0.0, 
#                  'kp_yaw': 0.005, 'ki_yaw': 0.0, 'kd_yaw': 0.0}
# initial_gains = {'kp_roll': 0.006, 'ki_roll': 0.0, 'kd_roll': 0.0001, 
#                  'kp_pitch': 0.006, 'ki_pitch': 0.0, 'kd_pitch': 0.0001, 
#                  'kp_yaw': 0.003, 'ki_yaw': 0.0, 'kd_yaw': 0.0}
initial_gains = {'kp_roll': 0.0, 'ki_roll': 0.0, 'kd_roll': 0.0, 
                 'kp_pitch': 0.0, 'ki_pitch': 0.0, 'kd_pitch': 0.0, 
                 'kp_yaw': 0.0, 'ki_yaw': 0.0, 'kd_yaw': 0.0}


throttle_idle:float = 0.2 # the minumum throttle needed to apply to the four motors for them all to spin up, but not provide lift (idling on the ground). 
throttle_max:float = 0.8 # Max throttle that can be applied by user
throttle_range:float = throttle_max - throttle_idle

class Drone:
    def __init__(self, tune_motor=True):
        self.flc = FlightController()
        self.logger = logging.getLogger()
        self.input_throttle: float = 0.0
        self.input_pitch: float = 0.0
        self.input_roll: float = 0.0
        self.input_yaw: float = 0.0
        
        self.init_sensors()
        self.logger.info("Setting initial PID gains...")
        self.set_gains(initial_gains)
        
        # Front is really heavy, left is heavy ==> ideally: [+, -, +, 0]
        self.motor_biases = [0,0,0,0] # [0.0311496467590332, -0.03912992782592771, 0.03912992782592771, -0.0311496467590332]
        
        self.tune_motor = tune_motor
        
        
        if self.tune_motor:
            self.stable_since = None
            self.motor_tuner = AdaptiveMotorTuner(self.motor_biases)
            self.logger.info("Motor Bias Optimizer initialized.")
            
                
    def init_sensors(self):
        self.flc.initialize_system()
        
    def update_input_throttle_callback(self, json_message):
        message = json.loads(json_message.decode())
        if (message["data"] >= 0):
            self.input_throttle = message["data"] / 100
            self.set_throttle()
            
    def set_gains(self, gains_dict):
        self.flc.set_pid_roll(gains_dict['kp_roll'], gains_dict['ki_roll'], gains_dict['kd_roll'])
        self.flc.set_pid_pitch(gains_dict['kp_pitch'], gains_dict['ki_pitch'], gains_dict['kd_pitch'])
        self.flc.set_pid_yaw(gains_dict['kp_yaw'], gains_dict['ki_yaw'], gains_dict['kd_yaw'])

    def set_setpoints(self):
        self.flc.set_setpoints(self.input_roll, self.input_pitch, self.input_yaw)
    
    def get_throttle(self):
        return throttle_idle + (throttle_range * self.input_throttle)
    
    def set_throttle(self):
        throttle = self.get_throttle()
        
        m1 = throttle + self.motor_biases[0]
        m2 = throttle + self.motor_biases[1]
        m3 = throttle + self.motor_biases[2]
        m4 = throttle + self.motor_biases[3]
        zeroMQServer.send("motor", {"m1": m1, "m2": m2, "m3": m3, "m4": m4})
        
        self.flc.set_throttles(m1, m2, m3, m4)

    def start(self):
        self.set_setpoints()
        self.set_throttle()
        self.flc.start()
        self.logger.info("Running...")

    def stop(self):
        self.flc.stop()
        self.logger.info("FAILSAFE ENGAGED")
    
    def process_tuning_tick(self):
        """Unified state machine routing to either bias optimization or PID tuning."""
        if not self.tune_motor:
            return
        
        angles = self.flc.get_euler_angles()
        error_pitch = abs(angles["pitch"])
        error_roll = abs(angles["roll"])
        
        if error_pitch < 1.0 and error_roll < 1.0:
            if self.stable_since is None:
                self.stable_since = time.time()
        else:
            self.stable_since = None

        
        if self.get_throttle() > 0.4:  # only updating if drone is in air
            new_biases = self.motor_tuner.update(angles["pitch"], angles["roll"])
            if new_biases != self.motor_biases:
                if self.stable_since is not None and time.time() - self.stable_since >= 5.0:
                    print(f"NEW BIAAASE: {new_biases}")
                self.motor_biases = new_biases
                self.set_throttle()
            
                                
    def send_telemetry(self):
        imu_dt = self.flc.get_imu_dt()
        euler_angles = self.flc.get_euler_angles()
        zeroMQServer.send("telemetry", {"roll": euler_angles["roll"], "pitch": euler_angles["pitch"], "yaw": euler_angles["yaw"], "imu_dt": imu_dt})
    
    def read_debug(self):
        euler_angles = self.flc.get_euler_angles()
#         print(f"Euler Angles: {euler_angles}")
        self.logger.debug(f"Euler Angles: {euler_angles}")
                        
        motors_throttle = self.flc.get_motor_outputs()
#         print(f"Throttles: {motors_throttle}")
        self.logger.debug(f"Throttles: {motors_throttle}")
        