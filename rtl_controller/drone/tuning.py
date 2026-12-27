import numpy as np
import time


class AdaptiveMotorTuner:
    def __init__(self, motor_biases, learning_rate=0.001):#  0.0003
        self.motor_trims = motor_biases
        
        # Adaptation gain (learning rate for online estimation)
        self.learning_rate = learning_rate
        self.smaller_rate_reduction_factor = 0.1 #0.2
        
        # Target setpoints (e.g., level hover = 0 degrees)
        self.target_pitch = 0.0
        self.target_roll = 0.0

    def update(self, measured_pitch, measured_roll):
        
        error_pitch = self.target_pitch - measured_pitch
        error_roll = self.target_roll - measured_roll
        
        
        roll_rate = self.learning_rate
        pitch_rate = self.learning_rate
        if(abs(error_pitch) < 2.0):
            pitch_rate *= self.smaller_rate_reduction_factor
        if(abs(error_roll) < 2.0):
            roll_rate *= self.smaller_rate_reduction_factor
            
        self.motor_trims[0] += pitch_rate * error_pitch - roll_rate * error_roll  # M1: Front-Right
        self.motor_trims[1] += pitch_rate * -error_pitch - roll_rate * error_roll  # M2: Rear-Right
        self.motor_trims[2] += pitch_rate * error_pitch + roll_rate * error_roll  # M3: Front-Left
        self.motor_trims[3] += pitch_rate * -error_pitch + roll_rate * error_roll  # M4: Rear-Left

        # Anti-windup clamping for trims so adaptation doesn't run away if stuck
        max_trim = 0.1
        self.motor_trims = [max(-max_trim, min(max_trim, t)) for t in self.motor_trims]    
        
        # Enforce the known bias structure
        # Front is really heavy, left is heavy ==> ideally: [+, -, +, ?!]
#         self.motor_trims[0] = max(0.0, self.motor_trims[0])
#         self.motor_trims[1] = min(0.0, self.motor_trims[1])
#         self.motor_trims[2] = max(0.0, self.motor_trims[2])
#         self.motor_trims[3]

        return self.motor_trims    
        
        
        
class SPSATuner():
    def __init__(self, initial_gains, alpha=0.602, gamma=0.101, a=0.001, c=0.01, bounds=None):
        self.gains = initial_gains.copy()
        self.alpha = alpha
        self.gamma = gamma
        self.a = a
        self.c = c
        self.bounds = bounds or {} # e.g., {'kp_roll': (0.0, 0.01)}
        
        self.k = 0
        self.eval_phase = 0 # 0: baseline, 1: positive perturbation, 2: negative perturbation
        self.theta = np.array(list(self.gains.values()), dtype=np.float32)
        self.keys = list(self.gains.keys())
        
        self.theta_plus = np.zeros_like(self.theta)
        self.theta_minus = np.zeros_like(self.theta)
        self.delta = np.zeros_like(self.theta)
        
        self.loss_plus = 0.0
        self.loss_minus = 0.0

    def compute_loss(self, angles, motors):
        """
        Cost function to minimize:
        Penalizes tracking error (roll/pitch deviation from 0) 
        and motor saturation/vibration penalty.
        """
        error_penalty = abs(angles["roll"]) + abs(angles["pitch"])
        
        # Penalize motor saturation (if motors hit max/min limits heavily)
        motor_values = list(motors.values())
        saturation_penalty = sum([1.0 for m in motor_values if m > 0.5 or m < 0.1])
        
        return error_penalty + (5.0 * saturation_penalty)

    def get_current_gains(self):
        return dict(zip(self.keys, self.theta))

    def perturb_parameters(self):
        self.k += 1
        # SPSA gain scaling coefficients decaying over time
        self.ak = self.a / (self.k ** self.alpha)
        self.ck = self.c / (self.k ** self.gamma)
        
        # Generate random Bernoulli perturbation vector (+1 or -1)
        self.delta = 2 * np.random.randint(0, 2, size=self.theta.shape) - 1
        
        self.theta_plus = self.theta + self.ck * self.delta
        self.theta_minus = self.theta - self.ck * self.delta
        
        # Apply safety bounds
        self.theta_plus = self._clip_bounds(self.theta_plus)
        self.theta_minus = self._clip_bounds(self.theta_minus)
        
        return dict(zip(self.keys, self.theta_plus))

    def evaluate_perturbation(self, loss_plus, loss_minus):
        # Estimate gradient
        gradient = (loss_plus - loss_minus) / (2.0 * self.ck * self.delta)
        
        # Gradient descent update step
        self.theta = self.theta - self.ak * gradient
        self.theta = self._clip_bounds(self.theta)
        
        return self.get_current_gains()

    def _clip_bounds(self, theta_arr):
        clipped = theta_arr.copy()
        for i, key in enumerate(self.keys):
            if key in self.bounds:
                low, high = self.bounds[key]
                clipped[i] = max(low, min(high, clipped[i]))
        return clipped
    
    
   