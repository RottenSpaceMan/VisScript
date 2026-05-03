# This class runs in the robotics_loop (Core 0)
import time
import _thread

class ServoSmoother:
    def __init__(self, servo_controller):
        self.servo_controller = servo_controller
        self.servo_count = 13
        
        # --- TUNABLE PARAMETERS ---
        # Alpha = smoothing factor (0.0 to 1.0)
        #   Higher = faster/more responsive, Lower = smoother/slower
        #   Formula: current += alpha * (target - current)
        #
        #   When 30° away: moves alpha*30 per tick
        #   When 2° away:  moves alpha*2 per tick (naturally slows down)
        #
        # Example at 100Hz update rate:
        #   alpha=0.15: 30° reached in ~200ms, smooth deceleration
        #   alpha=0.10: 30° reached in ~300ms, smoother
        #   alpha=0.25: 30° reached in ~120ms, snappy
        self.alpha = [
            0.12,  # Channel 0 (Base - DS3218 20kg) — heavy, smooth
            0.10,  # Channel 1 (Shoulder - DS3240 40kg) — heaviest, smoothest
            0.15,  # Channel 2 (Elbow - MG996)
            0.10,  # Channel 3 (REMOVED - no servo)
            0.15,  # Channel 4 (Wrist pitch - 20kg servo)
            0.18,  # Channel 5 (Hand rotation - MG90s)
            0.30,  # Channel 6 (Thumb Finger - MG90s) — light, snappy
            0.30,  # Channel 7 (Index Finger - MG90s)
            0.30,  # Channel 8 (Middle Finger - MG90s)
            0.30,  # Channel 9 (Ring Finger - MG90s)
            0.30,  # Channel 10 (Pinky Finger - MG90s)
            0.30,  # Channel 11 (Thumb Adduction - MG90s)
            0.20,  # Channel 12 (Parallel Gripper - MG996R)
        ]
        
        # Deadband: don't update servo if movement is smaller than this
        # Prevents constant micro-twitching and reduces I2C traffic
        self.deadband = 0.3  # degrees
        
        # --- Internal State ---
        # Compute safe home position per channel: midpoint of physical range
        # This prevents servos from being sent to 90° when their range
        # doesn't include 90° (e.g., ch11: 130-160° → home = 145°)
        self.home_angles = []
        for i in range(self.servo_count):
            cfg = self.servo_controller.servo_config[i]
            mid = (cfg["a_min"] + cfg["a_max"]) / 2.0
            self.home_angles.append(mid)
        
        # Per-channel overrides (when midpoint isn't the right rest pose)
        self.home_angles[5] = 10.0    # Hand rotation: palm down at startup
        self.home_angles[6] = 30.0    # Thumb finger: fully open (a_min)
        self.home_angles[7] = 0.0     # Index finger: fully open
        self.home_angles[8] = 0.0     # Middle finger: fully open
        self.home_angles[9] = 160.0   # Ring finger: fully open (inverted servo)
        self.home_angles[10] = 160.0  # Pinky finger: fully open (inverted servo)
        self.home_angles[11] = 160.0  # Thumb adduction: fully abducted at startup
        self.home_angles[12] = 90.0   # Gripper: fully open at startup
        
        # The angles the servos are ACTUALLY at right now
        self.current_angles = list(self.home_angles)
        # The angles the glove WANTS the servos to be at
        self.target_angles = list(self.home_angles)
        
        # Initialize all servos to their safe home position
        for i in range(self.servo_count):
            if i == 3:  # skip removed servo
                continue
            self.servo_controller.set_servo_angle(i, self.current_angles[i])
            
        # A "lock" to prevent Core 0 and Core 1 from
        # accessing the target_angles list at the same time
        self.lock = _thread.allocate_lock()

    def set_all_targets(self, new_targets):
        """
        This function is called by the Network Core (Core 1)
        to safely update the target angles.
        """
        with self.lock:
            for i in range(self.servo_count):
                if f"j{i}" in new_targets:
                    self.target_angles[i] = new_targets[f"j{i}"]

    def update(self):
        """
        This function is called continuously by the Robotics Core (Core 0).
        Uses exponential smoothing: fast for large movements, smooth for small.
        """
        with self.lock:
            # We make a copy to avoid holding the lock for too long
            targets_to_process = list(self.target_angles)
            
        for i in range(self.servo_count):
            if i == 3:  # skip removed servo
                continue
                
            current = self.current_angles[i]
            target = targets_to_process[i]
            diff = target - current
            
            # Skip if already within deadband
            if abs(diff) < self.deadband:
                continue
            
            # Exponential smoothing: move a fraction of the remaining distance
            self.current_angles[i] = current + self.alpha[i] * diff
            
            # Set the servo to its new position
            self.servo_controller.set_servo_angle(i, self.current_angles[i])