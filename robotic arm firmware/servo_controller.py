from machine import Pin, I2C
import pca9685
import time

class ServoController:
    def __init__(self, i2c_scl_pin=5, i2c_sda_pin=4):
        try:
            self.i2c = I2C(0, scl=Pin(i2c_scl_pin), sda=Pin(i2c_sda_pin))
            self.pca = pca9685.PCA9685(self.i2c)
            self.pca.freq(50)
            print("PCA9685 Servo Controller initialized.")
        except Exception as e:
            print(f"Error initializing PCA9685: {e}")
            print("Please check I2C wiring.")
            raise SystemExit

        # --- PER-SERVO CALIBRATION DATA ---
        # This is the "Tuning" part.
        # You MUST edit these values by hand for your arm.
        # Use your 'assembly_test.py' to find the real limits.
        #
        # 'p_min': The 12-bit PWM value for 0 degrees (e.g., 102)
        # 'p_max': The 12-bit PWM value for 180 degrees (e.g., 512)
        # 'a_min': The PHYSICAL minimum angle of your joint (e.g., 10)
        # 'a_max': The PHYSICAL maximum angle of your joint (e.g., 170)
        #
        # We will start with "standard" 0.5-2.5ms pulses (102-512)
        # and "standard" 0-180 degree limits for all servos.
        # You will need to change this.
        
        # p_min/p_max = PWM duty at the physical a_min/a_max positions.
        # Computed from standard servo calibration:
        #   Big servos (DS3218/DS3240/MG996): 102 at 0°, 492 at 180° (slope=2.167)
        #   MG90s: 105 at 0°, 490 at 180° (slope=2.139)
        # Formula: p = base + angle × slope
        
        self.servo_config = [
            # Channel 0: Base (DS3218 20kg) — 10° to 180°
            {"p_min": 124, "p_max": 492, "a_min": 10, "a_max": 180},
            # Channel 1: Shoulder (DS3240 40kg) — 10° to 180°
            {"p_min": 124, "p_max": 492, "a_min": 10, "a_max": 180},
            # Channel 2: Elbow (MG996) — 10° to 180°
            {"p_min": 124, "p_max": 492, "a_min": 10, "a_max": 180},
            # Channel 3: REMOVED (no servo connected)
            {"p_min": 102, "p_max": 492, "a_min": 0, "a_max": 180},
            # Channel 4: Wrist pitch — 20kg servo (palmarflexion/dorsiflexion) — 10° to 165°
            {"p_min": 124, "p_max": 460, "a_min": 10, "a_max": 165},
            # Channel 5: Hand rotation (MG90s — palm down 0°, palm left 90°) — 10° to 180°
            {"p_min": 126, "p_max": 490, "a_min": 10, "a_max": 180},
            # Channel 6: Thumb Finger (MG90s) — 30° to 180°
            {"p_min": 105, "p_max": 490, "a_min": 30, "a_max": 180},
            # Channel 7: Index Finger (MG90s) — 0° to 160°
            {"p_min": 105, "p_max": 447, "a_min": 0, "a_max": 160},
            # Channel 8: Middle Finger (MG90s) — 0° to 160°
            {"p_min": 105, "p_max": 447, "a_min": 0, "a_max": 160},
            # Channel 9: Ring Finger (MG90s) — 0° to 160°
            {"p_min": 105, "p_max": 447, "a_min": 0, "a_max": 160},
            # Channel 10: Pinky Finger (MG90s) — 0° to 160°
            {"p_min": 105, "p_max": 447, "a_min": 0, "a_max": 160},
            # Channel 11: Thumb Adduction/Abduction (MG90s) — 130° to 160°
            {"p_min": 383, "p_max": 447, "a_min": 130, "a_max": 160},
            # Channel 12: Parallel Gripper (MG996R) — 0° to 90°
            # 90° = fully open, 0° = fully closed
            # p_max for 90°: 102 + 90×2.167 = 297
            {"p_min": 102, "p_max": 297, "a_min": 0, "a_max": 90}
        ]
        
        # --- EXAMPLE OF A TUNED SERVO ---
        # After testing, you might find your 40kg shoulder servo (Ch 1)
        # has these limits:
        # self.servo_config[1] = {
        #     "p_min": 205,  # 1.0ms pulse
        #     "p_max": 410,  # 2.0ms pulse
        #     "a_min": 15.0, # Can't go below 15 degrees
        #     "a_max": 165.0 # Can't go above 165 degrees
        # }


    def set_servo_angle(self, channel, angle):
        """
        Sets a servo on a specific channel to a given angle,
        using per-servo calibration data.
        """
        if not 0 <= channel < len(self.servo_config):
            print(f"Invalid channel: {channel}")
            return
            
        # 1. Get the calibration data for this specific servo
        config = self.servo_config[channel]
        p_min = config["p_min"]
        p_max = config["p_max"]
        a_min = config["a_min"]
        a_max = config["a_max"]  

        # 2. Apply PHYSICAL safety clamp
        # Clamp the incoming angle to the joint's real limits
        safe_angle = max(a_min, min(a_max, angle))
        
        # 3. Map the angle (a_min to a_max) to the pulse width (p_min to p_max)
        # This is a standard 2-point mapping formula
        duty = int( (safe_angle - a_min) * (p_max - p_min) / (a_max - a_min) + p_min )
        
        # 4. Command the servo
        self.pca.duty(channel, duty)