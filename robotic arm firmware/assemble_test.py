from servo_controller import ServoController
import time

# --- Initialize the Servo Controller ---
# This script assumes you have servo_controller.py
# and pca9685.py saved on your Pico.
try:
    servo = ServoController()
    print("Servo Controller Initialized.")
except Exception as e:
    print(f"Failed to initialize controller: {e}")
    print("Check pca9685.py, servo_controller.py, and I2C wiring.")
    raise SystemExit

print("\n--- Interactive Servo Tuner ---")
print("This tool helps you find the correct calibration values for your servos.")
print("You will test one servo channel at a time.")
print("Type 'exit' to quit.")

while True:
    try:
        # --- 1. Get Servo Channel ---
        channel_input = input("\n\nEnter Servo Channel to TUNE (0-15): ")
        if channel_input.lower() == 'exit':
            break
        
        channel = int(channel_input)
        if not 0 <= channel <= 15:
            print("Invalid channel. Must be 0-15.")
            continue

        print(f"\n--- Now Tuning Channel {channel} ---")
        print("We will now find the 'pulse width' (p_min, p_max).")
        print("This is the raw 12-bit value (100-600) that moves the servo.")
        print("Type 'next' when you are done finding the min/max pulse.")

        # --- 2. Find Min/Max Pulse Widths (p_min, p_max) ---
        while True:
            pulse_input = input("Enter a PULSE value (e.g., 102) to test: ")
            if pulse_input.lower() == 'next':
                break
            if pulse_input.lower() == 'exit':
                raise SystemExit
            
            try:
                pulse_value = int(pulse_input)
                # Directly command the PCA9685 to this pulse value
                servo.pca.duty(channel, pulse_value)
                print(f"Sent pulse {pulse_value} to channel {channel}.")
            except ValueError:
                print("Invalid pulse. Enter a number like '102' or '512'.")
        
        print("\n--- Now Tuning Angles (a_min, a_max) ---")
        print("We will now test angles from 0-180.")
        print("Type 'done' when you are finished testing this channel.")

        # --- 3. Find Min/Max Angles (a_min, a_max) ---
        while True:
            angle_input = input("Enter an ANGLE (e.g., 90) to test: ")
            if angle_input.lower() == 'done':
                break
            if angle_input.lower() == 'exit':
                raise SystemExit
            
            try:
                angle = float(angle_input)
                # Use the 'set_servo_angle' function.
                # This will use the (still default) values in your controller.
                servo.set_servo_angle(channel, angle)
                print(f"Sent angle {angle} to channel {channel}.")
            except ValueError:
                print("Invalid angle. Enter a number like '90' or '45.5'.")

    except ValueError:
        print("Invalid channel. Please enter a number (0-5).")
    except SystemExit:
        break
    except Exception as e:
        print(f"An error occurred: {e}")

# --- Cleanup ---
print("\nExiting tuner script.")
print("Releasing all servos.")
for i in range(6):
    servo.pca.duty(i, 0)

   