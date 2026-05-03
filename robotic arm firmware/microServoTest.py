from machine import I2C, Pin
import pca9685
import time

def main():
    print("Micro Servo Test Script (Standalone)")
    print("------------------------------------")
    
    # Initialize I2C
    try:
        i2c = I2C(0, scl=Pin(5), sda=Pin(4))
        pca = pca9685.PCA9685(i2c)
        pca.freq(50)
        print("PCA9685 initialized at 50Hz.")
    except Exception as e:
        print(f"Error initializing I2C/PCA9685: {e}")
        return

    print("Enter 'q' to quit at any prompt.")

    # Standard servo pulse limits for 0-180 degrees
    # You may need to tweak these for your specific servo
    min_pulse = 102  # ~0.5ms at 50Hz
    max_pulse = 512  # ~2.5ms at 50Hz
    min_angle = 0
    max_angle = 180

    while True:
        try:
            # Get Channel
            channel_input = input("\nEnter Servo Channel (0-15): ")
            if channel_input.lower() == 'q':
                break
            
            try:
                channel = int(channel_input)
                if not (0 <= channel <= 15):
                    print("Channel must be between 0 and 15.")
                    continue
            except ValueError:
                print("Invalid input. Please enter a number.")
                continue

            # Get Angle
            angle_input = input(f"Enter Angle for Channel {channel} (0-180): ")
            if angle_input.lower() == 'q':
                break

            try:
                angle = float(angle_input)
                if not (0 <= angle <= 180):
                    print("Angle must be between 0 and 180.")
                    continue
            except ValueError:
                print("Invalid input. Please enter a number.")
                continue

            # Calculate duty cycle
            # Linear mapping from angle to pulse width
            duty = int((angle / 180.0) * (max_pulse - min_pulse) + min_pulse)
            
            # Additional clamp just in case
            duty = max(min_pulse, min(max_pulse, duty))

            print(f"Moving Servo {channel} to {angle} degrees (Duty: {duty})...")
            pca.duty(channel, duty)

        except KeyboardInterrupt:
            print("\nExiting...")
            break
        except Exception as e:
            print(f"An error occurred: {e}")
            # Try to re-init if I2C fails?
            # For now, just continue or break based on severity
              
    print("Test finished.")

if __name__ == "__main__":
    main()
