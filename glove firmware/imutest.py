from machine import Pin, I2C
from mpu6050 import MPU6050
from time import sleep
import math

# I2C setup
i2c = I2C(0, sda=Pin(4), scl=Pin(5))
print("I2C devices:", i2c.scan())

ref1, ref2, ref3 = 90, 90, 90
mpu = MPU6050(i2c ,1)

WINDOW_SIZE = 10   # number of samples per window

prev_avg = None   # to store previous window average


def get_avg_accel():
    ax_sum = 0
    ay_sum = 0
    az_sum = 0

    for _ in range(WINDOW_SIZE):
        az, ax, ay = mpu.accel.xyz
        ax_sum += ax
        ay_sum += az
        az_sum += ay
        sleep(0.01)

    return (
        ax_sum / WINDOW_SIZE,
        ay_sum / WINDOW_SIZE,
        az_sum / WINDOW_SIZE
    )



 
if __name__ == "__main__":
    while True:
        curr_avg = get_avg_accel()

        if prev_avg is None:
            prev_avg = curr_avg
            print("Calibrating... First window captured")
            continue

        # Difference (Δa)
        dax = curr_avg[0] - prev_avg[0]
        day = curr_avg[1] - prev_avg[1]
        daz = curr_avg[2] - prev_avg[2]

        # Magnitude of acceleration change
        delta_mag = math.sqrt(dax*dax + day*day + daz*daz)
        ax, ay, az = int(dax *100)/100,  int(day *100)/100, int(daz *100)/100
#         print(ax, ay, az)
#         angles = controller.update(
#                 ax, ay, az,
#                 ref1, ref2, ref3
#             )
# 
#             # Use new angles as next reference if needed
#         ref1, ref2, ref3 = angles 
# 
#             
#         
# 
#         theta1, theta2, theta3=angles
#         print(theta1, theta2, theta3)
# 
#     #     print("X:", int(dax *100),
#     #           "Y:", int(day *100),
#     #           "Z:", int(daz *100),
#     #           "| ΔMag:", round(delta_mag, 3))
# 
        prev_avg = curr_avg
        sleep(0.1)
