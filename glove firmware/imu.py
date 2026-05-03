from machine import Pin, I2C
from mpu6050 import MPU6050
from time import sleep

i2c = I2C(0, sda=Pin(4), scl=Pin(5))
print("I2C devices:", i2c.scan())

mpu = MPU6050(i2c )
while True:
    z,x,y = mpu.accel.xyz
    print(x,y,z)
#     print("Accel:", mpu.accel.xyz)
#     print("Gyro:", mpu.gyro.xyz)
#     print("Temp:", mpu.temperature)
    sleep(0.05)
