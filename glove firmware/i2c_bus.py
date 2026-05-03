# i2c_bus.py
# Shared I2C bus instance — all modules should import from here
# to avoid creating multiple I2C(0) instances on the same pins.

from machine import I2C, Pin

i2c = I2C(0, scl=Pin(5), sda=Pin(4))
