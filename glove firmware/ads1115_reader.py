# ads1115_reader.py
# -----------------------------------
# ADS1115 RAW reader (ALL CHANNELS)
# I2C is initialized ONLY here
# -----------------------------------

from machine import I2C, Pin
import time
from i2c_bus import i2c as _shared_i2c

class ADS1115:
    REG_CONVERSION = 0x00
    REG_CONFIG     = 0x01
    ADDRESS        = 0x48

    def __init__(self, i2c=None):
        self.i2c = i2c if i2c is not None else _shared_i2c

    def _write_config(self, config):
        self.i2c.writeto_mem(
            self.ADDRESS,
            self.REG_CONFIG,
            bytes([(config >> 8) & 0xFF, config & 0xFF])
        )

    def _read_raw_adc(self):
        data = self.i2c.readfrom_mem(self.ADDRESS, self.REG_CONVERSION, 2)
        value = (data[0] << 8) | data[1]

        if value > 0x7FFF:
            value -= 0x10000

        return value

    def _read_single_channel(self, channel):
        mux = {
            0: 0x4000,
            1: 0x5000,
            2: 0x6000,
            3: 0x7000
        }[channel]

        config = (
            0x8000 | mux |
            0x0200 |      # Gain = 1
            0x0100 |      # Single-shot
            0x0080 |      # 128 SPS
            0x0003
        )

        self._write_config(config)
        time.sleep_ms(9)

        raw = self._read_raw_adc()
        return 0 if raw < 0 else raw

    def read_all_raw(self):
        """
        Reads RAW values from all 4 channels
        Returns: [ch0, ch1, ch2, ch3]
        """

        values = []
        for ch in range(4):
            values.append(self._read_single_channel(ch))

        return values
    
if __name__ == "__main__":

    while True:
        ads = ADS1115()
        value = ads.read_all_raw()
        print("RAW:", value)   # 0 → 32767
        time.sleep(0.1)

