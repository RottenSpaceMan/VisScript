# fsr_reader.py
# -----------------------------------------------
# FSR (Force Sensitive Resistor) Reader
# Reads 5 fingertip pressure sensors:
#   Pico onboard ADC (GP26) → Thumb (smaller FSR)
#   ADS1115 channels 0-3 → Index, Middle, Ring, Pinky
#
# Uses shared I2C bus (same as PCA9685 servo driver)
# -----------------------------------------------

import time

try:
    from machine import ADC, Pin
except ImportError:
    ADC = None
    Pin = None


# ==========================================
# CONFIGURATION
# ==========================================

# ADS1115 I2C address (default 0x48, ADDR pin → GND)
ADS1115_ADDRESS = 0x48

# ADS1115 registers
REG_CONVERSION = 0x00
REG_CONFIG     = 0x01

# Onboard ADC pin for thumb FSR (smaller sensor)
ONBOARD_ADC_PIN = 26

# Number of FSR sensors
FSR_COUNT = 5

# Finger names (for debug printing)
FINGER_NAMES = ["thumb", "index", "middle", "ring", "pinky"]

# --- Smoothing ---
# EMA alpha (0-1): higher = less smoothing, more responsive
# FSRs are noisy, so moderate smoothing is good
EMA_ALPHA = 0.3

# --- Deadband ---
# Minimum change in pressure % to trigger an update
# Prevents sending data when pressure is held steady
PRESSURE_DEADBAND = 3  # percent

# --- Scaling ---
# ADS1115 max raw value (gain=1, single-ended: 0 to ~26000 typical for FSR)
ADS1115_MAX_RAW = 26000
# Onboard ADC for thumb FSR (measured)
# Idle reading ~10258, max press ~10706 → effective range = 448
ONBOARD_MIN_RAW = 10258
ONBOARD_MAX_RAW = 10706


# ==========================================
# FSR READER CLASS
# ==========================================
class FSRReader:
    def __init__(self, i2c, adc_pin=ONBOARD_ADC_PIN, debug=False):
        """
        Initialize FSR reader.

        Parameters:
            i2c:      Shared I2C bus object (from ServoController)
            adc_pin:  GPIO pin for the 5th FSR (onboard ADC)
            debug:    Print raw values periodically
        """
        self.i2c = i2c
        self.debug = debug
        self._sample_count = 0

        # EMA-smoothed values for all 5 fingers
        self._ema = [None] * FSR_COUNT

        # Last sent pressure values (for deadband comparison)
        self._last_sent = [0] * FSR_COUNT

        # Onboard ADC for thumb sensor (smaller FSR)
        self._onboard_adc = None
        if ADC is not None:
            try:
                self._onboard_adc = ADC(Pin(adc_pin))
            except Exception as e:
                print("FSR: Onboard ADC init failed: {}".format(e))

        # Verify ADS1115 is on the bus
        try:
            devices = self.i2c.scan()
            if ADS1115_ADDRESS in devices:
                print("FSR: ADS1115 found at 0x{:02X}".format(ADS1115_ADDRESS))
            else:
                print("FSR: WARNING - ADS1115 not found! Devices: {}".format(
                    ["0x{:02X}".format(d) for d in devices]))
        except Exception as e:
            print("FSR: I2C scan failed: {}".format(e))

    # ==========================================
    # ADS1115 LOW-LEVEL
    # ==========================================
    def _ads_write_config(self, config):
        """Write 16-bit config register to ADS1115."""
        self.i2c.writeto_mem(
            ADS1115_ADDRESS,
            REG_CONFIG,
            bytes([(config >> 8) & 0xFF, config & 0xFF])
        )

    def _ads_read_raw(self):
        """Read 16-bit conversion result from ADS1115."""
        data = self.i2c.readfrom_mem(ADS1115_ADDRESS, REG_CONVERSION, 2)
        value = (data[0] << 8) | data[1]
        # ADS1115 returns signed 16-bit; FSR only produces positive values
        if value > 0x7FFF:
            value -= 0x10000
        return max(0, value)  # clamp negatives to 0

    def _ads_read_channel(self, channel):
        """
        Read a single ADS1115 channel (0-3) in single-shot mode.
        Returns raw ADC value (0 to ~26000 for FSR with gain=1).
        """
        # MUX bits for single-ended channels
        mux = {
            0: 0x4000,  # AIN0 vs GND
            1: 0x5000,  # AIN1 vs GND
            2: 0x6000,  # AIN2 vs GND
            3: 0x7000,  # AIN3 vs GND
        }[channel]

        config = (
            0x8000 | mux |   # Start single conversion + channel
            0x0200 |          # PGA gain = ±4.096V (gain=1)
            0x0100 |          # Single-shot mode
            0x0080 |          # 128 SPS data rate
            0x0003            # Disable comparator
        )

        self._ads_write_config(config)
        time.sleep_ms(9)  # Wait for conversion (~8ms at 128SPS)

        return self._ads_read_raw()

    # ==========================================
    # READ ALL 5 FSRS (RAW + SMOOTHED)
    # ==========================================
    def read_all_raw(self):
        """
        Read all 5 FSR sensors.
        Order: [thumb, index, middle, ring, pinky]
        Returns list of 5 raw smoothed values (EMA applied).
        """
        values = []

        # Channel 0: Onboard ADC (Thumb — smaller FSR)
        if self._onboard_adc is not None:
            try:
                raw = self._onboard_adc.read_u16()
            except Exception:
                raw = 0
        else:
            raw = 0
        values.append(raw)

        # Channels 1-4: ADS1115 ch0-3 (Index, Middle, Ring, Pinky)
        for ch in range(4):
            try:
                raw = self._ads_read_channel(ch)
            except Exception:
                raw = 0
            values.append(raw)

        # Apply EMA smoothing
        smoothed = []
        for i in range(FSR_COUNT):
            if self._ema[i] is None:
                self._ema[i] = float(values[i])
            else:
                self._ema[i] = EMA_ALPHA * values[i] + (1.0 - EMA_ALPHA) * self._ema[i]
            smoothed.append(self._ema[i])

        return smoothed

    # ==========================================
    # SCALE TO PERCENTAGE
    # ==========================================
    @staticmethod
    def _to_percent(raw, max_raw):
        """Convert raw ADC value to 0-100 pressure percentage."""
        pct = (raw / max_raw) * 100.0
        if pct < 0.0:
            pct = 0.0
        if pct > 100.0:
            pct = 100.0
        return int(pct)

    # ==========================================
    # EVENT-DRIVEN READ (DEADBAND)
    # ==========================================
    def read_if_changed(self):
        """
        Read all FSRs. Returns a pressure dict ONLY if any finger's
        pressure has changed beyond the deadband threshold.

        Returns:
            {"p0": 82, "p1": 0, ...} if changed, or None if no change.
        """
        smoothed = self.read_all_raw()

        # Convert to percentages
        pressures = []
        for i in range(FSR_COUNT):
            if i == 0:
                # Onboard ADC (Thumb — smaller FSR with baseline offset)
                adjusted = max(0, smoothed[i] - ONBOARD_MIN_RAW)
                pct = self._to_percent(adjusted, ONBOARD_MAX_RAW - ONBOARD_MIN_RAW)
            else:
                # ADS1115 channels (Index, Middle, Ring, Pinky)
                pct = self._to_percent(smoothed[i], ADS1115_MAX_RAW)
            pressures.append(pct)

        # Check if any finger changed beyond deadband
        changed = False
        for i in range(FSR_COUNT):
            if abs(pressures[i] - self._last_sent[i]) >= PRESSURE_DEADBAND:
                changed = True
                break

        if not changed:
            return None

        # Update last-sent values
        for i in range(FSR_COUNT):
            self._last_sent[i] = pressures[i]

        # Debug output
        self._sample_count += 1
        if self.debug:
            parts = []
            for i in range(FSR_COUNT):
                parts.append("{}={}%".format(FINGER_NAMES[i], pressures[i]))
            print("FSR: " + " ".join(parts))

        # Build JSON-ready dict
        result = {}
        for i in range(FSR_COUNT):
            result["p{}".format(i)] = pressures[i]

        return result


# ==========================================
# STANDALONE TEST
# ==========================================
if __name__ == "__main__":
    from machine import I2C, Pin as MPin

    print("=== FSR Reader Standalone Test ===")
    print("I2C1 on SDA=GP4, SCL=GP5")
    print("Thumb on GP26 + ADS1115 ch0-3 for Index/Middle/Ring/Pinky")
    print("")

    i2c = I2C(0, scl=MPin(5), sda=MPin(4))
    fsr = FSRReader(i2c, debug=True)

    print("Press fingertips to see pressure values...")
    print("")

    while True:
        result = fsr.read_if_changed()
        if result:
            print("Changed: {}".format(result))

        time.sleep_ms(10)
