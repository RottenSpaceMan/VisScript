# ads_angle_reader.py
# -----------------------------------
# ADS1115 (4 fingers, A0-A3) + GP27 thumb flex + GP28 thumb adduction
# Auto-calibration: open hand → closed fist
# EMA smoothing per channel
# Output: 0-100% flexion (0 = fully open, 100 = fully closed)
# -----------------------------------

from ads1115_reader import ADS1115
from machine import ADC, Pin
import time
from status_led import led

# --- Smoothing ---
EMA_ALPHA = 0.2        # 0.1 = smoother/slower, 0.3 = more responsive

# --- Calibration timing (at ~100Hz loop) ---
WAIT_SAMPLES   = 300   # 3 seconds countdown before each phase
RECORD_SAMPLES = 100   # 1 second of ADC recording per phase

# --- Minimum ADC range to accept calibration as valid ---
MIN_ADC_RANGE  = 500   # ADS1115 raw units (fingers)
MIN_THUMB_RANGE = 1000 # Pico ADC units (0-65535, for GP27 and GP28)


NUM_CHANNELS = 6  # 4 ADS1115 fingers + GP27 thumb flex + GP28 thumb adduction

class ADSAngleReader:
    """
    Reads 4 finger flex sensors via ADS1115 (A0-A3),
    1 thumb flex sensor via Pico GP27 ADC, and
    1 thumb adduction sensor via Pico GP28 ADC.

    Usage:
        reader = ADSAngleReader()
        # In main loop (call ~100Hz):
        if not reader.is_calibrated:
            reader.calibrate_tick()
        else:
            angles = reader.read_all_angles()  # list of 6 values [0-100]
            # angles[0..3] = index/middle/ring/pinky
            # angles[4]    = thumb flex
            # angles[5]    = thumb adduction
    """

    def __init__(self):
        self.ads = ADS1115()

        # Thumb flex sensor on GP27 = ADC1
        self._thumb_adc = ADC(Pin(27))
        # Thumb adduction sensor on GP28 = ADC2
        self._thumb_add_adc = ADC(Pin(28))

        # Calibration state
        self.is_calibrated = False
        self._phase   = 0       # see _calibrate_tick phases
        self._counter = 0
        self._sum     = [0] * NUM_CHANNELS

        # Calibrated limits (populated after calibration)
        self._adc_open   = [0] * NUM_CHANNELS   # raw ADC when hand open
        self._adc_closed = [0] * NUM_CHANNELS   # raw ADC when fist closed

        # EMA state per channel
        self._ema = [None] * NUM_CHANNELS

    # -------------------------------------------------------
    # INTERNAL: read all 5 raw channels
    # -------------------------------------------------------
    def _read_raw_all(self):
        """Returns list of 6 raw ADC values [ch0..ch3, thumb_flex, thumb_add]."""
        finger_raws   = self.ads.read_all_raw()             # list of 4
        thumb_raw     = self._thumb_adc.read_u16()          # 0-65535
        thumb_add_raw = self._thumb_add_adc.read_u16()      # 0-65535
        return finger_raws + [thumb_raw, thumb_add_raw]

    # -------------------------------------------------------
    # AUTO-CALIBRATION
    # Phases:
    #   0 = countdown before recording open hand
    #   1 = recording open hand
    #   2 = countdown before recording closed fist
    #   3 = recording closed fist
    #   4 = done
    # -------------------------------------------------------
    def calibrate_tick(self):
        """
        Call once per loop iteration (~10ms) until is_calibrated = True.
        Guides user through open-hand then closed-fist poses.
        """

        # --- Phase 0: countdown before open-hand recording ---
        if self._phase == 0:
            if self._counter == 0:
                led.set("flex_wait_open")
            self._counter += 1
            remaining = (WAIT_SAMPLES - self._counter) // 100
            if self._counter % 100 == 1:
                print("  Open hand flat... recording in {}s".format(remaining + 1))
            if self._counter >= WAIT_SAMPLES:
                print(">>> RECORDING open hand...")
                led.set("flex_rec_open")
                self._phase   = 1
                self._counter = 0
                self._sum     = [0] * NUM_CHANNELS
            return

        # --- Phase 1: record open hand ---
        if self._phase == 1:
            raws = self._read_raw_all()
            for i in range(NUM_CHANNELS):
                self._sum[i] += raws[i]
            self._counter += 1
            if self._counter >= RECORD_SAMPLES:
                self._adc_open = [self._sum[i] // RECORD_SAMPLES for i in range(NUM_CHANNELS)]
                print("Open hand ADC: {}".format(self._adc_open))
                print("")
                print(">>> Now get ready to CLOSE your fist fully...")
                self._phase   = 2
                self._counter = 0
                self._sum     = [0] * NUM_CHANNELS
            return

        # --- Phase 2: countdown before closed-fist recording ---
        if self._phase == 2:
            if self._counter == 0:
                led.set("flex_wait_close")
            self._counter += 1
            remaining = (WAIT_SAMPLES - self._counter) // 100
            if self._counter % 100 == 1:
                print("  Close fist... recording in {}s".format(remaining + 1))
            if self._counter >= WAIT_SAMPLES:
                print(">>> RECORDING closed fist...")
                led.set("flex_rec_close")
                self._phase   = 3
                self._counter = 0
                self._sum     = [0] * NUM_CHANNELS
            return

        # --- Phase 3: record closed fist ---
        if self._phase == 3:
            raws = self._read_raw_all()
            for i in range(NUM_CHANNELS):
                self._sum[i] += raws[i]
            self._counter += 1
            if self._counter >= RECORD_SAMPLES:
                self._adc_closed = [self._sum[i] // RECORD_SAMPLES for i in range(NUM_CHANNELS)]
                print("Closed fist ADC: {}".format(self._adc_closed))

                # Validate ranges
                for i in range(NUM_CHANNELS):
                    diff = abs(self._adc_open[i] - self._adc_closed[i])
                    is_onboard = (i >= 4)  # channels 4,5 are onboard ADC (GP27, GP28)
                    thresh = MIN_THUMB_RANGE if is_onboard else MIN_ADC_RANGE
                    if diff < thresh:
                        names = ["Finger ch0", "Finger ch1", "Finger ch2", "Finger ch3",
                                 "Thumb flex", "Thumb adduction"]
                        print("WARNING: {} range too small ({}) — using defaults.".format(names[i], diff))
                        # Safe fallback defaults
                        if is_onboard:
                            self._adc_open[i]   = 50000
                            self._adc_closed[i] = 30000
                        else:
                            self._adc_open[i]   = 200
                            self._adc_closed[i] = 180

                print("")
                print("Finger + Thumb calibration DONE!")
                led.set("flex_done")
                self._phase = 4
                self.is_calibrated = True
            return

    def reset_calibration(self):
        """Reset calibration to re-run open/close hand phases."""
        self.is_calibrated = False
        self._phase = 0
        self._counter = 0
        self._sum = [0] * NUM_CHANNELS
        self._ema = [None] * NUM_CHANNELS
        print("Flex sensor calibration reset")

    # -------------------------------------------------------
    # READ ANGLES (after calibration)
    # -------------------------------------------------------
    def read_all_angles(self):
        """
        Returns list of 6 flexion percentages [0-100]:
          [index, middle, ring, pinky, thumb_flex, thumb_adduction]
          0 = fully open, 100 = fully closed/adducted
        """
        while not self.is_calibrated:
                self.calibrate_tick()
                time.sleep_ms(10)
        
        raws = self._read_raw_all()
        angles = []

        for i in range(NUM_CHANNELS):
            raw = float(raws[i])

            # EMA smoothing
            if self._ema[i] is None:
                self._ema[i] = raw
            else:
                self._ema[i] = EMA_ALPHA * raw + (1.0 - EMA_ALPHA) * self._ema[i]

            adc_val = self._ema[i]
            adc_open   = self._adc_open[i]
            adc_closed = self._adc_closed[i]
            adc_range  = adc_open - adc_closed

            if abs(adc_range) < 1:
                angles.append(0)
                continue

            # Normalize: 0.0 = open, 1.0 = closed
            t = (adc_open - adc_val) / adc_range
            if t < 0.0:
                t = 0.0
            if t > 1.0:
                t = 1.0

            angles.append(int(t * 100))

        return angles


# -------------------------------------------------------
# STANDALONE TEST
# -------------------------------------------------------
if __name__ == "__main__":
    reader = ADSAngleReader()

    print("=== Finger + Thumb Flex Calibration ===")
    print("Open your hand flat and hold still...")

    while not reader.is_calibrated:
        reader.calibrate_tick()
        time.sleep_ms(10)

    print(">>> Calibration complete! Reading angles...")

    while True:
        angles = reader.read_all_angles()
        print("Idx:{:3d}% Mid:{:3d}% Ring:{:3d}% Pnk:{:3d}% Thm:{:3d}% ThmAd:{:3d}%".format(
            angles[0], angles[1], angles[2], angles[3], angles[4], angles[5]
        ))
        time.sleep_ms(100)
