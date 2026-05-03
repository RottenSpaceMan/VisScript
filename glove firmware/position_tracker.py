"""
BNO055 + Flex Sensor Position Tracker — Quaternion-Based Exact FK
For Raspberry Pi Pico W (MicroPython)

Exact Two-Link FK for Isosceles Arms (L_upper = L_forearm):
  1. Flex sensor → R_local in BNO055's body frame (isosceles geometry)
  2. BNO055 quaternion → rotation from body frame to world frame
  3. Quaternion rotate R_local → R_world (exact hand position)
  4. Subtract calibrated neutral → offset from home
  5. Add HOME_POS → absolute (x, y, z)

Hardware:
  BNO055 on FOREARM — configured axis along forearm
  Flex sensor at ELBOW — GP26 ADC
  MPU6050 on hand dorsum — gripper orientation (separate system)
"""

import math

try:
    from machine import ADC, Pin
except ImportError:
    ADC = None
    Pin = None

from status_led import led


# ==========================================
# CONFIGURATION
# ==========================================

# Calibration
CALIBRATION_SAMPLES = 50   # 0.5s at 100Hz

# Arm geometry (cm) — MUST be equal for isosceles method
L_ARM = 15.0    # both upper arm and forearm = 15cm

# --- BNO055 AXIS MAPPING ---
# Which BNO055 body-frame axis points along the forearm (toward hand)?
# Options: 'x', 'y', 'z', '-x', '-y', '-z'
# Use bno_axis_test.py to determine this!
# Default BNO055 breakout: X points forward when chip text is readable
FOREARM_AXIS = 'y'

# Which BNO055 body-frame axis points "up" from the forearm
# (perpendicular to forearm, in the elbow bending plane)?
# This is the axis the forearm bends TOWARD when elbow bends.
BEND_AXIS = 'z'

# --- Flex sensor configuration ---
FLEX_ADC_PIN = 26  # GP26 (ADC0)

# Elbow angle limits (degrees)
ELBOW_ANGLE_MIN = 30.0
ELBOW_ANGLE_MAX = 180.0

# ADC smoothing: Exponential Moving Average alpha (0-1, higher = less smoothing)
# 0.1 = very smooth (slow response), 0.3 = moderate, 0.5 = responsive
EMA_ALPHA = 0.15

# Deadband: ignore angle changes smaller than this (degrees)
# Prevents micro-jitter when arm is held still
ANGLE_DEADBAND = 1.5

# Auto-calibration: samples to collect per phase (at ~100Hz)
FLEX_CAL_SAMPLES = 300   # 3 seconds per phase

# Home position (cm) — must match server
HOME_POS = [30.0, 0.0, 0.0]

# Workspace bounds (cm) — must match server
WS_X = (5.0, 28.0)
WS_Y = (-15.0, 15.0)
WS_Z = (-10.0, 20.0)


# ==========================================
# AXIS HELPERS
# ==========================================

def _axis_vector(axis_name):
    """Convert axis name ('x', 'y', 'z', '-x', etc.) to unit vector (i, j, k)."""
    mapping = {
        'x':  (1, 0, 0),  '-x': (-1, 0, 0),
        'y':  (0, 1, 0),  '-y': (0, -1, 0),
        'z':  (0, 0, 1),  '-z': (0, 0, -1),
    }
    return mapping.get(axis_name.lower(), (0, 1, 0))

# Precompute forearm and bend vectors from config
_FOREARM_VEC = _axis_vector(FOREARM_AXIS)
_BEND_VEC = _axis_vector(BEND_AXIS)


# ==========================================
# QUATERNION MATH
# ==========================================

def quat_conjugate(q):
    """Conjugate of quaternion q = (w, x, y, z) → (w, -x, -y, -z)."""
    return (q[0], -q[1], -q[2], -q[3])


def quat_multiply(q1, q2):
    """Hamilton product of two quaternions."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    )


def quat_rotate(q, v):
    """
    Rotate vector v = (vx, vy, vz) by quaternion q = (w, x, y, z).
    Returns rotated vector (rx, ry, rz).
    """
    v_quat = (0.0, v[0], v[1], v[2])
    q_conj = quat_conjugate(q)
    result = quat_multiply(quat_multiply(q, v_quat), q_conj)
    return (result[1], result[2], result[3])


# ==========================================
# ORIENTATION TRACKER CLASS
# ==========================================
class OrientationTracker:
    def __init__(self, debug=False):
        self.debug = debug
        self._sample_count = 0

        # --- Flex auto-calibration state ---
        self._flex_cal_phase = 0     # 0=extend, 1=bend, 2=done
        self._flex_cal_count = 0
        self._flex_cal_sum = 0
        self._flex_adc_extended = 0  # ADC when arm straight
        self._flex_adc_bent = 0      # ADC when arm bent max
        self._flex_calibrated = False

        # --- BNO055 calibration state ---
        self.is_calibrated = False
        self._cal_count = 0
        self._cal_r_world_sum = [0.0, 0.0, 0.0]
        self._bno_wait_count = 0   # countdown before BNO055 cal starts

        # Neutral R_world
        self.neutral_r_world = (0.0, 0.0, 0.0)
        self._heading_cos = 1.0   # cos(-heading) for frame rotation
        self._heading_sin = 0.0   # sin(-heading) for frame rotation
        
        # --- Flex sensor ADC + EMA smoothing ---
        self._flex_adc = None
        self._ema_value = None        # EMA-smoothed ADC
        self._last_angle = ELBOW_ANGLE_MAX  # for deadband
        if ADC is not None:
            try:
                self._flex_adc = ADC(Pin(FLEX_ADC_PIN))
            except Exception as e:
                print("Flex ADC init failed: {}".format(e))

    # ==========================================
    # FLEX AUTO-CALIBRATION
    # ==========================================
    def _flex_calibrate_tick(self):
        """
        Auto-calibrate flex sensor. Called each update (~100Hz).
        Phases: 0=wait-extend, 1=record-extend, 2=wait-bend, 3=record-bend, 4=done
        Returns True when calibration is complete.
        """
        if self._flex_adc is None:
            self._flex_calibrated = True
            return True

        WAIT_SAMPLES = 300  # 3 seconds countdown before each phase

        # --- Phase 0: Wait before recording extended ---
        if self._flex_cal_phase == 0:
            if self._flex_cal_count == 0:
                led.set("trk_wait_extend")
            self._flex_cal_count += 1
            remaining = (WAIT_SAMPLES - self._flex_cal_count) // 100
            if self._flex_cal_count % 100 == 1:
                print("  Extend arm... recording in {}s".format(remaining + 1))
            if self._flex_cal_count >= WAIT_SAMPLES:
                print(">>> RECORDING extended position...")
                led.set("trk_rec_extend")
                self._flex_cal_phase = 1
                self._flex_cal_count = 0
                self._flex_cal_sum = 0
            return False

        # --- Phase 1: Record extended ADC ---
        if self._flex_cal_phase == 1:
            raw = self._flex_adc.read_u16()
            self._flex_cal_sum += raw
            self._flex_cal_count += 1
            if self._flex_cal_count >= FLEX_CAL_SAMPLES:
                self._flex_adc_extended = self._flex_cal_sum // FLEX_CAL_SAMPLES
                print("Flex cal: EXTENDED ADC = {}".format(self._flex_adc_extended))
                print("")
                print(">>> Now get ready to BEND your arm fully...")
                self._flex_cal_phase = 2
                self._flex_cal_count = 0
                self._flex_cal_sum = 0
            return False

        # --- Phase 2: Wait before recording bent ---
        if self._flex_cal_phase == 2:
            if self._flex_cal_count == 0:
                led.set("trk_wait_bend")
            self._flex_cal_count += 1
            remaining = (WAIT_SAMPLES - self._flex_cal_count) // 100
            if self._flex_cal_count % 100 == 1:
                print("  Bend arm... recording in {}s".format(remaining + 1))
            if self._flex_cal_count >= WAIT_SAMPLES:
                print(">>> RECORDING bent position...")
                led.set("trk_rec_bend")
                self._flex_cal_phase = 3
                self._flex_cal_count = 0
                self._flex_cal_sum = 0
            return False

        # --- Phase 3: Record bent ADC ---
        if self._flex_cal_phase == 3:
            raw = self._flex_adc.read_u16()
            self._flex_cal_sum += raw
            self._flex_cal_count += 1
            if self._flex_cal_count >= FLEX_CAL_SAMPLES:
                self._flex_adc_bent = self._flex_cal_sum // FLEX_CAL_SAMPLES
                print("Flex cal: BENT ADC = {}".format(self._flex_adc_bent))

                # Validate
                diff = abs(self._flex_adc_extended - self._flex_adc_bent)
                if diff < 500:
                    print("WARNING: ADC range too small ({}). Using defaults.".format(diff))
                    self._flex_adc_extended = 40000
                    self._flex_adc_bent = 20000

                print("Flex cal DONE: range {} - {}".format(
                    self._flex_adc_bent, self._flex_adc_extended))
                print("")
                print(">>> Now hold arm in NEUTRAL for BNO055 calibration...")
                led.set("trk_flex_done")
                self._flex_calibrated = True
                self._flex_cal_phase = 4
                return True

        return False

    # ==========================================
    # FLEX SENSOR → ELBOW ANGLE (EMA + deadband)
    # ==========================================
    def read_elbow_angle(self):
        """
        Read flex sensor ADC with EMA smoothing + deadband → elbow angle.
        Returns: angle (ELBOW_ANGLE_MIN to ELBOW_ANGLE_MAX), or 180° if no sensor.
        """
        if self._flex_adc is None or not self._flex_calibrated:
            return ELBOW_ANGLE_MAX

        # Read raw ADC
        raw = self._flex_adc.read_u16()  # 0-65535

        # Exponential Moving Average
        if self._ema_value is None:
            self._ema_value = float(raw)
        else:
            self._ema_value = EMA_ALPHA * raw + (1.0 - EMA_ALPHA) * self._ema_value

        adc_val = self._ema_value

        # Linear map: extended_adc → 180°, bent_adc → ELBOW_ANGLE_MIN
        adc_range = self._flex_adc_extended - self._flex_adc_bent
        if abs(adc_range) < 1:
            return ELBOW_ANGLE_MAX

        # Normalize 0.0 (bent) to 1.0 (extended)
        t = (adc_val - self._flex_adc_bent) / adc_range
        if t < 0.0:
            t = 0.0
        if t > 1.0:
            t = 1.0

        # Map to angle: t=0 → ELBOW_ANGLE_MIN, t=1 → 180°
        angle = ELBOW_ANGLE_MIN + t * (ELBOW_ANGLE_MAX - ELBOW_ANGLE_MIN)

        # Deadband: only update if change exceeds threshold
        if abs(angle - self._last_angle) < ANGLE_DEADBAND:
            return self._last_angle

        self._last_angle = angle
        return angle

    # ==========================================
    # ISOSCELES FK: FLEX → R_LOCAL
    # ==========================================
    @staticmethod
    def compute_r_local(flex_deg):
        """
        Compute R vector in BNO055's local (body) frame.
        Uses isosceles triangle property (L_upper = L_forearm).

        R_local = L × (upper_arm_in_sensor_frame + forearm_in_sensor_frame)

        The forearm direction is FOREARM_AXIS.
        The upper arm bends away in the BEND_AXIS direction.

        Returns: (rx, ry, rz) in cm.
        """
        flex_rad = math.radians(flex_deg)
        cos_f = math.cos(flex_rad)
        sin_f = math.sin(flex_rad)

        # Forearm unit vector in sensor frame
        fx, fy, fz = _FOREARM_VEC

        # Upper arm in sensor frame:
        # upper_arm_local = -cos(flex) * forearm_dir + sin(flex) * bend_dir
        bx, by, bz = _BEND_VEC
        ux = -cos_f * fx + sin_f * bx
        uy = -cos_f * fy + sin_f * by
        uz = -cos_f * fz + sin_f * bz

        # R = L * (forearm + upper_arm)
        rx = L_ARM * (fx + ux)
        ry = L_ARM * (fy + uy)
        rz = L_ARM * (fz + uz)

        return (rx, ry, rz)

    # ==========================================
    # CALIBRATION
    # ==========================================
    def _calibrate_sample(self, quat, flex_deg):
        """Accumulate calibration samples → average R_world at neutral."""
        r_local = self.compute_r_local(flex_deg)
        r_world = quat_rotate(quat, r_local)

        self._cal_r_world_sum[0] += r_world[0]
        self._cal_r_world_sum[1] += r_world[1]
        self._cal_r_world_sum[2] += r_world[2]
        self._cal_count += 1

        if self._cal_count >= CALIBRATION_SAMPLES:
            n = CALIBRATION_SAMPLES
            self.neutral_r_world = (
                self._cal_r_world_sum[0] / n,
                self._cal_r_world_sum[1] / n,
                self._cal_r_world_sum[2] / n,
            )
            
            # --- Heading alignment ---
            # The horizontal direction of neutral_r_world is the user's
            # "forward" direction. Compute heading angle so we can rotate
            # all subsequent deltas to align user-forward → robot-X.
            nx = self.neutral_r_world[0]
            ny = self.neutral_r_world[1]
            horiz = math.sqrt(nx * nx + ny * ny)
            if horiz > 0.1:
                heading = math.atan2(ny, nx)
                self._heading_cos = math.cos(heading)
                self._heading_sin = math.sin(heading)
            else:
                # Arm pointing straight up/down — can't determine heading
                self._heading_cos = 1.0
                self._heading_sin = 0.0
            
            self.is_calibrated = True
            led.set("trk_calibrated")
            print("Calibration OK. Neutral R_world: "
                  "({:.1f}, {:.1f}, {:.1f})".format(*self.neutral_r_world))
            print("Heading alignment: {:.1f} deg".format(heading_deg))
            print("Axis config: forearm={} bend={}".format(FOREARM_AXIS, BEND_AXIS))

    # ==========================================
    # CLAMP
    # ==========================================
    @staticmethod
    def clamp(value, min_val, max_val):
        if value < min_val:
            return min_val
        if value > max_val:
            return max_val
        return value

    # ==========================================
    # MAIN UPDATE
    # ==========================================
    def update(self, quat, flex_deg=None):
        """
        Process one sample → (x, y, z) position.

        Parameters:
          quat:     (w, x, y, z) quaternion from bno.quaternion()
          flex_deg: elbow angle in degrees (or None to read from ADC)

        Returns:
          None during calibration.
          (x, y, z) tuple in cm after calibration.
        """
        # --- Flex auto-calibration first ---
        if not self._flex_calibrated:
            self._flex_calibrate_tick()
            return None

        # --- Wait for user to return arm to neutral ---
        if not self.is_calibrated and self._bno_wait_count < 300:
            if self._bno_wait_count == 0:
                led.set("trk_wait_neutral")
            self._bno_wait_count += 1
            remaining = (300 - self._bno_wait_count) // 100
            if self._bno_wait_count % 100 == 1:
                print("  Return arm to neutral... recording in {}s".format(remaining + 1))
            if self._bno_wait_count == 300:
                print(">>> RECORDING neutral position...")
                led.set("trk_rec_neutral")
            return None

        if flex_deg is None:
            flex_deg = self.read_elbow_angle()

        if quat is None or quat[0] is None:
            return None

        # --- BNO055 calibration ---
        if not self.is_calibrated:
            self._calibrate_sample(quat, flex_deg)
            return None

        # --- R_local from flex ---
        r_local = self.compute_r_local(flex_deg)

        # --- Rotate to world frame ---
        r_world = quat_rotate(quat, r_local)

        
        # --- Offset from neutral ---
        dx = r_world[0] - self.neutral_r_world[0]
        dy = r_world[1] - self.neutral_r_world[1]
        dz = r_world[2] - self.neutral_r_world[2]

        # --- Rotate delta into robot frame ---
        # Rotate (dx, dy) by -heading so user's forward → robot X axis
        # Uses: cos(-h) = cos(h), sin(-h) = -sin(h)
        c = self._heading_cos
        s = self._heading_sin
        rx = dx * c + dy * s     # cos(-h)*dx - sin(-h)*dy = cos(h)*dx + sin(h)*dy
        ry = -dx * s + dy * c    # sin(-h)*dx + cos(-h)*dy = -sin(h)*dx + cos(h)*dy

        x = HOME_POS[0] + rx
        y = HOME_POS[1] + ry
        z = HOME_POS[2] - dz  # negated: BNO055 Z points down (NED)

        # Clamping disabled for analysis — re-enable later
        x = self.clamp(x, WS_X[0], WS_X[1])
        y = self.clamp(y, WS_Y[0], WS_Y[1])
        z = self.clamp(z, WS_Z[0], WS_Z[1])

        # --- Debug ---
        self._sample_count += 1
        if self.debug and self._sample_count % 50 == 0:
            r_mag = math.sqrt(r_local[0]**2 + r_local[1]**2 + r_local[2]**2)
            print("DBG flex={:.0f} R={:.1f} rw=({:.1f},{:.1f},{:.1f}) -> x={:.1f} y={:.1f} z={:.1f}".format(
                flex_deg, r_mag, r_world[0], r_world[1], r_world[2], x, y, z))

        return (x, y, z)

    # ==========================================
    # RESET
    # ==========================================
    def reset(self, quat=None, flex_deg=None):
        """Reset tracker to current pose or start recalibration."""
        if quat is not None:
            if flex_deg is None:
                flex_deg = self.read_elbow_angle()
            r_local = self.compute_r_local(flex_deg)
            self.neutral_r_world = quat_rotate(quat, r_local)
            # Recompute heading alignment
            nx = self.neutral_r_world[0]
            ny = self.neutral_r_world[1]
            horiz = math.sqrt(nx * nx + ny * ny)
            if horiz > 0.1:
                heading = math.atan2(ny, nx)
                self._heading_cos = math.cos(heading)
                self._heading_sin = math.sin(heading)
            print("Tracker reset to current pose")
        else:
            self.is_calibrated = False
            self._cal_count = 0
            self._cal_r_world_sum = [0.0, 0.0, 0.0]
            self._heading_cos = 1.0
            self._heading_sin = 0.0
            self._ema_value = None
            self._last_angle = ELBOW_ANGLE_MAX
            print("Tracker reset -- recalibrating...")


# ==========================================
# USAGE EXAMPLE
# ==========================================
if __name__ == "__main__":
    import time
    import machine
    from bno055 import BNO055

    i2c = machine.I2C(0, sda=machine.Pin(4), scl=machine.Pin(5))
    bno = BNO055(i2c)

    tracker = OrientationTracker(debug=True)

    print("=== Position Tracker ===")
    print("Axis config: forearm={} bend={}".format(FOREARM_AXIS, BEND_AXIS))
    print("EMA alpha={}, deadband={}deg".format(EMA_ALPHA, ANGLE_DEADBAND))
    print("")
    print(">>> Hold arm EXTENDED (straight) for calibration...")

    while True:
        quat = bno.quaternion()

        if quat is None:
            time.sleep_ms(10)
            continue

        result = tracker.update(quat)

        if result is not None:
            x, y, z = result
            print("Pos: x={:.1f}, y={:.1f}, z={:.1f}".format(x, y, z))

        time.sleep_ms(10)
