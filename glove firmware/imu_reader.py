# imu_reader.py
from machine import Pin, I2C
from mpu6050 import MPU6050
import math
import time
from imu_linear_accel import IMUProcessor  # <— import our linear acceleration module
from bno055 import BNO055       # your Adafruit driver
from position_tracker import OrientationTracker
from i2c_bus import i2c as _i2c

# Global variables
_last_time = time.ticks_ms()
_yaw_angle = 0

_mpu1 = MPU6050(_i2c, 0)  # AD0 = GND
_bno = BNO055(_i2c)
_proc1 = IMUProcessor(_mpu1)
_tracker = OrientationTracker()

# ── Hand orientation state ──
# MPU6050 mounting: +X toward fingers, +Y toward thumb, +Z up from back of hand
_mpu_roll = 0.0       # radians (around X — wrist roll, pronation/supination)
_mpu_pitch = 0.0      # radians (around Y — hand up/down)
_mpu_yaw = 0.0        # radians (around Z — hand sweep left/right)
_neutral_rel = None    # neutral relative quaternion (set during calibration)
_COMP_ALPHA = 0.98     # complementary filter weight (higher = more gyro trust)


# ============================================================
# QUATERNION HELPERS (for relative orientation)
# ============================================================

def _euler_to_quat(roll, pitch, yaw):
    """Euler angles (radians, ZYX convention) → quaternion (w, x, y, z)."""
    cr = math.cos(roll / 2.0);  sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0); sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0);   sy = math.sin(yaw / 2.0)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _quat_conj(q):
    """Quaternion conjugate (inverse for unit quaternions)."""
    return (q[0], -q[1], -q[2], -q[3])


def _quat_mul(q1, q2):
    """Hamilton product of two quaternions."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def _quat_to_euler(q):
    """Quaternion → (roll, pitch, yaw) in degrees, ZYX convention."""
    w, x, y, z = q

    # Roll (rotation around X axis)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (rotation around Y axis) — clamped for asin safety
    sinp = 2.0 * (w * y - z * x)
    if sinp >= 1.0:
        pitch = math.pi / 2.0
    elif sinp <= -1.0:
        pitch = -math.pi / 2.0
    else:
        pitch = math.asin(sinp)

    # Yaw (rotation around Z axis)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


# ============================================================
# MPU6050 ORIENTATION (complementary filter)
# ============================================================

def _update_mpu_orientation(accel, gyro, dt):
    """Update MPU6050 roll/pitch/yaw using complementary filter.
    accel: (ax, ay, az) in g
    gyro:  (gx, gy, gz) in deg/s
    dt:    seconds since last update
    """
    global _mpu_roll, _mpu_pitch, _mpu_yaw

    ax, ay, az = accel
    gx, gy, gz = gyro

    # Roll & pitch from accelerometer (gravity reference)
    roll_acc = math.atan2(ay, az)
    pitch_acc = math.atan2(-ax, math.sqrt(ay * ay + az * az))

    # Gyro rates → rad/s
    gx_r = math.radians(gx)
    gy_r = math.radians(gy)
    gz_r = math.radians(gz)

    # Complementary filter: gyro for fast changes, accel for long-term
    if dt > 0:
        _mpu_roll = _COMP_ALPHA * (_mpu_roll + gx_r * dt) + (1.0 - _COMP_ALPHA) * roll_acc
        _mpu_pitch = _COMP_ALPHA * (_mpu_pitch + gy_r * dt) + (1.0 - _COMP_ALPHA) * pitch_acc
        _mpu_yaw += gz_r * dt  # gyro integration only (no mag reference)


def _get_relative_orientation(q_bno):
    """Compute hand orientation relative to forearm.

    Uses:
      q_bno:  BNO055 quaternion (forearm, world-frame)
      q_mpu:  MPU6050 quaternion built from complementary filter (hand, world-frame)

    Returns: (roll, pitch, yaw) in degrees.
      (0, 0, 0) = hand aligned with forearm (neutral position).
      roll  = wrist roll (pronation/supination) → j4
      pitch = hand up/down (dorsiflexion)       → j3
      yaw   = hand sweep left/right
    """
    global _neutral_rel

    # Build MPU6050 world-frame quaternion from Euler angles
    q_mpu = _euler_to_quat(_mpu_roll, _mpu_pitch, _mpu_yaw)

    # Relative orientation: hand in forearm's frame
    # q_rel = conj(q_forearm) × q_hand
    q_rel = _quat_mul(_quat_conj(q_bno), q_mpu)

    # First valid reading → save as neutral reference
    if _neutral_rel is None:
        _neutral_rel = q_rel
        return (0.0, 0.0, 0.0)

    # Delta from neutral: how much has the hand moved from calibrated pose
    # q_delta = conj(q_neutral) × q_rel
    q_delta = _quat_mul(_quat_conj(_neutral_rel), q_rel)

    return _quat_to_euler(q_delta)


def calibrate_hand_neutral():
    """Recapture current pose as the neutral (zero) orientation.
    Call this when the hand is flat, aligned with the forearm."""
    global _neutral_rel
    q_bno = _bno.quaternion()
    if q_bno is not None:
        q_mpu = _euler_to_quat(_mpu_roll, _mpu_pitch, _mpu_yaw)
        _neutral_rel = _quat_mul(_quat_conj(q_bno), q_mpu)
        print("Hand neutral orientation calibrated")






# ============================================================
# INIT & READ
# ============================================================

def init_imu():
    _proc1.calibrate(samples=400, delay=0.01)

    # Let the complementary filter settle with ~50 samples
    for _ in range(50):
        accel = _mpu1.accel.xyz
        gyro = _mpu1.gyro.xyz
        _update_mpu_orientation(accel, gyro, 0.01)
        time.sleep_ms(10)

    # Calibrate neutral hand orientation (hand should be flat on forearm)
    calibrate_hand_neutral()

    print("IMU initialized")
    return _mpu1


def complementary(accel, gyro, dt=0.05, alpha=0.98):
    ax, ay, az = accel
    gx, gy, gz = gyro
    roll_acc = math.atan2(ay, az) * 180 / math.pi
    pitch_acc = math.atan2(-ax, math.sqrt(ay*ay + az*az)) * 180 / math.pi
    return roll_acc, pitch_acc, gz * 4 * dt


def get_angle(accel):
    ax, ay, az = accel
    roll = math.atan2(ay, az) * 57.2958
    pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2)) * 57.2958
    return roll, pitch


def read_imu(mpu1):
    result = None

    global _last_time, _yaw_angle

    while result is None:
        accel1 = mpu1.accel.xyz
        gyro1 = mpu1.gyro.xyz

        # Calculate time difference
        current_time = time.ticks_ms()
        dt = time.ticks_diff(current_time, _last_time) / 1000.0
        _last_time = current_time

        # Update MPU6050 orientation (complementary filter)
        _update_mpu_orientation(accel1, gyro1, dt)

        quat = _bno.quaternion()

        # Skip if sensor returns None (BNO055 sometimes does this)
        if quat is None:
            time.sleep_ms(10)
            continue

        # Run the position pipeline
        result = _tracker.update(quat)

    x, y, z = result

    # Use ABSOLUTE MPU6050 angles (gravity-referenced)
    # This avoids the elbow coupling problem of relative orientation.
    # pitch: 0° = hand horizontal, +ve = hand tilted up, -ve = tilted down
    # roll:  0° = palm down, 90° = palm left, -90° = palm right
    hand_pitch = math.degrees(_mpu_pitch)
    hand_roll = math.degrees(_mpu_roll)

    return hand_pitch, 0.0, hand_roll, x, y, z

