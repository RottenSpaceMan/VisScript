# imu_linear_accel.py
# Purpose: read MPU6050-like IMU, calibrate, estimate orientation (complementary filter),
# convert raw accelerometer to linear acceleration (m/s^2) with gravity removed.

import time
import math

G = 9.80665  # m/s^2

# Default sensitivities for MPU6050 at ±2g and ±250°/s
ACCEL_SENSITIVITY = 16384.0  # LSB/g
GYRO_SENSITIVITY  = 131.0    # LSB / (deg/s)

class IMUProcessor:
    def __init__(self, mpu, accel_sens=ACCEL_SENSITIVITY, gyro_sens=GYRO_SENSITIVITY, alpha=0.98):
        """
        mpu: object exposing .get_accel_raw() -> (ax_raw, ay_raw, az_raw) ints
                      and .get_gyro_raw()  -> (gx_raw, gy_raw, gz_raw) ints
        accel_sens: LSB per g (e.g., 16384 for ±2g)
        gyro_sens: LSB per deg/s (e.g., 131 for ±250°/s)
        alpha: complementary filter weight (0..1) — higher favors gyro for short-term
        """
        self.mpu = mpu
        self.accel_sens = accel_sens
        self.gyro_sens = gyro_sens
        self.alpha = alpha

        # calibration params (filled by calibrate)
        self.accel_bias = [0.0, 0.0, 0.0]   # in LSB
        self.gyro_bias = [0.0, 0.0, 0.0]    # in LSB

        # orientation: roll, pitch, yaw in radians
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        self.last_time = None

    def calibrate(self, samples=500, delay=0.005):
        """Estimate static biases. Keep IMU perfectly still during calibration."""
        ax_sum = ay_sum = az_sum = 0
        gx_sum = gy_sum = gz_sum = 0
        for i in range(samples):
            ax, ay, az = self.mpu.accel.xyz
            gx, gy, gz = self.mpu.gyro.xyz
            ax_sum += ax
            ay_sum += ay
            az_sum += az
            gx_sum += gx
            gy_sum += gy
            gz_sum += gz
            time.sleep(delay)

        self.accel_bias[0] = ax_sum / samples
        self.accel_bias[1] = ay_sum / samples
        self.accel_bias[2] = az_sum / samples - self.accel_sens  # remove +1g on Z if sensor resting with Z up

        self.gyro_bias[0] = gx_sum / samples
        self.gyro_bias[1] = gy_sum / samples
        self.gyro_bias[2] = gz_sum / samples
        return {
            'accel_bias': self.accel_bias[:],
            'gyro_bias': self.gyro_bias[:]
        }

    def raw_to_physical(self, raw_acc):
        """Convert raw accelerometer LSB to m/s^2 as a 3-tuple."""
        ax = (raw_acc[0] - self.accel_bias[0]) / self.accel_sens * G
        ay = (raw_acc[1] - self.accel_bias[1]) / self.accel_sens * G
        az = (raw_acc[2] - self.accel_bias[2]) / self.accel_sens * G
        return (ax, ay, az)

    def raw_gyro_to_dps(self, raw_gyr):
        """Convert raw gyro LSB to degrees/s (bias removed)"""
        gx = (raw_gyr[0] - self.gyro_bias[0]) / self.gyro_sens
        gy = (raw_gyr[1] - self.gyro_bias[1]) / self.gyro_sens
        gz = (raw_gyr[2] - self.gyro_bias[2]) / self.gyro_sens
        return (gx, gy, gz)

    def update_orientation(self, dt, acc_mps2, gyro_dps):
        """
        Complementary filter to estimate roll/pitch and integrate yaw.
        - dt: seconds since last update
        - acc_mps2: tuple (ax, ay, az) in m/s^2
        - gyro_dps: tuple (gx, gy, gz) in degrees/s
        """
        ax, ay, az = acc_mps2
        gx, gy, gz = gyro_dps

        # Compute roll and pitch from accelerometer (safe when not highly dynamic)
        # roll = atan2(ay, az)
        # pitch = atan2(-ax, sqrt(ay^2 + az^2))
        # (signed axes depend on mounting — adjust signs if your orientation differs)
        roll_acc = math.atan2(ay, az) if (az != 0 or ay != 0) else self.roll
        pitch_acc = math.atan2(-ax, math.sqrt(ay*ay + az*az)) if True else self.pitch

        # Gyro rates (rad/s)
        gx_r = math.radians(gx)
        gy_r = math.radians(gy)
        gz_r = math.radians(gz)

        # Integrate gyro for angles
        roll_gyro = self.roll + gx_r * dt
        pitch_gyro = self.pitch + gy_r * dt
        yaw_gyro = self.yaw + gz_r * dt

        # Complementary filter: combine gyro short-term and accel long-term
        self.roll  = self.alpha * roll_gyro  + (1 - self.alpha) * roll_acc
        self.pitch = self.alpha * pitch_gyro + (1 - self.alpha) * pitch_acc
        self.yaw   = yaw_gyro  # yaw has no accel reference here (drifts). Use magnetometer if available.

    def rotate_world_gravity_to_sensor(self):
        """Return gravity vector expressed in sensor frame using current roll/pitch/yaw.
           We rotate the world gravity (0,0,G) into the sensor frame:
           sensor_g = R_body_to_sensor * [0,0,G]
           where R_body_to_sensor is rotation from world -> sensor using roll/pitch/yaw.
           For our usage, we compute gravity in sensor coords directly.
        """
        # Use standard Tait-Bryan (roll around x, pitch around y, yaw around z)
        cr = math.cos(self.roll); sr = math.sin(self.roll)
        cp = math.cos(self.pitch); sp = math.sin(self.pitch)
        cy = math.cos(self.yaw); sy = math.sin(self.yaw)

        # Rotation matrix from body(sensor) to world: R = Rz(yaw) * Ry(pitch) * Rx(roll)
        # We want gravity in sensor frame = R^T * [0,0,G]  (transpose = world->sensor)
        # Multiplying R^T by (0,0,G) is equivalent to take the third column of R^T times G, i.e.
        gx_s = -sp * G        # derived simplification
        gy_s = sr * cp * G
        gz_s = cr * cp * G

        # Note: signs depend on chosen axis definitions. If results seem inverted,
        # adjust the sign conventions (e.g., pitch_acc formula).
        return (gx_s, gy_s, gz_s)

    def get_linear_acceleration(self):
        """
        Main convenience function:
        - reads raw sensors,
        - converts to physical units,
        - updates orientation via complementary filter,
        - computes gravity in sensor frame,
        - subtracts gravity to yield linear acceleration (m/s^2).
        Returns:
           linear_acc (ax,ay,az) in sensor frame (m/s^2),
           orientation (roll,pitch,yaw) in radians,
           raw_acc_mps2 (the measured acceleration including gravity)
        """
        now = time.ticks_ms() / 1000.0
        if self.last_time is None:
            self.last_time = now
            dt = 0.01
        else:
            dt = now - self.last_time
            if dt <= 0: dt = 0.001
            self.last_time = now

        raw_a = self.mpu.accel.xyz
        raw_g = self.mpu.gyro.xyz

        acc_mps2 = self.raw_to_physical(raw_a)
        gyro_dps = self.raw_gyro_to_dps(raw_g)

        # update orientation
        self.update_orientation(dt, acc_mps2, gyro_dps)

        # gravity in sensor frame
        g_sensor = self.rotate_world_gravity_to_sensor()

        # linear acceleration = measured - gravity
        lin_ax = acc_mps2[0] - g_sensor[0]
        lin_ay = acc_mps2[1] - g_sensor[1]
        lin_az = acc_mps2[2] - g_sensor[2]

        return ( (lin_ax, lin_ay, lin_az), (self.roll, self.pitch, self.yaw), acc_mps2 )
