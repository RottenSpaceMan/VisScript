"""
System Test & Validation Script
================================
Comprehensive testing to verify your IMU tracking system is working correctly.

Run this script to:
1. Test hardware connections
2. Verify sensor functionality
3. Calibrate and test tracking
4. Benchmark performance
5. Validate tracking accuracy
"""

import machine
import time
import math
import sys

import config
from bno055_imu import BNO055_IMU
from position_tracker import PositionTracker
from quaternion_math import quaternion_to_euler, vector_magnitude


class SystemTester:
    """
    Automated testing suite for IMU position tracking.
    """
    
    def __init__(self):
        self.i2c = None
        self.imu = None
        self.tracker = None
        self.test_results = {}
    
    
    def print_header(self, title):
        """Print formatted test section header."""
        print("\n" + "="*60)
        print(f"  {title}")
        print("="*60 + "\n")
    
    
    def print_result(self, test_name, passed, details=""):
        """Print test result with consistent formatting."""
        status = "✓ PASS" if passed else "✗ FAIL"
        print(f"{status}: {test_name}")
        if details:
            print(f"       {details}")
        self.test_results[test_name] = passed
    
    
    def test_i2c_connection(self):
        """Test I2C bus and device detection."""
        self.print_header("TEST 1: I2C Connection")
        
        try:
            # Initialize I2C
            self.i2c = machine.I2C(
                config.I2C_ID,
                scl=machine.Pin(config.I2C_SCL_PIN),
                sda=machine.Pin(config.I2C_SDA_PIN),
                freq=config.I2C_FREQ
            )
            
            print(f"I2C{config.I2C_ID} initialized")
            print(f"  SCL: GP{config.I2C_SCL_PIN}")
            print(f"  SDA: GP{config.I2C_SDA_PIN}")
            print(f"  Frequency: {config.I2C_FREQ} Hz\n")
            
            # Scan for devices
            devices = self.i2c.scan()
            
            if not devices:
                self.print_result("I2C Device Detection", False, 
                                "No devices found! Check wiring.")
                print("\nExpected wiring:")
                print("  BNO055 VIN -> Pico 3.3V")
                print("  BNO055 GND -> Pico GND")
                print(f"  BNO055 SDA -> Pico GP{config.I2C_SDA_PIN}")
                print(f"  BNO055 SCL -> Pico GP{config.I2C_SCL_PIN}\n")
                return False
            
            print(f"Devices found: {[hex(d) for d in devices]}")
            
            # Check for BNO055
            if config.BNO055_ADDRESS in devices:
                self.print_result("BNO055 Detection", True,
                                f"Found at address {hex(config.BNO055_ADDRESS)}")
                return True
            else:
                self.print_result("BNO055 Detection", False,
                                f"Expected {hex(config.BNO055_ADDRESS)}, found {[hex(d) for d in devices]}")
                print("\nTry:")
                print("  - Check ADR pin (LOW=0x28, HIGH=0x29)")
                print("  - Update config.BNO055_ADDRESS")
                return False
                
        except Exception as e:
            self.print_result("I2C Initialization", False, str(e))
            return False
    
    
    def test_bno055_communication(self):
        """Test BNO055 register reading and chip ID."""
        self.print_header("TEST 2: BNO055 Communication")
        
        try:
            # Initialize sensor
            self.imu = BNO055_IMU(self.i2c, address=config.BNO055_ADDRESS)
            
            if self.imu._simulation_mode:
                self.print_result("Sensor Mode", False, "Running in simulation mode")
                return False
            
            # Read chip ID
            chip_id = self.imu.sensor._read_reg(0x00, 1)[0]
            
            if chip_id == 0xA0:
                self.print_result("Chip ID", True, f"0x{chip_id:02X} (correct)")
            else:
                self.print_result("Chip ID", False, f"0x{chip_id:02X} (expected 0xA0)")
                return False
            
            # Read sensor data
            quat = self.imu.read_quaternion()
            accel = self.imu.read_accelerometer()
            gyro = self.imu.read_gyroscope()
            
            print(f"\nSensor readings:")
            print(f"  Quaternion: {quat}")
            print(f"  Accel: {accel}")
            print(f"  Gyro: {gyro}")
            
            self.print_result("Sensor Communication", True, "All registers readable")
            return True
            
        except Exception as e:
            self.print_result("Sensor Communication", False, str(e))
            return False
    
    
    def test_calibration(self):
        """Test sensor calibration."""
        self.print_header("TEST 3: Sensor Calibration")
        
        print("Starting calibration...")
        print("Instructions:")
        print("  1. Keep STILL for gyro (3 seconds)")
        print("  2. Rotate slowly through 6 orientations for accel")
        print("  3. Draw figure-8 in air for magnetometer\n")
        
        success = self.imu.wait_for_calibration(timeout=60, threshold=2)
        
        calib = self.imu.get_calibration_status()
        print(f"\nFinal calibration:")
        print(f"  System:        {calib['system']}/3")
        print(f"  Gyroscope:     {calib['gyro']}/3")
        print(f"  Accelerometer: {calib['accel']}/3")
        print(f"  Magnetometer:  {calib['mag']}/3")
        
        if success:
            self.print_result("Calibration", True, "All sensors calibrated")
        else:
            self.print_result("Calibration", False, "Timeout or incomplete")
            print("\nTip: If magnetometer won't calibrate, use mode='IMU' in config")
        
        return success
    
    
    def test_stationary_readings(self):
        """Test sensor stability when stationary."""
        self.print_header("TEST 4: Stationary Stability")
        
        print("Keep sensor COMPLETELY STILL for 5 seconds...\n")
        time.sleep(2)
        
        # Collect samples
        accel_samples = []
        gyro_samples = []
        
        for i in range(500):  # 5 seconds at 100Hz
            accel = self.imu.read_linear_accel()
            gyro = self.imu.read_gyroscope()
            
            accel_samples.append(vector_magnitude(accel))
            gyro_samples.append(vector_magnitude(gyro))
            
            if i % 100 == 0:
                print(f"  {i//100}s: accel={accel_samples[-1]:.4f} m/s², gyro={gyro_samples[-1]:.2f} deg/s")
            
            time.sleep(0.01)
        
        # Calculate statistics
        accel_mean = sum(accel_samples) / len(accel_samples)
        gyro_mean = sum(gyro_samples) / len(gyro_samples)
        
        accel_std = math.sqrt(sum((x - accel_mean)**2 for x in accel_samples) / len(accel_samples))
        gyro_std = math.sqrt(sum((x - gyro_mean)**2 for x in gyro_samples) / len(gyro_samples))
        
        print(f"\nStatistics:")
        print(f"  Accel: mean={accel_mean:.4f}, std={accel_std:.4f} m/s²")
        print(f"  Gyro:  mean={gyro_mean:.2f}, std={gyro_std:.2f} deg/s")
        
        # Check if within thresholds
        accel_good = accel_mean < 0.1 and accel_std < 0.05
        gyro_good = gyro_mean < 2.0 and gyro_std < 2.0
        
        if accel_good and gyro_good:
            self.print_result("Stationary Stability", True, "Low noise, good calibration")
        else:
            self.print_result("Stationary Stability", False, "High noise or drift")
            print("\nRecommendations:")
            if not accel_good:
                print("  - Recalibrate accelerometer")
                print("  - Check for vibrations")
            if not gyro_good:
                print("  - Recalibrate gyroscope")
                print("  - Keep sensor completely still during calibration")
        
        return accel_good and gyro_good
    
    
    def test_position_tracking(self):
        """Test position tracking algorithm."""
        self.print_header("TEST 5: Position Tracking")
        
        # Initialize tracker
        self.tracker = PositionTracker(self.imu)
        
        print("Calibrating tracker biases...")
        self.tracker.calibrate(samples=100)
        
        print("\nTest 1: Stationary Drift")
        print("Keep sensor still for 10 seconds...\n")
        time.sleep(1)
        
        for i in range(1000):
            self.tracker.update()
            if i % 200 == 0:
                pos = self.tracker.position
                print(f"  {i//100}s: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m")
            time.sleep(0.01)
        
        # Check drift
        final_drift = vector_magnitude(self.tracker.position)
        print(f"\nStationary drift: {final_drift:.3f} m")
        
        if final_drift < 0.1:
            self.print_result("Stationary Drift", True, f"{final_drift:.3f} m (excellent)")
        elif final_drift < 0.3:
            self.print_result("Stationary Drift", True, f"{final_drift:.3f} m (acceptable)")
        else:
            self.print_result("Stationary Drift", False, f"{final_drift:.3f} m (too high)")
        
        # Test 2: Movement tracking
        print("\n\nTest 2: Movement Detection")
        print("Move sensor in a ~10cm circle and return to start...\n")
        
        self.tracker.reset()
        input("Press Enter when ready to start...")
        
        positions = []
        for i in range(500):  # 5 seconds
            state = self.tracker.update()
            positions.append(list(state['position']))
            
            if i % 100 == 0:
                pos = state['position']
                vel = vector_magnitude(state['velocity'])
                print(f"  {i//100}s: pos=[{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m, vel={vel:.2f} m/s")
            
            time.sleep(0.01)
        
        # Analyze movement
        max_displacement = max(vector_magnitude(p) for p in positions)
        final_position = vector_magnitude(positions[-1])
        
        print(f"\nMovement analysis:")
        print(f"  Max displacement: {max_displacement:.3f} m")
        print(f"  Final position:   {final_position:.3f} m")
        print(f"  Path length:      {self.tracker.path_length:.3f} m")
        print(f"  Return accuracy:  {final_position:.3f} m")
        
        movement_detected = max_displacement > 0.05
        return_accuracy = final_position < 0.15
        
        if movement_detected and return_accuracy:
            self.print_result("Movement Tracking", True, "Motion detected, good return accuracy")
        elif movement_detected:
            self.print_result("Movement Tracking", True, "Motion detected (return accuracy needs tuning)")
        else:
            self.print_result("Movement Tracking", False, "Little/no movement detected")
        
        return movement_detected
    
    
    def test_zupt_detection(self):
        """Test ZUPT (stationary detection)."""
        self.print_header("TEST 6: ZUPT Detection")
        
        print("This test verifies stationary period detection.\n")
        
        print("Phase 1: Keep still for 3 seconds...")
        time.sleep(1)
        
        still_count = 0
        for i in range(300):
            state = self.tracker.update()
            if state['is_stationary']:
                still_count += 1
            time.sleep(0.01)
        
        still_percent = (still_count / 300) * 100
        print(f"  Detected as stationary: {still_percent:.1f}%")
        
        print("\nPhase 2: Move continuously for 3 seconds...")
        input("Press Enter when ready...")
        
        moving_count = 0
        for i in range(300):
            state = self.tracker.update()
            if not state['is_stationary']:
                moving_count += 1
            time.sleep(0.01)
        
        moving_percent = (moving_count / 300) * 100
        print(f"  Detected as moving: {moving_percent:.1f}%")
        
        zupt_works = still_percent > 80 and moving_percent > 80
        
        if zupt_works:
            self.print_result("ZUPT Detection", True, "Correctly detects stationary and moving")
        else:
            self.print_result("ZUPT Detection", False, "Detection sensitivity needs tuning")
            print("\nAdjust in config.py:")
            if still_percent < 80:
                print("  - Increase ZUPT thresholds (less sensitive)")
            if moving_percent < 80:
                print("  - Decrease ZUPT thresholds (more sensitive)")
        
        return zupt_works
    
    
    def benchmark_performance(self):
        """Benchmark system performance."""
        self.print_header("TEST 7: Performance Benchmark")
        
        import gc
        
        print("Running 1000 updates...")
        
        gc.collect()
        mem_start = gc.mem_free()
        time_start = time.ticks_us()
        
        for i in range(1000):
            self.tracker.update()
        
        time_elapsed = time.ticks_diff(time.ticks_us(), time_start)
        mem_used = mem_start - gc.mem_free()
        
        samples_per_sec = 1000000000 / time_elapsed
        avg_time_us = time_elapsed / 1000
        
        print(f"\nResults:")
        print(f"  Sample rate: {samples_per_sec:.1f} Hz")
        print(f"  Time per update: {avg_time_us:.1f} µs")
        print(f"  Memory used: {mem_used} bytes")
        print(f"  Target rate: {config.SAMPLE_RATE_HZ} Hz")
        
        meets_target = samples_per_sec >= config.SAMPLE_RATE_HZ
        
        if meets_target:
            self.print_result("Performance", True, f"Achieves {config.SAMPLE_RATE_HZ} Hz target")
        else:
            self.print_result("Performance", False, f"Below {config.SAMPLE_RATE_HZ} Hz target")
            print("\nRecommendations:")
            print("  - Install ulab for 10-20x speedup")
            print("  - Reduce SAMPLE_RATE_HZ in config")
            print("  - Disable ENABLE_HISTORY")
        
        return meets_target
    
    
    def print_summary(self):
        """Print test summary."""
        self.print_header("TEST SUMMARY")
        
        total = len(self.test_results)
        passed = sum(1 for v in self.test_results.values() if v)
        
        print(f"Tests run: {total}")
        print(f"Passed: {passed}")
        print(f"Failed: {total - passed}\n")
        
        for test, result in self.test_results.items():
            status = "✓" if result else "✗"
            print(f"  {status} {test}")
        
        print()
        
        if passed == total:
            print("🎉 ALL TESTS PASSED!")
            print("Your system is ready for position tracking!\n")
        elif passed >= total * 0.7:
            print("⚠️  MOST TESTS PASSED")
            print("System should work, but consider addressing failures.\n")
        else:
            print("❌ MULTIPLE FAILURES")
            print("Review failed tests and check hardware/configuration.\n")
        
        return passed == total
    
    
    def run_all_tests(self):
        """Run complete test suite."""
        print("\n" + "="*60)
        print("  IMU POSITION TRACKING SYSTEM TEST")
        print("  Comprehensive Validation Suite")
        print("="*60)
        
        # Hardware tests
        if not self.test_i2c_connection():
            print("\n⚠️  I2C connection failed. Fix hardware before proceeding.")
            return False
        
        if not self.test_bno055_communication():
            print("\n⚠️  BNO055 communication failed. Check sensor.")
            return False
        
        # Calibration (required for remaining tests)
        if not self.test_calibration():
            print("\n⚠️  Calibration incomplete. Continuing anyway...")
        
        # Functional tests
        self.test_stationary_readings()
        self.test_position_tracking()
        self.test_zupt_detection()
        self.benchmark_performance()
        
        # Summary
        return self.print_summary()


def quick_test():
    """
    Quick 30-second test for basic functionality.
    """
    print("\n=== QUICK SYSTEM TEST (30 seconds) ===\n")
    
    try:
        # Setup
        i2c = machine.I2C(0, scl=machine.Pin(5), sda=machine.Pin(4), freq=100000)
        devices = i2c.scan()
        
        if not devices:
            print("✗ No I2C devices found!")
            print("Check your wiring and try again.")
            return False
        
        print(f"✓ I2C devices: {[hex(d) for d in devices]}")
        
        # Initialize
        imu = BNO055_IMU(i2c)
        print("✓ BNO055 initialized")
        
        # Quick calibration check
        calib = imu.get_calibration_status()
        print(f"  Calibration: SYS={calib['system']} GYRO={calib['gyro']} "
              f"ACCEL={calib['accel']} MAG={calib['mag']}")
        
        # Read sensors
        for i in range(10):
            quat = imu.read_quaternion()
            accel = imu.read_linear_accel()
            print(f"  [{i}] Q:[{quat[0]:.2f},{quat[1]:.2f},{quat[2]:.2f},{quat[3]:.2f}] "
                  f"A:[{accel[0]:.2f},{accel[1]:.2f},{accel[2]:.2f}]")
            time.sleep(0.1)
        
        print("\n✓ Quick test passed!")
        print("Run full test with: tester.run_all_tests()")
        return True
        
    except Exception as e:
        print(f"\n✗ Quick test failed: {e}")
        return False


# ==========================================
# MAIN
# ==========================================

def main():
    """Main test execution."""
    print("\nIMU System Testing Options:")
    print("1. Quick test (30 seconds)")
    print("2. Full test suite (5-10 minutes)")
    print("3. Exit")
    
    try:
        choice = input("\nSelect option (1/2/3): ").strip()
        
        if choice == '1':
            quick_test()
        elif choice == '2':
            tester = SystemTester()
            tester.run_all_tests()
        elif choice == '3':
            print("Exiting...")
        else:
            print("Invalid choice")
            
    except KeyboardInterrupt:
        print("\n\nTest interrupted.")
    except Exception as e:
        print(f"\n\nError: {e}")


if __name__ == "__main__":
    main()
