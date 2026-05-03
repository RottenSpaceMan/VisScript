# data_sender.py
import json
from time import sleep, sleep_ms
from ads_angle_reader import ADSAngleReader
from status_led import led


reader = ADSAngleReader()

def safe_float(value):
    """Convert safely to float; return 0.0 if invalid."""
    try:
        return float(value)
    except (ValueError, TypeError):
        return 0.0

def send_imu_data(socket, imu1, read_func, touch=None, delay=0.01):
    frozen_x, frozen_y, frozen_z = 0.0, 0.0, 0.0
    was_stable = False

    while True:
        try:
            # ── Check touch: system on/off ──
            if touch:
                touch.check()
                if not touch.system_on:
                    print("System OFF — stopping data stream")
                    break

            # ── Check touch: reset ──
            if touch and touch.reset_requested:
                led.set("resetting")
                # Send reset signal to server
                socket.send((json.dumps({"reset": True}) + "\n").encode())
                print("Reset signal sent to server")

                # Recalibrate finger sensors
                reader.reset_calibration()
                was_stable = False

                touch.reset_requested = False
                led.set("running")
                continue

            # ── Check touch: mode switch (hand ↔ gripper) ──
            if touch and touch.mode_switch_requested:
                mode_name = "gripper" if touch.gripper_mode else "hand"
                socket.send((json.dumps({"mode": mode_name}) + "\n").encode())
                print("Mode switch sent to server: " + mode_name)
                touch.mode_switch_requested = False

            # ── Read sensor data ──
            f_angles = reader.read_all_angles()
            values = read_func(imu1)

            # Ensure it's the right length
            if not isinstance(values, (list, tuple)) or len(values) < 6:
                print("Invalid IMU data:", values)
                sleep(1)
                continue

            # Convert safely to floats
            # imu_reader returns: (rel_pitch, rel_yaw, rel_roll, x, y, z)
            rel_pitch, rel_yaw, rel_roll, ax, ay, az = [safe_float(v) for v in values]
            f1, f2, f3, f4, f0, s1 = [safe_float(vi) for vi in f_angles]

            # ── Check touch: stable mode (freeze x,y,z) ──
            if touch and touch.stable_mode:
                if not was_stable:
                    # Just entered stable mode — freeze current values
                    frozen_x, frozen_y, frozen_z = ax, ay, az
                    touch.frozen_xyz = (ax, ay, az)
                    was_stable = True
                ax, ay, az = frozen_x, frozen_y, frozen_z
            else:
                was_stable = False

            # Format into JSON
            # j4 = palmarflexion/dorsiflexion (hand up/down)
            # j5 = hand rotation (pronation/supination)
            # j3 removed (servo damaged)
            data_dict = {
                "j4": round(rel_pitch, 2),
                "j5": round(rel_roll, 2),
                "x": round(ax, 2),
                "y": round(ay, 2),
                "z": round(az, 2),
            }

            # ── End-effector mode: hand vs gripper ──
            if touch and touch.gripper_mode:
                # Gripper mode: only index finger (f1) controls gripper
                data_dict["g0"] = round(f1, 2)
            else:
                # Hand mode: send all finger flex + thumb adduction
                data_dict["f0"] = round(f0, 2)
                data_dict["f1"] = round(f1, 2)
                data_dict["f2"] = round(f2, 2)
                data_dict["f3"] = round(f3, 2)
                data_dict["f4"] = round(f4, 2)
                data_dict["s1"] = round(s1, 2)

            # Convert to JSON and send
            json_data = json.dumps(data_dict)
            socket.send((json_data + "\n").encode())
            print(data_dict)
            sleep(delay)

            # ── Poll touch between sends ──
            if touch:
                touch.check()

        except OSError as e:
            # Connection errors — break so main.py can reconnect
            print("Connection lost:", e)
            break
        except Exception as e:
            print("Error sending data:", e)
            sleep(1)

