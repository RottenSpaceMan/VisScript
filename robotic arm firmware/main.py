from servo_controller import ServoController
from tcp_server import TCPServer
from client_handler import handle_client, ClientConnection
from servo_smoother import ServoSmoother
from InverseKinematics import InverseKinematics
from fsr_reader import FSRReader
import _thread
import json
import time
import machine

machine.Pin(11,machine.Pin.OUT).value(0)

# ── End-effector mode ──
# "hand" = finger servos active (ch6-11), gripper open
# "gripper" = gripper servo active (ch12), fingers at open position
current_mode = "hand"

# ==========================================
# WORKSPACE CONFIGURATION
# ==========================================
# The glove sends absolute (x, y, z) position in cm,
# computed from BNO055 quaternion + flex sensor via exact FK.
# We clamp reach to robot arm limits and feed to IK.
#
# Units: centimeters (IK link lengths: l1=14cm, l2=17cm)

# Home position — robot arm's resting pose in cm
HOME_POS = [30.0, 0.0, 0.0]

# Reach limits (distance from base to end-effector)
REACH_MIN = 10.0   # cm — closest the arm can fold
REACH_MAX = 30.0   # cm — max extension (l1+l2=31, leave 1cm margin)

import math

def clamp_reach(x, y, z, r_min, r_max):
    """
    Clamp (x, y, z) so that the reach r = sqrt(x²+y²+z²)
    is within [r_min, r_max]. Preserves direction.
    """
    r = math.sqrt(x*x + y*y + z*z)
    if r < 0.001:
        # At origin — can't determine direction, push to min reach along x
        return (r_min, 0.0, 0.0)
    if r < r_min:
        scale = r_min / r
        return (x * scale, y * scale, z * scale)
    if r > r_max:
        scale = r_max / r
        return (x * scale, y * scale, z * scale)
    return (x, y, z)

# ===== Initialize Modules =====
try:
    print("Initializing Servo Controller...")
    servo = ServoController()
    
    print("Initializing TCP Server...")
    server = TCPServer()
    
    print("Initializing Servo Smoother...")
    smoother = ServoSmoother(servo)
    
    print("Initializing Inverse Kinematics...")
    ik = InverseKinematics()

    print("Initializing FSR Reader (shared I2C)...")
    fsr = FSRReader(servo.i2c)

    print("Initializing Client Connection...")
    client_conn = ClientConnection()

    machine.Pin(11,machine.Pin.OUT).value(1)
     
except Exception as e:
    print(f"Failed to initialize modules: {e}")
    raise SystemExit

# ===== Define the Robotics Loop (Core 0) =====
def robotics_loop():
    """
    This loop runs on the first core.
    Updates servos smoothly AND reads FSR pressure sensors.
    When pressure changes, sends haptic data back to the glove.
    """
    print("Robotics Loop (Core 0) started.")
    while True:
        smoother.update()

        # Read FSR sensors — only returns data when pressure changes
        pressure = fsr.read_if_changed()
        if pressure is not None:
            client_conn.send(json.dumps(pressure))

        # 100 updates per second
        time.sleep_ms(10)
 
# ===== Define the Data Callback (Core 1) =====
def on_data_received(data):
    """
    This function is called by client_handler for each
    complete line of data received from the client.
    
    Handles:
      - Absolute position:  {"x": ..., "y": ..., "z": ...}  (from orientation tracker)
      - Reset command:      {"reset": true}
      - Finger flex data:   {"f0": ..., "f1": ..., ...}
    """
    
    print(f"Received raw: {data}")
    global current_mode
    try:
        # 1. Parse the JSON string
        new_targets = json.loads(data)
        
        # 2. Check that it's a dictionary
        if isinstance(new_targets, dict):
            
            # IK results — used later by wrist orientation
            angles = None
            theta2 = 0
            theta3 = 180

            # --- Reset Command ---
            if new_targets.get('reset', False):
                print(f"Reset: moving to home {HOME_POS}")
                angles = ik.get_angles(HOME_POS[0], HOME_POS[1], HOME_POS[2])
                if angles:
                    theta1, theta2, theta3 = angles
                    new_targets['j0'] = theta1 + 90  # servo offset: 0°IK=90°servo=forward
                    new_targets['j1'] = theta2
                    new_targets['j2'] = 180 - theta3

            # --- Absolute Position (from Quaternion FK) ---
            elif 'x' in new_targets and 'y' in new_targets and 'z' in new_targets:
                try:
                    x = float(new_targets['x'])
                    y = float(new_targets['y'])
                    z = float(new_targets['z'])

                    # Clamp reach to robot arm limits
                    x, y, z = clamp_reach(x, y, z, REACH_MIN, REACH_MAX)

                    angles = ik.get_angles(x, y, z)
                    
                    if angles:
                        theta1, theta2, theta3 = angles
                        new_targets['j0'] = theta1 + 90  # servo offset: 0°IK=90°servo=forward
                        new_targets['j1'] = theta2
                        new_targets['j2'] = 180 - theta3
                        print(f"IK: pos=[{x:.1f},{y:.1f},{z:.1f}] -> j0={theta1:.1f}, j1={theta2:.1f}, j2={theta3:.1f}")
                    else:
                        print(f"IK: Target ({x:.1f}, {y:.1f}, {z:.1f}) out of reach.")
                except ValueError:
                    print(f"IK: Invalid coordinate values: {new_targets}")
                except Exception as e:
                    print(f"IK Error: {e}")

            # --- Finger Flex Integration ---
            # Only active in HAND mode
            if current_mode == "hand":
                # Map flex sensor percentages (0-100%) to finger servo angles (0-180°)
                finger_keys = {"f0": "j6", "f1": "j7", "f2": "j8", "f3": "j9", "f4": "j10"}
                for flex_key, joint_key in finger_keys.items():
                    if flex_key in new_targets:
                        try:
                            percent = float(new_targets[flex_key])
                            percent = max(0, min(100, percent))  # clamp 0-100
                            angle = percent * 1.8  # 0% → 0°, 100% → 180°
                            if flex_key == 'f0' or flex_key == 'f3' or flex_key == 'f4':
                                angle = 180 - angle
                            new_targets[joint_key] = angle
                        except ValueError:
                            print(f"Invalid flex value for {flex_key}")

                # --- Thumb Adduction/Abduction ---
                # s1: flex sensor percentage (0%=open/abducted, 100%=closed/adducted)
                # j11: servo angle (180°=abducted, 120°=adducted)
                if 's1' in new_targets:
                    try:
                        percent = float(new_targets['s1'])
                        percent = max(0, min(100, percent))
                        angle = 180 - (percent * 0.6)  # 0%→180°, 100%→120°
                        new_targets['j11'] = angle
                    except ValueError:
                        print("Invalid s1 value")

            # --- Gripper Control ---
            # Only active in GRIPPER mode
            if current_mode == "gripper":
                if 'g0' in new_targets:
                    try:
                        percent = float(new_targets['g0'])
                        percent = max(0, min(100, percent))
                        # 0% flex (open hand) → 90° (gripper open)
                        # 100% flex (closed fist) → 0° (gripper closed)
                        angle = 90 - (percent * 0.9)
                        new_targets['j12'] = angle
                    except ValueError:
                        print("Invalid g0 value")

            # --- Mode Switch Command ---
            if 'mode' in new_targets:
                new_mode = new_targets['mode']
                if new_mode in ('hand', 'gripper') and new_mode != current_mode:
                    current_mode = new_mode
                    print(f"MODE SWITCH: {current_mode}")
                    if current_mode == "gripper":
                        # Move all hand servos to fully open
                        new_targets['j6'] = 30.0    # thumb open (a_min, inverted)
                        new_targets['j7'] = 0.0     # index open
                        new_targets['j8'] = 0.0     # middle open
                        new_targets['j9'] = 160.0   # ring open (inverted)
                        new_targets['j10'] = 160.0  # pinky open (inverted)
                        new_targets['j11'] = 160.0  # thumb adduction open
                    elif current_mode == "hand":
                        # Move gripper to fully open
                        new_targets['j12'] = 90.0
                    # Send haptic buzz to glove
                    try:
                        buzz = {"p0": 50, "p1": 50, "p2": 50, "p3": 50, "p4": 50}
                        client_conn.send(json.dumps(buzz))
                        time.sleep_ms(200)
                        buzz_off = {"p0": 0, "p1": 0, "p2": 0, "p3": 0, "p4": 0}
                        client_conn.send(json.dumps(buzz_off))
                    except Exception as e:
                        print(f"Haptic buzz error: {e}")

            # --- Wrist Orientation ---
            # j4: palmarflexion/dorsiflexion using ABSOLUTE hand pitch
            # Compensate for the forearm's angle so elbow bending
            # doesn't affect the wrist servo.
            #   forearm_pitch = theta2 + theta3 - 180 (from IK)
            #   j4 = 90 + (hand_abs_pitch - forearm_pitch)
            if 'j4' in new_targets:
                try:
                    hand_abs_pitch = float(new_targets['j4'])
                    if angles:
                        forearm_pitch = theta2 + theta3 - 180
                        servo_j4 = 90 + forearm_pitch + hand_abs_pitch
                        print(f"J4 DBG: hand_pitch={hand_abs_pitch:.1f}, t2={theta2:.1f}, t3={theta3:.1f}, forearm={forearm_pitch:.1f}, servo_j4={servo_j4:.1f}")
                    else:
                        servo_j4 = 90 + hand_abs_pitch
                    new_targets['j4'] = max(10, min(165, servo_j4))
                except ValueError:
                    new_targets.pop('j4', None)

            # j5: hand rotation using ABSOLUTE roll
            # 0° = palm down, 90° = palm left (direct 1:1 servo mapping)
            if 'j5' in new_targets:
                try:
                    hand_abs_roll = float(new_targets['j5'])
                    new_targets['j5'] = max(10, min(170, hand_abs_roll))
                except ValueError:
                    new_targets.pop('j5', None)

            # j3: servo removed — block passthrough
            new_targets.pop('j3', None)

            # 3. Safely set the new targets
            # This handles arm joints, IK-calculated j0/j1/j2,
            # wrist j4/j5, and finger j6-j10
            smoother.set_all_targets(new_targets)
        else:
            print("Invalid data: Not a JSON dictionary.")

    except ValueError:
        print(f"Invalid data: Not a valid JSON string.")
    except Exception as e:
        print(f"Error processing data: {e}")

# ===== Start Core 0 (Robotics) =====
try:
    _thread.start_new_thread(robotics_loop, ())
except Exception as e:
    print(f"Failed to start robotics core: {e}")
    raise SystemExit

# ===== Start Core 1 (Networking) =====
# This is the main thread
print(f"End-effector home: {HOME_POS} cm")
print(f"Reach limits: {REACH_MIN} - {REACH_MAX} cm")
print("Starting Network Server (Core 1)...")
server.start_ap()
sock = server.create_socket()

# This is a blocking loop that runs forever
print("Starting client handler...")
handle_client(sock, on_data_received, client_conn)