# haptic_receiver.py
# Receives force sensor data from server via TCP
# and drives 5 haptic motors using PWM signals.
#
# Expected JSON from server (newline-delimited):
#   {"h0": 0-100, "h1": 0-100, "h2": 0-100, "h3": 0-100, "h4": 0-100}
#   h0=thumb, h1=index, h2=middle, h3=ring, h4=pinky

import json
import select
import _thread
from machine import Pin, PWM
from time import sleep

# === Pin mapping (board pin → GPIO) ===
# p0 (thumb)  → board pin 14  → GP10
# p1 (index)  → board pin 12 → GP9
# p2 (middle) → board pin 11 → GP8
# p3 (ring)   → board pin 10 → GP7
# p4 (pinky)  → board pin 9 → GP6
HAPTIC_PINS = [10, 9, 8, 7, 6]

PWM_FREQ = 1000  # Hz — typical for small vibration motors


class HapticController:
    """Controls 5 haptic motors via PWM."""

    def __init__(self):
        self.motors = []
        for pin_num in HAPTIC_PINS:
            pwm = PWM(Pin(pin_num))
            pwm.freq(PWM_FREQ)
            pwm.duty_u16(0)
            self.motors.append(pwm)
        print("Haptic motors initialized on pins:", HAPTIC_PINS)

    def set_motor(self, index, value):
        """Set single motor intensity. value: 0–100 (percent)."""
        if 0 <= index < len(self.motors):
            if value < 0:
                value = 0
            if value > 100:
                value = 100
            duty = int((value / 100.0) * 65535)
            self.motors[index].duty_u16(duty)

    def set_all(self, values):
        """Set all 5 motors. values: list of 5 values (0–100)."""
        for i in range(min(len(values), len(self.motors))):
            self.set_motor(i, values[i])

    def stop_all(self):
        """Turn off all motors."""
        for motor in self.motors:
            motor.duty_u16(0)


def _recv_loop(sock, controller):
    """Thread target: read force data from server, drive haptic motors."""
    buffer = ""
    poller = select.poll()
    poller.register(sock, select.POLLIN)

    while True:
        try:
            # Wait up to 100ms for incoming data
            events = poller.poll(100)
            if not events:
                continue

            chunk = sock.recv(256)
            if not chunk:
                print("Haptic: server disconnected")
                controller.stop_all()
                break

            buffer += chunk.decode()

            # Process all complete JSON lines in buffer
            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                line = line.strip()
                if not line:
                    continue

                try:
                    data = json.loads(line)
                    forces = [
                        data.get("p0", 0),
                        data.get("p1", 0),
                        data.get("p2", 0),
                        data.get("p3", 0),
                        data.get("p4", 0),
                    ]
                    controller.set_all(forces)
                except (ValueError, KeyError) as e:
                    print("Haptic parse error:", e)

        except Exception as e:
            print("Haptic recv error:", e)
            controller.stop_all()
            sleep(1)


def start_haptic_thread(sock):
    """Initialize haptic motors and start the receiver thread.

    Args:
        sock: The TCP socket connected to the server.

    Returns:
        HapticController instance (for manual control if needed).
    """
    controller = HapticController()
    _thread.start_new_thread(_recv_loop, (sock, controller))
    print("Haptic feedback thread started")
    return controller


# -------------------------------------------------------
# MANUAL TEST — run this file directly to test motors
# -------------------------------------------------------
if __name__ == "__main__":
    NAMES = ["p0 (thumb)", "p1 (index)", "p2 (middle)", "p3 (ring)", "p4 (pinky)"]

    hc = HapticController()
    print("")
    print("=== Haptic Motor Test ===")
    print("Testing each motor one by one...")
    print("")

    # Test each motor individually
    for i in range(5):
        print("Motor {} — GP{} — ON".format(NAMES[i], HAPTIC_PINS[i]))
        hc.set_motor(i, 80)
        sleep(1)
        hc.set_motor(i, 0)
        print("Motor {} — OFF".format(NAMES[i]))
        sleep(0.5)

    print("")
    print("All motors ON together...")
    hc.set_all([80, 80, 80, 80, 80])
    sleep(2)
    hc.stop_all()
    print("All motors OFF")

    print("")
    print("Ramp test (all motors 0→100→0)...")
    for v in range(0, 101, 10):
        print("  Intensity: {}%".format(v))
        hc.set_all([v, v, v, v, v])
        sleep(0.3)
    for v in range(100, -1, -10):
        print("  Intensity: {}%".format(v))
        hc.set_all([v, v, v, v, v])
        sleep(0.3)
    hc.stop_all()

    print("")
    print("=== Test Complete ===")
