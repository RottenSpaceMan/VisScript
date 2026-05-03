# main.py
from wifi_client import wifi_connect, connect_server, wifi_disconnect
from imu_reader import init_imu, read_imu
from data_sender import send_imu_data
from haptic_receiver import start_haptic_thread
from bno_setup import BNO_setup
from status_led import led
from touch_control import TouchController
import time
from bno055 import BNO055
from position_tracker import OrientationTracker


# ====== Wi-Fi credentials ======
SSID = "rotten-laptop"
PASSWORD = "trolololo"

# ====== TCP Server Details ======
SERVER_IP = "192.168.137.1"   # Change to your PC's IP
SERVER_PORT = 12345


def _cleanup(sock, haptic_ctrl):
    """Close socket, stop motors, disconnect WiFi."""
    try:
        haptic_ctrl.stop_all()
    except:
        pass
    try:
        sock.close()
    except:
        pass
    wifi_disconnect()


def _wait_for_on(touch):
    """Show standby glow and wait for long press to restart."""
    _wait_for_power_on(touch)


def _wait_for_power_on(touch):
    """Pulse a warm glow and wait for long press to boot the system."""
    print("GLOW standby — long press to start")

    # Gentle amber pulse while waiting
    r, g, b = 255, 100, 0  # amber
    steps = 40
    while not touch.system_on:
        # Fade in
        for i in range(steps + 1):
            touch.check()
            if touch.system_on:
                break
            scale = i / steps
            led.color(int(r * scale), int(g * scale), int(b * scale))
            time.sleep_ms(20)
        if touch.system_on:
            break
        # Fade out
        for i in range(steps, -1, -1):
            touch.check()
            if touch.system_on:
                break
            scale = i / steps
            led.color(int(r * scale), int(g * scale), int(b * scale))
            time.sleep_ms(20)

    # Power-on confirmation
    led.blink_color(0, 255, 0, times=3, on_ms=200, off_ms=200)
    print("SYSTEM ON — booting up")
    time.sleep(0.3)


def main():
    # Touch controller starts immediately (polling, no separate thread)
    touch = TouchController()

    # ── Wait for long press before starting anything ──
    _wait_for_power_on(touch)

    while True:  # ── restart loop ──
        try:
            led.set("boot")
            time.sleep(0.3)

            # ── WiFi ──
            if not wifi_connect(SSID, PASSWORD):
                led.blink("wifi_failed", times=5)
                led.set("wifi_failed")
                time.sleep(2)
                continue

            # Check if user turned off during WiFi
            touch.check()
            if not touch.system_on:
                wifi_disconnect()
                _wait_for_on(touch)
                continue

            led.set("wifi_connected")
            time.sleep(0.5)

            # ── TCP Server ──
            led.set("server_connecting")
            sock = connect_server(SERVER_IP, SERVER_PORT)
            led.set("server_connected")
            time.sleep(0.5)

            # ── Haptic Motors ──
            led.set("haptic_init")
            haptic = start_haptic_thread(sock)
            time.sleep(0.3)

            # ── BNO055 Calibration ──
#             led.set("bno_calibrating")
#             BNO_setup()
#             print("BNO calibrated")
#             led.set("bno_calibrated")
#             time.sleep(5)

            # Check touch during setup
            touch.check()
            if not touch.system_on:
                _cleanup(sock, haptic)
                _wait_for_on(touch)
                continue

            # ── IMU Calibration ──
            led.set("imu_calibrating")
            imu1 = init_imu()
            led.set("imu_ready")
            time.sleep(0.5)

            # ── Wait to Start ──
            led.set("waiting_start")
            print("Starting in 3 seconds... (long press to cancel)")
            for _ in range(150):  # 3 seconds (150 × 20ms)
                touch.check()
                if not touch.system_on:
                    break
                time.sleep_ms(20)

            if not touch.system_on:
                _cleanup(sock, haptic)
                _wait_for_on(touch)
                continue

            # ── Running ──
            led.set("running")
            send_imu_data(sock, imu1, read_imu, touch)

            # ── Send loop exited ──
            _cleanup(sock, haptic)

            if not touch.system_on:
                _wait_for_on(touch)
            else:
                # Error or unexpected exit — retry after pause
                led.set("error")
                time.sleep(3)

        except Exception as e:
            print("Main error:", e)
            led.set("error")
            time.sleep(3)
            try:
                wifi_disconnect()
            except:
                pass

if __name__ == "__main__":
    main()
