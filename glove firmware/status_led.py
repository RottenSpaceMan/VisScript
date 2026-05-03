# status_led.py
# Common-anode RGB LED controller for Pico W
# Provides status indication during setup and operation.
#
# Hardware:
#   Common anode → 3.3V
#   Red   → GP19 (active LOW)
#   Blue  → GP20 (active LOW)
#   Green → GP21 (active LOW)
#
# Usage:
#   from status_led import led
#   led.set("wifi_connecting")
#   led.set("ready")
#   led.color(255, 0, 128)   # custom RGB

from machine import Pin, PWM
from time import sleep, sleep_ms

# === Pin config ===
PIN_RED   = 19
PIN_BLUE  = 20
PIN_GREEN = 21

PWM_FREQ = 1000  # Hz


class StatusLED:
    """Common-anode RGB LED with named status states."""

    # ── Default status → color map ──
    # Colors are (R, G, B) tuples, range 0–255.
    # Edit these to customize what each state looks like.
    STATUS_COLORS = {
        # ── Setup phases ──
        "boot":              (255, 255, 255),  # white  — just powered on
        "wifi_connecting":   (0,   0,   255),  # blue   — connecting to WiFi
        "wifi_connected":    (0,   255, 255),  # cyan   — WiFi OK
        "wifi_failed":       (255, 0,   0),    # red    — WiFi failed
        "server_connecting": (0,   0,   128),  # dim blue — connecting to server
        "server_connected":  (0,   128, 255),  # light blue — server OK
        "haptic_init":       (128, 0,   255),  # purple — haptic motors init
        "bno_calibrating":   (255, 165, 0),    # orange — BNO055 calibrating
        "bno_calibrated":    (255, 255, 0),    # yellow — BNO055 done
        "imu_calibrating":   (255, 128, 0),    # dark orange — IMU calibrating
        "imu_ready":         (128, 255, 0),    # lime   — IMU ready
        "waiting_start":     (0,   255, 0),    # green  — waiting for user input
        # ── Flex sensor calibration (ads_angle_reader) ──
        "flex_wait_open":    (255, 0,   255),  # magenta — open hand countdown
        "flex_rec_open":     (255, 0,   128),  # pink    — recording open hand
        "flex_wait_close":   (128, 0,   255),  # violet  — close fist countdown
        "flex_rec_close":    (128, 0,   128),  # dark purple — recording closed fist
        "flex_done":         (0,   255, 128),  # mint    — flex calibration done
        # ── Position tracker calibration ──
        "trk_wait_extend":   (0,   128, 128),  # teal    — extend arm countdown
        "trk_rec_extend":    (0,   200, 200),  # bright teal — recording extended
        "trk_wait_bend":     (200, 100, 0),    # amber   — bend arm countdown
        "trk_rec_bend":      (200, 50,  0),    # dark amber — recording bent
        "trk_flex_done":     (100, 255, 100),  # light green — tracker flex done
        "trk_wait_neutral":  (255, 200, 0),    # gold    — return to neutral
        "trk_rec_neutral":   (255, 255, 100),  # light yellow — recording neutral
        "trk_calibrated":    (0,   255, 0),    # green   — tracker calibrated
        # ── Running ──
        "running":           (0,   255, 0),    # green  — sending data
        "stable_mode":       (0,   200, 200),  # teal   — stable mode (xyz frozen)
        "resetting":         (255, 50,  0),    # red-orange — resetting
        "error":             (255, 0,   0),    # red    — error occurred
        # ── System ──
        "system_off":        (255, 100, 0),    # amber  — system off (standby)
        # ── End-effector mode ──
        "mode_hand":         (0,   255, 0),    # green  — hand mode (same as running)
        "mode_gripper":      (255, 200, 0),    # gold   — gripper mode
        # ── Off ──
        "off":               (0,   0,   0),    # off
    }

    def __init__(self):
        self._red = PWM(Pin(PIN_RED))
        self._green = PWM(Pin(PIN_GREEN))
        self._blue = PWM(Pin(PIN_BLUE))

        self._red.freq(PWM_FREQ)
        self._green.freq(PWM_FREQ)
        self._blue.freq(PWM_FREQ)

        self.off()

    # ── Core color control ──

    def color(self, r, g, b):
        """Set RGB color (0–255 per channel).
        Common anode: duty is INVERTED (0=full on, 65535=off)."""
        self._red.duty_u16(self._invert(r))
        self._green.duty_u16(self._invert(g))
        self._blue.duty_u16(self._invert(b))

    def off(self):
        """Turn LED off."""
        self.color(0, 0, 0)

    # ── Status-based control ──

    def set(self, status_name):
        """Set LED to a named status color.
        Raises KeyError if status_name is not in STATUS_COLORS."""
        r, g, b = self.STATUS_COLORS[status_name]
        self.color(r, g, b)

    def add_status(self, name, r, g, b):
        """Add or update a custom status color.
        Example: led.add_status("my_state", 255, 0, 128)"""
        self.STATUS_COLORS[name] = (r, g, b)

    # ── Effects ──

    def blink(self, status_name, times=3, on_ms=200, off_ms=200):
        """Blink a status color."""
        for _ in range(times):
            self.set(status_name)
            sleep_ms(on_ms)
            self.off()
            sleep_ms(off_ms)

    def blink_color(self, r, g, b, times=3, on_ms=200, off_ms=200):
        """Blink a custom RGB color."""
        for _ in range(times):
            self.color(r, g, b)
            sleep_ms(on_ms)
            self.off()
            sleep_ms(off_ms)

    def pulse(self, status_name, duration_ms=1000, steps=50):
        """Fade in and out once for a status color."""
        r, g, b = self.STATUS_COLORS[status_name]
        step_ms = duration_ms // (steps * 2)
        # Fade in
        for i in range(steps + 1):
            scale = i / steps
            self.color(int(r * scale), int(g * scale), int(b * scale))
            sleep_ms(step_ms)
        # Fade out
        for i in range(steps, -1, -1):
            scale = i / steps
            self.color(int(r * scale), int(g * scale), int(b * scale))
            sleep_ms(step_ms)

    # ── Internal ──

    @staticmethod
    def _invert(value):
        """Convert 0–255 brightness to inverted 16-bit duty for common anode.
        0 → 65535 (off), 255 → 0 (full on)."""
        if value <= 0:
            return 65535
        if value >= 255:
            return 0
        return 65535 - int((value / 255.0) * 65535)


# ── Global instance ──
led = StatusLED()


# -------------------------------------------------------
# MANUAL TEST — run this file directly
# -------------------------------------------------------
if __name__ == "__main__":
    print("=== RGB LED Test ===")
    print("")

    print("Testing all status colors...")
    for name in StatusLED.STATUS_COLORS:
        if name == "off":
            continue
        r, g, b = StatusLED.STATUS_COLORS[name]
        print("  {} → ({}, {}, {})".format(name, r, g, b))
        led.set(name)
        sleep(1)

    led.off()
    sleep(0.5)

    print("")
    print("Blink test (error)...")
    led.blink("error", times=5)
    sleep(0.5)

    print("Pulse test (running)...")
    led.pulse("running", duration_ms=2000)

    print("")
    print("Custom color test (255, 0, 128)...")
    led.color(255, 0, 128)
    sleep(2)

    led.off()
    print("=== Test Complete ===")
