# touch_control.py
# Capacitive touch gesture controller for GLOW
# GP18 — HIGH when touched
#
# Gestures:
#   Double tap        → toggle stable/regular mode (freeze x,y,z)
#   Triple tap        → toggle hand/gripper end-effector mode
#   Tap + long press  → full system reset + recalibrate
#   Long press        → system on/off (shutdown WiFi, restart)

from machine import Pin
from time import sleep_ms
import time
from status_led import led

TOUCH_PIN = 18
LONG_PRESS_MS = 1000
TAP_MAX_MS = 500
DOUBLE_TAP_WINDOW_MS = 400
TRIPLE_TAP_WINDOW_MS = 400


class TouchController:
    """Polling-based gesture detector. Call check() every ~10–20ms."""

    def __init__(self):
        self._pin = Pin(TOUCH_PIN, Pin.IN, Pin.PULL_DOWN)

        # ── Shared state (read by data_sender / main) ──
        self.system_on = False
        self.stable_mode = False
        self.reset_requested = False
        self.frozen_xyz = (0.0, 0.0, 0.0)

        # ── End-effector mode ──
        self.gripper_mode = False           # True = gripper, False = hand
        self.mode_switch_requested = False  # Consumed by data_sender

        # ── Internal gesture state machine ──
        self._state = 'IDLE'
        self._touch_start = 0
        self._tap_time = 0
        self._was_touched = False

    def _is_touched(self):
        return self._pin.value() == 1

    def check(self):
        """Call frequently (~10–20ms) from main loop. Detects gestures."""
        touched = self._is_touched()
        now = time.ticks_ms()

        just_touched = touched and not self._was_touched
        just_released = not touched and self._was_touched
        self._was_touched = touched

        # ── IDLE: waiting for first touch ──
        if self._state == 'IDLE':
            if just_touched:
                self._touch_start = now
                self._state = 'FIRST_TOUCH'

        # ── FIRST_TOUCH: held or released? ──
        elif self._state == 'FIRST_TOUCH':
            if touched:
                if time.ticks_diff(now, self._touch_start) >= LONG_PRESS_MS:
                    self._on_long_press()
                    self._state = 'WAIT_RELEASE'
            elif just_released:
                hold = time.ticks_diff(now, self._touch_start)
                if hold < TAP_MAX_MS:
                    self._tap_time = now
                    self._state = 'WAIT_SECOND'
                else:
                    self._state = 'IDLE'

        # ── WAIT_SECOND: waiting for second tap or timeout ──
        elif self._state == 'WAIT_SECOND':
            if just_touched:
                self._touch_start = now
                self._state = 'SECOND_TOUCH'
            elif time.ticks_diff(now, self._tap_time) > DOUBLE_TAP_WINDOW_MS:
                self._state = 'IDLE'  # single tap — ignored

        # ── SECOND_TOUCH: double-tap or tap+long-press? ──
        elif self._state == 'SECOND_TOUCH':
            if touched:
                if time.ticks_diff(now, self._touch_start) >= LONG_PRESS_MS:
                    self._on_tap_long_press()
                    self._state = 'WAIT_RELEASE'
            elif just_released:
                hold = time.ticks_diff(now, self._touch_start)
                if hold < TAP_MAX_MS:
                    # Second tap completed — wait to see if triple-tap follows
                    self._tap_time = now
                    self._state = 'WAIT_THIRD'
                else:
                    self._state = 'IDLE'

        # ── WAIT_THIRD: waiting for third tap or timeout ──
        elif self._state == 'WAIT_THIRD':
            if just_touched:
                self._touch_start = now
                self._state = 'THIRD_TOUCH'
            elif time.ticks_diff(now, self._tap_time) > TRIPLE_TAP_WINDOW_MS:
                # No third tap — it was a double-tap
                self._on_double_tap()
                self._state = 'IDLE'

        # ── THIRD_TOUCH: confirm triple-tap ──
        elif self._state == 'THIRD_TOUCH':
            if just_released:
                hold = time.ticks_diff(now, self._touch_start)
                if hold < TAP_MAX_MS:
                    self._on_triple_tap()
                self._state = 'IDLE'
            elif touched:
                # If held too long, ignore and go back to idle on release
                if time.ticks_diff(now, self._touch_start) >= LONG_PRESS_MS:
                    self._state = 'WAIT_RELEASE'

        # ── WAIT_RELEASE: wait for finger to lift after long press ──
        elif self._state == 'WAIT_RELEASE':
            if not touched:
                sleep_ms(50)
                self._state = 'IDLE'

    # ── Gesture callbacks ──

    def _on_double_tap(self):
        """Toggle stable mode (freeze x,y,z position)."""
        if not self.system_on:
            return
        self.stable_mode = not self.stable_mode
        if self.stable_mode:
            led.color(0, 255, 255)  # cyan flash
            sleep_ms(200)
            led.set("stable_mode")
            print("STABLE mode ON — x,y,z frozen")
        else:
            led.color(0, 255, 0)  # green flash
            sleep_ms(200)
            if self.gripper_mode:
                led.set("mode_gripper")
            else:
                led.set("running")
            print("STABLE mode OFF — live x,y,z")

    def _on_triple_tap(self):
        """Toggle hand/gripper end-effector mode."""
        if not self.system_on:
            return
        self.gripper_mode = not self.gripper_mode
        self.mode_switch_requested = True
        if self.gripper_mode:
            led.blink_color(255, 200, 0, times=3, on_ms=150, off_ms=150)
            led.set("mode_gripper")
            print("MODE: GRIPPER — index finger controls gripper")
        else:
            led.blink_color(0, 255, 0, times=3, on_ms=150, off_ms=150)
            led.set("running")
            print("MODE: HAND — all fingers active")

    def _on_tap_long_press(self):
        """Request full system reset + recalibration."""
        if not self.system_on:
            return
        self.reset_requested = True
        self.stable_mode = False
        led.blink("error", times=3, on_ms=150, off_ms=150)
        led.set("running")
        print("RESET requested — recalibrating everything")

    def _on_long_press(self):
        """Toggle system on/off."""
        self.system_on = not self.system_on
        if not self.system_on:
            self.stable_mode = False
            self.gripper_mode = False
            self.mode_switch_requested = False
            led.blink_color(255, 100, 0, times=3, on_ms=200, off_ms=200)
            print("SYSTEM OFF")
        else:
            led.blink_color(0, 255, 0, times=3, on_ms=200, off_ms=200)
            print("SYSTEM ON — restarting")


# -------------------------------------------------------
# MANUAL TEST
# -------------------------------------------------------
if __name__ == "__main__":
    tc = TouchController()
    print("=== Touch Gesture Test ===")
    print("Double tap    → stable mode toggle")
    print("Triple tap    → hand/gripper mode toggle")
    print("Tap+hold      → reset")
    print("Long press    → on/off")
    print("")

    while True:
        tc.check()
        sleep_ms(15)

