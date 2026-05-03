# wifi_client.py
from machine import Pin
from time import sleep
import network
import socket
from status_led import led

def wifi_connect(ssid, password):
    sta = network.WLAN(network.STA_IF)
    ap = network.WLAN(network.AP_IF)

    # Disable AP mode if active
    if ap.active():
        ap.active(False)

    # Reset connection
    if sta.isconnected():
        sta.disconnect()
        sleep(1)

    sta.active(False)
    sleep(1)
    sta.active(True)
    sleep(0.5)

    print("Connecting to", ssid)
    sta.connect(ssid, password)

    for _ in range(20):
        if sta.isconnected():
            break
        led.set("wifi_connecting")
        sleep(0.25)
        led.off()
        sleep(0.25)

    if sta.isconnected():
        print("Connected:", sta.ifconfig())
        return True
    else:
        print("Failed to connect")
        sta.active(False)
        return False


def connect_server(server_ip, server_port):
    s = socket.socket()
    s.connect((server_ip, server_port))
    print("Connected to server:", server_ip)
    return s


def wifi_disconnect():
    """Disconnect WiFi and deactivate the interface."""
    sta = network.WLAN(network.STA_IF)
    if sta.isconnected():
        sta.disconnect()
    sta.active(False)
    print("WiFi disconnected")
