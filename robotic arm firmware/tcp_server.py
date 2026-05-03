# tcp_server.py
import network
import socket
import time

class TCPServer:
    def __init__(self, ssid="Pico_Arm", password="12345678", port=12345):
        self.ap = network.WLAN(network.AP_IF)
        self.ssid = ssid
        self.password = password
        self.port = port
        self.sock = None

    def start_ap(self):
        self.ap.active(True)
        self.ap.config(essid=self.ssid, password=self.password)
        time.sleep(2)
        print("Access Point started with SSID:", self.ssid)
        print("AP IP:", self.ap.ifconfig()[0])

    def create_socket(self):
        """Creates and returns a listening TCP socket"""
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.bind(("", self.port))
        self.sock.listen(1)
        print(f"Server listening on {self.ap.ifconfig()[0]}:{self.port}")
        return self.sock
