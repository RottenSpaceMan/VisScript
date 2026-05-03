# client_handler.py
# -----------------------------------------------
# Full-duplex TCP client handler
#
# - Receives JSON lines from glove → on_data_callback
# - Sends JSON lines back to glove ← ClientConnection.send()
#
# Thread-safe: recv runs on Core 1 (main thread),
# send can be called from Core 0 (robotics loop).
# -----------------------------------------------

import time
import _thread


class ClientConnection:
    """
    Thread-safe wrapper around the active TCP client connection.
    Allows the robotics loop (Core 0) to send data back to the
    glove while the network loop (Core 1) handles receiving.
    """

    def __init__(self):
        self.conn = None
        self.lock = _thread.allocate_lock()

    def set(self, conn):
        """Store the client connection (called when client connects)."""
        with self.lock:
            self.conn = conn

    def clear(self):
        """Clear the connection (called on disconnect)."""
        with self.lock:
            self.conn = None

    def send(self, data_str):
        """
        Send a string to the glove client (thread-safe).
        Appends newline delimiter automatically.
        Returns True if sent, False if no client or error.
        """
        with self.lock:
            if self.conn is None:
                return False
            try:
                self.conn.send((data_str + "\n").encode())
                return True
            except Exception:
                # Connection broken — don't crash the robotics loop
                return False


def handle_client(server_socket, on_data_callback, client_conn=None):
    """
    Accepts a client, handles its data stream, and calls a
    callback function for each complete message (line).

    If client_conn (ClientConnection) is provided, stores the
    active connection so other threads can send data back.
    """
    buffer = b""  # Use a byte buffer

    while True:
        try:
            # Wait for a client to connect
            print("Waiting for client connection...")
            conn, addr = server_socket.accept()
            print("Client connected from:", addr)

            # Store connection for full-duplex sending
            if client_conn is not None:
                client_conn.set(conn)

            while True:
                # Receive data from the client
                data = conn.recv(1024)
                if not data:
                    break  # Client disconnected

                # Add new data to our buffer
                buffer += data

                # Process all complete lines in the buffer
                while b'\n' in buffer:
                    # Split at the first newline
                    line, buffer = buffer.split(b'\n', 1)

                    # Decode the line to a string and strip whitespace
                    message = line.decode().strip()

                    if message:
                        # Pass the complete message to our main logic
                        on_data_callback(message)

        except Exception as e:
            print(f"Error in client handling: {e}")
        finally:
            # Clear the connection reference
            if client_conn is not None:
                client_conn.clear()
            if 'conn' in locals():
                conn.close()
            print("Client disconnected. Waiting for new client.")
            buffer = b""  # Clear buffer for next client
            time.sleep(1)