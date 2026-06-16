from __future__ import annotations
import json
import queue
from typing import Optional, Tuple
import paho.mqtt.client as mqtt
from helper import debug

BROKER = "mqtt.ics.ele.tue.nl"

# Robot A Credentials
USER_A = "robot_90_1" 
PASS_A = "zs8vvJSn"
ID_A   = "90"

# Robot B Credentials
USER_B = "robot_21_1"
PASS_B = "8aqQHTKr"
ID_B   = "21"

# Topics
# Robots publish their scans on `send`; the bridge publishes commands back on `recv`.
A_SEND = f"/pynqbridge/{ID_A}/send"
A_RECV = f"/pynqbridge/{ID_A}/recv"
B_SEND = f"/pynqbridge/{ID_B}/send"
B_RECV = f"/pynqbridge/{ID_B}/recv"

class MQTTBridge:

    def __init__(self):
        self._inbox: "queue.Queue[Tuple[object, str]]" = queue.Queue()
        # Populated on receive so callers can log the origin and send_json() can reply
        # to the last sender, mirroring udp.UDPClient.remote_host / remote_port.
        self.remote_host: Optional[str] = None
        self.remote_port: Optional[str] = None
        self.client_a = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2)
        self.client_b = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2)
        self._init_client(self.client_a, USER_A, PASS_A, self.on_message_from_A)
        self._init_client(self.client_b, USER_B, PASS_B, self.on_message_from_B)
        self._setup()


    def on_message_from_A(self, client, userdata, msg):
        """Listens to Robot A's send topic and queues the message tagged with its source."""
        self._enqueue(msg, "A")


    def on_message_from_B(self, client, userdata, msg):
        """Listens to Robot B's send topic and queues the message tagged with its source."""
        self._enqueue(msg, "B")

    def _enqueue(self, msg, source: str) -> None:
        """Parses an incoming payload as JSON and queues it tagged with its source ("A"/"B")."""
        if not msg.payload:
            debug(f"[{source}] dropping empty payload")
            return

        text = msg.payload.decode('utf-8', errors='ignore')
        try:
            obj = json.loads(text)
        except json.JSONDecodeError:
            debug(f"[{source}] dropping non-JSON payload: {msg.payload.hex()} text={text!r}")
            return
        debug(f"[{source}] queued {len(msg.payload)} bytes. Content: {text}")
        self._inbox.put((obj, source))

    def recv_json(self, timeout: float = 0.1) -> Optional[Tuple[object, str]]:
        """Returns the next (packet, source) where source is "A" or "B", or None on timeout.

        Mirrors udp.UDPClient.recv_json, but the address is replaced by the robot the
        message originated from. The origin is stored so send_json() replies to it.
        """
        try:
            obj, source = self._inbox.get(timeout=timeout)
        except queue.Empty:
            return None
        self.remote_host = f"Robot {source}"
        self.remote_port = ID_A if source == "A" else ID_B
        return obj, source

    def send_json(self, obj, encoding: str = "utf-8", addr: Optional[str] = None) -> None:
        """Publishes a command back to a specific robot.

        `addr` is the source ("A"/"B") returned alongside the packet by recv_json,
        so the reply goes to the exact robot whose message was processed rather than
        to whichever robot happened to send last. With no addr it falls back to the
        last sender, mirroring udp.UDPClient.send_json's reply-to-last-sender behaviour.
        """
        if addr is None:
            addr = "A" if self.remote_port == ID_A else "B" if self.remote_port == ID_B else None
        if addr == "A":
            client, topic = self.client_a, A_RECV
        elif addr == "B":
            client, topic = self.client_b, B_RECV
        else:
            raise ValueError("send_json called before any message was received")
        payload = json.dumps(obj).encode(encoding)
        client.publish(topic, payload=payload)

    def on_connect(self, client, userdata, flags, rc, properties=None):
        """Verifies successful authentication with the broker."""   
        client_name = "Robot A" if client == self.client_a else "Robot B"
        if rc == 0:
            debug(f"SUCCESS: {client_name} connected to broker.")
        else:
            debug(f"ERROR: {client_name} connection failed with code {rc}")
        
    def on_subscribe(self, client, userdata, mid, granted_qos, properties=None):
        """Verifies the bridge is actively listening to the topics."""
        client_name = "Robot A" if client == self.client_a else "Robot B"
        debug(f"CONFIRMED: Bridge is now listening to {client_name}.")

    def _init_client(self, client, user, password, on_message):
        """Initializes an MQTT client with the given credentials and message handler."""
        client.username_pw_set(user, password)
        client.on_connect = self.on_connect
        client.on_subscribe = self.on_subscribe
        client.on_message = on_message
    
    def _setup(self):
        """Connects both clients to the broker and subscribes to the appropriate topics."""
        self.client_a.connect(BROKER)
        self.client_b.connect(BROKER)
        self.client_a.subscribe(A_SEND)
        self.client_b.subscribe(B_SEND)
        self.client_a.loop_start()
        self.client_b.loop_start()

    def close(self) -> None:
        """Disconnects both clients and stops their network loops (matches UDPClient.close)."""
        self._teardown()

    def _teardown(self):
        """Safely disconnects both clients and stops their network loops."""
        self.client_a.loop_stop()
        self.client_b.loop_stop()
        self.client_a.disconnect()
        self.client_b.disconnect()

def main():
    bridge = MQTTBridge()
    debug("MQTT Bridge initialized and listening for messages. Press Ctrl+C to stop.")
    try:
        while True:
            msg = bridge.recv_json()   # returns None on the 0.1s timeout
            if msg is not None:
                packet, source = msg
                debug(f"Received message from Robot {source}: {packet}")
                # Here you would handle the packet and possibly send a response using bridge.send_json()
    except KeyboardInterrupt:
        debug("MQTT Bridge stopped by user.")
    finally:
        bridge.close()

if __name__ == "__main__":
    main()