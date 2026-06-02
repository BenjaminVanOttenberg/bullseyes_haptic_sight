"""
BULL'S EYES  —  WebSocket → UDP Bridge
======================================
Runs on your computer alongside the browser app.
Receives telemetry packets from the web app via WebSocket,
forwards them as UDP datagrams to the Teensy 4.1.

ARCHITECTURE
  [Browser App] ──WebSocket──▶ [bridge.py :8765] ──UDP──▶ [Teensy :4210]

QUICK START
  1. pip install websockets
  2. Set TEENSY_IP below (check Teensy Serial Monitor for its IP after boot)
  3. python bridge.py
  4. In the web app, open console and run:
       connectBridge()          ← see web app patch instructions below
     OR (temporary test):
       window._bridgeWs = new WebSocket('ws://localhost:8765');

WEB APP INTEGRATION  (two-line patch to person-track_12.html)
  In connectSerial(), after opening the port add:
    connectBridge();
  Add this function anywhere in the <script>:

    let _bws = null;
    function connectBridge() {
      _bws = new WebSocket('ws://localhost:8765');
      _bws.onopen  = () => addLog('-- BRIDGE CONNECTED --', 'meta');
      _bws.onclose = () => addLog('-- BRIDGE CLOSED --', 'warn');
    }

  Then in sendSerial(data), append:
    if (_bws && _bws.readyState === WebSocket.OPEN) _bws.send(data);

  This sends every packet to both USB Serial AND the WiFi bridge simultaneously,
  so wired and wireless work at the same time.

CONFIGURATION
"""

TEENSY_IP   = "192.168.1.XXX"   # ← set to Teensy's IP (printed in Serial Monitor)
TEENSY_PORT = 4210               # must match UDP_LISTEN_PORT in bullseyes_teensy.ino
WS_HOST     = "localhost"
WS_PORT     = 8765               # browser connects here

# ─────────────────────────────────────────────────────────────────────────────

import asyncio
import socket
import sys
import time
from datetime import datetime

try:
    import websockets
except ImportError:
    print("Missing dependency: pip install websockets")
    sys.exit(1)


def log(msg: str):
    ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
    print(f"[{ts}] {msg}")


class Bridge:
    def __init__(self):
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setblocking(False)
        self.client_count = 0
        self.packet_count = 0
        self.last_stat_t  = time.time()

    def forward(self, data: str):
        """Send one text packet (or multiple newline-separated packets) to Teensy."""
        payload = data.encode("ascii", errors="replace")
        self.udp.sendto(payload, (TEENSY_IP, TEENSY_PORT))
        self.packet_count += 1

        # Print throughput every 5 seconds
        now = time.time()
        if now - self.last_stat_t >= 5.0:
            rate = self.packet_count / (now - self.last_stat_t)
            log(f"  → {rate:.1f} pkt/s  clients={self.client_count}  dest={TEENSY_IP}:{TEENSY_PORT}")
            self.packet_count = 0
            self.last_stat_t  = now

    async def handle_client(self, websocket):
        self.client_count += 1
        addr = websocket.remote_address
        log(f"Client connected: {addr}  (total={self.client_count})")
        try:
            async for message in websocket:
                if isinstance(message, str):
                    self.forward(message)
                elif isinstance(message, bytes):
                    self.forward(message.decode("ascii", errors="replace"))
        except websockets.exceptions.ConnectionClosedError:
            pass
        finally:
            self.client_count -= 1
            log(f"Client disconnected: {addr}  (total={self.client_count})")

    async def run(self):
        log(f"BULL'S EYES bridge starting")
        log(f"  WebSocket server  : ws://{WS_HOST}:{WS_PORT}")
        log(f"  Forwarding UDP to : {TEENSY_IP}:{TEENSY_PORT}")
        if "XXX" in TEENSY_IP:
            log("  ⚠  TEENSY_IP not set — edit bridge.py line 52")

        async with websockets.serve(self.handle_client, WS_HOST, WS_PORT):
            log("  Ready. Waiting for browser connection...")
            await asyncio.Future()   # run forever


if __name__ == "__main__":
    try:
        asyncio.run(Bridge().run())
    except KeyboardInterrupt:
        log("Bridge stopped.")
