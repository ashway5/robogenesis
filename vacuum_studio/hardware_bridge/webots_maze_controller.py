"""
Webots Maze Controller for AeroClean Maze Studio.
Place inside your Webots project's `controllers/webots_maze_controller/` directory.
Connects to `ws://127.0.0.1:8766` (zero external pip dependencies) to receive
`/cmd_vel` from AeroClean Studio and stream `/odom` + LiDAR scan back.
Falls back to autonomous left-wall obstacle avoidance if Studio is disconnected.
"""
from __future__ import annotations

import base64
import json
import math
import os
import socket
import struct
import threading
import time
from typing import Optional

try:
    from controller import Robot
except ImportError as exc:
    raise SystemExit(
        "This script must be run inside Webots (missing `controller` module)."
    ) from exc

WS_HOST = "127.0.0.1"
WS_PORT = 8766
WHEEL_RADIUS = 0.033   # TurtleBot3 Burger wheel radius (m)
WHEEL_TRACK = 0.160    # TurtleBot3 Burger wheel separation (m)
MAX_WHEEL_RAD = 6.67


class StdlibWsClient:
    """Minimal non-blocking RFC-6455 WebSocket client using Python stdlib only."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.sock: Optional[socket.socket] = None
        self.connected = False
        self.latest_cmd = {"linear_x": 0.0, "angular_z": 0.0}
        self._lock = threading.Lock()
        self._stop = False

    def start(self) -> None:
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def _run(self) -> None:
        while not self._stop:
            try:
                s = socket.create_connection((self.host, self.port), timeout=2.0)
                key = base64.b64encode(os.urandom(16)).decode()
                req = (
                    f"GET / HTTP/1.1\r\n"
                    f"Host: {self.host}:{self.port}\r\n"
                    f"Upgrade: websocket\r\n"
                    f"Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Key: {key}\r\n"
                    f"Sec-WebSocket-Version: 13\r\n\r\n"
                )
                s.sendall(req.encode())
                resp = s.recv(1024)
                if b"101" not in resp:
                    s.close()
                    time.sleep(2.0)
                    continue
                s.settimeout(0.5)
                self.sock = s
                self.connected = True
                print("[Webots Bridge] Connected to ws://127.0.0.1:8766")

                while not self._stop:
                    msg = self._recv_frame(s)
                    if msg is None:
                        break
                    pkt = json.loads(msg)
                    if pkt.get("topic") == "/cmd_vel":
                        with self._lock:
                            self.latest_cmd = {
                                "linear_x": float(pkt.get("linear_x", 0.0)),
                                "angular_z": float(pkt.get("angular_z", 0.0)),
                            }
            except Exception:
                self.connected = False
                if self.sock:
                    try:
                        self.sock.close()
                    except Exception:
                        pass
                    self.sock = None
                time.sleep(1.5)

    def _recv_frame(self, s: socket.socket) -> Optional[str]:
        try:
            hdr = self._recv_exact(s, 2)
        except socket.timeout:
            return ""
        except Exception:
            return None
        if not hdr:
            return None
        opcode = hdr[0] & 0x0F
        if opcode == 0x8:
            return None
        length = hdr[1] & 0x7F
        if length == 126:
            length = struct.unpack("!H", self._recv_exact(s, 2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self._recv_exact(s, 8))[0]
        payload = self._recv_exact(s, length)
        return payload.decode("utf-8", errors="replace")

    def _recv_exact(self, s: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("EOF")
            buf.extend(chunk)
        return bytes(buf)

    def send_json(self, obj: dict) -> None:
        if not self.connected or not self.sock:
            return
        try:
            data = json.dumps(obj).encode("utf-8")
            mask = os.urandom(4)
            length = len(data)
            if length < 126:
                hdr = struct.pack("!BB", 0x81, 0x80 | length)
            elif length < 65536:
                hdr = struct.pack("!BBH", 0x81, 0x80 | 126, length)
            else:
                hdr = struct.pack("!BBQ", 0x81, 0x80 | 127, length)
            masked = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
            self.sock.sendall(hdr + mask + masked)
        except Exception:
            self.connected = False

    def get_cmd(self) -> tuple[float, float]:
        with self._lock:
            return self.latest_cmd["linear_x"], self.latest_cmd["angular_z"]


def main() -> None:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())

    left_motor = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    lidar = robot.getDevice("lidar")
    if lidar:
        lidar.enable(timestep)

    gps = robot.getDevice("gps")
    if gps:
        gps.enable(timestep)

    compass = robot.getDevice("compass")
    if compass:
        compass.enable(timestep)

    ws = StdlibWsClient(WS_HOST, WS_PORT)
    ws.start()

    last_odom = 0.0
    while robot.step(timestep) != -1:
        if ws.connected:
            vx, wz = ws.get_cmd()
        else:
            # Standalone fallback: simple LiDAR wall-avoidance cruise
            vx, wz = 0.16, 0.0
            if lidar:
                ranges = lidar.getRangeImage()
                if ranges:
                    front = min(ranges[0:15] + ranges[-15:])
                    if front < 0.35:
                        vx, wz = 0.0, 1.4

        v_l = (vx - (wz * WHEEL_TRACK) / 2.0) / WHEEL_RADIUS
        v_r = (vx + (wz * WHEEL_TRACK) / 2.0) / WHEEL_RADIUS
        left_motor.setVelocity(max(-MAX_WHEEL_RAD, min(MAX_WHEEL_RAD, v_l)))
        right_motor.setVelocity(max(-MAX_WHEEL_RAD, min(MAX_WHEEL_RAD, v_r)))

        now = robot.getTime()
        if now - last_odom >= 0.1 and ws.connected:
            last_odom = now
            odom_pkt = {
                "topic": "/odom",
                "source": "webots",
                "sim_time": round(now, 2),
                "left_rad_s": round(v_l, 2),
                "right_rad_s": round(v_r, 2),
            }
            if gps:
                xyz = gps.getValues()
                odom_pkt["x"] = round(xyz[0], 3)
                odom_pkt["y"] = round(xyz[1], 3)
            if compass:
                cvals = compass.getValues()
                odom_pkt["theta"] = round(math.atan2(cvals[0], cvals[1]), 3)
            ws.send_json(odom_pkt)


if __name__ == "__main__":
    main()
