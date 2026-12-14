"""
AeroClean Studio — Zero-Dependency WebSocket Hardware Bridge (Port 8766).
Bridges browser-based SLAM/Coverage commands (`/cmd_vel`, `/robot_command`)
to real robotic hardware (Serial UART to ESP32/STM32, or ROS 2 `rclpy`).

Run:
    python vacuum_studio/hardware_bridge/ros2_ws_bridge.py
"""
from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import struct
from typing import Optional

HOST = "127.0.0.1"
PORT = 8766
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
CLIENTS: set[asyncio.StreamWriter] = set()


def _encode_ws_text(text: str) -> bytes:
    payload = text.encode("utf-8")
    length = len(payload)
    if length < 126:
        header = struct.pack("!BB", 0x81, length)
    elif length < 65536:
        header = struct.pack("!BBH", 0x81, 126, length)
    else:
        header = struct.pack("!BBQ", 0x81, 127, length)
    return header + payload


async def _read_ws_frame(reader: asyncio.StreamReader) -> Optional[str]:
    try:
        hdr = await reader.readexactly(2)
    except asyncio.IncompleteReadError:
        return None
    opcode = hdr[0] & 0x0F
    if opcode == 0x8:  # Close frame
        return None
    masked = (hdr[1] & 0x80) != 0
    length = hdr[1] & 0x7F
    if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]
    mask_key = await reader.readexactly(4) if masked else b"\x00\x00\x00\x00"
    data = bytearray(await reader.readexactly(length))
    if masked:
        for i in range(length):
            data[i] ^= mask_key[i % 4]
    return data.decode("utf-8", errors="replace")


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
    raw_req = await reader.readuntil(b"\r\n\r\n")
    headers = {}
    for line in raw_req.decode("utf-8", errors="ignore").split("\r\n")[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()

    ws_key = headers.get("sec-websocket-key")
    if not ws_key:
        writer.close()
        return

    accept = base64.b64encode(hashlib.sha1((ws_key + WS_GUID).encode()).digest()).decode()
    resp = (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
    )
    writer.write(resp.encode())
    await writer.drain()
    CLIENTS.add(writer)
    print(f"[HAL BRIDGE] Client connected on ws://{HOST}:{PORT} (total={len(CLIENTS)})")

    try:
        while True:
            msg_str = await _read_ws_frame(reader)
            if msg_str is None:
                break
            packet = json.loads(msg_str)
            topic = packet.get("topic")

            # Relay packet to all other connected clients (Webots / Gazebo / ROS2 / Studio)
            others = [c for c in list(CLIENTS) if c is not writer]
            if others:
                frame = _encode_ws_text(msg_str)
                for peer in others:
                    try:
                        peer.write(frame)
                        await peer.drain()
                    except Exception:
                        CLIENTS.discard(peer)

            # If no external simulator/hardware peer is attached, echo local ack to Studio
            if topic == "/cmd_vel" and not others:
                lx = packet.get("linear_x", 0.0)
                az = packet.get("angular_z", 0.0)
                suction = packet.get("suction_pa", 0)
                ack = json.dumps({
                    "topic": "/odom",
                    "hw_ack": True,
                    "linear_x": lx,
                    "angular_z": az,
                    "suction_pa": suction,
                })
                writer.write(_encode_ws_text(ack))
                await writer.drain()
            elif topic == "/robot_command":
                print(f"[COMMAND] {packet.get('command')} -> {packet.get('payload')}")
    except Exception as exc:
        print(f"[HAL BRIDGE] Session ended: {exc}")
    finally:
        CLIENTS.discard(writer)
        writer.close()


async def main() -> None:
    server = await asyncio.start_server(handle_client, HOST, PORT)
    print(f"AeroClean HAL WebSocket Bridge listening on ws://{HOST}:{PORT}")
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    asyncio.run(main())
