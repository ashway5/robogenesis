/**
 * Hardware Abstraction Layer (HAL) & Live WebSocket Bridge.
 * Standardizes outbound actuator commands (`cmd_vel`, `suction_pa`, `brush_rpm`)
 * and inbound sensor telemetry (`odom`, `scan`) for real robot integration
 * (ROS 2 / ESP32 / Raspberry Pi / STM32).
 */

export class HardwareBridge {
  constructor() {
    this.adapterMode = 'SIMULATED'; // 'SIMULATED' | 'WEBSOCKET'
    this.wsUrl = 'ws://localhost:8766';
    this.ws = null;
    this.connected = false;
    this.statusText = 'Digital Twin (Simulated HAL)';

    this.latestOutbound = null;
    this.latestInbound = null;
    this.packetsOut = 0;
    this.packetsIn = 0;
    this._lastSendTs = 0;
    this.onHardwareOdom = null;
  }

  connectWebSocket(url) {
    this.wsUrl = url || this.wsUrl;
    this.disconnect();
    this.adapterMode = 'WEBSOCKET';
    this.statusText = `Connecting to ${this.wsUrl}...`;

    try {
      this.ws = new WebSocket(this.wsUrl);
      this.ws.onopen = () => {
        this.connected = true;
        this.statusText = `Connected (${this.wsUrl})`;
      };
      this.ws.onmessage = (evt) => {
        try {
          const msg = JSON.parse(evt.data);
          this.latestInbound = msg;
          this.packetsIn++;
          if (msg.topic === '/odom' && this.onHardwareOdom) {
            this.onHardwareOdom(msg);
          }
        } catch {
          // Ignore malformed telemetry frame
        }
      };
      this.ws.onerror = () => {
        this.connected = false;
        this.statusText = 'Bridge offline — run ros2_ws_bridge.py';
      };
      this.ws.onclose = () => {
        this.connected = false;
        if (this.adapterMode === 'WEBSOCKET') {
          this.statusText = 'Disconnected (fallback to Digital Twin)';
        }
      };
    } catch {
      this.connected = false;
      this.statusText = 'Invalid WebSocket URL';
    }
  }

  disconnect() {
    if (this.ws) {
      try {
        this.ws.close();
      } catch {
        // ignore
      }
      this.ws = null;
    }
    this.connected = false;
    this.adapterMode = 'SIMULATED';
    this.statusText = 'Digital Twin (Simulated HAL)';
  }

  publishFrame(frame) {
    this.latestOutbound = {
      topic: '/cmd_vel',
      stamp: Date.now(),
      ...frame.cmd_vel,
    };
    this.latestInbound = {
      topic: '/odom_scan',
      ...frame.odom,
      scan_preview_m: frame.scan_sample,
    };

    const now = performance.now();
    if (now - this._lastSendTs < 100) return; // Rate limit to 10 Hz
    this._lastSendTs = now;
    this.packetsOut++;

    if (this.connected && this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(this.latestOutbound));
    } else {
      this.packetsIn++;
    }
  }

  sendRawCommand(commandName, payload = {}) {
    const packet = {
      topic: '/robot_command',
      command: commandName,
      payload,
      stamp: Date.now(),
    };
    this.latestOutbound = packet;
    this.packetsOut++;
    if (this.connected && this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(packet));
    }
  }
}
