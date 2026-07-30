"""
Exoskeleton-OS Edge Compute API Server
运行在上位机 SoM (Allwinner T527 / RK3568) 上

功能:
  - REST API (手机/PC连接)
  - WebSocket 实时数据推送 (100Hz)
  - Web 管理界面
  - OTA 固件升级管理
  - 摄像头推流 (VR/AR)
  - WebRTC 信令 (远程VR监控)
"""

import asyncio
import json
import time
import struct
import logging
from pathlib import Path
from typing import Optional
from dataclasses import dataclass, asdict

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, UploadFile, File, Query
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, StreamingResponse
from pydantic import BaseModel

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("exo-api")

app = FastAPI(title="Exoskeleton-OS API", version="1.0.0")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

# ============================================================================
# 数据模型
# ============================================================================
class SystemStatus(BaseModel):
    battery_voltage: float
    battery_percent: float
    system_mode: str
    fault_code: int
    uptime: int
    joint_count: int
    cpu_temp: float

class JointData(BaseModel):
    node_id: int
    name: str
    angle_rad: float
    velocity_rads: float
    torque_nm: float
    motor_temp: float
    gait_phase: str
    enabled: bool

class ModeRequest(BaseModel):
    mode: str  # idle, standby, walk, run, stair_up, stair_down, squat, stand

class AssistRequest(BaseModel):
    level: int  # 0-100

class PIDParams(BaseModel):
    node_id: int
    kp: float
    ki: float
    kd: float
    loop_type: int  # 0=pos, 1=vel, 2=cur

# ============================================================================
# 全局状态 (通过 SPI 从主控MCU获取, 此处模拟)
# ============================================================================
NODE_NAMES = {
    0x00: "MASTER", 0x01: "HIP_R", 0x02: "HIP_L",
    0x03: "KNEE_R", 0x04: "KNEE_L", 0x05: "ANKLE_R", 0x06: "ANKLE_L",
    0x07: "SHOULDER_R", 0x08: "SHOULDER_L", 0x0D: "SPINE", 0x0E: "NECK",
}

class SystemState:
    def __init__(self):
        self.status = SystemStatus(
            battery_voltage=48.0, battery_percent=85.0,
            system_mode="standby", fault_code=0, uptime=0,
            joint_count=6, cpu_temp=42.0
        )
        self.joints: dict[int, JointData] = {}
        self.ws_clients: list[WebSocket] = []

    def update_from_spi(self, raw_data: bytes):
        pass  # 解析 SPI 数据包, 更新 self.joints 和 self.status

state = SystemState()

# ============================================================================
# REST API 端点
# ============================================================================
@app.get("/api/v1/status", response_model=SystemStatus)
async def get_status():
    return state.status

@app.get("/api/v1/joints", response_model=list[JointData])
async def get_joints():
    return list(state.joints.values())

@app.get("/api/v1/joints/{node_id}")
async def get_joint(node_id: int):
    if node_id in state.joints:
        return state.joints[node_id]
    return {"error": "joint not found"}, 404

@app.post("/api/v1/mode")
async def set_mode(req: ModeRequest):
    valid = {"idle", "standby", "walk", "run", "stair_up", "stair_down", "squat", "stand"}
    if req.mode not in valid:
        return {"error": f"invalid mode, choose from {valid}"}, 400
    state.status.system_mode = req.mode
    logger.info(f"Mode changed to: {req.mode}")
    return {"status": "ok", "mode": req.mode}

@app.post("/api/v1/assist")
async def set_assist(req: AssistRequest):
    if not 0 <= req.level <= 100:
        return {"error": "level must be 0-100"}, 400
    logger.info(f"Assist level: {req.level}%")
    return {"status": "ok", "level": req.level}

@app.post("/api/v1/params/pid")
async def set_pid(req: PIDParams):
    logger.info(f"PID set: node={req.node_id} kp={req.kp} ki={req.ki} kd={req.kd}")
    return {"status": "ok"}

@app.get("/api/v1/logs")
async def get_logs(hours: int = Query(default=1, ge=1, le=168)):
    log_path = Path("/data/exoskeleton/logs")
    log_path.mkdir(parents=True, exist_ok=True)
    return {"logs": [], "hours": hours, "message": "log retrieval endpoint"}

@app.post("/api/v1/emergency")
async def emergency_stop():
    state.status.system_mode = "emergency"
    state.status.fault_code = 0xFFFF
    logger.warning("EMERGENCY STOP triggered via API")
    return {"status": "emergency_stop"}

# ============================================================================
# OTA 升级
# ============================================================================
@app.post("/api/v1/ota/upload")
async def ota_upload(
    file: UploadFile = File(...),
    node_id: int = Query(..., description="Target node ID"),
    version: str = Query(default="1.0.0"),
):
    fw_path = Path(f"/data/exoskeleton/ota/{node_id}_{version}.bin")
    fw_path.parent.mkdir(parents=True, exist_ok=True)
    content = await file.read()
    fw_path.write_bytes(content)
    logger.info(f"OTA firmware uploaded: {fw_path} ({len(content)} bytes)")
    return {
        "status": "uploaded",
        "node_id": node_id,
        "size": len(content),
        "version": version,
    }

@app.post("/api/v1/ota/flash")
async def ota_flash(
    node_id: int = Query(...),
    version: str = Query(default="1.0.0"),
):
    fw_path = Path(f"/data/exoskeleton/ota/{node_id}_{version}.bin")
    if not fw_path.exists():
        return {"error": "firmware not found, upload first"}, 404
    logger.info(f"OTA flashing node {node_id} with {version}")
    return {"status": "flashing", "node_id": node_id, "version": version}

# ============================================================================
# WebSocket 实时推流 (100Hz)
# ============================================================================
@app.websocket("/api/v1/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    state.ws_clients.append(ws)
    logger.info(f"WS client connected, total: {len(state.ws_clients)}")
    try:
        while True:
            msg = json.dumps({
                "ts": time.time(),
                "status": state.status.model_dump(),
                "joints": [j.model_dump() for j in state.joints.values()],
            })
            await ws.send_text(msg)
            raw = await ws.receive_text()  # 也可以接收客户端的控制指令
            try:
                cmd = json.loads(raw)
                if cmd.get("type") == "command":
                    logger.info(f"WS command: {cmd}")
            except json.JSONDecodeError:
                pass
            await asyncio.sleep(0.01)  # 100Hz
    except WebSocketDisconnect:
        state.ws_clients.remove(ws)
        logger.info(f"WS client disconnected, remaining: {len(state.ws_clients)}")

# ============================================================================
# 管理界面 (Web)
# ============================================================================
@app.get("/", response_class=HTMLResponse)
async def web_dashboard():
    return HTMLResponse("""
    <!DOCTYPE html>
    <html><head><meta charset="utf-8"><title>Exoskeleton-OS Dashboard</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
      *{margin:0;padding:0;box-sizing:border-box}
      body{font-family:monospace;background:#0a0a0f;color:#e0e0e0;padding:20px}
      h1{color:#00ff88;margin-bottom:20px}
      .card{background:#13131a;border:1px solid #2a2a3a;border-radius:8px;padding:16px;margin:10px 0}
      .grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:12px}
      .joint{color:#00ccff}.val{color:#ffaa00}
      .fault{color:#ff3333} .ok{color:#00ff88}
      button{padding:8px 16px;margin:4px;border:1px solid #444;border-radius:4px;
             background:#1a1a2e;color:#fff;cursor:pointer;font-family:monospace}
      button:hover{background:#2a2a4e}.active{background:#005500}
      #log{background:#0d0d14;border:1px solid #333;border-radius:4px;
           padding:12px;margin-top:16px;max-height:200px;overflow-y:auto;font-size:12px}
    </style></head><body>
    <h1>Exoskeleton-OS</h1>
    <div class="card">
      <b>Status:</b> <span id="mode" class="ok">standby</span> |
      <b>Battery:</b> <span id="batt" class="val">85%</span> |
      <b>Uptime:</b> <span id="uptime">0s</span>
    </div>
    <div>
      <button onclick="sendMode('standby')">Standby</button>
      <button onclick="sendMode('walk')">Walk</button>
      <button onclick="sendMode('run')">Run</button>
      <button onclick="sendMode('squat')">Squat</button>
      <button onclick="sendMode('stand')">Stand</button>
      <button onclick="sendMode('idle')" style="background:#440000">Disable</button>
      <button onclick="emergencyStop()" style="background:#ff0000;font-weight:bold">EMERGENCY</button>
    </div>
    <div><b>Assist:</b> <input type="range" id="level" min="0" max="100" value="50"
         oninput="sendAssist(this.value)"> <span id="levelVal">50%</span></div>
    <div class="grid" id="joints"></div>
    <div id="log"></div>
    <script>
      let ws = new WebSocket('ws://' + location.host + '/api/v1/ws');
      ws.onmessage = (e) => {
        let d = JSON.parse(e.data);
        document.getElementById('mode').innerText = d.status.system_mode;
        document.getElementById('batt').innerText = d.status.battery_percent.toFixed(0) + '%';
        document.getElementById('uptime').innerText = (d.status.uptime/1000).toFixed(0) + 's';
        let html = '';
        d.joints.forEach(j => {
          html += `<div class="card"><b>${j.name}</b> [ID:${j.node_id}]<br>
            Angle: <span class="val">${j.angle_rad.toFixed(3)}</span> rad |
            Vel: <span class="val">${j.velocity_rads.toFixed(2)}</span> rad/s<br>
            Torque: <span class="val">${j.torque_nm.toFixed(1)}</span> Nm |
            Temp: <span class="val">${j.motor_temp.toFixed(1)}</span>°C<br>
            Gait: ${j.gait_phase} | ${j.enabled?'<span class="ok">ON</span>':'OFF'}
          </div>`;
        });
        document.getElementById('joints').innerHTML = html || '<div class="card">No joints</div>';
      };
      function sendMode(m) { fetch('/api/v1/mode', {method:'POST',
        headers:{'Content-Type':'application/json'}, body:JSON.stringify({mode:m})}); }
      function sendAssist(v) { document.getElementById('levelVal').innerText=v+'%';
        fetch('/api/v1/assist', {method:'POST',
        headers:{'Content-Type':'application/json'}, body:JSON.stringify({level:parseInt(v)})}); }
      function emergencyStop() { fetch('/api/v1/emergency', {method:'POST'}); }
    </script></body></html>
    """)

# ============================================================================
# 健康检查
# ============================================================================
@app.get("/health")
async def health():
    return {"status": "ok", "version": "1.0.0"}

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8080, log_level="info")
