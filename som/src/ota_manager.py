"""
OTA 固件升级管理器
运行在 SoM 上, 负责通过 SPI → CAN 向各节点推送固件
"""

import asyncio
import struct
import hashlib
import logging
from pathlib import Path
from dataclasses import dataclass
from typing import Optional

logger = logging.getLogger("exo-ota")

FW_DIR = Path("/data/exoskeleton/ota")
FW_DIR.mkdir(parents=True, exist_ok=True)


@dataclass
class FirmwareInfo:
    node_id: int
    version: str
    size: int
    sha256: str
    path: Path

    @classmethod
    def from_file(cls, path: Path, node_id: int, version: str) -> "FirmwareInfo":
        data = path.read_bytes()
        return cls(
            node_id=node_id,
            version=version,
            size=len(data),
            sha256=hashlib.sha256(data).hexdigest(),
            path=path,
        )


class OTAManager:
    def __init__(self):
        self.firmwares: dict[int, FirmwareInfo] = {}
        self._scan()

    def _scan(self):
        for fw_path in FW_DIR.glob("*.bin"):
            try:
                parts = fw_path.stem.split("_")
                if len(parts) >= 2:
                    node_id = int(parts[0])
                    version = parts[1]
                    info = FirmwareInfo.from_file(fw_path, node_id, version)
                    self.firmwares[node_id] = info
                    logger.info(f"Found FW: node={node_id} ver={version} size={info.size}")
            except (ValueError, IndexError):
                pass

    def upload(self, node_id: int, version: str, data: bytes) -> FirmwareInfo:
        path = FW_DIR / f"{node_id}_{version}.bin"
        path.write_bytes(data)
        info = FirmwareInfo.from_file(path, node_id, version)
        self.firmwares[node_id] = info
        logger.info(f"FW uploaded: {info}")
        return info

    def get_latest(self, node_id: int) -> Optional[FirmwareInfo]:
        return self.firmwares.get(node_id)

    async def flash_node(self, node_id: int, version: str) -> dict:
        info = self.get_latest(node_id)
        if info is None:
            return {"error": "no firmware for this node"}

        data = info.path.read_bytes()

        # 1. 通知 MCU 主控进入 OTA 模式
        await self._send_spi_command("ota_enter", node_id)

        # 2. 分块发送固件 (每块 256 bytes)
        CHUNK = 256
        total_chunks = (len(data) + CHUNK - 1) // CHUNK

        for i in range(total_chunks):
            offset = i * CHUNK
            chunk = data[offset:offset + CHUNK]
            await self._send_spi_ota_block(node_id, offset, chunk)
            await asyncio.sleep(0.005)  # 5ms delay between chunks

            if (i + 1) % 100 == 0:
                logger.info(f"OTA progress: {i+1}/{total_chunks} chunks")

        # 3. 校验
        await self._send_spi_command("ota_verify", node_id)

        # 4. 重启到新固件
        await self._send_spi_command("ota_reboot", node_id)

        logger.info(f"OTA completed: node={node_id} version={version}")
        return {
            "status": "completed",
            "node_id": node_id,
            "version": version,
            "chunks": total_chunks,
            "size": len(data),
        }

    async def _send_spi_command(self, cmd: str, node_id: int):
        logger.debug(f"SPI cmd: {cmd} → node {node_id}")
        # 实际通过 SPI 发送给主控MCU, 主控再通过CAN转发给目标节点
        await asyncio.sleep(0.001)

    async def _send_spi_ota_block(self, node_id: int, addr: int, data: bytes):
        # 构造 EdgePacket 帧
        pass


# ============================================================================
# CLI
# ============================================================================
if __name__ == "__main__":
    import sys

    mgr = OTAManager()

    if len(sys.argv) < 2:
        print("Usage: python ota_manager.py <command> [args]")
        print("  list              - list available firmware")
        print("  flash <node> <ver> - flash firmware to node")
        sys.exit(1)

    cmd = sys.argv[1]
    if cmd == "list":
        for nid, info in mgr.firmwares.items():
            print(f"  Node {nid}: {info.version} ({info.size} bytes, SHA256: {info.sha256[:16]}...)")

    elif cmd == "flash":
        if len(sys.argv) < 4:
            print("Usage: python ota_manager.py flash <node_id> <version>")
            sys.exit(1)
        node_id = int(sys.argv[2])
        version = sys.argv[3]

        async def main():
            result = await mgr.flash_node(node_id, version)
            print(result)

        asyncio.run(main())
