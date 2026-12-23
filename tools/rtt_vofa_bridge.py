#!/usr/bin/env python3
"""Bridge SEGGER RTT channel 1 ("VOFA", JustFloat) to a local TCP server for VOFA+.

Usage:
    python tools/rtt_vofa_bridge.py
    python tools/rtt_vofa_bridge.py --profile 4 --port 9001
    python tools/rtt_vofa_bridge.py --map MC_02/MDK-ARM/tank_gimbal/tank_gimbal.map

In VOFA+:
    - Engine: JustFloat
    - Interface: TCP Client -> 127.0.0.1:9001
"""

from __future__ import annotations

import argparse
import os
import re
import socket
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

try:
    import msvcrt
except ImportError:  # pragma: no cover - non-Windows fallback
    msvcrt = None  # type: ignore[assignment]

try:
    import pylink
except ImportError as exc:
    raise SystemExit(
        "未找到 pylink 模块，请先运行: pip install pylink-square"
    ) from exc


DEFAULT_MAP = (
    Path(__file__).resolve().parent.parent
    / "MC_02"
    / "MDK-ARM"
    / "tank_gimbal"
    / "tank_gimbal.map"
)

PROFILE_DESCRIPTIONS = {
    0: "拨盘 (200 Hz, 8 ch)",
    1: "摩擦轮 (50 Hz, 9 ch)",
    2: "云台精简 (100 Hz, 12 ch)",
    3: "云台完整 (50 Hz, 29 ch)",
    4: "位置跟踪门控 (200 Hz, 9 ch)",
}

SYMBOL_RE = re.compile(r"^\s*(_SEGGER_RTT|vofa_enable|vofa_profile)\s+(0x[0-9a-fA-F]+)\s+")


def parse_map_symbols(map_path: Path) -> Dict[str, int]:
    """Extract _SEGGER_RTT, vofa_enable, and vofa_profile addresses from Keil .map."""
    symbols: Dict[str, int] = {}
    if not map_path.is_file():
        return symbols
    with map_path.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = SYMBOL_RE.match(line)
            if m:
                symbols[m.group(1)] = int(m.group(2), 16)
    return symbols


def parse_int(text: str) -> int:
    return int(text, 0)


def try_set_enable(jlink: pylink.JLink, addr: Optional[int], enable: bool) -> None:
    if addr is None:
        print("[WARN] 未找到 vofa_enable 地址，跳过写入。")
        return
    val = 1 if enable else 0
    jlink.memory_write8(addr, [val])
    print(f"[RTT] vofa_enable @ 0x{addr:08X} -> {val}")


def try_set_profile(jlink: pylink.JLink, addr: Optional[int], profile: int) -> None:
    if addr is None:
        print("[WARN] 未找到 vofa_profile 地址，跳过写入。")
        return
    jlink.memory_write32(addr, [profile])
    desc = PROFILE_DESCRIPTIONS.get(profile, "自定义")
    print(f"[RTT] vofa_profile @ 0x{addr:08X} -> {profile} ({desc})")


def wait_for_rtt_channel(
    jlink: pylink.JLink, rtt_addr: Optional[int], channel: int, timeout_s: float = 3.0
) -> bool:
    jlink.rtt_start(block_address=rtt_addr)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            num_up = jlink.rtt_get_num_up_buffers()
            if num_up > channel:
                desc = jlink.rtt_get_buf_descriptor(channel, up=True)
                name = desc.name.decode("utf-8", errors="ignore") if isinstance(desc.name, bytes) else str(desc.name)
                if desc.SizeOfBuffer > 0:
                    print(
                        f"[RTT] 已连接上行通道 {channel}: name=\"{name}\", "
                        f"size={desc.SizeOfBuffer} B, flags={desc.Flags}"
                    )
                    return True
        except pylink.errors.JLinkRTTException:
            pass
        time.sleep(0.05)
    return False


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="将 MC_02 的 SEGGER RTT 上行通道 1 (JustFloat) 实时转发到本地 TCP 端口供 VOFA+ 连接。"
    )
    p.add_argument("--device", default="STM32H723VG", help="J-Link 目标芯片名 (默认: STM32H723VG)")
    p.add_argument("--speed", type=int, default=4000, help="SWD 时钟速率 kHz (默认: 4000)")
    p.add_argument("--serial", type=int, default=None, help="指定 J-Link 序列号（多探针时使用）")
    p.add_argument("--channel", type=int, default=1, help="RTT 上行通道号 (默认: 1)")
    p.add_argument("--map", type=Path, default=DEFAULT_MAP, help="Keil .map 文件路径，用于自动解析地址")
    p.add_argument("--rtt-addr", type=parse_int, default=None, help="手动指定 _SEGGER_RTT 地址 (覆盖 .map)")
    p.add_argument("--host", default="127.0.0.1", help="TCP 监听地址 (默认: 127.0.0.1)")
    p.add_argument("--port", type=int, default=9001, help="TCP 监听端口 (默认: 9001)")
    p.add_argument("--profile", type=int, choices=range(5), default=None, help="启动时切换 vofa_profile (0~4)")
    p.add_argument("--parse-only", action="store_true", help="仅解析 .map 并打印符号地址后退出（不连硬件）")
    return p


def main() -> int:
    args = build_parser().parse_args()
    symbols = parse_map_symbols(args.map)
    rtt_addr = args.rtt_addr if args.rtt_addr is not None else symbols.get("_SEGGER_RTT")
    enable_addr = symbols.get("vofa_enable")
    profile_addr = symbols.get("vofa_profile")

    print(f"[MAP] {args.map}")
    print(f"      _SEGGER_RTT  = {f'0x{rtt_addr:08X}' if rtt_addr is not None else '自动搜索'}")
    print(f"      vofa_enable  = {f'0x{enable_addr:08X}' if enable_addr is not None else '未找到'}")
    print(f"      vofa_profile = {f'0x{profile_addr:08X}' if profile_addr is not None else '未找到'}")

    if args.parse_only:
        return 0 if rtt_addr is not None else 1

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(4)
    server.setblocking(False)
    print(f"[TCP] 监听中: {args.host}:{args.port}  (VOFA+: 引擎 JustFloat, 接口 TCP Client)")

    jlink = pylink.JLink()
    clients: List[socket.socket] = []

    try:
        print(f"[JLINK] 正在打开探针并连接 {args.device} (SWD {args.speed} kHz)...")
        jlink.open(serial_no=args.serial)
        jlink.set_tif(pylink.enums.JLinkInterfaces.SWD)
        jlink.connect(args.device, speed=args.speed, verbose=False)

        if not wait_for_rtt_channel(jlink, rtt_addr, args.channel, timeout_s=3.0):
            print(
                f"[WARN] 3s 内未检测到 RTT 通道 {args.channel}，若固件刚上电或 .map 过期，"
                "请确认已重新烧录或用 --rtt-addr 指定正确地址。"
            )

        if args.profile is not None:
            try_set_enable(jlink, enable_addr, True)
            try_set_profile(jlink, profile_addr, args.profile)

        print("[INFO] 快捷键: 按 0~4 实时切换 vofa_profile，e 开启，d 关闭，q / Ctrl+C 退出。")
        last_stat = time.monotonic()
        bytes_this_sec = 0
        dropped_warned = False

        while True:
            # 1. Accept any waiting VOFA+ TCP clients
            while True:
                try:
                    conn, addr = server.accept()
                except BlockingIOError:
                    break
                conn.settimeout(0.05)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                clients.append(conn)
                print(f"[TCP] 客户端已连接: {addr[0]}:{addr[1]} (当前连接数: {len(clients)})")

            # 2. Read raw JustFloat bytes from RTT channel
            raw_list = jlink.rtt_read(args.channel, 2048)
            if raw_list:
                payload = bytes(raw_list)
                bytes_this_sec += len(payload)
                if clients:
                    dead: List[socket.socket] = []
                    for conn in clients:
                        try:
                            conn.sendall(payload)
                        except socket.timeout:
                            if not dropped_warned:
                                print("[WARN] TCP 发送超时，连接接收过慢。")
                                dropped_warned = True
                            dead.append(conn)
                        except OSError:
                            dead.append(conn)
                    for conn in dead:
                        clients.remove(conn)
                        try:
                            conn.close()
                        except OSError:
                            pass
                        print(f"[TCP] 客户端已断开 (当前连接数: {len(clients)})")
            else:
                time.sleep(0.001)

            # 3. Handle single-key live controls on Windows console
            if msvcrt is not None and msvcrt.kbhit():
                ch = msvcrt.getwch().lower()
                if ch in ("0", "1", "2", "3", "4"):
                    try_set_profile(jlink, profile_addr, int(ch))
                elif ch == "e":
                    try_set_enable(jlink, enable_addr, True)
                elif ch == "d":
                    try_set_enable(jlink, enable_addr, False)
                elif ch == "q":
                    print("[INFO] 收到退出指令。")
                    break

            # 4. Periodic rate log
            now = time.monotonic()
            if now - last_stat >= 2.0:
                rate_kbps = (bytes_this_sec / (now - last_stat)) / 1024.0
                print(
                    f"[STAT] RTT ch{args.channel}: {rate_kbps:.2f} KB/s | TCP 客户端: {len(clients)}"
                )
                bytes_this_sec = 0
                last_stat = now
                dropped_warned = False

    except KeyboardInterrupt:
        print("\n[INFO] 用户中断，正在清理退出...")
    finally:
        for conn in clients:
            try:
                conn.close()
            except OSError:
                pass
        try:
            server.close()
        except OSError:
            pass
        try:
            if jlink.opened():
                try:
                    jlink.rtt_stop()
                except Exception:
                    pass
                jlink.close()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    if os.name == "nt":
        os.system("")  # Ensure consistent console behavior
    sys.exit(main())
