#!/usr/bin/env python3
"""
用藍牙更新水杯的韌體（韌體 0.7.0 起；0.6.0 以前要先用 USB 燒一次 0.7.0）。

校正工具（tools/cup_tool.py）的「燒錄韌體 → 藍牙」也是用這裡的 update()。命令列：

    .venv/bin/pip install -r tools/requirements-cup-tool.txt   # 第一次（含 bleak）
    .venv/bin/python tools/ble_ota.py                         # 燒 build/smart_cup_test.bin
    .venv/bin/python tools/ble_ota.py 下載的資料夾/smart_cup_test.bin --name SmartCup-E0CE

流程：檢查 .bin（晶片、專案名稱、版本）→ 找水杯、讀目前版本與電量 → 確認 → BEGIN → 傳資料 → END
→ 水杯驗證、重開機 → 重新連線讀版本確認。協定見 main/ota_proto.h。
同一時間只能有一個程式連著水杯：手機 App 要先斷開。
"""

from __future__ import annotations

import argparse
import asyncio
import hashlib
import struct
import sys
import time
from pathlib import Path
from typing import Callable, Optional

UUID = "3c8b00{:02x}-efc1-4061-946c-e5916790df93"
DATA_SVC_UUID = UUID.format(0x01)
STATUS_UUID = UUID.format(0x05)
OTA_SVC_UUID = UUID.format(0x10)
OTA_CTRL_UUID = UUID.format(0x11)
OTA_DATA_UUID = UUID.format(0x12)

CMD_BEGIN, CMD_END, CMD_ABORT = 0x01, 0x02, 0x03
RSP_BEGIN, RSP_END, RSP_ABORT = 0x81, 0x82, 0x83
EVT_PROGRESS, EVT_DATA_ERROR = 0x90, 0x91
CHUNK_HDR, CHUNK_MAX = 4, 512
ERR_OFFSET = 4
STATUS_TEXT = {
    0: "成功", 1: "狀態不對", 2: "大小不對（超過分割區）", 3: "電量太低（0.9.3 以前的韌體：只靠電池時至少要 30%，接上電腦 USB 就可以更新；0.9.4 起不檢查）",
    4: "資料位置不連續", 5: "不是給這個水杯的韌體", 6: "寫 flash 失敗", 7: "SHA-256 不符", 8: "映像檔驗證失敗",
    9: "看不懂的指令", 10: "還沒收完",
}
PROJECT = "smart_cup_test"
BIN_NAME = "smart_cup_test.bin"
CHIP_ESP32C6 = 13
MIN_OTA_VERSION = (0, 7, 0)   # 這版以前的韌體沒有藍牙更新功能：用藍牙燒下去之後就只能用 USB 更新
CONFIRM_S = 15                # 新韌體開機後多久確認成功（韌體 main.c 的 OTA_CONFIRM_MS）
WINDOW = 16384                # 最多領先水杯回報的進度幾 bytes（水杯的 queue 裝得下）
REPO_ROOT = Path(__file__).resolve().parent.parent

Log = Callable[[str], None]
Progress = Callable[[int, int, float], None]          # (已確認 bytes, 總 bytes, KB/s)
Confirm = Callable[[str, str, int], bool]             # (水杯目前版本, 新版本, 電量 %／0xFF) → 要不要更新


class OtaError(Exception):
    pass


# ============================================================================
#  韌體檔
# ============================================================================
def version_tuple(v: str) -> tuple[int, ...]:
    try:
        return tuple(int(x) for x in v.split(".")[:3])
    except ValueError:
        return ()


def check_image(data: bytes) -> str:
    """確認是給 ESP32-C6 smart_cup_test 的映像檔，回傳 app_desc 的版本字串"""
    if len(data) < 112 or data[0] != 0xE9:
        raise OtaError("不是 ESP32 的韌體映像檔（.bin 開頭不對）")
    chip = struct.unpack_from("<H", data, 12)[0]
    magic = struct.unpack_from("<I", data, 32)[0]
    proj = data[80:112].split(b"\0")[0].decode(errors="replace")
    if chip != CHIP_ESP32C6 or magic != 0xABCD5432 or proj != PROJECT:
        raise OtaError(f"不是水杯的韌體（晶片代碼 {chip}、專案 {proj!r}，要 ESP32-C6 的 {PROJECT}）")
    return data[48:80].split(b"\0")[0].decode(errors="replace")


def check_ota_capable(version: str):
    """0.7.0 以前的韌體沒有藍牙更新功能，用藍牙燒下去之後就只能接 USB 更新"""
    t = version_tuple(version)
    if t and t < MIN_OTA_VERSION:
        raise OtaError(f"韌體 {version} 比 0.7.0 舊，沒有藍牙更新功能：用藍牙燒下去之後就只能接 USB 更新。"
                       "要燒舊版請用 USB")


def find_bin(path: Path) -> Path:
    if path.is_dir():
        if (path / BIN_NAME).exists():
            return path / BIN_NAME
        raise OtaError(f"{path} 裡面沒有 {BIN_NAME}")
    if not path.exists():
        raise OtaError(f"找不到 {path}（要先 idf.py build，或指定下載的 {BIN_NAME}）")
    return path


# ============================================================================
#  藍牙
# ============================================================================
async def scan_cups(timeout: float = 6.0) -> list[tuple[str, str, int]]:
    """掃描附近的水杯，回傳 [(名稱, 位址, 訊號 RSSI)]，訊號強的排前面"""
    from bleak import BleakScanner
    found = await BleakScanner.discover(timeout=timeout, return_adv=True)
    cups = []
    for dev, ad in found.values():
        name = dev.name or ad.local_name or ""
        if name.startswith("SmartCup-") or DATA_SVC_UUID in [u.lower() for u in ad.service_uuids]:
            cups.append((name or "SmartCup", dev.address, ad.rssi))
    return sorted(cups, key=lambda c: -c[2])


async def find_cup(name: Optional[str], address: Optional[str], timeout: float = 15):
    from bleak import BleakScanner

    def match(d, ad):
        n = d.name or ad.local_name or ""
        if address:
            return d.address.lower() == address.lower()
        if name:
            return n == name
        return n.startswith("SmartCup-")
    dev = await BleakScanner.find_device_by_filter(match, timeout=timeout)
    if dev is None:
        raise OtaError("找不到水杯：拿起水杯晃一下再試（休眠中連著手機時不廣播）。還是找不到的話：藍牙有開嗎？"
                       "水杯已經連著兩個裝置了嗎（0.8.x 以前只能連一個，手機 App 連著時要先斷開）？")
    return dev


async def read_status(client) -> tuple[str, int]:
    st = await client.read_gatt_char(STATUS_UUID)
    return f"{st[1]}.{st[2]}.{st[3]}", st[0]


def _cb_peripheral(client):
    """macOS（CoreBluetooth）的 CBPeripheral；其他平台回傳 None"""
    return getattr(getattr(client, "_backend", None), "_peripheral", None)


async def wait_can_send(client, timeout: float = 2.0):
    """macOS：CoreBluetooth 的「不需回應寫入」佇列滿了時，再寫會被直接丟掉，bleak 3.1 沒有等
    （peripheralIsReadyToSendWriteWithoutResponse 沒用到）。這裡先等 canSendWriteWithoutResponse。
    Linux（BlueZ）、Windows 由系統排隊，不用等"""
    p = _cb_peripheral(client)
    if p is None or not hasattr(p, "canSendWriteWithoutResponse"):
        return
    end = time.monotonic() + timeout
    while not p.canSendWriteWithoutResponse() and time.monotonic() < end:
        await asyncio.sleep(0.002)


class _Session:
    """收 Control 的 Notify：[代碼, 狀態, u32]"""

    def __init__(self):
        self.q: asyncio.Queue[tuple[int, int, int]] = asyncio.Queue()

    def on_notify(self, _, data: bytearray):
        if len(data) >= 6:
            self.q.put_nowait((data[0], data[1], struct.unpack_from("<I", data, 2)[0]))

    async def wait_for(self, codes: set[int], timeout: float) -> tuple[int, int, int]:
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise OtaError("水杯沒有回應（逾時）")
            try:
                code, status, value = await asyncio.wait_for(self.q.get(), left)
            except asyncio.TimeoutError:
                raise OtaError("水杯沒有回應（逾時）")
            if code in codes:
                return code, status, value


async def send_image(client, data: bytes, window: int = WINDOW,
                     on_progress: Optional[Progress] = None, log: Log = print) -> float:
    """BEGIN → 傳資料（流量控制、續傳）→ END。回傳花了幾秒"""
    s = _Session()
    await client.start_notify(OTA_CTRL_UUID, s.on_notify)
    size = len(data)
    begin = bytes([CMD_BEGIN]) + struct.pack("<I", size) + hashlib.sha256(data).digest()
    await client.write_gatt_char(OTA_CTRL_UUID, begin, response=True)
    _, status, value = await s.wait_for({RSP_BEGIN}, 15)
    if status != 0:
        extra = f"（最大 {value} bytes）" if status == 2 else f"（電量 {value}%）" if status == 3 else ""
        raise OtaError(f"水杯拒絕更新：{STATUS_TEXT.get(status, status)}{extra}")

    mtu = getattr(client, "mtu_size", 23) or 23
    chunk = max(20, min(CHUNK_MAX, mtu - 3 - CHUNK_HDR))
    log(f"[藍牙] 開始傳送：{size} bytes，每筆 {chunk} bytes（MTU {mtu}）")
    t0 = time.monotonic()
    offset = acked = 0
    last_report = 0.0

    def handle(code, status, value):
        nonlocal offset, acked
        if code == EVT_PROGRESS:
            acked = max(acked, value)
        elif code == EVT_DATA_ERROR:
            if status == ERR_OFFSET:
                log(f"[藍牙] 水杯要從 {value} 續傳（中間有資料沒收到）")
                offset = acked = value
            else:
                raise OtaError(f"水杯回報錯誤：{STATUS_TEXT.get(status, status)}")

    try:
        while acked < size:
            while not s.q.empty():
                handle(*s.q.get_nowait())
            if offset < size and offset - acked < window:
                n = min(chunk, size - offset)
                await wait_can_send(client)
                await client.write_gatt_char(OTA_DATA_UUID, struct.pack("<I", offset) + data[offset:offset + n],
                                             response=False)
                offset += n
            else:
                # 送太前面了（或送完了）：等水杯回報進度；太久沒進度就從最後確認的位置重送
                try:
                    handle(*await asyncio.wait_for(s.q.get(), 10))
                except asyncio.TimeoutError:
                    log(f"[藍牙] 10 秒沒有進度，從 {acked} 重送")
                    offset = acked
            now = time.monotonic()
            if on_progress and (now - last_report > 0.25 or acked >= size):
                last_report = now
                on_progress(acked, size, acked / max(now - t0, 0.001) / 1024)
    except BaseException:
        # 中途出錯或被取消：告訴水杯取消（舊韌體本來就不受影響，只是讓它馬上恢復休眠等正常狀態）
        try:
            await client.write_gatt_char(OTA_CTRL_UUID, bytes([CMD_ABORT]), response=True)
        except Exception:
            pass
        raise

    await client.write_gatt_char(OTA_CTRL_UUID, bytes([CMD_END]), response=True)
    _, status, value = await s.wait_for({RSP_END}, 30)
    if status != 0:
        raise OtaError(f"水杯驗證失敗：{STATUS_TEXT.get(status, status)}（舊韌體不受影響）")
    return time.monotonic() - t0


async def update(data: bytes, *, name: Optional[str] = None, address: Optional[str] = None,
                 confirm: Optional[Confirm] = None, on_progress: Optional[Progress] = None,
                 log: Log = print, verify: bool = True, window: int = WINDOW) -> tuple[str, float]:
    """完整流程。回傳 (重開機後讀到的版本（verify=False 時是空字串）, 水杯開始重開機的 time.monotonic())。
    confirm 回傳 False 就取消（丟 OtaError("已取消")）"""
    from bleak import BleakClient

    new_ver = check_image(data)
    check_ota_capable(new_ver)
    log("[藍牙] 找水杯中 …")
    dev = await find_cup(name, address)
    log(f"[藍牙] 找到 {dev.name} {dev.address}，連線中 …")
    async with BleakClient(dev, timeout=20) as client:
        if not any(svc.uuid.lower() == OTA_SVC_UUID for svc in client.services):
            raise OtaError("這個水杯的韌體不支援藍牙更新（0.7.0 以前）：要先用 USB 燒一次 0.7.0 以上")
        cur_ver, bat = await read_status(client)
        log(f"[藍牙] 水杯目前韌體 {cur_ver}，電量 {'未知（只插 USB？）' if bat == 0xFF else f'{bat}%'}")
        if confirm is not None and not confirm(cur_ver, new_ver, bat):
            raise OtaError("已取消")
        secs = await send_image(client, data, window, on_progress, log)
    rebooted_at = time.monotonic()
    log(f"[藍牙] 傳送完成（{secs:.0f} 秒，平均 {len(data) / secs / 1024:.1f} KB/s），水杯驗證通過，重新開機中 …")
    if not verify:
        return "", rebooted_at

    await asyncio.sleep(8)
    ver = ""
    for attempt in range(6):
        try:
            d2 = await find_cup(None, dev.address, timeout=10)
            async with BleakClient(d2, timeout=20) as client:
                ver, _ = await read_status(client)
            break
        except Exception as e:   # 重開機中，多試幾次
            if attempt == 5:
                raise OtaError(f"重新連線失敗（{e}）：請自己確認版本")
            await asyncio.sleep(3)
    if ver != new_ver:
        raise OtaError(f"水杯回報 {ver}，不是 {new_ver}：可能新韌體開機失敗、自動退回舊版了，看序列埠的 [OTA] 訊息")
    log(f"[藍牙] ✓ 水杯現在是 {ver}（開機 {CONFIRM_S} 秒後確認，確認前當機會自動退回舊版）")
    return ver, rebooted_at


# ============================================================================
#  命令列
# ============================================================================
def _cli_confirm(cur: str, new: str, bat: int) -> bool:
    ans = input(f"把水杯從 {cur} 更新成 {new}？傳送期間不要讓水杯離開電腦旁邊 [y/N] ")
    return ans.strip().lower() in ("y", "yes")


def _cli_progress(acked: int, size: int, rate: float):
    print(f"\r  {acked * 100 // size:3d}%  {acked // 1024:4d}/{size // 1024} KB  {rate:5.1f} KB/s",
          end="\n" if acked >= size else "", flush=True)


async def _main_async(args) -> int:
    path = find_bin(Path(args.file))
    data = path.read_bytes()
    new_ver = check_image(data)
    print(f"韌體檔：{path}（{len(data) // 1024} KB，版本 {new_ver}）")

    def log(msg: str):
        print(msg.replace("[藍牙] ", ""))
    await update(data, name=args.name, address=args.address, confirm=None if args.yes else _cli_confirm,
                 on_progress=_cli_progress, log=log, verify=not args.no_verify, window=args.window)
    return 0


def main():
    ap = argparse.ArgumentParser(description="用藍牙更新水杯韌體（0.7.0 起）")
    ap.add_argument("file", nargs="?", default=str(REPO_ROOT / "build" / BIN_NAME),
                    help=f"{BIN_NAME} 或含它的資料夾（預設 build/{BIN_NAME}）")
    ap.add_argument("--name", help="水杯名稱，例如 SmartCup-E0CE（預設找第一個 SmartCup-）")
    ap.add_argument("--address", help="水杯的藍牙位址（Linux／Windows 是 MAC，macOS 是 UUID）")
    ap.add_argument("-y", "--yes", action="store_true", help="不詢問，直接更新")
    ap.add_argument("--window", type=int, default=WINDOW, help=f"最多領先水杯回報的進度幾 bytes（預設 {WINDOW}）")
    ap.add_argument("--no-verify", action="store_true", help="傳完不重新連線確認版本")
    args = ap.parse_args()
    try:
        sys.exit(asyncio.run(_main_async(args)))
    except OtaError as e:
        print(f"\n✗ {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n已取消（水杯的舊韌體不受影響）")
        sys.exit(1)


if __name__ == "__main__":
    main()
