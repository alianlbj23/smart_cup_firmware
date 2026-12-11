#!/usr/bin/env python3
"""
智慧水杯校正工具（韌體 0.5.0 起）：用 USB（或韌體 0.8.0 起用藍牙）連水杯，量空杯、量滿杯、把校正值寫進水杯的 flash，
也可以燒錄韌體（USB 線，或韌體 0.7.0 起用藍牙，藍牙的部分在 tools/ble_ota.py）。

    python3 -m venv .venv
    .venv/bin/pip install -r tools/requirements-cup-tool.txt
    .venv/bin/python tools/cup_tool.py          # 加 --no-update-check 不檢查工具更新

需要有 Tkinter 的 Python：macOS 用 python.org 的安裝檔（Homebrew 的要另外 brew install python-tk@3.13）、
Linux 要 sudo apt install python3-tk、Windows 的官方安裝檔內建。

和水杯之間的指令見 main/tool_cmd.h（PING、CAL?、CAL SET、CAL RESET、MEASURE、LIVE），USB 和藍牙一樣。
同一個序列埠一次只能給一個程式用：VS Code 的 monitor、idf.py monitor 要先關掉。
水杯同時只能連一個藍牙裝置：用藍牙連線、更新前手機 App 要先斷開。
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import contextlib
import functools
import json
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import urllib.error
import urllib.request
import webbrowser
import zipfile
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports

import cup_updater as updater

GITHUB_REPO = updater.GITHUB_REPO
ESPRESSIF_VID = 0x303A
MEASURE_MS = 5000
KEEPALIVE_S = 20          # 水杯在最後一個指令 60 秒後恢復休眠，連著時每 20 秒 PING 一次
READY_TIMEOUT_S = 15      # 打開序列埠可能讓板子重開機，開機約 5 秒後才收指令
MIN_SPAN = 20             # 和韌體的 LEVEL_MIN_SPAN 一致
WARN_SPAN = 100           # 空杯、滿杯差距小於這個值，大概量錯了（韌體 0.9.5 起電極0 用 26 µA，正常約 160；以前約 113）
WARN_RL_DELTA = 25        # 杯底 RL 空杯→滿杯變化太小：杯子大概沒壓到保護套底部（實測壓到底約 50、沒壓到底約 10）
WARN_NOISE = 6            # 量測期間電極0 最大－最小超過這個值：杯子在動或手太近
WARN_STILL = 0.9          # 量測期間「直立靜止」的比例低於這個值：杯子沒放穩
POSES = {"upright": "直立", "tilted": "傾斜", "drinking": "飲用中", "lying": "倒下", "unknown": "未知"}
REPO_ROOT = Path(__file__).resolve().parent.parent
FROZEN = bool(getattr(sys, "frozen", False))   # PyInstaller 打包後才會自我更新
TOOL_VERSION = updater.current_version(Path(getattr(sys, "_MEIPASS", ".")) if FROZEN else None, REPO_ROOT)
UPDATE_DELAY_MS = 2000    # 開視窗後多久自動檢查工具更新
UPDATE_RETRY_MS = 5000    # 工具忙（燒錄、量測）或連線中時延後多久再問
CLEANUP_DELAY_MS = 5000   # 更新後啟動多久再刪舊版的 .old
BLE_RECONNECT_GAP_S = 2.0  # 校正的藍牙連線斷開後，等一下再讓藍牙更新連同一個水杯
NOT_CONNECTED = {"usb": "還沒連線。VS Code 的 monitor 要先關掉。",
                 "ble": "還沒連線。手機 App 要先斷開（水杯同時只能連一個裝置）。"}


SCALE_MEASURE_MS = 3000   # 電子秤校正每一點量多久
SCALE_STABLE = 3          # 電子秤校正：量測期間電極0 最大－最小超過這個值就自動重量（手碰到、水還在晃）
SCALE_TRIES = 3
WZ_PLUG_STABLE = 5        # 簡易模式插線量測：插上後讀值會慢慢爬 10 秒左右，容許差距放寬
WZ_PLUG_TRIES = 6         # 最多重量幾次（約 20 秒）
SCALE_MAX_PTS = 16        # 和韌體的 CUP_WATER_MAX_PTS 一致


def scale_table(points: list[dict]) -> tuple[list[tuple[int, int]], int]:
    """電子秤量測點 [{g, e0, full}] → 對照表 [(讀值, mL)] 和 100% 的 mL。
    讀值要一路變小、mL 要一路變大：水還沒碰到主條時讀值不會變（或雜訊讓讀值反而變大），
    這種點丟掉，那一段就當成還是空杯。超過 SCALE_MAX_PTS 點時平均挑（第一點、最後一點一定留）"""
    if not points:
        return [], 0
    pts = sorted(points, key=lambda r: r["g"])
    full = [r for r in pts if r.get("full")]
    full_g = round(full[-1]["g"] if full else pts[-1]["g"])
    table = [(round(pts[0]["e0"]), round(pts[0]["g"]))]
    for r in pts[1:]:
        e, g = round(r["e0"]), round(r["g"])
        if e < table[-1][0] and g > table[-1][1]:
            table.append((e, g))
    if len(table) > SCALE_MAX_PTS:
        idx = sorted({round(i * (len(table) - 1) / (SCALE_MAX_PTS - 1)) for i in range(SCALE_MAX_PTS)})
        table = [table[i] for i in idx]
    return table, full_g


def scale_table_problem(table: list[tuple[int, int]], full_g: int) -> str | None:
    """寫進水杯前檢查（和韌體 cup_water_points_valid 一樣），有問題回傳原因"""
    if len(table) < 2:
        return "有效的點太少：至少要空杯加上 1 個讀值有變小的點"
    if table[0][0] - table[-1][0] < MIN_SPAN:
        return f"空杯到最後一點的讀值只差 {table[0][0] - table[-1][0]}（至少要 {MIN_SPAN}）"
    if not table[1][1] <= full_g <= table[-1][1]:
        return f"100% 的 {full_g} g 不在表的範圍內（{table[1][1]}～{table[-1][1]} g）"
    return None


def scale_line_error(points: list[dict]) -> float | None:
    """只用空杯、100% 兩點直線（舊的換算）時，各點換成 mL 的最大誤差；點不夠回傳 None"""
    pts = sorted(points, key=lambda r: r["g"])
    full = [r for r in pts if r.get("full")] or pts[-1:]
    if len(pts) < 3 or pts[0]["e0"] == full[-1]["e0"]:
        return None
    e_empty, e_full, g_full = pts[0]["e0"], full[-1]["e0"], full[-1]["g"]
    worst = 0.0
    for r in pts:
        frac = min(1.0, max(0.0, (e_empty - r["e0"]) / (e_empty - e_full)))
        worst = max(worst, abs(frac * g_full - r["g"]))
    return worst


PLUG_POLL_S = 1.0         # 插拔偏移測試：多久問一次插電狀態（PING 的 chg=）
PLUG_SETTLE_S = 2.0       # 每段開頭幾秒不算（讀值剛跳、插電狀態最多慢 1 秒）
PLUG_TAIL_S = 1.5         # 因為插拔結束的段，最後幾秒也不算（插拔後讀值先跳，插電狀態晚一點才收到）
PLUG_MIN_N = 4            # 一段至少幾筆（0.5 秒一筆）才算
PLUG_SAME_TOL = 3.0       # 空杯、滿杯的偏移差在這以內 = 差不多（固定偏移就能修）
PLUG_CHG_YES = "2"        # PING 的 chg=：0 未知、1 沒插、2 插著（有焊 D3 時 = 有沒有插線）
PLUG_CSV = Path.home() / "smart_cup_plug_test.csv"   # 插拔測試的原始讀值（一直往後加）
CAL_NEED_BLE = ("校正量測只能用藍牙連線：插著 USB 線時讀值會偏，拔線後校正值就不準。\n"
                "請先中斷連線，拔掉 USB 線，上面選「藍牙」、掃描水杯再連線。")
CAL_NEED_UNPLUG = "水杯插著 USB 線或充電頭，讀值會偏。請拔掉線、等 2 秒再量。"


def plug_segment(samples: list[tuple[float, float]], start: float, end: float | None = None) -> dict | None:
    """一段的讀值 [(時間, 電極0)]：去掉開頭 PLUG_SETTLE_S 秒（給了 end 時再去掉 end 前 PLUG_TAIL_S 秒）
    後的平均、最小、最大、筆數；筆數不夠回傳 None"""
    last = float("inf") if end is None else end - PLUG_TAIL_S
    v = [e for t, e in samples if start + PLUG_SETTLE_S <= t <= last]
    if len(v) < PLUG_MIN_N:
        return None
    return {"mean": sum(v) / len(v), "min": min(v), "max": max(v), "n": len(v)}


def plug_offsets(segs: list[dict]) -> dict[str, list[float]]:
    """依時間排的段 [{note, plug, stat}] → {水量: [插電 − 拔電, …]}。
    相鄰兩段水量一樣、一段插一段拔、兩段都有量到，才算一次插拔"""
    out: dict[str, list[float]] = {}
    for a, b in zip(segs, segs[1:]):
        if a["note"] != b["note"] or a["plug"] == b["plug"] or not a["stat"] or not b["stat"]:
            continue
        on, off = (b, a) if b["plug"] else (a, b)
        out.setdefault(a["note"], []).append(on["stat"]["mean"] - off["stat"]["mean"])
    return out


def plug_summary(offsets: dict[str, list[float]], span: float | None) -> list[str]:
    """插拔偏移的結論文字。span = 空杯 − 滿杯的讀值差（換算成 %，沒有就不換）"""
    lines = []
    avg = {}
    for note, d in offsets.items():
        avg[note] = sum(d) / len(d)
        pct = f"，約 {abs(avg[note]) * 100 / span:.0f}% 水位" if span else ""
        lines.append(f"{note}：插電讀值比拔電 {avg[note]:+.1f}（{len(d)} 次，{min(d):+.1f}～{max(d):+.1f}）{pct}")
    if len(avg) >= 2:
        diff = max(avg.values()) - min(avg.values())
        if diff <= PLUG_SAME_TOL:
            lines.append(f"→ 各水量的偏移只差 {diff:.1f}：差不多固定，韌體插拔時自動扣掉就好")
        else:
            lines.append(f"→ 各水量的偏移差了 {diff:.1f}：跟水量有關，要按比例修正")
    elif avg:
        lines.append("→ 再換另一個水量（例如滿杯）插拔幾次，才知道偏移是不是固定的")
    return lines


def parse_kv(line: str) -> dict[str, str]:
    """「@MEAS n=50 e0=480.2 …」→ {"n": "50", "e0": "480.2", …}"""
    return dict(tok.split("=", 1) for tok in line.split()[1:] if "=" in tok)


def ssl_context():
    """python.org 的 macOS Python 預設沒有根憑證，有 certifi 就用它"""
    import ssl
    try:
        import certifi
        return ssl.create_default_context(cafile=certifi.where())
    except ImportError:
        return ssl.create_default_context()


def list_ports() -> list[tuple[str, str]]:
    """回傳 [(裝置, 說明)]，Espressif 的板子排前面；macOS 只列 /dev/cu.*（tty.* 打開時可能卡住）"""
    items = []
    for p in serial.tools.list_ports.comports():
        if sys.platform == "darwin" and p.device.startswith("/dev/tty."):
            continue
        is_esp = p.vid == ESPRESSIF_VID
        desc = ("★ 水杯（ESP32） " if is_esp else "") + (p.description or "")
        items.append((not is_esp, p.device, desc))
    items.sort()
    return [(dev, desc) for _, dev, desc in items]


class CupError(Exception):
    pass


# ============================================================================
#  和水杯連線（USB 序列埠、藍牙共用：@ 回覆佇列、request()、wait_ready()）
# ============================================================================
class _LinkBase:
    """收到的每一行：@LIVE 交給 on_live，其他 @ 回覆給 request() 等待，一般文字交給 on_text。
    子類別要實作 send()、close()，斷線時把 alive 設成 False"""

    KIND = ""                 # 狀態列顯示的連線方式
    LOST_MSG = "已經斷開"      # 等回覆時斷線
    LOST_HINT = "斷線了"       # 連著時斷線（視窗狀態列）
    READY_TIMEOUT_S = 5.0     # wait_ready() 最多等幾秒
    READY_PING_S = 1.0        # wait_ready() 每次 PING 等幾秒
    NOT_READY_MSG = "等不到水杯回應"

    def __init__(self, on_live, on_text):
        self.on_live = on_live
        self.on_text = on_text
        self.replies: queue.Queue[str] = queue.Queue()
        self.req_lock = threading.Lock()
        self.alive = True

    def _handle_line(self, line: str):
        line = line.strip()
        if not line:
            return
        at = line.find("@")
        if at >= 0 and line[at + 1:at + 2].isupper():
            msg = line[at:]
            if msg.startswith("@LIVE"):
                self.on_live(parse_kv(msg))
            else:
                self.replies.put(msg)
            return
        self.on_text(line)

    def send(self, cmd: str):
        raise NotImplementedError

    def close(self):
        raise NotImplementedError

    def request(self, cmd: str, tag: str, timeout: float = 5.0) -> dict[str, str]:
        """送一行指令，等回覆的 tag（例如 @CAL）；收到 @ERR 或逾時丟 CupError"""
        with self.req_lock:
            while not self.replies.empty():
                self.replies.get_nowait()
            self.send(cmd)
            end = time.time() + timeout
            while time.time() < end:
                try:
                    msg = self.replies.get(timeout=0.1)
                except queue.Empty:
                    if not self.alive:
                        raise CupError(self.LOST_MSG)
                    continue
                if msg.startswith("@ERR"):
                    raise CupError(msg[4:].strip())
                if msg.startswith(tag):
                    return parse_kv(msg)
            raise CupError(f"水杯沒有回應「{cmd}」（等了 {timeout:.0f} 秒）")

    def wait_ready(self, timeout: float | None = None) -> dict[str, str]:
        """一直送 PING，直到收到 @PONG"""
        end = time.time() + (self.READY_TIMEOUT_S if timeout is None else timeout)
        while time.time() < end:
            try:
                return self.request("PING", "@PONG", timeout=self.READY_PING_S)
            except CupError:
                if not self.alive:
                    raise
        raise CupError(self.NOT_READY_MSG)


class CupLink(_LinkBase):
    """USB 序列埠：背景執行緒一直讀序列埠，一行一行交給 _handle_line()"""

    KIND = "USB"
    LOST_MSG = "序列埠已經斷開"
    LOST_HINT = "序列埠斷開了（拔線或板子重開？）"
    READY_TIMEOUT_S = READY_TIMEOUT_S   # 打開序列埠可能讓板子重開機：每秒送一次 PING
    READY_PING_S = 1.0
    NOT_READY_MSG = "等不到水杯回應。韌體是 0.5.0 以上嗎？VS Code 的 monitor 有關掉嗎？"

    def __init__(self, port: str, on_live, on_text):
        super().__init__(on_live, on_text)
        self.port = port
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.1
        self.ser.dtr = False   # 不拉 DTR／RTS，盡量不讓板子重開機（USB Serial/JTAG 還是可能重開）
        self.ser.rts = False
        self.ser.open()
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.ser.read(4096)
            except (serial.SerialException, OSError) as e:
                if self.alive:
                    self.on_text(f"[工具] 序列埠讀取失敗：{e}")
                    self.alive = False
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle_line(raw.decode("utf-8", "replace"))

    def send(self, cmd: str):
        self.ser.write((cmd + "\n").encode())
        self.ser.flush()

    def close(self):
        self.alive = False
        with contextlib.suppress(Exception):
            self.send("LIVE 0")
        with contextlib.suppress(Exception):
            self.ser.close()


# 藍牙校正（韌體 0.8.0 起）：一個 characteristic，Write（要回應）送一行指令，Notify 回一行 @ 回覆，內容和 USB 一樣
TOOL_SVC_UUID = "3c8b0020-efc1-4061-946c-e5916790df93"
TOOL_CHR_UUID = "3c8b0021-efc1-4061-946c-e5916790df93"
BLE_CMD_MAX = 63              # 一次寫入最多幾 bytes（韌體的緩衝區）
BLE_CONNECT_TIMEOUT_S = 20


class BleCupLink(_LinkBase):
    """藍牙：整個連線期間用一個專屬執行緒跑 asyncio event loop（bleak 的 connect／notify／write／disconnect
    要在同一個 loop）。公開的方法都可以從其他執行緒呼叫、會等到做完（都有逾時，不會卡住視窗）。
    連藍牙不會讓水杯重開機，PING 有回就可以用"""

    KIND = "藍牙"
    LOST_MSG = "藍牙已經斷開"
    LOST_HINT = "藍牙斷線了（水杯離太遠、沒電，或被別的裝置連走？）"
    READY_TIMEOUT_S = 6.0
    READY_PING_S = 2.0
    NOT_READY_MSG = "藍牙連上了，但水杯沒有回應 PING（韌體是 0.8.0 以上嗎？）"
    WRITE_TIMEOUT_S = 5.0
    CLOSE_TIMEOUT_S = 6.0     # close() 最多等這麼久（送 LIVE 0 + 斷線）

    def __init__(self, address: str, on_live, on_text, connect_timeout: float = BLE_CONNECT_TIMEOUT_S):
        super().__init__(on_live, on_text)
        self.address = address
        self.client = None
        self._closed = False
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self._run_loop, daemon=True, name="ble-cup-link")
        self.thread.start()
        try:
            self._call(self._connect(connect_timeout), connect_timeout + 10, "連線逾時")
        except BaseException:
            self.close()
            raise

    def _run_loop(self):
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_forever()
        finally:
            with contextlib.suppress(Exception):
                for task in asyncio.all_tasks(self.loop):
                    task.cancel()
                self.loop.run_until_complete(asyncio.sleep(0))
            self.loop.close()

    def _call(self, coro, timeout: float, what: str):
        """在藍牙執行緒跑 coro，等它做完（逾時就取消、丟 CupError）"""
        if self._closed or not self.loop.is_running() and not self.thread.is_alive():
            coro.close()
            raise CupError(self.LOST_MSG)
        fut = asyncio.run_coroutine_threadsafe(coro, self.loop)
        try:
            return fut.result(timeout)
        except concurrent.futures.TimeoutError:
            fut.cancel()
            raise CupError(f"藍牙{what}（{timeout:.0f} 秒）")

    async def _connect(self, timeout: float):
        from bleak import BleakClient
        self.client = BleakClient(self.address, disconnected_callback=self._on_disconnect, timeout=timeout)
        try:
            await self.client.connect()
        except CupError:
            raise
        except Exception as e:   # bleak 的 BleakDeviceNotFoundError、BleakError、逾時等
            raise CupError(f"藍牙連不上水杯（{e or type(e).__name__}）：水杯有開機、在旁邊嗎？"
                           "手機 App 連著的話要先斷開（水杯同時只能連一個裝置）")
        if not any(svc.uuid.lower() == TOOL_SVC_UUID for svc in self.client.services):
            raise CupError("這個水杯的韌體不支援藍牙校正（要 0.8.0 以上）：先用藍牙或 USB 更新韌體")
        try:
            await self.client.start_notify(TOOL_CHR_UUID, self._on_notify)
        except Exception as e:
            raise CupError(f"藍牙訂閱水杯回覆失敗：{e}")

    def _on_disconnect(self, _client):
        self.alive = False

    def _on_notify(self, _char, data: bytearray):
        """一個 Notify 是一行 @ 回覆（沒有換行）；保險起見也照換行拆開"""
        for line in bytes(data).decode("utf-8", "replace").splitlines():
            self._handle_line(line)

    def send(self, cmd: str):
        data = cmd.encode()
        if len(data) > BLE_CMD_MAX:
            raise CupError(f"指令太長（最多 {BLE_CMD_MAX} bytes）：{cmd}")
        if not self.alive or self.client is None:
            raise CupError(self.LOST_MSG)
        try:
            self._call(self.client.write_gatt_char(TOOL_CHR_UUID, data, response=True),
                       self.WRITE_TIMEOUT_S, "送指令逾時")
        except CupError:
            raise
        except Exception as e:   # bleak 的錯誤（斷線中等）
            raise CupError(f"藍牙送指令失敗：{e}")

    async def _shutdown(self):
        client = self.client
        if client is None or not client.is_connected:
            return
        with contextlib.suppress(Exception):   # 斷線時水杯也會停 LIVE，送不出去沒關係
            await asyncio.wait_for(client.write_gatt_char(TOOL_CHR_UUID, b"LIVE 0", response=True), 1.5)
        with contextlib.suppress(Exception):
            await asyncio.wait_for(client.disconnect(), self.CLOSE_TIMEOUT_S - 2)

    def close(self):
        """停 LIVE、斷線、結束藍牙執行緒。可以重複呼叫；最多等 CLOSE_TIMEOUT_S 秒左右"""
        if self._closed:
            return
        self.alive = False
        with contextlib.suppress(Exception):
            self._call(self._shutdown(), self.CLOSE_TIMEOUT_S, "斷線逾時")
        self._closed = True
        with contextlib.suppress(RuntimeError):   # loop 已經關了
            self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(2)


# ============================================================================
#  韌體檔案
# ============================================================================
def flash_args_files(text: str) -> list[str]:
    """flash_args 裡「位址 檔案」行的檔名（依出現順序）"""
    files = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0].startswith("0x"):
            files.append(parts[1])
    return files


def read_flash_args(folder: Path) -> list[str]:
    """把 flash_args（--flash-mode … 和「位址 檔案」）轉成 esptool 參數，檔案改成絕對路徑"""
    text = (folder / "flash_args").read_text()
    args: list[str] = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0].startswith("0x"):
            path = folder / parts[1]
            if not path.exists():
                raise CupError(f"找不到 {path}")
            args += [parts[0], str(path)]
        else:
            args += parts
    return args


# 燒錄說明檔：Release 的檔名不能有中文（GitHub 會改成 default.txt），內容還是中文。舊的 Actions zip 是 燒錄說明.txt
FLASH_NOTE = "FLASHING.txt"
_OLD_FLASH_NOTE = "燒錄說明.txt"
# Release 要下載哪些燒錄檔由 flash_args 決定（0.7.0 起多了 ota_data_initial.bin，程式從 0x10000 搬到 0x20000），
# 新舊版 Release 都能燒。FLASHING.txt 有就順便下載（只用來顯示版號）
RELEASE_FLASH_ARGS = "flash_args"


def firmware_version(folder: Path) -> str:
    for name in (FLASH_NOTE, _OLD_FLASH_NOTE):
        note = folder / name
        if note.exists():
            first = note.read_text(encoding="utf-8").splitlines()[0]
            return first.split("（")[0].replace("韌體", "").strip()
    return "本機建置"


def download_latest_release(dest: Path, log) -> Path:
    """從 GitHub Release（改版號推上 main 時 Actions 自動建立）下載最新版的燒錄檔"""
    ctx = ssl_context()
    api = f"https://api.github.com/repos/{GITHUB_REPO}/releases/latest"
    req = urllib.request.Request(api, headers={"Accept": "application/vnd.github+json", "User-Agent": "cup-tool"})
    try:
        with urllib.request.urlopen(req, context=ctx, timeout=20) as r:
            rel = json.load(r)
    except urllib.error.HTTPError as e:
        if e.code == 404:
            raise CupError("GitHub 上還沒有 Release（改 main/ble_gatt_svr.h 的版號推上 main，Actions 才會建立）")
        raise CupError(f"讀取 GitHub Release 失敗：{e}")
    except OSError as e:
        raise CupError(f"連不上 GitHub：{e}")
    assets = {a["name"]: a["browser_download_url"] for a in rel.get("assets", [])}
    tag = rel.get("tag_name")
    if RELEASE_FLASH_ARGS not in assets:
        raise CupError(f"Release {tag} 缺少檔案：{RELEASE_FLASH_ARGS}")
    log(f"[韌體] 下載 GitHub Release {tag} …")
    _download_asset(assets, RELEASE_FLASH_ARGS, dest, ctx)
    try:
        files = flash_args_files((dest / RELEASE_FLASH_ARGS).read_text(encoding="utf-8"))
    except UnicodeDecodeError:
        raise CupError(f"Release {tag} 的 {RELEASE_FLASH_ARGS} 不是文字檔")
    if not files:
        raise CupError(f"Release {tag} 的 {RELEASE_FLASH_ARGS} 裡沒有要燒的檔案")
    # 只接受和 flash_args 同一層的檔名（CI 的 sed 已經把路徑去掉），不能寫到下載資料夾外面
    bad = [f for f in files if "/" in f or "\\" in f or f in (".", "..", RELEASE_FLASH_ARGS)]
    if bad:
        raise CupError(f"Release {tag} 的 {RELEASE_FLASH_ARGS} 裡有不合法的檔名：{', '.join(bad)}")
    missing = [f for f in files if f not in assets]
    if missing:
        raise CupError(f"Release {tag} 缺少 {RELEASE_FLASH_ARGS} 要燒的檔案：{', '.join(missing)}")
    for name in dict.fromkeys(files):
        _download_asset(assets, name, dest, ctx)
    if FLASH_NOTE in assets:
        _download_asset(assets, FLASH_NOTE, dest, ctx)
    return dest


def _download_asset(assets: dict[str, str], name: str, dest: Path, ctx) -> None:
    req = urllib.request.Request(assets[name], headers={"User-Agent": "cup-tool"})
    try:
        with urllib.request.urlopen(req, context=ctx, timeout=60) as r:
            (dest / name).write_bytes(r.read())
    except OSError as e:
        raise CupError(f"下載 {name} 失敗：{e}")


def prepare_folder(path: Path, tmp: Path) -> Path:
    """使用者選的 zip（Actions 的 Artifacts）或資料夾 → 有 flash_args 的資料夾"""
    if path.is_file() and path.suffix.lower() == ".zip":
        with zipfile.ZipFile(path) as z:
            z.extractall(tmp)
        path = tmp
    if (path / "flash_args").exists():
        return path
    for sub in path.rglob("flash_args"):
        return sub.parent
    raise CupError(f"{path} 裡面找不到 flash_args")


class _QueueWriter:
    """把 esptool 印的東西逐行丟給 log"""

    def __init__(self, log):
        self.log = log
        self.buf = ""

    def write(self, s):
        self.buf += s.replace("\r", "\n")
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            if line.strip():
                self.log(line)
        return len(s)

    def flush(self):
        pass


def run_esptool(port: str, folder: Path, log):
    import esptool
    argv = ["--chip", "esp32c6", "-p", port, "-b", "460800",
            "--before", "default-reset", "--after", "hard-reset", "write-flash", *read_flash_args(folder)]
    log("[韌體] esptool " + " ".join(argv))
    w = _QueueWriter(log)
    with contextlib.redirect_stdout(w), contextlib.redirect_stderr(w):
        try:
            esptool.main(argv)
        except SystemExit as e:
            if e.code not in (0, None):
                raise CupError(f"esptool 結束代碼 {e.code}")
        except Exception as e:   # esptool 的 FatalError 等
            raise CupError(f"燒錄失敗：{e}")


# ============================================================================
#  視窗
# ============================================================================
class App:
    def __init__(self, root: tk.Tk, auto_update_check: bool = True):
        self.root = root
        root.title(f"智慧水杯 校正工具 {TOOL_VERSION}")
        self.opener = functools.partial(urllib.request.urlopen, context=ssl_context())
        root.minsize(700, 560)
        self.link: _LinkBase | None = None
        self.link_closer: threading.Thread | None = None   # 背景關藍牙連線的執行緒
        self.ui_q: queue.Queue = queue.Queue()
        self.busy = False
        self.closing = False          # 視窗關掉後，佇列裡剩下的介面更新都不做
        self.checking_update = False  # 同時只查一次，避免跳兩個更新對話框
        self.empty: dict | None = None
        self.full: dict | None = None
        self.device_cal: tuple[int, int] | None = None
        self.device_pts = 0           # 水杯目前電子秤對照表有幾點（0 = 沒有；-1 = 韌體不支援）
        self.scale_pts: list[dict] = []   # 電子秤校正量到的點 {g, e0, e0min, e0max, e1, full}
        self.default_cal: tuple[int, int] | None = None
        self.last_ping = 0.0
        # 插拔偏移測試：plug_on = 正在記錄；plug_state = 目前插電（None = 還不知道）；
        # plug_cur = 正在量的這段 {note, plug, start, samples}；plug_segs = 量完的段 {note, plug, stat}
        self.plug_on = False
        self.plug_state: bool | None = None
        self.plug_cur: dict | None = None
        self.plug_segs: list[dict] = []
        self._build()
        self.refresh_ports()
        root.after(50, self._pump)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        if FROZEN:   # Windows 舊版的行程剛結束時 .old 可能還鎖著，等一下再刪
            root.after(CLEANUP_DELAY_MS, self._cleanup_old_version)
        if auto_update_check:
            root.after(UPDATE_DELAY_MS, lambda: self.check_update(auto=True))

    # ---------------- 介面 ----------------
    def _build(self):
        pad = {"padx": 8, "pady": 4}
        # 上方：切換簡易／進階模式。簡易模式 = 一步一步的電子秤校正（給不熟電子的人）；進階 = 原本全部的功能
        bar = ttk.Frame(self.root)
        bar.pack(fill="x", padx=8, pady=(6, 0))
        ttk.Style().configure("Big.TButton", font=("TkDefaultFont", 13, "bold"), padding=(14, 6))
        self.pct_var = tk.StringVar(value="--")   # 即時水位：簡易、進階兩邊都顯示
        self.adv_mode = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="進階模式（開發人員用）", variable=self.adv_mode,
                        command=self._on_adv_mode).pack(side="right")
        self.simple = ttk.Frame(self.root)
        self.adv = ttk.Frame(self.root)
        self._build_simple(self.simple)
        self.simple.pack(fill="both", expand=True)
        top = ttk.LabelFrame(self.adv, text="1. 連線")
        top.pack(fill="x", **pad)
        # 連線方式：USB 線（序列埠）或藍牙（韌體 0.8.0 起）。下面選的藍牙水杯「3. 燒錄韌體」的藍牙也會用
        conn_row = ttk.Frame(top)
        conn_row.pack(fill="x", padx=6, pady=(6, 2))
        ttk.Label(conn_row, text="連線方式：").pack(side="left")
        self.conn_mode = tk.StringVar(value="usb")
        self.conn_radios = [
            ttk.Radiobutton(conn_row, text="USB 線", variable=self.conn_mode, value="usb", command=self._on_conn_mode),
            ttk.Radiobutton(conn_row, text="藍牙（水杯韌體 0.8.0 起，不用接線）", variable=self.conn_mode, value="ble",
                            command=self._on_conn_mode),
        ]
        for r in self.conn_radios:
            r.pack(side="left", padx=4)
        self.update_btn = ttk.Button(conn_row, text="檢查工具更新", command=lambda: self.check_update(auto=False))
        self.update_btn.pack(side="right", padx=4)
        port_row = ttk.Frame(top)
        port_row.pack(fill="x", padx=6, pady=2)
        ttk.Label(port_row, text="序列埠：").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(port_row, textvariable=self.port_var, width=48, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(port_row, text="重新整理", command=self.refresh_ports).pack(side="left", padx=4)
        cup_row = ttk.Frame(top)
        cup_row.pack(fill="x", padx=6, pady=2)
        ttk.Label(cup_row, text="藍牙水杯：").pack(side="left")
        self.cup_var = tk.StringVar()
        self.cup_map: dict[str, str] = {}
        self.cup_box = ttk.Combobox(cup_row, textvariable=self.cup_var, width=36, state="readonly")
        self.cup_box.pack(side="left", padx=4)
        self.cup_box.bind("<<ComboboxSelected>>", lambda _e: self._update_buttons())
        self.scan_btn = ttk.Button(cup_row, text="掃描水杯", command=self.scan_cups)
        self.scan_btn.pack(side="left", padx=4)
        self.scan_var = tk.StringVar(value="手機 App 要先斷開，水杯連著別的裝置時找不到")
        ttk.Label(cup_row, textvariable=self.scan_var, foreground="#555").pack(side="left", padx=4)
        status_row = ttk.Frame(top)
        status_row.pack(fill="x", padx=6, pady=(2, 6))
        self.conn_btn = ttk.Button(status_row, text="連線", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=(0, 6))
        self.status_var = tk.StringVar(value=NOT_CONNECTED["usb"])
        ttk.Label(status_row, textvariable=self.status_var).pack(side="left")

        live = ttk.LabelFrame(self.adv, text="即時讀值")
        live.pack(fill="x", **pad)
        self.live_var = tk.StringVar(value="")
        ttk.Label(live, textvariable=self.pct_var, font=("TkDefaultFont", 32, "bold"), width=7, anchor="e").grid(
            row=0, column=0, rowspan=2, padx=10)
        ttk.Label(live, textvariable=self.live_var).grid(row=0, column=1, sticky="w")
        ttk.Label(live, text="水位用水杯目前的校正值換算；校正時看電極0 的數字").grid(row=1, column=1, sticky="w")

        calf = ttk.LabelFrame(self.adv, text="2. 校正")
        calf.pack(fill="x", **pad)
        self.cal_tabs = ttk.Notebook(calf)
        self.cal_tabs.pack(fill="x", padx=4, pady=4)
        cal = ttk.Frame(self.cal_tabs)
        self.cal_tabs.add(cal, text="空杯／滿杯（兩點）")
        scale = ttk.Frame(self.cal_tabs)
        self.cal_tabs.add(scale, text="電子秤（水量，韌體 0.9.7 起，最準）")
        self._build_scale(scale)
        plug = ttk.Frame(self.cal_tabs)
        self.cal_tabs.add(plug, text="插拔偏移測試")
        self._build_plug(plug)
        tips = ("要用藍牙連線、拔掉 USB 線／充電頭（插著線讀值會偏）。杯子擦乾、壓到保護套底部、直立放在桌上，手離開再按。\n"
                "滿杯 = 水面和主條銅箔的頂端切齊（倒更滿讀值會偏）。")
        ttk.Label(cal, text=tips, foreground="#555", wraplength=720, justify="left").grid(
            row=0, column=0, columnspan=4, sticky="w", padx=6, pady=4)
        self.empty_btn = ttk.Button(cal, text="量空杯（5 秒）", command=lambda: self.measure("empty"))
        self.empty_btn.grid(row=1, column=0, padx=6, pady=4, sticky="w")
        self.empty_var = tk.StringVar(value="—")
        ttk.Label(cal, textvariable=self.empty_var).grid(row=1, column=1, columnspan=3, sticky="w")
        self.full_btn = ttk.Button(cal, text="量滿杯（5 秒）", command=lambda: self.measure("full"))
        self.full_btn.grid(row=2, column=0, padx=6, pady=4, sticky="w")
        self.full_var = tk.StringVar(value="—")
        ttk.Label(cal, textvariable=self.full_var).grid(row=2, column=1, columnspan=3, sticky="w")

        row3 = ttk.Frame(cal)
        row3.grid(row=3, column=0, columnspan=4, sticky="w", padx=6, pady=6)
        ttk.Label(row3, text="要寫入的校正值：空杯").pack(side="left")
        self.new_empty = tk.StringVar()
        ttk.Entry(row3, textvariable=self.new_empty, width=6).pack(side="left", padx=4)
        ttk.Label(row3, text="滿杯").pack(side="left")
        self.new_full = tk.StringVar()
        ttk.Entry(row3, textvariable=self.new_full, width=6).pack(side="left", padx=4)
        for v in (self.new_empty, self.new_full):   # 手動改數字時也重新檢查
            v.trace_add("write", lambda *_: self._check())
        self.write_btn = ttk.Button(row3, text="寫入水杯", command=self.write_cal)
        self.write_btn.pack(side="left", padx=8)
        self.reset_btn = ttk.Button(row3, text="恢復程式預設值", command=self.reset_cal)
        self.reset_btn.pack(side="left", padx=4)
        self.check_var = tk.StringVar(value="")
        ttk.Label(cal, textvariable=self.check_var, foreground="#b35c00", wraplength=700, justify="left").grid(
            row=4, column=0, columnspan=4, sticky="w", padx=6, pady=(0, 6))

        self._build_fw_and_log(pad)

    def _build_simple(self, f: ttk.Frame):
        """簡易模式：一步一步的電子秤校正，大字、一次一個動作"""
        big = ("TkDefaultFont", 22, "bold")
        mid = ("TkDefaultFont", 15)
        self.wz_step = tk.StringVar()
        self.wz_title = tk.StringVar()
        self.wz_text = tk.StringVar()
        self.wz_msg = tk.StringVar()
        self.wz_info = tk.StringVar()
        self.wz_g = tk.StringVar()
        ttk.Label(f, textvariable=self.wz_step, foreground="#888").pack(anchor="w", padx=20, pady=(14, 0))
        ttk.Label(f, textvariable=self.wz_title, font=big).pack(anchor="w", padx=20, pady=(2, 8))
        ttk.Label(f, textvariable=self.wz_text, font=mid, wraplength=660, justify="left").pack(
            anchor="w", padx=20)
        self.wz_input = ttk.Frame(f)
        ttk.Label(self.wz_input, text="電子秤上的數字：", font=mid).pack(side="left")
        self.wz_entry = ttk.Entry(self.wz_input, textvariable=self.wz_g, font=big, width=6, justify="center")
        self.wz_entry.pack(side="left", padx=6)
        self.wz_entry.bind("<Return>", lambda _e: self.wz_record(False))
        ttk.Label(self.wz_input, text="克", font=mid).pack(side="left")
        self.wz_btns = ttk.Frame(f)
        self.wz_msg_label = ttk.Label(f, textvariable=self.wz_msg, font=mid, wraplength=660, justify="left")
        ttk.Label(f, textvariable=self.wz_info, foreground="#666", wraplength=660, justify="left").pack(
            side="bottom", anchor="w", padx=20, pady=(0, 6))
        water = ttk.Frame(f)
        water.pack(side="bottom", anchor="w", padx=20, pady=4)
        ttk.Label(water, text="水杯現在的水位：", font=mid).pack(side="left")
        ttk.Label(water, textvariable=self.pct_var, font=big).pack(side="left")
        self.wz_btn_list: list[ttk.Button] = []
        self.wz_pts: list[dict] = []
        self.wz_full_g = 0
        self.wz_ep = 0.0   # 插著線量的空杯
        self.wz_go("connect")

    def _build_scale(self, f: ttk.Frame):
        tips = ("要用藍牙連線、拔掉 USB 線／充電頭（插著線讀值會偏）。整個水杯放秤上，空杯時秤歸零，克數填 0 量第一點。之後每次倒約 25 g，手放開，填秤上的克數按「量這一點」。\n"
                "最後倒到水面切齊主條銅箔頂端，勾「這點 = 100%」再量。量完按「寫入水杯」，再把 App 的杯子容量改成 100% 的克數。")
        ttk.Label(f, text=tips, foreground="#555", wraplength=720, justify="left").grid(
            row=0, column=0, columnspan=3, sticky="w", padx=6, pady=4)
        row = ttk.Frame(f)
        row.grid(row=1, column=0, columnspan=3, sticky="w", padx=6, pady=2)
        ttk.Label(row, text="秤上的克數").pack(side="left")
        self.scale_g = tk.StringVar(value="0")
        ttk.Entry(row, textvariable=self.scale_g, width=7).pack(side="left", padx=4)
        self.scale_full = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="這點 = 100%（切齊銅箔頂端）", variable=self.scale_full).pack(side="left", padx=6)
        self.scale_btn = ttk.Button(row, text="量這一點（3 秒）", command=self.scale_measure)
        self.scale_btn.pack(side="left", padx=6)

        cols = ("g", "e0", "rng", "full")
        self.scale_tree = ttk.Treeview(f, columns=cols, show="headings", height=5, selectmode="browse")
        for c, text, w in (("g", "克數（mL）", 90), ("e0", "電極0", 80), ("rng", "量測範圍", 100), ("full", "", 60)):
            self.scale_tree.heading(c, text=text)
            self.scale_tree.column(c, width=w, anchor="center")
        self.scale_tree.grid(row=2, column=0, rowspan=3, sticky="w", padx=6, pady=4)
        self.scale_del_btn = ttk.Button(f, text="刪掉選取的點", command=self.scale_delete)
        self.scale_del_btn.grid(row=2, column=1, sticky="nw", padx=4, pady=4)
        self.scale_clear_btn = ttk.Button(f, text="全部重來", command=self.scale_restart)
        self.scale_clear_btn.grid(row=3, column=1, sticky="nw", padx=4)
        self.scale_info = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.scale_info, wraplength=360, justify="left").grid(
            row=2, column=2, rowspan=3, sticky="nw", padx=6, pady=4)

        row2 = ttk.Frame(f)
        row2.grid(row=5, column=0, columnspan=3, sticky="w", padx=6, pady=6)
        self.scale_write_btn = ttk.Button(row2, text="寫入水杯（水量對照表）", command=self.scale_write)
        self.scale_write_btn.pack(side="left")
        self.scale_erase_btn = ttk.Button(row2, text="清掉水杯的對照表", command=self.scale_erase)
        self.scale_erase_btn.pack(side="left", padx=8)
        self.scale_dev = tk.StringVar(value="水杯目前：—")
        ttk.Label(row2, textvariable=self.scale_dev).pack(side="left", padx=8)
        self._scale_refresh()

    def _build_plug(self, f: ttk.Frame):
        tips = ("插上 USB 線／充電頭後讀值會跳（接地不一樣）。這頁量跳多少：要用「藍牙」連線（USB 連線拔線會斷）。\n"
                "杯子放好、手離開，按「開始記錄」，然後插、拔線，每個狀態放 10 秒以上。空杯插拔 2 次，倒到滿杯再插拔 2 次。")
        ttk.Label(f, text=tips, foreground="#555", wraplength=720, justify="left").grid(
            row=0, column=0, columnspan=3, sticky="w", padx=6, pady=4)
        row = ttk.Frame(f)
        row.grid(row=1, column=0, columnspan=3, sticky="w", padx=6, pady=2)
        ttk.Label(row, text="現在水量").pack(side="left")
        self.plug_note = tk.StringVar(value="空杯")
        note_box = ttk.Combobox(row, textvariable=self.plug_note, width=8, values=("空杯", "半杯", "滿杯"))
        note_box.pack(side="left", padx=4)
        note_box.bind("<<ComboboxSelected>>", lambda _e: self._plug_note_changed())
        note_box.bind("<Return>", lambda _e: self._plug_note_changed())
        self.plug_btn = ttk.Button(row, text="開始記錄", command=self.plug_toggle)
        self.plug_btn.pack(side="left", padx=6)
        self.plug_clear_btn = ttk.Button(row, text="清除", command=self.plug_clear)
        self.plug_clear_btn.pack(side="left", padx=4)
        self.plug_now = tk.StringVar(value="還沒開始")
        ttk.Label(row, textvariable=self.plug_now).pack(side="left", padx=8)

        cols = ("note", "plug", "e0", "rng", "e1", "n", "jump")
        self.plug_tree = ttk.Treeview(f, columns=cols, show="headings", height=5, selectmode="none")
        for c, text, w in (("note", "水量", 50), ("plug", "狀態", 50), ("e0", "電極0 平均", 80),
                           ("rng", "範圍", 75), ("e1", "電極1 平均", 80), ("n", "筆數", 45),
                           ("jump", "和前一段差（0／1）", 130)):
            self.plug_tree.heading(c, text=text)
            self.plug_tree.column(c, width=w, anchor="center")
        self.plug_tree.grid(row=2, column=0, sticky="w", padx=6, pady=4)
        self.plug_info = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.plug_info, wraplength=250, justify="left").grid(
            row=2, column=1, sticky="nw", padx=6, pady=4)

    def _build_fw_and_log(self, pad: dict):
        fw = ttk.LabelFrame(self.adv, text="3. 燒錄韌體（會保留 flash 裡的校正值和未確認的喝水事件）")
        fw.pack(fill="x", **pad)
        # 燒錄方式：USB 線（上面「1. 連線」選的序列埠）或藍牙（上面選的藍牙水杯，韌體 0.7.0 起，不用接線）
        mode_row = ttk.Frame(fw)
        mode_row.pack(fill="x", padx=6, pady=(6, 2))
        ttk.Label(mode_row, text="燒錄方式：").pack(side="left")
        self.fw_mode = tk.StringVar(value="usb")
        ttk.Radiobutton(mode_row, text="USB 線（用上面選的序列埠）", variable=self.fw_mode, value="usb",
                        command=self._on_mode).pack(side="left", padx=4)
        ttk.Radiobutton(mode_row, text="藍牙（用上面選的藍牙水杯，水杯韌體 0.7.0 起）", variable=self.fw_mode,
                        value="ble", command=self._on_mode).pack(side="left", padx=4)
        src_row = ttk.Frame(fw)
        src_row.pack(fill="x", padx=6, pady=4)
        self.fw_btn_release = ttk.Button(src_row, text="下載 GitHub 最新版並燒錄", command=self.flash_release)
        self.fw_btn_release.pack(side="left", padx=(0, 6))
        self.fw_btn_file = ttk.Button(src_row, text="選擇檔案燒錄（Actions 的 zip 或資料夾）…", command=self.flash_file)
        self.fw_btn_file.pack(side="left", padx=6)
        self.fw_btn_build = ttk.Button(src_row, text="燒錄本機 build/", command=self.flash_build)
        self.fw_btn_build.pack(side="left", padx=6)
        prog_row = ttk.Frame(fw)
        prog_row.pack(fill="x", padx=6, pady=(2, 6))
        self.ota_pct = tk.DoubleVar(value=0)
        ttk.Progressbar(prog_row, variable=self.ota_pct, maximum=100, length=320).pack(side="left")
        self.ota_status = tk.StringVar(value="")
        ttk.Label(prog_row, textvariable=self.ota_status).pack(side="left", padx=8)

        logf = ttk.LabelFrame(self.adv, text="紀錄")
        logf.pack(fill="both", expand=True, **pad)
        self.log_text = tk.Text(logf, height=7, wrap="word", state="disabled")
        sb = ttk.Scrollbar(logf, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self._update_buttons()

    def _update_buttons(self):
        connected = self.link is not None and not self.busy
        for b in (self.empty_btn, self.full_btn, self.write_btn, self.reset_btn, self.scale_btn,
                  self.scale_write_btn, self.scale_erase_btn):
            b.state(["!disabled"] if connected and not self.plug_on else ["disabled"])
        self.plug_btn.state(["!disabled"] if connected or self.plug_on else ["disabled"])
        for b in getattr(self, "wz_btn_list", []):
            b.state(["disabled"] if self.busy or self.plug_on else ["!disabled"])
        self.plug_btn.configure(text="停止記錄" if self.plug_on else "開始記錄")
        ble = self.fw_mode.get() == "ble"
        target_ok = bool(self.cup_map.get(self.cup_var.get())) if ble else bool(self.port_var.get())
        for b in (self.fw_btn_release, self.fw_btn_file, self.fw_btn_build):
            b.state(["!disabled"] if not self.busy and target_ok else ["disabled"])
        # 藍牙水杯的選單：連線或燒錄有一個選藍牙才用得到
        use_cup = not self.busy and (ble or self.conn_mode.get() == "ble")
        self.scan_btn.state(["!disabled"] if use_cup else ["disabled"])
        self.cup_box.state(["readonly"] if use_cup else ["disabled"])
        # 連著的時候不能換連線方式（要先中斷連線）
        for r in self.conn_radios:
            r.state(["disabled"] if self.busy or self.link else ["!disabled"])
        self.conn_btn.state(["disabled"] if self.busy else ["!disabled"])
        self.update_btn.state(["disabled"] if self.busy else ["!disabled"])
        self.conn_btn.configure(text="中斷連線" if self.link else "連線")

    # ---------------- 執行緒 → 介面 ----------------
    def ui(self, fn, *args):
        self.ui_q.put((fn, args))

    def log(self, text: str):
        self.ui(self._append_log, text)

    def _append_log(self, text: str):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _pump(self):
        try:
            while not self.closing:
                fn, args = self.ui_q.get_nowait()
                fn(*args)
        except queue.Empty:
            pass
        if self.closing:
            return
        # 連著時定期 PING，水杯才不會回去休眠
        if self.link and not self.busy and time.time() - self.last_ping > KEEPALIVE_S:
            self.last_ping = time.time()
            self.background(self._keepalive, quiet=True)
        if self.link and not self.link.alive:
            self._disconnected(self.link.LOST_HINT)
        self.root.after(50, self._pump)

    def background(self, fn, *args, quiet=False):
        """在背景執行緒跑 fn；執行期間按鈕停用，CupError 跳對話框"""
        if self.busy:
            return
        self.busy = not quiet
        self._update_buttons()

        def run():
            try:
                fn(*args)
            except CupError as e:
                if not quiet:
                    self.ui(messagebox.showerror, "智慧水杯", str(e))
                self.log(f"[錯誤] {e}")
            except Exception as e:   # 不預期的錯誤也要讓使用者看到
                self.ui(messagebox.showerror, "智慧水杯", f"發生錯誤：{e!r}")
                self.log(f"[錯誤] {e!r}")
            finally:
                if not quiet:
                    self.ui(self._done)

        threading.Thread(target=run, daemon=True).start()

    def _done(self):
        self.busy = False
        if not self.closing:
            self._update_buttons()

    # ---------------- 連線 ----------------
    def refresh_ports(self):
        ports = list_ports()
        self.port_map = {f"{dev}  {desc}": dev for dev, desc in ports}
        self.port_box["values"] = list(self.port_map)
        if ports and not self.port_var.get():
            self.port_box.current(0)
        self._update_buttons()

    def selected_port(self) -> str:
        dev = self.port_map.get(self.port_var.get())
        if not dev:
            raise CupError("請先選擇序列埠（水杯用 USB 線接上電腦後按「重新整理」）")
        return dev

    def selected_cup(self) -> tuple[str, str]:
        """(藍牙位址, 水杯名稱)"""
        label = self.cup_var.get()
        address = self.cup_map.get(label)
        if not address:
            raise CupError("先按「掃描水杯」選一個水杯")
        return address, label.split("　")[0]

    def _on_conn_mode(self):
        if not self.link:
            self.status_var.set(NOT_CONNECTED[self.conn_mode.get()])
        self._update_buttons()
        if self.conn_mode.get() == "ble" and not self.cup_map and not self.busy:
            self.scan_cups()   # 第一次切到藍牙就自動掃一次

    def toggle_connect(self):
        if self.link:
            self._disconnected("已中斷連線")
            return
        try:   # Tk 的變數只能在主執行緒讀
            if self.conn_mode.get() == "ble":
                self.background(self._connect_ble, *self.selected_cup())
            else:
                self.background(self._connect, self.selected_port())
        except CupError as e:
            messagebox.showerror("智慧水杯", str(e))

    def _connect(self, port: str):
        self.log(f"[工具] 打開 {port} …（板子可能會重開機，最多等 {READY_TIMEOUT_S} 秒）")
        try:
            link = CupLink(port, on_live=lambda d: self.ui(self._on_live, d), on_text=self._on_text)
        except serial.SerialException as e:
            raise CupError(f"打不開 {port}：{e}\n\n其他程式（VS Code 的 monitor、idf.py monitor）用著這個序列埠嗎？")
        self._finish_connect(link)

    def _connect_ble(self, address: str, name: str):
        _import_ble_ota()   # 沒裝 bleak 時給中文錯誤
        self.wait_link_closed()   # 剛中斷的藍牙連線還沒斷完的話先等它
        self.log(f"[藍牙] 連線到 {name} …（最多 {BLE_CONNECT_TIMEOUT_S} 秒；手機 App 要先斷開）")
        link = BleCupLink(address, on_live=lambda d: self.ui(self._on_live, d), on_text=self._on_text)
        self._finish_connect(link)

    def _finish_connect(self, link: _LinkBase):
        """等水杯回 PONG、開 LIVE，成功才換成 self.link"""
        try:
            pong = link.wait_ready()
            for _ in range(4):   # 剛開機時藍牙名稱還沒產生（name=-），多等一下
                if pong.get("name", "-") != "-":
                    break
                time.sleep(1)
                pong = link.request("PING", "@PONG")
            link.request("LIVE 1", "@OK")
        except CupError:
            link.close()
            raise
        self.link = link
        self.last_ping = time.time()
        self.ui(self._on_connected, pong)
        self._query_scale()

    def _on_connected(self, pong: dict):
        self.device_cal = (int(pong.get("empty", 0)), int(pong.get("full", 0)))
        src = "flash 裡的值" if pong.get("src") == "nvs" else "程式預設值"
        kind = self.link.KIND if self.link else ""
        self.status_var.set(f"已連線（{kind}）：韌體 {pong.get('fw')} · {pong.get('name', '-')} · "
                            f"目前校正值 空杯 {self.device_cal[0]}、滿杯 {self.device_cal[1]}（{src}）")
        self.log(f"[工具] 已連線（{kind}）：{pong}")
        self._update_buttons()

    def _keepalive(self):
        link = self.link
        if link:
            with contextlib.suppress(CupError):
                link.request("PING", "@PONG", timeout=3)

    def _disconnected(self, why: str):
        if self.plug_on:
            self._plug_stop()
        if getattr(self, "wz_cur", "connect") not in ("connect", "done"):
            self.wz_go("connect")
            self._wz_set_msg(f"水杯斷線了（{why}）。拿起水杯搖一下，再按「連接水杯」，校正要從頭開始。")
        if self.link:
            self._close_link(self.link)
        self.link = None
        self.status_var.set(why)
        self.pct_var.set("--")
        self.live_var.set("")
        self.log(f"[工具] {why}")
        self._update_buttons()

    def _close_link(self, link: _LinkBase):
        if isinstance(link, BleCupLink):
            # 藍牙斷線要一點時間（最多幾秒）：在背景關，不卡住視窗；之後要連線、藍牙燒錄的先 wait_link_closed()
            self.link_closer = threading.Thread(target=link.close, daemon=True)
            self.link_closer.start()
        else:
            link.close()   # 序列埠馬上關好（接著用 USB 燒錄要用同一個序列埠）

    def wait_link_closed(self, timeout: float = BleCupLink.CLOSE_TIMEOUT_S + 3) -> bool:
        """等背景的藍牙斷線做完（背景執行緒、程式結束前用）。回傳之前是不是有藍牙連線在關"""
        t = self.link_closer
        if t is None:
            return False
        t.join(timeout)
        self.link_closer = None
        return True

    def _on_text(self, line: str):
        # 韌體的一般輸出：只記重要的（校正、事件、休眠、錯誤、開機）
        keys = ("[校正]", "[事件]", "[休眠]", "[BLE]", "[工具]", "smart_cup", "Guru", "abort", "panic")
        if any(k in line for k in keys):
            self.log(line)

    def _on_live(self, d: dict):
        if not self.link:
            return
        if self.plug_on:
            self._plug_sample(d)
        self.pct_var.set(f"{float(d.get('pct', 0)):.0f}%")
        self.live_var.set(f"電極0 {d.get('e0')}　電極1（杯底 RL）{d.get('e1')}　"
                          f"姿態 {POSES.get(d.get('pose', 'unknown'), '?')}{'（移動中）' if d.get('moving') == '1' else ''}")

    # ---------------- 校正 ----------------
    def measure(self, which: str):
        self.background(self._measure, which)

    def _cal_guard(self):
        """校正量測一律藍牙連線、拔掉線：插著 USB 線／充電頭時電路板的地接到外面，同樣的水讀值會偏一截，
        量出來的校正值拔線後就不準（韌體 0.9.8 起插著線時會自己扣掉偏移，校正值要是拔線時的）"""
        if not isinstance(self.link, BleCupLink):
            raise CupError(CAL_NEED_BLE)
        pong = self.link.request("PING", "@PONG", timeout=4)
        if pong.get("chg") == PLUG_CHG_YES:
            raise CupError(CAL_NEED_UNPLUG)

    @staticmethod
    def _plugged_during(m: dict):
        if m.get("plug") == 1:   # 韌體 0.9.8 起 @MEAS 有 plug=
            raise CupError("量的時候插上了線，這次不算。" + CAL_NEED_UNPLUG)

    def _measure(self, which: str):
        name = "空杯" if which == "empty" else "滿杯"
        self._cal_guard()
        self.log(f"[校正] 量{name} {MEASURE_MS / 1000:.0f} 秒，杯子不要動 …")
        d = self.link.request(f"MEASURE {MEASURE_MS}", "@MEAS", timeout=MEASURE_MS / 1000 + 8)
        m = {k: float(v) for k, v in d.items()}
        self._plugged_during(m)
        self.log(f"[校正] {name}：電極0 平均 {m['e0']:.1f}（{m['e0min']:.0f}～{m['e0max']:.0f}）、"
                 f"電極1 平均 {m['e1']:.1f}、直立靜止 {m['still']:.0f}/{m['n']:.0f} 筆")
        self.ui(self._on_measured, which, m)

    def _on_measured(self, which: str, m: dict):
        text = (f"電極0 {m['e0']:.1f}（{m['e0min']:.0f}～{m['e0max']:.0f}）　電極1 {m['e1']:.1f}　"
                f"目前換算 {m['pct']:.0f}%")
        warn = []
        if m["e0max"] - m["e0min"] > WARN_NOISE:
            warn.append("讀值跳動大（杯子在動或手太近？）")
        if m["n"] and m["still"] / m["n"] < WARN_STILL:
            warn.append("杯子沒有一直直立靜止")
        if warn:
            text += "　⚠ " + "、".join(warn)
        if which == "empty":
            self.empty = m
            self.empty_var.set(text)
            self.new_empty.set(str(round(m["e0"])))
        else:
            self.full = m
            self.full_var.set(text)
            self.new_full.set(str(round(m["e0"])))
        self._check()

    def _check(self) -> list[str]:
        """檢查要寫入的值，回傳警告（也顯示在畫面上）"""
        warn = []
        try:
            e, f = int(self.new_empty.get()), int(self.new_full.get())
        except ValueError:
            self.check_var.set("")
            return warn
        if f >= e or e - f < MIN_SPAN:
            warn.append(f"滿杯要比空杯小至少 {MIN_SPAN}（水越多讀值越小），這組值水杯不會接受")
        elif e - f < WARN_SPAN:
            warn.append(f"空杯和滿杯只差 {e - f}，比平常（約 160）小很多，空杯或滿杯可能量錯了")
        if self.empty and self.full:
            rl = self.empty["e1"] - self.full["e1"]
            if rl < WARN_RL_DELTA:
                warn.append(f"杯底 RL 從空杯到滿杯只變了 {rl:.0f}（正常約 40～50）："
                            "杯子可能沒壓到保護套底部，壓到底後重量滿杯")
        self.check_var.set("⚠ " + "\n⚠ ".join(warn) if warn else f"✓ 空杯 {e}、滿杯 {f}，差距 {e - f}")
        return warn

    def write_cal(self):
        try:
            e, f = int(self.new_empty.get()), int(self.new_full.get())
        except ValueError:
            messagebox.showerror("智慧水杯", "空杯、滿杯要填整數（先按「量空杯」「量滿杯」會自動填）")
            return
        warn = self._check()
        msg = f"把校正值寫進水杯？\n\n空杯 {e}、滿杯 {f}"
        if self.device_cal:
            msg += f"\n（目前是空杯 {self.device_cal[0]}、滿杯 {self.device_cal[1]}）"
        if self.device_pts > 0:
            warn.append(f"水杯裡的電子秤水量對照表（{self.device_pts} 點）會被清掉，改回兩點直線")
        if warn:
            msg += "\n\n注意：\n" + "\n".join(warn)
        if not messagebox.askyesno("智慧水杯", msg, icon="warning" if warn else "question"):
            return
        self.background(self._write_cal, e, f)

    def _write_cal(self, e: int, f: int):
        d = self.link.request(f"CAL SET {e} {f}", "@CAL", timeout=6)
        self.log(f"[校正] 已寫入水杯並生效：空杯 {d['empty']}、滿杯 {d['full']}（存在 flash，重開機、燒錄韌體都會保留）")
        self.ui(self._cal_changed, d)

    def reset_cal(self):
        if not messagebox.askyesno("智慧水杯", "清掉水杯 flash 裡的校正值，回到韌體程式裡的預設值？"):
            return
        self.background(self._reset_cal)

    def _reset_cal(self):
        d = self.link.request("CAL RESET", "@CAL", timeout=6)
        self.log(f"[校正] 已恢復程式預設值：空杯 {d['empty']}、滿杯 {d['full']}")
        self.ui(self._cal_changed, d)

    def _cal_changed(self, d: dict):
        self.device_cal = (int(d["empty"]), int(d["full"]))
        if "pts" in d:   # 0.9.7 起：CAL SET／CAL RESET 會清掉電子秤對照表
            self._scale_device({"n": d["pts"], "full_ml": d.get("full_ml", 0)})
        src = "flash 裡的值" if d.get("src") == "nvs" else "程式預設值"
        cur = self.status_var.get().split(" · 目前校正值")[0]
        self.status_var.set(f"{cur} · 目前校正值 空杯 {d['empty']}、滿杯 {d['full']}（{src}）")
        messagebox.showinfo("智慧水杯", f"完成。水杯現在的校正值：空杯 {d['empty']}、滿杯 {d['full']}。\n"
                                       "看上面的即時水位驗證（空杯約 0%、滿杯約 100%）。")

    # ---------------- 電子秤校正（韌體 0.9.7 起）----------------
    def _scale_refresh(self):
        """量測點表格、摘要"""
        self.scale_tree.delete(*self.scale_tree.get_children())
        for i, r in enumerate(sorted(self.scale_pts, key=lambda r: r["g"])):
            warn = " ⚠" if r.get("unstable") else ""
            self.scale_tree.insert("", "end", iid=str(i), values=(
                f"{r['g']:.0f}", f"{r['e0']:.1f}", f"{r['e0min']:.0f}～{r['e0max']:.0f}{warn}",
                "100%" if r["full"] else ""))
        if not self.scale_pts:
            self.scale_info.set("還沒有量測點")
            return
        table, full_g = scale_table(self.scale_pts)
        lines = [f"{len(self.scale_pts)} 點（寫入 {len(table)} 點）"]
        if any(r["full"] for r in self.scale_pts):
            lines.append(f"100% = {full_g} mL")
        else:
            lines.append("還沒標 100%（最後倒到切齊銅箔頂端時勾選）")
        err = scale_line_error(self.scale_pts)
        if err is not None:
            lines.append(f"只用空杯、100% 兩點直線的話，最大誤差 {err:.0f} mL（對照表就是用來修這個）")
        dropped = len(self.scale_pts) - len(table)
        if dropped:
            lines.append(f"{dropped} 點讀值沒有變小（水還沒碰到主條或雜訊），不放進表裡")
        problem = scale_table_problem(table, full_g)
        if problem and len(self.scale_pts) >= 3:
            lines.append("⚠ " + problem)
        self.scale_info.set("\n".join(lines))

    def scale_measure(self):
        try:
            g = float(self.scale_g.get())
        except ValueError:
            messagebox.showerror("智慧水杯", "克數要填數字（空杯歸零時填 0）")
            return
        if g < 0 or g > 5000:
            messagebox.showerror("智慧水杯", "克數要在 0～5000")
            return
        if any(abs(r["g"] - g) < 0.5 for r in self.scale_pts):
            if not messagebox.askyesno("智慧水杯", f"{g:.0f} g 已經量過了，要重量並取代嗎？"):
                return
        self.background(self._scale_measure, g, self.scale_full.get())

    def _scale_measure(self, g: float, full: bool):
        self._cal_guard()
        self.log(f"[電子秤] 量 {g:.0f} g，{SCALE_MEASURE_MS / 1000:.0f} 秒，杯子不要碰 …")
        m: dict = {}
        for i in range(SCALE_TRIES):
            d = self.link.request(f"MEASURE {SCALE_MEASURE_MS}", "@MEAS", timeout=SCALE_MEASURE_MS / 1000 + 8)
            m = {k: float(v) for k, v in d.items()}
            self._plugged_during(m)
            still = m["n"] and m["still"] >= m["n"]
            if m["e0max"] - m["e0min"] <= SCALE_STABLE and still:
                break
            why = "杯子有在動" if not still else f"讀值差了 {m['e0max'] - m['e0min']:.0f}"
            self.log(f"[電子秤] 還不穩定（{why}），手不要碰杯子，再量一次 …")
        else:
            self.log("[電子秤] ⚠ 一直不穩定，先用最後一次（可以選取這點刪掉再量）")
            m["unstable"] = True
        self.log(f"[電子秤] {g:.0f} g → 電極0 {m['e0']:.1f}（{m['e0min']:.0f}～{m['e0max']:.0f}）"
                 + ("　← 100%" if full else ""))
        self.ui(self._scale_add, g, full, m)

    def _scale_add(self, g: float, full: bool, m: dict):
        self.scale_pts = [r for r in self.scale_pts if abs(r["g"] - g) >= 0.5]
        if full:   # 100% 只會有一點
            for r in self.scale_pts:
                r["full"] = False
        self.scale_pts.append({"g": g, "e0": m["e0"], "e0min": m["e0min"], "e0max": m["e0max"], "e1": m["e1"],
                               "full": full, "unstable": bool(m.get("unstable"))})
        self.scale_g.set("")
        self.scale_full.set(False)
        self._scale_refresh()

    def scale_delete(self):
        sel = self.scale_tree.selection()
        if not sel:
            return
        pts = sorted(self.scale_pts, key=lambda r: r["g"])
        del pts[int(sel[0])]
        self.scale_pts = pts
        self._scale_refresh()

    def scale_restart(self):
        if self.scale_pts and not messagebox.askyesno("智慧水杯", "清掉這次量的所有點，從空杯重來？"):
            return
        self.scale_pts = []
        self.scale_g.set("0")
        self.scale_full.set(False)
        self._scale_refresh()

    def scale_write(self):
        if not any(r["full"] for r in self.scale_pts):
            messagebox.showerror("智慧水杯", "還沒有標 100% 的點：倒到水面切齊主條銅箔頂端，勾「這點 = 100%」再量")
            return
        table, full_g = scale_table(self.scale_pts)
        problem = scale_table_problem(table, full_g)
        if problem:
            messagebox.showerror("智慧水杯", f"這張表不能寫入：{problem}")
            return
        msg = (f"把水量對照表寫進水杯？\n\n{len(table)} 點，100% = {full_g} mL\n"
               + "  ".join(f"{e}→{g}" for e, g in table)
               + "\n\n寫入後水杯的水位 % 改成「水量比例」。"
               f"\n記得把 App「設定」的杯子容量改成 {full_g} mL。")
        if any(r.get("unstable") for r in self.scale_pts):
            msg += "\n\n注意：有些點量的時候讀值不穩定（表格裡有 ⚠）"
        if not messagebox.askyesno("智慧水杯", msg):
            return
        self.background(self._scale_write, table, full_g)

    def _write_points(self, table: list[tuple[int, int]], full_g: int) -> dict:
        """電子秤對照表寫進水杯（CALP），回傳 @CALP"""
        try:
            self.link.request("CALP BEGIN", "@OK", timeout=6)
        except CupError as e:
            if "不認得" in str(e):
                raise CupError("水杯的韌體不支援電子秤校正（要 0.9.7 起），先到「3. 燒錄韌體」更新") from e
            raise
        for e0, g in table:
            self.link.request(f"CALP ADD {e0} {g}", "@OK", timeout=6)
        d = self.link.request(f"CALP END {full_g}", "@CALP", timeout=6)
        self.log(f"[電子秤] 已寫入水杯並生效：{d.get('n')} 點，100% = {d.get('full_ml')} mL（{d.get('pts')}）")
        self.ui(self._scale_device, d)
        return d

    def _scale_write(self, table: list[tuple[int, int]], full_g: int):
        self._write_points(table, full_g)
        self.ui(messagebox.showinfo, "智慧水杯",
                f"完成。水杯現在用電子秤對照表換算（100% = {full_g} mL）。\n\n"
                f"請把 App「設定」裡的杯子容量改成 {full_g} mL。\n看上面的即時水位驗證。")

    def scale_erase(self):
        if not messagebox.askyesno("智慧水杯", "清掉水杯裡的水量對照表，回到空杯／滿杯兩點直線換算？"):
            return
        self.background(self._scale_erase)

    def _scale_erase(self):
        try:
            d = self.link.request("CALP CLEAR", "@CALP", timeout=6)
        except CupError as e:
            if "不認得" in str(e):
                raise CupError("水杯的韌體沒有電子秤對照表功能（0.9.7 以前），不用清") from e
            raise
        self.log("[電子秤] 已清掉水杯的對照表，回到空杯／滿杯兩點直線")
        self.ui(self._scale_device, d)

    def _scale_device(self, d: dict | None):
        """水杯目前的對照表（CALP? 的回覆；None = 韌體不支援）"""
        if d is None:
            self.device_pts = -1
            self.scale_dev.set("水杯目前：韌體不支援（要 0.9.7 起）")
            return
        self.device_pts = int(d.get("n", 0))
        self.scale_dev.set(f"水杯目前：{self.device_pts} 點對照表，100% = {d.get('full_ml')} mL" if self.device_pts
                           else "水杯目前：沒有對照表（用空杯／滿杯兩點）")

    def _query_scale(self):
        link = self.link
        if not link:
            return
        try:
            d = link.request("CALP?", "@CALP", timeout=4)
        except CupError:
            d = None
        self.ui(self._scale_device, d)

    # ---------------- 燒錄 ----------------
    # ---------------- 簡易模式（一步一步的電子秤校正）----------------
    WZ_STEPS = {"connect": 1, "empty": 2, "empty_plug": 3, "water": 4, "full_plug": 5, "done": 6}

    def _on_adv_mode(self):
        if self.adv_mode.get():
            self.simple.pack_forget()
            self.adv.pack(fill="both", expand=True)
        else:
            self.adv.pack_forget()
            self.simple.pack(fill="both", expand=True)

    def _wz_buttons(self, *specs):
        """換一組按鈕：(文字, 函式, 主要按鈕?)"""
        for w in self.wz_btns.winfo_children():
            w.destroy()
        self.wz_btn_list = []
        for text, fn, primary in specs:
            b = ttk.Button(self.wz_btns, text=("▶ " + text) if primary else text, command=fn,
                           style="Big.TButton" if primary else "TButton")
            b.pack(side="left", padx=(0, 12), ipady=0 if primary else 4)
            self.wz_btn_list.append(b)
        if hasattr(self, "conn_btn"):   # 開視窗時進階的按鈕還沒建好
            self._update_buttons()

    def _wz_set_msg(self, text: str, color: str = "#b00020"):
        self.wz_msg.set(text)
        self.wz_msg_label.configure(foreground=color)

    def wz_go(self, step: str):
        self.wz_cur = step
        n = self.WZ_STEPS[step]
        self.wz_step.set(f"步驟 {n} / {len(self.WZ_STEPS)}")
        self._wz_set_msg("")
        self.wz_input.pack_forget()
        self.wz_btns.pack_forget()
        self.wz_msg_label.pack_forget()
        if step == "connect":
            self.wz_title.set("連接水杯")
            self.wz_text.set("1. 手機上的水杯 App 先關掉（水杯同時只能連一台）。\n"
                             "2. 拔掉水杯的充電線（插著線量會不準）。\n"
                             "3. 拿起水杯輕輕搖一下叫醒它，再放回桌上。\n\n"
                             "準備好就按「連接水杯」。")
            self._wz_buttons(("連接水杯", self.wz_connect, True))
        elif step == "empty":
            self.wz_pts = []
            self.wz_title.set("量空杯")
            self.wz_text.set("準備：電子秤、一大杯水（約 300 毫升）、擦乾的空水杯。\n\n"
                             "1. 空的水杯整個放到電子秤上。\n"
                             "2. 按電子秤的「歸零」（TARE）鍵，讓秤顯示 0。\n"
                             "3. 手離開杯子，也不要碰桌子。\n\n"
                             "然後按「量空杯」（大約 3 秒）。")
            self._wz_buttons(("量空杯", self.wz_empty, True))
        elif step == "empty_plug":
            self.wz_title.set("插上充電線，再量一次空杯")
            self.wz_text.set("插著充電線時水杯的讀值會偏，這一步讓水杯學會修正。\n\n"
                             "1. 拿平常充電用的線（接充電頭或電腦都可以），插上水杯。\n"
                             "2. 杯子放回秤上，手離開杯子和線。\n\n"
                             "然後按「量插線的空杯」。")
            self._wz_buttons(("量插線的空杯", self.wz_empty_plug, True))
        elif step == "water":
            self.wz_title.set("一點一點加水")
            self.wz_text.set("先拔掉充電線。\n"
                             "1. 倒一小口水進杯子（秤上大約多 20～30 克）。\n"
                             "2. 手離開杯子，等秤上的數字不動。\n"
                             "3. 把秤上的數字填到下面，按「記錄這一點」。\n\n"
                             "一直重複。等水面剛好碰到杯子外面銅片的最上緣，那一次改按「最後一點（滿杯）」。")
            self.wz_input.pack(anchor="w", padx=20, pady=(14, 4))
            self._wz_buttons(("記錄這一點", lambda: self.wz_record(False), True),
                             ("最後一點（滿杯）", lambda: self.wz_record(True), False),
                             ("刪掉上一點", self.wz_undo, False))
            self.wz_g.set("")
            self.wz_entry.focus_set()
        elif step == "full_plug":
            self.wz_title.set("插上充電線，再量一次滿杯")
            self.wz_text.set("最後一個量測。水不要動。\n\n"
                             "1. 把充電線插上水杯。\n"
                             "2. 手離開杯子和線。\n\n"
                             "然後按「量插線的滿杯」，量完就會自動存進水杯。")
            self._wz_buttons(("量插線的滿杯", self.wz_full_plug, True))
        elif step == "done":
            self.wz_title.set("完成！")
            self.wz_text.set(f"校正好了，滿杯 = {self.wz_full_g} 毫升。\n\n"
                             f"最後一步：打開手機的水杯 App →「設定」→「杯子容量」，改成 {self.wz_full_g} 毫升。\n\n"
                             "插著充電線時，水杯也會自動換算成正確的水位。")
            self._wz_buttons(("再校正一次", lambda: self.wz_go("empty"), False),
                             ("中斷連線", self.wz_disconnect, False))
        self.wz_btns.pack(anchor="w", padx=20, pady=(14, 4))
        self.wz_msg_label.pack(anchor="w", padx=20, pady=4)
        self._wz_refresh_info()

    def _wz_refresh_info(self):
        if self.wz_cur == "water" and self.wz_pts:
            gs = "、".join(f"{r['g']:.0f}" for r in self.wz_pts)
            self.wz_info.set(f"已經記錄 {len(self.wz_pts)} 點（克）：{gs}　　大約要 8～12 點")
        else:
            self.wz_info.set(self.status_var.get() if self.link else "")

    def _wz_run(self, fn, *args):
        """背景做事；錯誤用大字紅色顯示在畫面上（不跳視窗）"""
        if self.busy:
            return
        self.busy = True
        self._update_buttons()
        self._wz_set_msg("請稍等 …", "#666")

        def run():
            try:
                fn(*args)
            except CupError as e:
                self.ui(self._wz_set_msg, str(e))
                self.log(f"[簡易] {e}")
            except Exception as e:   # 不預期的錯誤也要讓使用者看到
                self.ui(self._wz_set_msg, f"發生錯誤：{e!r}")
                self.log(f"[簡易] {e!r}")
            finally:
                self.ui(self._done)

        threading.Thread(target=run, daemon=True).start()

    def wz_connect(self):
        self._wz_run(self._wz_connect)

    def _wz_connect(self):
        if self.link and not isinstance(self.link, BleCupLink):
            self.ui(self._disconnected, "改用藍牙")
            time.sleep(0.5)
        if not self.link:
            ble_ota = _import_ble_ota()
            self.ui(self._wz_set_msg, "找水杯中 …（約 6 秒）", "#666")
            cups = asyncio.run(ble_ota.scan_cups(6))
            if not cups:
                raise CupError("找不到水杯。\n請確認：手機 App 已經關掉、水杯有電；拿起水杯搖一下，再按一次「連接水杯」。")
            name, addr, _rssi = cups[0]   # 訊號最強的
            self.ui(self.conn_mode.set, "ble")
            self.ui(self._wz_set_msg, f"連接 {name} 中 …", "#666")
            try:
                self._connect_ble(addr, name)
            except CupError as e:
                raise CupError(f"連不上水杯（{e}）。\n手機 App 要關掉；拿起水杯搖一下，再按一次「連接水杯」。") from e
        pong = self.link.request("PING", "@PONG", timeout=4)
        fw = tuple(int(x) for x in pong.get("fw", "0.0.0").split(".")[:3])
        if fw < (0, 9, 8):
            raise CupError("水杯裡的程式太舊，不能用這個校正。\n"
                           "請勾右上角「進階模式」→「3. 燒錄韌體」選「藍牙」→ 按「下載 GitHub 最新版並燒錄」，更新後再回來。")
        self.ui(self.wz_go, "empty")

    def wz_disconnect(self):
        if self.link:
            self._disconnected("已中斷連線")
        self.wz_go("connect")

    def _wz_measure(self, plugged: bool = False) -> dict:
        """量一點：要藍牙；plugged = 這一步要插著充電線（其他步驟要拔掉）。不穩定自動重量，三次都不穩就請使用者再按一次"""
        if not isinstance(self.link, BleCupLink):
            raise CupError("水杯沒有用藍牙連著，請回到第 1 步重新連接。")
        need_plug = "還沒插上充電線。請把充電線插上水杯，手離開，等 2 秒再按一次。"
        need_unplug = "水杯插著充電線。請拔掉充電線，等 2 秒再按一次。"
        pong = self.link.request("PING", "@PONG", timeout=4)
        if (pong.get("chg") == PLUG_CHG_YES) != plugged:
            raise CupError(need_plug if plugged else need_unplug)
        tries = WZ_PLUG_TRIES if plugged else SCALE_TRIES
        stable = WZ_PLUG_STABLE if plugged else SCALE_STABLE
        for i in range(tries):
            wait = "插上線後讀值要幾秒才會穩定，" if plugged else ""
            self.ui(self._wz_set_msg, f"量測中，{wait}手不要碰杯子 …（{i + 1}／{tries}）", "#666")
            d = self.link.request(f"MEASURE {SCALE_MEASURE_MS}", "@MEAS", timeout=SCALE_MEASURE_MS / 1000 + 8)
            m = {k: float(v) for k, v in d.items()}
            if (m.get("plug") == 1) != plugged:
                raise CupError(("量的時候拔掉了充電線。" + need_plug) if plugged else
                               ("量的時候插上了充電線。" + need_unplug))
            if m["n"] and m["still"] >= m["n"] and m["e0max"] - m["e0min"] <= stable:
                return m
            self.log(f"[簡易] 還不穩定：電極0 {m['e0min']:.0f}～{m['e0max']:.0f}、靜止 {m['still']:.0f}/{m['n']:.0f}")
        if plugged and m["n"] and m["still"] >= m["n"]:
            raise CupError("插上線後讀值還在慢慢變。杯子不要動，再等 10 秒按一次。")
        raise CupError("杯子一直在晃（手或東西碰到杯子、桌子在動，或水還在晃）。\n手離開，等 3 秒再按一次。")

    def wz_empty(self):
        self._wz_run(self._wz_empty)

    def _wz_empty(self):
        m = self._wz_measure()
        self.log(f"[簡易] 空杯：電極0 {m['e0']:.1f}")
        self.ui(self._wz_empty_done, m)

    def _wz_empty_done(self, m: dict):
        self.wz_pts = [{"g": 0.0, "e0": m["e0"], "e0min": m["e0min"], "e0max": m["e0max"], "full": False}]
        self.wz_go("empty_plug")
        self._wz_set_msg("空杯量好了 ✓", "#1b7f2a")

    def wz_empty_plug(self):
        self._wz_run(self._wz_empty_plug)

    def _wz_empty_plug(self):
        m = self._wz_measure(plugged=True)
        self.log(f"[簡易] 插線空杯：電極0 {m['e0']:.1f}（沒插線 {self.wz_pts[0]['e0']:.1f}）")
        self.ui(self._wz_empty_plug_done, m["e0"])

    def _wz_empty_plug_done(self, ep: float):
        self.wz_ep = ep
        self.wz_go("water")
        self._wz_set_msg("插線的空杯量好了 ✓　現在拔掉充電線，開始加水。", "#1b7f2a")

    def wz_record(self, full: bool):
        if self.wz_cur != "water" or self.busy:
            return
        text = self.wz_g.get().strip()
        try:
            g = float(text)
        except ValueError:
            self._wz_set_msg("請先把電子秤上的數字填進格子（只填數字，例如 27）。")
            return
        last = self.wz_pts[-1]["g"] if self.wz_pts else 0.0
        if g <= last:
            self._wz_set_msg(f"數字要比上一點大（上一點是 {last:.0f} 克）。秤有沒有歸零過？")
            return
        if g > 3000:
            self._wz_set_msg("數字太大了，請確認是「克」。")
            return
        self._wz_run(self._wz_record, g, full)

    def _wz_record(self, g: float, full: bool):
        m = self._wz_measure()
        self.log(f"[簡易] {g:.0f} g：電極0 {m['e0']:.1f}" + ("（滿杯）" if full else ""))
        pts = self.wz_pts + [{"g": g, "e0": m["e0"], "e0min": m["e0min"], "e0max": m["e0max"], "full": full}]
        if not full:
            self.ui(self._wz_recorded, pts, g)
            return
        table, full_g = scale_table(pts)
        if len(table) < 2:
            raise CupError("從空杯到現在，水杯都沒有感覺到水。\n請確認水有碰到杯子外面的銅片，或銅片有沒有貼好。可以按「刪掉上一點」再加點水試試。")
        if table[0][0] - table[-1][0] < MIN_SPAN:
            raise CupError("從空杯到滿杯，水杯感覺到的變化太小。\n請確認水面真的到了銅片最上緣；還不夠就再加水，再按一次「最後一點（滿杯）」。")
        self.ui(self._wz_full_measured, pts, full_g)

    def _wz_full_measured(self, pts: list[dict], full_g: int):
        self.wz_pts = pts
        self.wz_full_g = full_g
        self.wz_go("full_plug")
        self._wz_set_msg("滿杯量好了 ✓", "#1b7f2a")

    def wz_full_plug(self):
        self._wz_run(self._wz_full_plug)

    def _wz_full_plug(self):
        m = self._wz_measure(plugged=True)
        e, f = self.wz_pts[0]["e0"], self.wz_pts[-1]["e0"]
        ep, fp = self.wz_ep, m["e0"]
        self.log(f"[簡易] 插線滿杯：電極0 {fp:.1f}（沒插線 {f:.1f}）；插線空杯 {ep:.1f}（沒插線 {e:.1f}）")
        if ep - fp < MIN_SPAN or abs(e - ep) > 200 or abs(f - fp) > 200:
            raise CupError("插著線量到的數字不合理（可能手碰到杯子或線）。\n手離開杯子和線，等 3 秒再按一次。")
        table, full_g = scale_table(self.wz_pts)
        self.ui(self._wz_set_msg, "寫入水杯中 …", "#666")
        self._write_points(table, full_g)
        self.link.request(f"PLUGCAL {round(e * 10)} {round(f * 10)} {round(ep * 10)} {round(fp * 10)}",
                          "@PLUG", timeout=6)
        self.log("[簡易] 插線校正已寫入水杯")
        self.ui(self._wz_finished, self.wz_pts, full_g)

    def _wz_recorded(self, pts: list[dict], g: float):
        self.wz_pts = pts
        self.wz_g.set("")
        self.wz_entry.focus_set()
        self._wz_refresh_info()
        self._wz_set_msg(f"記錄好了 ✓（{g:.0f} 克）　再倒一小口水。", "#1b7f2a")

    def _wz_finished(self, pts: list[dict], full_g: int):
        self.wz_pts = pts
        self.wz_full_g = full_g
        self.wz_go("done")

    def wz_undo(self):
        if self.busy or len(self.wz_pts) <= 1:
            self._wz_set_msg("沒有可以刪的點（空杯那一點要重來的話，按「中斷連線」後重新開始）。")
            return
        g = self.wz_pts.pop()["g"]
        self._wz_refresh_info()
        self._wz_set_msg(f"已經刪掉 {g:.0f} 克那一點。", "#1b7f2a")

    # ---------------- 插拔偏移測試 ----------------
    def plug_toggle(self):
        if self.plug_on:
            self._plug_stop()
            return
        if not self.link:
            return
        if not isinstance(self.link, BleCupLink):
            messagebox.showerror("智慧水杯", "插拔偏移測試要用「藍牙」連線：USB 連線一拔線就斷了。\n"
                                 "請先中斷連線，上面選「藍牙」、掃描水杯再連線。")
            return
        self.plug_on = True
        self.plug_state = None
        self.plug_cur = None
        self.plug_now.set("等水杯回報插電狀態 …")
        self.log(f"[插拔] 開始記錄，原始資料存在 {PLUG_CSV}")
        self._update_buttons()
        threading.Thread(target=self._plug_poll, args=(self.link,), daemon=True).start()

    def _plug_poll(self, link: _LinkBase):
        """記錄期間每秒 PING 一次拿 chg=（同時讓水杯不休眠）"""
        while self.plug_on and link is self.link and link.alive:
            try:
                pong = link.request("PING", "@PONG", timeout=3)
                self.last_ping = time.time()
                self.ui(self._plug_seen, pong.get("chg", "0"))
            except CupError:
                pass
            time.sleep(PLUG_POLL_S)

    def _plug_seen(self, chg: str):
        if not self.plug_on:
            return
        if chg not in ("1", PLUG_CHG_YES):
            self.plug_now.set("⚠ 水杯還不知道插電狀態（剛開機，或這顆杯子沒焊 D3 插電偵測）")
            return
        plugged = chg == PLUG_CHG_YES
        if plugged != self.plug_state:
            if self.plug_state is not None:
                self.log(f"[插拔] {'插上' if plugged else '拔掉'}了")
            self.plug_state = plugged
            self._plug_new_segment(plug_changed=True)

    def _plug_note_changed(self):
        if self.plug_on and self.plug_state is not None:
            self._plug_new_segment()

    def _plug_new_segment(self, plug_changed: bool = False):
        self._plug_close_segment(plug_changed)
        self.plug_cur = {"note": self.plug_note.get().strip() or "?", "plug": self.plug_state,
                         "start": time.time(), "samples": [], "samples1": []}

    def _plug_close_segment(self, plug_changed: bool = False):
        cur, self.plug_cur = self.plug_cur, None
        if not cur:
            return
        end = time.time() if plug_changed else None
        stat = plug_segment(cur["samples"], cur["start"], end)
        seg = {"note": cur["note"], "plug": cur["plug"], "stat": stat,
               "stat1": plug_segment(cur["samples1"], cur["start"], end)}
        self.plug_segs.append(seg)
        state = "插電" if cur["plug"] else "拔電"
        if stat:
            self.log(f"[插拔] {cur['note']} {state}：電極0 平均 {stat['mean']:.1f}"
                     f"（{stat['min']:.0f}～{stat['max']:.0f}，{stat['n']} 筆）")
        else:
            self.log(f"[插拔] {cur['note']} {state}：時間太短或杯子在動，這段不算")
        self._plug_refresh()

    def _plug_sample(self, d: dict):
        cur = self.plug_cur
        if not cur:
            return
        try:
            e0, e1 = float(d["e0"]), float(d["e1"])
        except (KeyError, ValueError):
            return
        still = d.get("moving") != "1" and d.get("pose") == "upright"
        now = time.time()
        if still:
            cur["samples"].append((now, e0))
            cur["samples1"].append((now, e1))
        with contextlib.suppress(OSError):
            new = not PLUG_CSV.exists()
            with PLUG_CSV.open("a", encoding="utf-8") as fp:
                if new:
                    fp.write("time,note,plug,e0,e1,still\n")
                fp.write(f"{now:.2f},{cur['note']},{int(cur['plug'])},{e0:.0f},{e1:.0f},{int(still)}\n")
        n = len([t for t, _ in cur["samples"] if t >= cur["start"] + PLUG_SETTLE_S])
        self.plug_now.set(f"現在：{cur['note']} · {'插電' if cur['plug'] else '拔電'} · 電極0 {e0:.0f}"
                          f"{'' if still else '（在動，不算）'} · 這段 {n} 筆")

    def _plug_stop(self):
        self._plug_close_segment()
        self.plug_on = False
        self.plug_state = None
        self.plug_now.set("已停止")
        self._update_buttons()

    def plug_clear(self):
        self.plug_segs = []
        if self.plug_cur:   # 正在量的這段也從現在重新算
            self.plug_cur.update(start=time.time(), samples=[])
        self._plug_refresh()

    def _plug_refresh(self):
        self.plug_tree.delete(*self.plug_tree.get_children())
        prev = None
        for i, s in enumerate(self.plug_segs):
            st, st1 = s["stat"], s.get("stat1")
            jump = ""
            if st and prev and prev["stat"] and prev["note"] == s["note"] and prev["plug"] != s["plug"]:
                jump = f"{st['mean'] - prev['stat']['mean']:+.1f}"
                if st1 and prev.get("stat1"):
                    jump += f"／{st1['mean'] - prev['stat1']['mean']:+.1f}"
            self.plug_tree.insert("", "end", iid=str(i), values=(
                s["note"], "插電" if s["plug"] else "拔電",
                f"{st['mean']:.1f}" if st else "—", f"{st['min']:.0f}～{st['max']:.0f}" if st else "",
                f"{st1['mean']:.1f}" if st1 else "—", st["n"] if st else 0, jump))
            prev = s
        if self.plug_segs:
            self.plug_tree.see(str(len(self.plug_segs) - 1))
        span = None
        if self.device_cal and self.device_cal[0] > self.device_cal[1]:
            span = self.device_cal[0] - self.device_cal[1]
        lines = plug_summary(plug_offsets(self.plug_segs), span)
        self.plug_info.set("\n".join(lines) if lines else "插拔一次後這裡會算出偏移")

    def flash_release(self):
        self._start_flash(lambda tmp: download_latest_release(tmp, self.log))

    def flash_file(self):
        path = filedialog.askopenfilename(title="選擇 Actions 下載的 zip（取消可以改選資料夾）",
                                          filetypes=[("zip", "*.zip"), ("全部", "*")])
        if not path:
            path = filedialog.askdirectory(title="選擇有 flash_args 的資料夾")
        if not path:
            return
        self._start_flash(lambda tmp: prepare_folder(Path(path), tmp))

    def flash_build(self):
        build = REPO_ROOT / "build"
        if not (build / "flash_args").exists():
            messagebox.showerror("智慧水杯", f"{build} 沒有建置結果，先執行 idf.py build")
            return
        self._start_flash(lambda tmp: build)

    def _start_flash(self, get_folder):
        if self.fw_mode.get() == "ble":
            self._start_flash_ble(get_folder)
            return
        try:
            port = self.selected_port()
        except CupError as e:
            messagebox.showerror("智慧水杯", str(e))
            return
        if not messagebox.askyesno("智慧水杯", f"燒錄韌體到 {port}？\n\n"
                                              "會保留 flash 裡的校正值和還沒送給 App 的喝水事件。\n燒錄約需 30 秒，期間不要拔線。"):
            return
        was_connected = self.link is not None
        if self.link:
            self._disconnected("燒錄前先中斷連線")
        self.background(self._flash, port, get_folder, was_connected)

    def _flash(self, port: str, get_folder, reconnect: bool):
        with tempfile.TemporaryDirectory() as tmp:
            folder = get_folder(Path(tmp))
            self.log(f"[韌體] 燒錄 {firmware_version(folder)}（{folder}）")
            run_esptool(port, folder, self.log)
        self.log("[韌體] 燒錄完成，板子重開機中")
        self.ui(messagebox.showinfo, "智慧水杯", "燒錄完成。板子會自動重開機，約 10 秒後可以重新連線。")
        if reconnect:
            time.sleep(3)
            self.ui(self._reconnect_after_flash)

    def _reconnect_after_flash(self):
        self.refresh_ports()
        self.toggle_connect()

    # ---------------- 藍牙更新韌體（tools/ble_ota.py，韌體 0.7.0 起） ----------------
    def _on_mode(self):
        self._update_buttons()
        if self.fw_mode.get() == "ble" and not self.cup_map and not self.busy:
            self.scan_cups()   # 第一次切到藍牙就自動掃一次

    def ask_main(self, title: str, msg: str) -> bool:
        """背景執行緒問使用者 是／否（對話框要在主執行緒開）"""
        done = threading.Event()
        ans = {}

        def ask():
            ans["v"] = messagebox.askyesno(title, msg)
            done.set()
        self.ui(ask)
        done.wait()
        return ans["v"]

    def scan_cups(self):
        self.background(self._scan_cups)

    def _scan_cups(self):
        ble_ota = _import_ble_ota()
        self.log("[藍牙] 掃描附近的水杯（6 秒）…")
        self.ui(self.scan_var.set, "掃描中 …")
        cups = asyncio.run(ble_ota.scan_cups(6))
        self.ui(self._on_cups, cups)

    def _on_cups(self, cups: list[tuple[str, str, int]]):
        self.cup_map = {}
        for name, addr, rssi in cups:
            label = f"{name}　訊號 {rssi} dBm"
            if label in self.cup_map:
                label += f"　[{addr[-5:]}]"
            self.cup_map[label] = addr
        self.cup_box["values"] = list(self.cup_map)
        self.cup_var.set(next(iter(self.cup_map), ""))
        if cups:
            self.scan_var.set(f"找到 {len(cups)} 個水杯（手機 App 連著的找不到）")
            self.log(f"[藍牙] 找到 {len(cups)} 個水杯：{', '.join(n for n, _, _ in cups)}")
        else:
            self.scan_var.set("找不到水杯：拿起水杯晃一下再掃描")
            self.log("[藍牙] 找不到水杯：拿起水杯晃一下再掃描（休眠中連著手機時不廣播）；"
                     "韌體 0.8.x 以前一次只能連一個，手機 App 連著的話要先斷開")
        self._update_buttons()

    def _start_flash_ble(self, get_folder):
        try:
            address, name = self.selected_cup()
        except CupError as e:
            messagebox.showerror("智慧水杯", str(e))
            return
        # USB：更新完新韌體要試用 15 秒，這段期間打開序列埠可能讓板子重開機、被當成失敗而退回舊版：先斷開
        # 藍牙：水杯同時只能連一個裝置，藍牙更新要自己連，校正的藍牙連線要先完全斷開
        if self.link:
            self._disconnected(f"藍牙更新前先中斷{self.link.KIND}連線")
        self.background(self._flash_ble, address, name, get_folder)

    def _flash_ble(self, address: str, name: str, get_folder):
        ble_ota = _import_ble_ota()
        if self.wait_link_closed():
            time.sleep(BLE_RECONNECT_GAP_S)   # 斷線後水杯要一下子才重新廣播
        with tempfile.TemporaryDirectory() as tmp:
            folder = get_folder(Path(tmp))
            try:
                data = ble_ota.find_bin(folder).read_bytes()
                new_ver = ble_ota.check_image(data)
                ble_ota.check_ota_capable(new_ver)
            except ble_ota.OtaError as e:
                raise CupError(str(e))
        self.log(f"[藍牙] 韌體 {new_ver}（{len(data) // 1024} KB）→ {name}")
        self.ui(self._ota_progress, 0, len(data), 0.0)

        def confirm(cur: str, new: str, bat: int) -> bool:
            battery = "未知（只插 USB？）" if bat == 0xFF else f"{bat}%"
            return self.ask_main("智慧水杯", f"用藍牙把 {name} 從 {cur} 更新成 {new}？\n\n電量 {battery}\n"
                                            "傳送約 30 秒～1 分鐘，期間水杯不要離開電腦旁邊。\n"
                                            "會保留校正值和還沒送給 App 的喝水事件；中途斷線舊韌體也不受影響。")

        def progress(acked: int, size: int, rate: float):
            self.ui(self._ota_progress, acked, size, rate)

        try:
            ver, rebooted_at = asyncio.run(ble_ota.update(data, address=address, confirm=confirm,
                                                          on_progress=progress, log=self.log))
        except ble_ota.OtaError as e:
            if str(e) == "已取消":
                self.log("[藍牙] 已取消")
                self.ui(self.ota_status.set, "已取消")
                return
            self.ui(self.ota_status.set, "更新失敗（舊韌體不受影響）")
            raise CupError(str(e))
        # 新韌體試用中：等它確認成功再放開按鈕（這段期間打開序列埠可能讓它退回舊版）
        wait_until = rebooted_at + ble_ota.CONFIRM_S + 5
        while time.monotonic() < wait_until:
            self.ui(self.ota_status.set, f"新韌體 {ver} 試用中，{wait_until - time.monotonic():.0f} 秒後確認 …")
            time.sleep(1)
        self.ui(self.ota_status.set, f"✓ 已更新成 {ver}")
        self.log(f"[藍牙] 更新完成：{name} 現在是 {ver}")
        self.ui(messagebox.showinfo, "智慧水杯", f"更新完成：{name} 現在是韌體 {ver}。")

    def _ota_progress(self, acked: int, size: int, rate: float):
        self.ota_pct.set(acked * 100 / size if size else 0)
        self.ota_status.set(f"{acked * 100 // max(size, 1)}%　{acked // 1024}／{size // 1024} KB　{rate:.1f} KB/s")

    # ---------------- 工具自我更新（cup_updater.py） ----------------
    def _cleanup_old_version(self):
        """上次更新留下的 .old（Windows 執行中的 exe 只能改名，要等下次啟動才刪得掉）"""
        try:
            updater.cleanup_old(updater.install_target(Path(sys.executable), sys.platform))
        except (OSError, updater.UpdateError) as e:
            self.log(f"[更新] 清理舊版失敗（不影響使用）：{e}")

    def check_update(self, auto: bool):
        if self.checking_update:
            return
        if self.busy:
            if auto:
                self.root.after(UPDATE_RETRY_MS, lambda: self.check_update(auto=True))
            return
        self.checking_update = True
        threading.Thread(target=self._check_update_thread, args=(auto,), daemon=True).start()

    def _check_update_thread(self, auto: bool):
        """背景執行緒：任何例外都記下來（打包成 --windowed 後沒有 stderr，不接住就無聲無息）"""
        try:
            self._check_update(auto)
        except Exception as e:   # 不預期的錯誤也要讓使用者看到
            self.log(f"[更新] 檢查工具更新發生錯誤：{e!r}")
            if not auto:
                self.ui(messagebox.showerror, "智慧水杯", f"檢查工具更新發生錯誤：{e!r}")
        finally:
            self.ui(self._check_finished)

    def _check_finished(self):
        self.checking_update = False

    def _check_update(self, auto: bool):
        if TOOL_VERSION == updater.DEV:
            self.log("[更新] 版號是 dev（讀不到 VERSION 或 main/ble_gatt_svr.h），不檢查更新")
            return
        try:
            u = updater.latest_update(TOOL_VERSION, sys.platform, self.opener)
        except updater.UpdateError as e:
            self.log(f"[更新] 檢查工具更新失敗：{e}")
            if not auto:
                self.ui(messagebox.showerror, "智慧水杯", f"檢查工具更新失敗：{e}")
            return
        if u is None:
            self.log(f"[更新] 工具 {TOOL_VERSION} 已經是最新版")
            if not auto:
                self.ui(messagebox.showinfo, "智慧水杯", f"工具 {TOOL_VERSION} 已經是最新版。")
            return
        self.log(f"[更新] 發現新版 {u.version}（目前 {TOOL_VERSION}）：{u.page_url}")
        if not FROZEN and auto:   # 從原始碼執行：自動檢查只記在紀錄，不跳視窗
            self.log("[更新] 從原始碼執行不會自動更新，git pull 即可")
            return
        self.ui(self._offer_update, u, auto)

    def _offer_update(self, u: updater.Update, auto: bool):
        # 燒錄、量測中一律延後；自動檢查連線中也延後（不打斷校正，沒寫入的量測值會不見）
        if self.busy or (auto and self.link):
            self.root.after(UPDATE_RETRY_MS, lambda: self._offer_update(u, auto))
            return
        if not FROZEN:
            if messagebox.askyesno("智慧水杯", f"有新版工具 {u.version}（目前 {TOOL_VERSION}）。\n\n"
                                              "從原始碼執行不會自動更新（git pull 即可）。要打開 Release 網頁嗎？"):
                webbrowser.open(u.page_url)
            return
        msg = (f"有新版工具 {u.version}（目前 {TOOL_VERSION}），要現在更新嗎？\n\n"
               "會下載新版、比對檔案雜湊，換好後自動重新啟動。")
        if self.link:
            msg += "\n\n注意：會中斷和水杯的連線，還沒按「寫入水杯」的量測值會消失。"
        if not messagebox.askyesno("智慧水杯", msg):
            return
        if self.link:
            self._disconnected("更新工具前先中斷連線")
        self.background(self._apply_update, u)

    def _apply_update(self, u: updater.Update):
        try:
            target = updater.install_target(Path(sys.executable), sys.platform)
            updater.apply_update(u, sys.platform, target, self.opener, log=self.log)
        except updater.UpdateError as e:
            raise CupError(f"{e}\n\n也可以到 {u.page_url} 手動下載。") from e
        self.log(f"[更新] 已換成 {u.version}，重新啟動")
        self.ui(self._restart, target)

    def _restart(self, target: Path):
        try:
            subprocess.Popen(updater.restart_command(sys.platform, target), env=updater.restart_env(os.environ))
        except OSError as e:
            self.log(f"[更新] 重新啟動失敗：{e}")
            messagebox.showerror("智慧水杯", f"已經更新，但重新啟動失敗（{e}），請手動打開 {target}")
            return
        self.on_close()

    def on_close(self):
        self.closing = True
        if self.link:
            self._close_link(self.link)   # 藍牙在背景斷，main() 結束前再等它一下
            self.link = None
        self.root.destroy()


def _import_ble_ota():
    """藍牙更新要 bleak；沒裝時給中文錯誤（用 Python 跑、沒裝 requirements 時）"""
    import importlib
    try:
        importlib.import_module("bleak")
        import ble_ota
    except ImportError as e:
        raise CupError(f"沒有藍牙套件（{e}）：pip install -r tools/requirements-cup-tool.txt")
    return ble_ota


def _ble_backend_module() -> str:
    if sys.platform == "darwin":
        return "bleak.backends.corebluetooth.client"
    if sys.platform == "win32":
        return "bleak.backends.winrt.client"
    return "bleak.backends.bluezdbus.client"


def self_test() -> int:
    """打包後（PyInstaller）檢查：esptool 的燒錄 stub 有包進去、介面建得起來。CI 也會跑"""
    import esptool
    stub = Path(esptool.__file__).parent / "targets" / "stub_flasher" / "1" / "esp32c6.json"
    if not stub.exists():
        print(f"缺少 {stub}（PyInstaller 要加 --collect-data esptool）")
        return 1
    if FROZEN and TOOL_VERSION == updater.DEV:
        print("打包後讀不到 VERSION（PyInstaller 要加 --add-data VERSION:.），自動更新會失效")
        return 1
    updater.asset_name(sys.platform)   # 這個平台要有對應的 Release 檔名
    # 藍牙更新：bleak 和這個平台的 backend 要包進去（PyInstaller 漏掉時要到使用者按下去才會發現）
    import importlib
    try:
        import ble_ota
        importlib.import_module(_ble_backend_module())
    except Exception as e:
        print(f"藍牙套件沒有包進去：{e!r}")
        return 1
    root = tk.Tk()
    root.withdraw()
    App(root, auto_update_check=False)
    root.update()
    root.destroy()
    print(f"self-test OK：工具 {TOOL_VERSION}、esptool {esptool.__version__}、藍牙（bleak，{_ble_backend_module()}）、"
          f"藍牙更新最低韌體 {'.'.join(map(str, ble_ota.MIN_OTA_VERSION))}、序列埠 {len(list_ports())} 個")
    return 0


def main():
    if "--self-test" in sys.argv:
        sys.exit(self_test())
    root = tk.Tk()
    if sys.platform.startswith("linux"):   # Linux 預設主題太舊，換 clam
        with contextlib.suppress(tk.TclError):
            ttk.Style().theme_use("clam")
    app = App(root, auto_update_check="--no-update-check" not in sys.argv)
    root.mainloop()
    app.wait_link_closed()


if __name__ == "__main__":
    main()
