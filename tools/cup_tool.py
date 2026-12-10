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
        root.minsize(760, 640)
        self.link: _LinkBase | None = None
        self.link_closer: threading.Thread | None = None   # 背景關藍牙連線的執行緒
        self.ui_q: queue.Queue = queue.Queue()
        self.busy = False
        self.closing = False          # 視窗關掉後，佇列裡剩下的介面更新都不做
        self.checking_update = False  # 同時只查一次，避免跳兩個更新對話框
        self.empty: dict | None = None
        self.full: dict | None = None
        self.device_cal: tuple[int, int] | None = None
        self.default_cal: tuple[int, int] | None = None
        self.last_ping = 0.0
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
        top = ttk.LabelFrame(self.root, text="1. 連線")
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

        live = ttk.LabelFrame(self.root, text="即時讀值")
        live.pack(fill="x", **pad)
        self.pct_var = tk.StringVar(value="--")
        self.live_var = tk.StringVar(value="")
        ttk.Label(live, textvariable=self.pct_var, font=("TkDefaultFont", 32, "bold"), width=7, anchor="e").grid(
            row=0, column=0, rowspan=2, padx=10)
        ttk.Label(live, textvariable=self.live_var).grid(row=0, column=1, sticky="w")
        ttk.Label(live, text="水位用水杯目前的校正值換算；校正時看電極0 的數字").grid(row=1, column=1, sticky="w")

        cal = ttk.LabelFrame(self.root, text="2. 校正")
        cal.pack(fill="x", **pad)
        tips = ("杯子擦乾、壓到保護套底部、直立放在桌上，手離開再按。\n"
                "滿杯 = 水面和主條銅箔的頂端切齊（倒更滿讀值會偏）。")
        ttk.Label(cal, text=tips, foreground="#555").grid(row=0, column=0, columnspan=4, sticky="w", padx=6, pady=4)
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

        fw = ttk.LabelFrame(self.root, text="3. 燒錄韌體（會保留 flash 裡的校正值和未確認的喝水事件）")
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

        logf = ttk.LabelFrame(self.root, text="紀錄")
        logf.pack(fill="both", expand=True, **pad)
        self.log_text = tk.Text(logf, height=12, wrap="word", state="disabled")
        sb = ttk.Scrollbar(logf, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self._update_buttons()

    def _update_buttons(self):
        connected = self.link is not None and not self.busy
        for b in (self.empty_btn, self.full_btn, self.write_btn, self.reset_btn):
            b.state(["!disabled"] if connected else ["disabled"])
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
        self.pct_var.set(f"{float(d.get('pct', 0)):.0f}%")
        self.live_var.set(f"電極0 {d.get('e0')}　電極1（杯底 RL）{d.get('e1')}　"
                          f"姿態 {POSES.get(d.get('pose', 'unknown'), '?')}{'（移動中）' if d.get('moving') == '1' else ''}")

    # ---------------- 校正 ----------------
    def measure(self, which: str):
        self.background(self._measure, which)

    def _measure(self, which: str):
        name = "空杯" if which == "empty" else "滿杯"
        self.log(f"[校正] 量{name} {MEASURE_MS / 1000:.0f} 秒，杯子不要動 …")
        d = self.link.request(f"MEASURE {MEASURE_MS}", "@MEAS", timeout=MEASURE_MS / 1000 + 8)
        m = {k: float(v) for k, v in d.items()}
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
        src = "flash 裡的值" if d.get("src") == "nvs" else "程式預設值"
        cur = self.status_var.get().split(" · 目前校正值")[0]
        self.status_var.set(f"{cur} · 目前校正值 空杯 {d['empty']}、滿杯 {d['full']}（{src}）")
        messagebox.showinfo("智慧水杯", f"完成。水杯現在的校正值：空杯 {d['empty']}、滿杯 {d['full']}。\n"
                                       "看上面的即時水位驗證（空杯約 0%、滿杯約 100%）。")

    # ---------------- 燒錄 ----------------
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
