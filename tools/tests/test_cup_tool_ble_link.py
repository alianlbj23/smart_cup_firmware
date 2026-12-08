"""cup_tool.BleCupLink：藍牙校正連線（韌體 0.8.0 起）。用假的 bleak（不需要真的藍牙）模擬水杯"""
import asyncio
import sys
import threading
import time
import types

import pytest

import cup_tool
from cup_tool import BleCupLink, CupError, TOOL_CHR_UUID, TOOL_SVC_UUID

ADDR = "AA:BB:CC:DD:EE:FF"
PONG = "@PONG fw=0.8.0 name=SmartCup-E0CE empty=480 full=356 src=nvs"


class FakeCup:
    """假水杯：收到指令（字串）→ 回傳要 Notify 的內容（list），None 表示不回應"""

    def __init__(self, services=(TOOL_SVC_UUID,), connect_error=None, write_hangs=False):
        self.services = services
        self.connect_error = connect_error
        self.write_hangs = write_hangs
        self.writes: list[tuple[str, bytes, bool]] = []
        self.client = None
        self.ignore_pings = 0

    def reply(self, cmd: str):
        if cmd == "PING":
            if self.ignore_pings > 0:
                self.ignore_pings -= 1
                return None
            return [PONG]
        if cmd.startswith("CAL SET"):
            _, _, e, f = cmd.split()
            if int(e) - int(f) < 20:
                return ["@ERR bad values"]
            return [f"@CAL empty={e} full={f} src=nvs def_empty=480 def_full=356"]
        if cmd == "LIVE 1":
            return ["@OK LIVE 1", "@LIVE e0=470 e1=300 pct=8.1 pose=upright moving=0"]
        if cmd == "SILENT":
            return None
        return ["@ERR unknown"]


def install_fake_bleak(monkeypatch, cup: FakeCup):
    class FakeClient:
        def __init__(self, address, disconnected_callback=None, timeout=10.0):
            assert address == ADDR
            self.disconnected_callback = disconnected_callback
            self.timeout = timeout
            self.is_connected = False
            self.services = []
            self.notify = None
            self.loop_thread = None
            cup.client = self

        async def connect(self):
            self.loop_thread = threading.current_thread()
            if cup.connect_error:
                raise cup.connect_error
            self.is_connected = True
            self.services = [types.SimpleNamespace(uuid=u.upper()) for u in cup.services]

        async def start_notify(self, uuid, callback):
            assert uuid == TOOL_CHR_UUID and self.is_connected
            self.notify = callback

        async def write_gatt_char(self, uuid, data, response=False):
            assert threading.current_thread() is self.loop_thread   # 都在同一個藍牙執行緒
            assert uuid == TOOL_CHR_UUID
            if not self.is_connected:
                raise RuntimeError("not connected")
            cup.writes.append((uuid, bytes(data), response))
            if cup.write_hangs:
                await asyncio.sleep(3600)
            out = cup.reply(bytes(data).decode())
            if out:   # Notify 在寫入回應之後才到（和真的一樣）
                loop = asyncio.get_running_loop()
                for line in out:
                    loop.call_soon(self.notify, None, bytearray(line.encode()))

        async def disconnect(self):
            assert threading.current_thread() is self.loop_thread
            if self.is_connected:
                self.is_connected = False
                if self.disconnected_callback:
                    self.disconnected_callback(self)

        def drop(self):
            """模擬水杯離太遠：從藍牙執行緒呼叫斷線 callback"""
            self.is_connected = False
            self.disconnected_callback(self)

    mod = types.ModuleType("bleak")
    mod.BleakClient = FakeClient
    monkeypatch.setitem(sys.modules, "bleak", mod)


@pytest.fixture
def cup(monkeypatch):
    c = FakeCup()
    install_fake_bleak(monkeypatch, c)
    return c


class Recorder:
    def __init__(self):
        self.live: list[dict] = []
        self.text: list[str] = []


def connect(rec: Recorder | None = None) -> BleCupLink:
    rec = rec or Recorder()
    return BleCupLink(ADDR, on_live=rec.live.append, on_text=rec.text.append, connect_timeout=5)


def sent(cup: FakeCup) -> list[bytes]:
    return [data for _, data, _ in cup.writes]


def test_connect_ping_and_close(cup):
    link = connect()
    try:
        assert link.alive
        assert link.wait_ready() == {"fw": "0.8.0", "name": "SmartCup-E0CE", "empty": "480", "full": "356",
                                     "src": "nvs"}
        assert cup.writes == [(TOOL_CHR_UUID, b"PING", True)]   # 一個指令一次寫入、要回應、沒有換行
    finally:
        link.close()
    assert not link.alive
    assert sent(cup)[-1] == b"LIVE 0"          # 關之前停 LIVE
    assert not cup.client.is_connected
    assert not link.thread.is_alive()
    link.close()                                # 重複關沒關係


def test_request_returns_tag_and_live_goes_to_on_live(cup):
    rec = Recorder()
    link = connect(rec)
    try:
        assert link.request("LIVE 1", "@OK") == {}
        d = link.request("CAL SET 470 350", "@CAL")
        assert d["empty"] == "470" and d["full"] == "350"
        assert sent(cup)[-1] == b"CAL SET 470 350"
    finally:
        link.close()
    assert rec.live == [{"e0": "470", "e1": "300", "pct": "8.1", "pose": "upright", "moving": "0"}]


def test_err_reply_raises_cup_error(cup):
    link = connect()
    try:
        with pytest.raises(CupError, match="^bad values$"):
            link.request("CAL SET 400 390", "@CAL")
    finally:
        link.close()


def test_no_reply_times_out(cup):
    link = connect()
    try:
        t0 = time.time()
        with pytest.raises(CupError, match="水杯沒有回應「SILENT」"):
            link.request("SILENT", "@OK", timeout=0.5)
        assert time.time() - t0 < 2
    finally:
        link.close()


def test_wait_ready_retries_ping(cup, monkeypatch):
    monkeypatch.setattr(BleCupLink, "READY_PING_S", 0.2)
    cup.ignore_pings = 2
    link = connect()
    try:
        assert link.wait_ready()["fw"] == "0.8.0"
        assert sent(cup) == [b"PING"] * 3
    finally:
        link.close()


def test_wait_ready_gives_up(cup, monkeypatch):
    monkeypatch.setattr(BleCupLink, "READY_PING_S", 0.2)
    cup.ignore_pings = 100
    link = connect()
    try:
        with pytest.raises(CupError, match="0.8.0"):
            link.wait_ready(timeout=0.7)
    finally:
        link.close()


def test_notify_handling_like_serial(cup):
    """和 USB 一樣：@ 前面有雜訊也認得、一般文字給 on_text、空行忽略；一個 Notify 有多行也照拆"""
    rec = Recorder()
    link = connect(rec)
    try:
        link._on_notify(None, bytearray(b"xx@CAL empty=1 full=0"))
        link._on_notify(None, bytearray("[校正] 你好\n\n@LIVE e0=1 pct=2".encode()))
        link._on_notify(None, bytearray(b"@lower case is text"))
        assert link.replies.get_nowait() == "@CAL empty=1 full=0"
        assert link.replies.empty()
        assert rec.text == ["[校正] 你好", "@lower case is text"]
        assert rec.live == [{"e0": "1", "pct": "2"}]
    finally:
        link.close()


def test_old_firmware_without_tool_service(monkeypatch):
    cup = FakeCup(services=("3c8b0001-efc1-4061-946c-e5916790df93", "3c8b0010-efc1-4061-946c-e5916790df93"))
    install_fake_bleak(monkeypatch, cup)
    with pytest.raises(CupError, match="不支援藍牙校正（要 0.8.0 以上）"):
        connect()
    assert not cup.client.is_connected          # 連上了也要斷開
    assert not any(t.name == "ble-cup-link" and t.is_alive() for t in threading.enumerate())


def test_connect_error_is_chinese_cup_error(monkeypatch):
    cup = FakeCup(connect_error=RuntimeError("Device with address AA:BB was not found"))
    install_fake_bleak(monkeypatch, cup)
    with pytest.raises(CupError, match="藍牙連不上水杯.*手機 App"):
        connect()
    assert not any(t.name == "ble-cup-link" and t.is_alive() for t in threading.enumerate())


def test_disconnect_callback_marks_dead(cup):
    link = connect()
    try:
        link.loop.call_soon_threadsafe(cup.client.drop)
        deadline = time.time() + 2
        while link.alive and time.time() < deadline:
            time.sleep(0.01)
        assert not link.alive
        with pytest.raises(CupError, match="藍牙已經斷開"):
            link.request("PING", "@PONG")
    finally:
        link.close()


def test_dead_while_waiting_reply_raises(cup):
    link = connect()
    try:
        threading.Timer(0.2, lambda: link.loop.call_soon_threadsafe(cup.client.drop)).start()
        with pytest.raises(CupError, match="藍牙已經斷開"):
            link.request("SILENT", "@OK", timeout=5)
    finally:
        link.close()


def test_too_long_command_rejected(cup):
    link = connect()
    try:
        with pytest.raises(CupError, match="指令太長"):
            link.send("X" * 64)
        assert cup.writes == []
    finally:
        link.close()


def test_write_that_never_answers_does_not_hang(cup, monkeypatch):
    monkeypatch.setattr(BleCupLink, "WRITE_TIMEOUT_S", 0.3)
    monkeypatch.setattr(BleCupLink, "CLOSE_TIMEOUT_S", 3.0)
    link = connect()
    cup.write_hangs = True
    t0 = time.time()
    with pytest.raises(CupError, match="送指令逾時"):
        link.request("PING", "@PONG", timeout=1)
    link.close()                                # LIVE 0 也寫不完：最多等 1.5 秒就斷線
    assert time.time() - t0 < 4
    assert not cup.client.is_connected
    assert not link.thread.is_alive()


def test_serial_and_ble_share_request_logic():
    assert cup_tool.CupLink.request is BleCupLink.request
    assert cup_tool.CupLink.wait_ready is BleCupLink.wait_ready
    assert cup_tool.CupLink.READY_TIMEOUT_S == cup_tool.READY_TIMEOUT_S   # USB 的等待時間沒變


class FakeSerial:
    """假序列埠：read() 依序吐出 chunks，write() 收到指令就排進要回的內容"""

    def __init__(self):
        self.chunks = [b"boot log\r\nI (5) smart_cup: hi\n@PO", b"NG fw=0.8.0 name=- empty=480 full=356 src=default\n",
                       b"@LIVE e0=480 pct=0 pose=upright moving=0\n"]
        self.written = b""
        self.lock = threading.Lock()

    def open(self):
        pass

    def read(self, n):
        time.sleep(0.01)
        with self.lock:
            return self.chunks.pop(0) if self.chunks else b""

    def write(self, data):
        self.written += data
        if data == b"CAL?\n":
            with self.lock:
                self.chunks.append(b"@CAL empty=480 full=356 src=default\n")

    def flush(self):
        pass

    def close(self):
        pass


def test_serial_link_still_splits_lines(monkeypatch):
    """USB 的 CupLink 改成共用 _handle_line 後行為不變：跨 chunk 的行、雜訊、@LIVE、一般文字"""
    fake = FakeSerial()
    monkeypatch.setattr(cup_tool.serial, "Serial", lambda: fake)
    rec = Recorder()
    link = cup_tool.CupLink("/dev/fake", on_live=rec.live.append, on_text=rec.text.append)
    try:
        deadline = time.time() + 2
        while not rec.live and time.time() < deadline:
            time.sleep(0.01)
        assert link.replies.get_nowait().startswith("@PONG fw=0.8.0")
        assert link.request("CAL?", "@CAL")["src"] == "default"
        assert fake.written == b"CAL?\n"            # USB 每行加換行
    finally:
        link.close()
    assert rec.text == ["boot log", "I (5) smart_cup: hi"]
    assert rec.live == [{"e0": "480", "pct": "0", "pose": "upright", "moving": "0"}]
    assert fake.written.endswith(b"LIVE 0\n")
