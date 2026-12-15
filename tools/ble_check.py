"""模擬 App 的 BLE 流程：掃描 → 連線 → 對時 → 讀電量 → 訂閱 → 收封包並 ACK（ATTITUDE、WATER_LIVE、DETECT 不 ACK）→ 統計。

Device Status（韌體 0.4.0 起 10 bytes、0.9.0 起 11 bytes、0.9.10 起 13 bytes）會印出杯子自己回報的 BLE 位址，
並和掃描到的位址比對（Linux／Windows 掃描到的就是 BLE 位址；macOS 給的是 UUID，沒辦法比），
還有充電旗標（byte 10）和滿杯 mL（bytes 11..12，電子秤對照表的 100% 水量；0 = 只有兩點校正）。

DRINK_EVENT（0x07）每一筆都印出來。預設「不」回 ACK：韌體收到 3-byte ACK [0x07, seq 低 8 bits, seq 高 3 bits]
就把那一筆從 flash 刪掉，對著住民每天在用的杯子跑這個工具會把紀錄偷走（App 再也收不到）。
要測 ACK 流程（測試用的杯子）才加 --ack。沒回 ACK 時韌體會重送（2 秒逾時、最多重試 3 次），下次連線再補傳，紀錄不會少。

WATER（0x02，穩定水位，每秒一次）和 WATER_LIVE（0x08，即時水位，韌體 0.9.9 起，直立時每 200 ms 一次）
只在數值變了才印一行（不會被每秒 5 筆洗版），方便對照：倒水時 0x08 馬上跟著變、0x02 等放穩才變。

DETECT（0x09，韌體 0.9.10 起，喝水偵測的進度）只在階段改變時印一行（拿起中、確認中每秒會送一筆，不重複印）。

  python tools/ble_check.py 10            # 收 10 秒（不回 0x07 的 ACK，事件留在水杯裡）
  python tools/ble_check.py 30 --ack      # 回 0x07 的 ACK（會從水杯 flash 刪掉事件：只對測試用的杯子用）
  （--no-ack 是舊的參數，現在本來就不回，留著相容）
"""
import argparse, asyncio, struct, sys, time
from collections import Counter
from bleak import BleakScanner, BleakClient

SVC = "3c8b0001-efc1-4061-946c-e5916790df93"
TIME = "3c8b0002-efc1-4061-946c-e5916790df93"
DATA = "3c8b0003-efc1-4061-946c-e5916790df93"
ACK = "3c8b0004-efc1-4061-946c-e5916790df93"
STATUS = "3c8b0005-efc1-4061-946c-e5916790df93"
POSES = ["未知", "直立", "傾斜", "飲用中", "倒下"]
MSG_DRINK_EVENT = 0x07
MSG_WATER = 0x02
MSG_ATTITUDE = 0x05
MSG_WATER_LIVE = 0x08
MSG_DETECT = 0x09
NO_ACK = (MSG_ATTITUDE, MSG_WATER_LIVE, MSG_DETECT)   # App 不回 ACK 的即時資料
DETECT_PHASES = {
    0: "idle（放穩了，沒有待確認）",
    1: "lifted（拿起／傾斜／移動中）",
    2: "settling（放回直立，等放穩結算）",
    3: "rise_pending（直立不動的加水確認中）",
    4: "drop_pending（直立不動的喝水確認中）",
    5: "paused（不偵測：校正工具在用／插拔線後等讀值穩定）",
    6: "result_none（結算完，沒有事件）",
}

ap = argparse.ArgumentParser(description="用電腦模擬 App 測試 SmartCup BLE")
ap.add_argument("seconds", nargs="?", type=float, default=10, help="收幾秒（預設 10）")
ap.add_argument("--ack", action="store_true",
                help="回 DRINK_EVENT（0x07）的 3-byte ACK。水杯收到就從 flash 刪掉那一筆，App 再也收不到："
                     "只對測試用的杯子用")
ap.add_argument("--no-ack", action="store_true", help="（舊參數，現在預設就不回 0x07 的 ACK；留著相容，沒有作用）")
ARGS = ap.parse_args()
SECONDS = ARGS.seconds


def fmt_time(ts: int) -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ts))


def fmt_status(st: bytes, scan_addr: str = "") -> str:
    """Device Status：[電量, major, minor, patch]，長度 ≥ 10 時後面 6 bytes 是 BLE 位址（顯示順序，最高位元組在前），
    長度 ≥ 11 時 byte 10 是旗標（充電狀態），長度 ≥ 13 時 bytes 11..12 是滿杯 mL（uint16 LE）。"""
    if len(st) < 4:
        return f"Device Status: {list(st)}（長度 {len(st)}，少於 4 bytes，格式不對）"
    bat = "未知" if st[0] == 0xFF else f"{st[0]}%"
    text = f"Device Status: {list(st)}（電量 {bat}，韌體 {st[1]}.{st[2]}.{st[3]}"
    if len(st) >= 10:
        addr = ":".join(f"{b:02X}" for b in st[4:10])
        text += f"，位址 {addr}"
        scan = scan_addr.upper()
        if len(scan) == 17 and scan.count(":") == 5:   # 掃描到的是 BLE 位址（不是 macOS 的 UUID）才比對
            text += "，和掃描到的位址一致" if scan == addr else f"，和掃描到的位址 {scan} 不一致！"
    else:
        text += "，沒有位址：韌體 0.4.0 以前，或位址還沒準備好"
    if len(st) >= 11:
        flags = st[10]
        chg = ("充電中" if flags & 0x01 else "沒在充電") if flags & 0x02 else "充電狀態未知"
        text += f"，{chg}"
    if len(st) >= 13:
        full_ml = st[11] | (st[12] << 8)
        text += f"，滿杯 {full_ml} mL（電子秤對照表）" if full_ml else "，滿杯 mL 未知（只有兩點校正）"
    elif len(st) >= 10:
        text += "，沒有滿杯 mL（韌體 0.9.9 以前）"
    return text + "）"


def decode_drink_event(v: int, ts: int) -> str:
    a = (v & 0xFF) / 2
    b = ((v >> 8) & 0xFF) / 2
    kind = {0: "喝水", 1: "加水"}.get((v >> 16) & 0x3, f"保留({(v >> 16) & 0x3})")
    saw = (v >> 18) & 1
    too_long = (v >> 19) & 1
    time_unknown = (v >> 20) & 1
    seq = v >> 21
    flags = []
    flags.append("有飲用姿態" if saw else "沒有飲用姿態")
    if too_long:
        flags.append("過程太久")
    when = "時間未知" if time_unknown else f"開始 {fmt_time(ts)}"
    return f"DRINK_EVENT seq {seq} {kind} {a:.1f}% → {b:.1f}%（{'、'.join(flags)}，{when}）"


def decode_detect(v: int) -> tuple[int, str]:
    """0x09 DETECT：bits 2..0 階段、bit 3 saw_drinking、bits 11..4 參考水位、bits 19..12 目前水位（0.5%）、
    bits 25..20 倒數秒數（63 = 沒有）"""
    phase = v & 0x7
    saw = (v >> 3) & 1
    ref = ((v >> 4) & 0xFF) / 2
    level = ((v >> 12) & 0xFF) / 2
    cd = (v >> 20) & 0x3F
    text = f"DETECT {DETECT_PHASES.get(phase, f'未知階段 {phase}')} 參考 {ref:.1f}% 目前 {level:.1f}%"
    if saw:
        text += " 有飲用姿態"
    if cd != 63:
        text += f"，{cd} 秒後有結果"
    if v >> 26:
        text += f"（保留位元不是 0：0x{v >> 26:x}）"
    return phase, text


def water_pct(v: int) -> float:
    """0x02 WATER、0x08 WATER_LIVE 的 value：bits 24..0 = 25-bit 分數"""
    return (v & ((1 << 25) - 1)) / ((1 << 25) - 1) * 100


def decode(b: bytes):
    t, v, ts = struct.unpack("<BII", b)
    if t == MSG_WATER:
        return t, f"WATER {water_pct(v):.2f}% 刻度 {(v >> 25) & 0xF}", ts
    if t == MSG_WATER_LIVE:
        return t, f"WATER_LIVE 即時 {water_pct(v):.2f}% 刻度 {(v >> 25) & 0xF}", ts
    if t == 3:
        return t, f"RAW {v}", ts
    if t == 4:
        return t, f"POSE {POSES[(v >> 16) & 0xFF] if ((v >> 16) & 0xFF) < 5 else '?'} 傾斜 {(v & 0xFFFF) / 10:.1f}° 移動 {(v >> 24) & 0xFF}", ts
    if t == 5:
        p, r = struct.unpack("<hh", struct.pack("<I", v))
        return t, f"ATTITUDE pitch {p / 10:+.1f}° roll {r / 10:+.1f}°", ts
    if t == 6:
        state = {0: "活動中", 1: "休眠中"}.get(v & 0xFF, f"未知({v & 0xFF})")
        return t, f"STATE {state}（已 {v >> 8} 秒）", ts
    if t == MSG_DRINK_EVENT:
        return t, decode_drink_event(v, ts), ts
    if t == MSG_DETECT:
        return t, decode_detect(v)[1], ts
    return t, f"type 0x{t:02x} value {v}", ts


async def main():
    print("掃描中…")
    dev = await BleakScanner.find_device_by_filter(
        lambda d, ad: (d.name or "").startswith("SmartCup-") or SVC in [u.lower() for u in ad.service_uuids],
        timeout=15)
    if dev is None:
        sys.exit("找不到 SmartCup")
    print(f"找到 {dev.name} {dev.address}")
    async with BleakClient(dev) as c:
        svc_uuids = [s.uuid for s in c.services]
        print("Service 存在:", SVC in svc_uuids)
        now = int(time.time())
        await c.write_gatt_char(TIME, struct.pack("<I", now), response=True)
        st = await c.read_gatt_char(STATUS)
        print(fmt_status(bytes(st), dev.address))
        counts = Counter()
        last = {}
        first_ts = []
        drink_seen = {}
        water_last = {}   # 0x02、0x08 上次印出的 value（數值變了才印）
        detect_last = [None]   # 0x09 上次印出的階段（階段變了才印）

        t_start = time.time()

        async def on_data(_, data: bytearray):
            t, text, ts = decode(bytes(data))
            if t in (6, MSG_DRINK_EVENT):   # 狀態改變、喝水事件很重要，每一筆都印出來
                print(f"  {time.time() - t_start:5.1f}s  {text}", flush=True)
            elif t in (MSG_WATER, MSG_WATER_LIVE):   # 水位：數值變了才印
                v = struct.unpack_from("<I", data, 1)[0]
                if water_last.get(t) != v:
                    water_last[t] = v
                    print(f"  {time.time() - t_start:5.1f}s  {text}", flush=True)
            elif t == MSG_DETECT:   # 偵測進度：階段變了才印（拿起中、確認中每秒一筆）
                phase = struct.unpack_from("<I", data, 1)[0] & 0x7
                if detect_last[0] != phase:
                    detect_last[0] = phase
                    print(f"  {time.time() - t_start:5.1f}s  {text}", flush=True)
            counts[t] += 1
            last[t] = text
            if not first_ts and t != MSG_DRINK_EVENT:   # 0x07 的時間戳是事件開始時間，不拿來比對時
                first_ts.append(ts)
            if t == MSG_DRINK_EVENT:
                v = struct.unpack_from("<I", data, 1)[0]
                seq = v >> 21
                if not ARGS.ack:
                    print(f"          （沒回 seq {seq} 的 ACK：事件留在水杯 flash，App 下次連線會收到；要回 ACK 加 --ack）",
                          flush=True)
                else:
                    await c.write_gatt_char(ACK, bytes([MSG_DRINK_EVENT, seq & 0xFF, (seq >> 8) & 0x07]), response=True)
                    seen = drink_seen.setdefault(seq, 0)
                    drink_seen[seq] = seen + 1
                    print(f"          已回 ACK [0x07, 0x{seq & 0xFF:02x}, 0x{(seq >> 8) & 0x07:02x}]"
                          + ("（重複收到，可能是 ACK 晚到）" if seen else ""), flush=True)
            elif t not in NO_ACK:
                await c.write_gatt_char(ACK, b"\x01", response=True)

        await c.start_notify(DATA, on_data)
        await asyncio.sleep(SECONDS)
        await c.stop_notify(DATA)
        print(f"{SECONDS:.0f} 秒內收到：", {f"0x{k:02x}": v for k, v in sorted(counts.items())})
        if not counts[MSG_DETECT]:
            print("  沒收到 DETECT（0x09）：韌體 0.9.10 以前，或沒有 IMU")
        if counts[MSG_WATER_LIVE]:
            print(f"  WATER_LIVE（0x08）平均每秒 {counts[MSG_WATER_LIVE] / SECONDS:.1f} 筆（直立時約 5 筆）")
        else:
            print("  沒收到 WATER_LIVE（0x08）：韌體 0.9.9 以前、杯子不是直立，或在休眠中")
        for k in sorted(last):
            print("  最後一筆", last[k])
        if first_ts:
            print(f"  封包時間戳與對時差 {first_ts[0] - now} 秒")

asyncio.run(main())
