#!/usr/bin/env python3
"""用藍牙記錄水杯的電池電壓（0.9.1 起的 BATLOG 指令），調充電判斷的門檻用。

  python3 tools/bat_log.py --out bat.csv                  # 連上、每 5 分鐘把新紀錄存進 CSV
  python3 tools/bat_log.py --out bat.csv --wake 5:20      # 另外每 20 分鐘讓水杯醒著 5 分鐘（模擬有人在用）

水杯每量一次電池（活動中 10 秒、休眠中 30 秒）就在 RAM 記一筆，最多 720 筆，重開機清掉。
這支程式連著水杯（同時訂閱喝水資料，跟手機 App 一樣，休眠中也不會被斷線），定時讀新的紀錄。
CSV 欄位：電腦時間、序號、水杯時間（秒）、電壓（mV）、USB 接電腦、休眠中、充電判斷（0 未知、1 沒在充電、2 充電中）
斷線會自動重連；中間漏掉的紀錄只要還在水杯的 720 筆裡就補得回來。Ctrl+C 結束。
"""
import argparse
import asyncio
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ble_ota import UUID, find_cup  # noqa: E402

TOOL_CHR_UUID = "3c8b0021-efc1-4061-946c-e5916790df93"
DATA_UUID = UUID.format(0x03)
CHG_WORDS = {0: "未知", 1: "沒在充電", 2: "充電中"}


class Logger:
    def __init__(self, out: Path):
        self.out = out
        self.next_seq = 0
        self.replies: asyncio.Queue = asyncio.Queue()
        new = not out.exists() or out.stat().st_size == 0
        self.f = open(out, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(["host_time", "seq", "cup_t_s", "mv", "usb", "doze", "chg"])
        else:
            # 接著上次的檔案：從最後一筆的下一個序號開始（水杯重開機過的話序號會從 0 重來，見 poll）
            rows = list(csv.reader(open(out)))
            if len(rows) > 1:
                self.next_seq = int(rows[-1][1]) + 1
        self.last_chg = None
        self.last_mv = None

    def on_notify(self, _h, data: bytearray):
        text = bytes(data).decode("utf-8", "replace").strip()
        if text.startswith("@"):
            self.replies.put_nowait(text)

    async def cmd(self, client, line: str, want: str, timeout: float = 5.0) -> str:
        while not self.replies.empty():
            self.replies.get_nowait()
        await client.write_gatt_char(TOOL_CHR_UUID, (line + "\n").encode(), response=True)
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise TimeoutError(f"{line} 沒有回覆")
            r = await asyncio.wait_for(self.replies.get(), left)
            if r.startswith(want) or r.startswith("@ERR"):
                return r

    async def poll(self, client) -> int:
        got = 0
        while True:
            r = await self.cmd(client, f"BATLOG {self.next_seq}", "@BATLOG")
            if r.startswith("@ERR"):
                raise RuntimeError(f"水杯不支援 BATLOG（要 0.9.1 以上）：{r}")
            kv = dict(p.split("=", 1) for p in r.split()[1:] if "=" in p)
            frm, nxt = int(kv["from"]), int(kv["next"])
            if frm > self.next_seq:
                print(f"  ⚠ 漏掉 {frm - self.next_seq} 筆（水杯的紀錄已經被蓋掉）")
            if nxt < self.next_seq:
                print("  ⚠ 水杯重開機過（序號變小），從頭讀")
                self.next_seq = 0
                continue
            now = time.strftime("%Y-%m-%d %H:%M:%S")
            items = [x for x in kv.get("d", "").split(";") if x]
            for i, item in enumerate(items):
                t_s, mv, fl = (int(v) for v in item.split(","))
                chg = (fl >> 2) & 3
                self.w.writerow([now, frm + i, t_s, mv, fl & 1, (fl >> 1) & 1, chg])
                self.last_mv = mv
                if chg != self.last_chg:
                    print(f"  {now} 充電判斷 → {CHG_WORDS.get(chg, chg)}（{mv} mV，{'USB' if fl & 1 else ''}"
                          f"{'休眠' if fl & 2 else '活動'}）")
                    self.last_chg = chg
                got += 1
            self.f.flush()
            self.next_seq = nxt
            if nxt == frm:
                return got


async def run(args):
    from bleak import BleakClient
    lg = Logger(Path(args.out))
    wake = None
    if args.wake:
        on_min, period_min = (float(x) for x in args.wake.split(":"))
        wake = (on_min * 60, period_min * 60)
    t0 = time.monotonic()
    while True:
        try:
            dev = await find_cup(args.name, args.address, timeout=30)
            print(f"連線 {dev.name or dev.address} …")
            async with BleakClient(dev, timeout=20) as client:
                await client.start_notify(TOOL_CHR_UUID, lg.on_notify)
                try:
                    await client.start_notify(DATA_UUID, lambda *_: None)   # 跟 App 一樣訂閱，休眠中不會被當成閒置斷掉
                except Exception as e:  # noqa: BLE001
                    print(f"  （訂閱喝水資料失敗：{e}）")
                print(" ", await lg.cmd(client, "PING", "@PONG"))
                last_poll = 0.0
                while client.is_connected:
                    now = time.monotonic()
                    if wake and (now - t0) % wake[1] < wake[0]:
                        await lg.cmd(client, "PING", "@PONG")   # 有指令就保持醒著 60 秒
                    if now - last_poll >= args.poll:
                        n = await lg.poll(client)
                        last_poll = now
                        print(f"  {time.strftime('%H:%M:%S')} +{n} 筆 · {lg.last_mv} mV · "
                              f"{CHG_WORDS.get(lg.last_chg, '?')}")
                    await asyncio.sleep(20)
        except KeyboardInterrupt:
            raise
        except Exception as e:  # noqa: BLE001
            print(f"  {time.strftime('%H:%M:%S')} 斷線／錯誤：{e}，10 秒後重連")
            await asyncio.sleep(10)


def main():
    ap = argparse.ArgumentParser(description="用藍牙記錄水杯的電池電壓（BATLOG，0.9.1 起）")
    ap.add_argument("--out", required=True, help="CSV 檔（已經存在就接著寫）")
    ap.add_argument("--name", help="水杯名稱，例如 SmartCup-E0CE")
    ap.add_argument("--address", help="水杯的藍牙位址")
    ap.add_argument("--poll", type=float, default=300, help="多久讀一次新紀錄（秒，預設 300；讀紀錄不會讓水杯醒著）")
    ap.add_argument("--wake", help="開:週期（分鐘），例如 5:20 = 每 20 分鐘讓水杯醒著 5 分鐘")
    args = ap.parse_args()
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\n結束")


if __name__ == "__main__":
    main()
