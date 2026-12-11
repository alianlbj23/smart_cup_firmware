"""校正工具的插拔偏移測試：分段平均、插拔偏移、結論文字"""
import cup_tool as ct


def seg(note, plug, mean):
    return {"note": note, "plug": plug, "stat": None if mean is None else {"mean": mean}}


def test_segment_drops_settle_time_and_needs_enough_samples():
    start = 100.0
    samples = [(100.5, 690.0), (101.0, 695.0)] + [(102.0 + i * 0.5, 720.0 + i % 2) for i in range(6)]
    s = ct.plug_segment(samples, start)
    assert s["n"] == 6 and s["min"] == 720 and s["max"] == 721
    assert abs(s["mean"] - 720.5) < 1e-9
    assert ct.plug_segment(samples[:4], start) is None   # 開頭 2 秒後只剩 2 筆


def test_offsets_pair_adjacent_plug_changes_of_same_water():
    segs = [seg("空杯", False, 720), seg("空杯", True, 705), seg("空杯", False, 719),
            seg("滿杯", False, 560),   # 換水量：和上一段不配對
            seg("滿杯", True, 548), seg("滿杯", True, 547),   # 同狀態不配對
            seg("滿杯", False, None)]   # 沒量到不算
    off = ct.plug_offsets(segs)
    assert off == {"空杯": [-15, -14], "滿杯": [-12]}


def test_summary_says_whether_offset_is_fixed():
    same = ct.plug_summary({"空杯": [-15, -14], "滿杯": [-13]}, span=150)
    assert "-14.5" in same[0] and "約 10% 水位" in same[0]
    assert "固定" in same[-1]
    diff = ct.plug_summary({"空杯": [-15], "滿杯": [-5]}, span=None)
    assert "按比例" in diff[-1] and "水位" not in diff[0]
    assert "另一個水量" in ct.plug_summary({"空杯": [-15]}, span=None)[-1]
    assert ct.plug_summary({}, span=None) == []


def test_segment_ending_in_plug_change_drops_tail():
    # 插拔後讀值先跳到 705，插電狀態 1 秒後才收到：最後那幾筆不算進前一段
    samples = [(102.0 + i * 0.5, 720.0) for i in range(8)] + [(106.0, 705.0), (106.5, 705.0)]
    s = ct.plug_segment(samples, 100.0, end=107.0)
    assert s["min"] == 720 and s["n"] == 8
