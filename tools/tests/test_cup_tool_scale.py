"""校正工具的電子秤校正（韌體 0.9.7 起）：量測點 → 水量對照表"""
import cup_tool as ct


def pt(g, e0, full=False):
    return {"g": g, "e0": e0, "full": full}


def test_table_keeps_points_in_order_and_full_g():
    pts = [pt(0, 710.2), pt(52, 686.4), pt(25, 701.0), pt(262, 562.0, True), pt(280, 552.0)]
    table, full_g = ct.scale_table(pts)
    assert table == [(710, 0), (701, 25), (686, 52), (562, 262), (552, 280)]
    assert full_g == 262
    assert ct.scale_table_problem(table, full_g) is None


def test_points_whose_reading_did_not_drop_are_dropped():
    # 12 g 時水還沒碰到主條（讀值一樣）、80 g 那點雜訊讓讀值反而變大
    pts = [pt(0, 710), pt(12, 710.3), pt(52, 686), pt(80, 690), pt(110, 650, True)]
    table, full_g = ct.scale_table(pts)
    assert table == [(710, 0), (686, 52), (650, 110)]
    assert full_g == 110


def test_without_full_mark_uses_last_point():
    table, full_g = ct.scale_table([pt(0, 700), pt(100, 650), pt(200, 600)])
    assert full_g == 200


def test_more_than_max_points_are_thinned_keeping_ends():
    pts = [pt(i * 10, 900 - i * 10) for i in range(30)]
    pts[-1]["full"] = True
    table, full_g = ct.scale_table(pts)
    assert len(table) == ct.SCALE_MAX_PTS
    assert table[0] == (900, 0) and table[-1] == (610, 290)
    assert ct.scale_table_problem(table, full_g) is None


def test_problems():
    assert "太少" in ct.scale_table_problem([(700, 0)], 0)
    assert "只差" in ct.scale_table_problem([(700, 0), (690, 100)], 100)
    assert "不在表的範圍" in ct.scale_table_problem([(700, 0), (650, 100), (600, 200)], 300)
    assert ct.scale_table_problem([], 0)


def test_empty_points():
    assert ct.scale_table([]) == ([], 0)
    assert ct.scale_line_error([]) is None


def test_line_error_shows_how_far_two_point_line_is_off():
    # 上寬下窄：讀值每段差一樣，水量越往上越多 → 兩點直線在中間會少算
    pts = [pt(0, 700), pt(60, 650), pt(140, 600), pt(260, 550, True)]
    err = ct.scale_line_error(pts)
    # 650 → 兩點直線 1/3 × 260 = 86.7 mL，實際 60 → 26.7；600 → 173.3 vs 140 → 33.3
    assert abs(err - 33.33) < 0.1
    straight = [pt(0, 700), pt(100, 650), pt(200, 600, True)]
    assert ct.scale_line_error(straight) < 1e-6
