"""tools/ble_ota.py 不需要藍牙的部分：映像檔檢查、版本、找 .bin（bleak 只在連線時才載入）"""
import struct

import pytest

import ble_ota


def make_image(chip=13, magic=0xABCD5432, version=b"0.7.1", project=b"smart_cup_test", size=300):
    img = bytearray(size)
    img[0] = 0xE9
    struct.pack_into("<H", img, 12, chip)
    struct.pack_into("<I", img, 32, magic)
    img[48:48 + len(version)] = version
    img[80:80 + len(project)] = project
    return bytes(img)


def test_check_image_ok():
    assert ble_ota.check_image(make_image()) == "0.7.1"


@pytest.mark.parametrize("img", [
    b"",
    make_image()[:100],                       # 太短
    b"\x00" + make_image()[1:],               # 不是 ESP32 映像檔
    make_image(chip=5),                       # ESP32-C3
    make_image(magic=0x12345678),             # 沒有 app_desc
    make_image(project=b"other_project"),     # 別的專案
])
def test_check_image_rejects(img):
    with pytest.raises(ble_ota.OtaError):
        ble_ota.check_image(img)


def test_check_image_real_build_if_present():
    bin_path = ble_ota.REPO_ROOT / "build" / ble_ota.BIN_NAME
    if not bin_path.exists():
        pytest.skip("沒有本機建置")
    assert ble_ota.version_tuple(ble_ota.check_image(bin_path.read_bytes()))


@pytest.mark.parametrize("ver, ok", [
    ("0.7.0", True), ("0.7.1", True), ("1.0.0", True), ("0.10.0", True),
    ("0.6.0", False), ("0.5.1", False),
    ("0293903-dirty", True),   # 不是版號（舊的 git describe）：看不出新舊，不擋
])
def test_check_ota_capable(ver, ok):
    if ok:
        ble_ota.check_ota_capable(ver)
    else:
        with pytest.raises(ble_ota.OtaError, match="0.7.0"):
            ble_ota.check_ota_capable(ver)


def test_find_bin(tmp_path):
    (tmp_path / ble_ota.BIN_NAME).write_bytes(make_image())
    assert ble_ota.find_bin(tmp_path) == tmp_path / ble_ota.BIN_NAME
    assert ble_ota.find_bin(tmp_path / ble_ota.BIN_NAME) == tmp_path / ble_ota.BIN_NAME
    empty = tmp_path / "empty"
    empty.mkdir()
    with pytest.raises(ble_ota.OtaError):
        ble_ota.find_bin(empty)
    with pytest.raises(ble_ota.OtaError):
        ble_ota.find_bin(tmp_path / "nope.bin")


def test_import_does_not_need_bleak():
    # 校正工具沒裝 bleak 時也要能啟動（藍牙按下去才報錯）
    import sys
    assert "ble_ota" in sys.modules
    src = (ble_ota.REPO_ROOT / "tools" / "ble_ota.py").read_text(encoding="utf-8")
    top = src.split("def ", 1)[0]
    assert "import bleak" not in top and "from bleak" not in top
