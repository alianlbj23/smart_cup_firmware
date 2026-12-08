"""cup_tool：韌體燒錄檔（flash_args、說明檔、從 GitHub Release 下載）"""
import io
import json
from pathlib import Path

import pytest

import cup_tool
from cup_tool import CupError

NOTE = "韌體 v0.5.1（commit cb44bdd）ESP-IDF v6.1、esp32c6\n\nA. ...\n"


def test_flash_note_name_is_ascii():
    assert cup_tool.FLASH_NOTE.isascii()


def test_release_flash_args_name_is_ascii():
    assert cup_tool.RELEASE_FLASH_ARGS.isascii()


def test_firmware_version_reads_ascii_note(tmp_path: Path):
    (tmp_path / cup_tool.FLASH_NOTE).write_text(NOTE, encoding="utf-8")
    assert cup_tool.firmware_version(tmp_path) == "v0.5.1"


def test_firmware_version_still_reads_old_chinese_note(tmp_path: Path):
    """舊的 Actions zip（保留 90 天）裡還是 燒錄說明.txt"""
    (tmp_path / "燒錄說明.txt").write_text(NOTE, encoding="utf-8")
    assert cup_tool.firmware_version(tmp_path) == "v0.5.1"


def test_firmware_version_without_note_is_local_build(tmp_path: Path):
    assert cup_tool.firmware_version(tmp_path) == "本機建置"


# ---------------- flash_args ----------------
# 0.7.0 起（OTA 分割表）：多了 ota_data_initial.bin，程式從 0x10000 搬到 0x20000
FLASH_ARGS_OTA = """--flash-mode dio --flash-freq 80m --flash-size 4MB
0x0 bootloader.bin
0x8000 partition-table.bin
0x10000 ota_data_initial.bin
0x20000 smart_cup_test.bin
"""
# 0.6.0 以前（單一程式）
FLASH_ARGS_OLD = """--flash-mode dio --flash-freq 80m --flash-size 4MB
0x0 bootloader.bin
0x8000 partition-table.bin
0x10000 smart_cup_test.bin
"""
OTA_FILES = ["bootloader.bin", "partition-table.bin", "ota_data_initial.bin", "smart_cup_test.bin"]
OLD_FILES = ["bootloader.bin", "partition-table.bin", "smart_cup_test.bin"]


def test_flash_args_files_lists_files_in_order():
    assert cup_tool.flash_args_files(FLASH_ARGS_OTA) == OTA_FILES
    assert cup_tool.flash_args_files(FLASH_ARGS_OLD) == OLD_FILES


def test_read_flash_args_ota_layout_uses_absolute_paths(tmp_path: Path):
    (tmp_path / "flash_args").write_text(FLASH_ARGS_OTA)
    for name in OTA_FILES:
        (tmp_path / name).write_bytes(b"x")
    assert cup_tool.read_flash_args(tmp_path) == [
        "--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "4MB",
        "0x0", str(tmp_path / "bootloader.bin"),
        "0x8000", str(tmp_path / "partition-table.bin"),
        "0x10000", str(tmp_path / "ota_data_initial.bin"),
        "0x20000", str(tmp_path / "smart_cup_test.bin"),
    ]


def test_read_flash_args_build_folder_subpaths(tmp_path: Path):
    """本機 build/ 的 flash_args 路徑有子資料夾（bootloader/、partition_table/）"""
    (tmp_path / "flash_args").write_text(
        "--flash-mode dio --flash-freq 80m --flash-size 4MB\n0x0 bootloader/bootloader.bin\n"
        "0x8000 partition_table/partition-table.bin\n0x10000 ota_data_initial.bin\n0x20000 smart_cup_test.bin\n")
    for name in ("bootloader/bootloader.bin", "partition_table/partition-table.bin",
                 "ota_data_initial.bin", "smart_cup_test.bin"):
        (tmp_path / name).parent.mkdir(exist_ok=True)
        (tmp_path / name).write_bytes(b"x")
    args = cup_tool.read_flash_args(tmp_path)
    assert args[args.index("0x0") + 1] == str(tmp_path / "bootloader" / "bootloader.bin")
    assert args[args.index("0x20000") + 1] == str(tmp_path / "smart_cup_test.bin")


def test_read_flash_args_missing_ota_data_raises(tmp_path: Path):
    (tmp_path / "flash_args").write_text(FLASH_ARGS_OTA)
    for name in OTA_FILES:
        if name != "ota_data_initial.bin":
            (tmp_path / name).write_bytes(b"x")
    with pytest.raises(CupError, match="ota_data_initial.bin"):
        cup_tool.read_flash_args(tmp_path)


# ---------------- 從 GitHub Release 下載 ----------------
class FakeResp(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


API = f"https://api.github.com/repos/{cup_tool.GITHUB_REPO}/releases/latest"


def fake_github(monkeypatch, tag: str, files: dict[str, bytes]) -> list[str]:
    """假的 GitHub：Release 有 files 這些檔案（另外附 merged.bin、elf、工具 zip 等不該下載的檔）。回傳下載過的網址"""
    extra = {f"smart_cup_firmware-{tag}-abc1234-merged.bin": b"M", "smart_cup_test.elf": b"E",
             "SmartCupTool-macOS.zip": b"Z", "SHA256SUMS.txt": b"S"}
    pages = {f"https://dl/{name}": data for name, data in {**files, **extra}.items()}
    rel = {"tag_name": tag, "assets": [{"name": url.removeprefix("https://dl/"), "browser_download_url": url}
                                       for url in pages]}
    pages[API] = json.dumps(rel).encode()
    calls: list[str] = []

    def urlopen(req, context=None, timeout=None):
        calls.append(req.full_url)
        return FakeResp(pages[req.full_url])

    monkeypatch.setattr(cup_tool.urllib.request, "urlopen", urlopen)
    monkeypatch.setattr(cup_tool, "ssl_context", lambda: None)
    return calls


def release_files(flash_args: str, names: list[str], note: bool = True) -> dict[str, bytes]:
    files = {"flash_args": flash_args.encode(), **{n: n.encode() for n in names}}
    if note:
        files[cup_tool.FLASH_NOTE] = NOTE.encode()
    return files


def test_download_new_release_gets_ota_data(tmp_path: Path, monkeypatch):
    calls = fake_github(monkeypatch, "v0.7.0", release_files(FLASH_ARGS_OTA, OTA_FILES))
    logs = []
    assert cup_tool.download_latest_release(tmp_path, logs.append) == tmp_path
    assert calls[:2] == [API, "https://dl/flash_args"]       # 先下載 flash_args
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(["flash_args", cup_tool.FLASH_NOTE, *OTA_FILES])
    assert (tmp_path / "ota_data_initial.bin").read_bytes() == b"ota_data_initial.bin"
    assert cup_tool.read_flash_args(tmp_path)[-4:] == ["0x10000", str(tmp_path / "ota_data_initial.bin"),
                                                        "0x20000", str(tmp_path / "smart_cup_test.bin")]
    assert cup_tool.firmware_version(tmp_path) == "v0.5.1"
    assert any("v0.7.0" in line for line in logs)


def test_download_old_release_without_ota_data(tmp_path: Path, monkeypatch):
    """0.6.0 以前的 Release 沒有 ota_data_initial.bin，照樣能下載、燒錄"""
    calls = fake_github(monkeypatch, "v0.6.0", release_files(FLASH_ARGS_OLD, OLD_FILES))
    cup_tool.download_latest_release(tmp_path, lambda s: None)
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(["flash_args", cup_tool.FLASH_NOTE, *OLD_FILES])
    assert "https://dl/ota_data_initial.bin" not in calls
    args = cup_tool.read_flash_args(tmp_path)
    assert args[args.index("0x10000") + 1] == str(tmp_path / "smart_cup_test.bin")


def test_download_only_files_in_flash_args(tmp_path: Path, monkeypatch):
    """merged.bin、elf、工具 zip 都不下載"""
    calls = fake_github(monkeypatch, "v0.7.0", release_files(FLASH_ARGS_OTA, OTA_FILES))
    cup_tool.download_latest_release(tmp_path, lambda s: None)
    names = {u.removeprefix("https://dl/") for u in calls[1:]}
    assert names == {"flash_args", cup_tool.FLASH_NOTE, *OTA_FILES}
    assert all(n.isascii() for n in names)


def test_download_without_note_still_works(tmp_path: Path, monkeypatch):
    fake_github(monkeypatch, "v0.7.0", release_files(FLASH_ARGS_OTA, OTA_FILES, note=False))
    cup_tool.download_latest_release(tmp_path, lambda s: None)
    assert not (tmp_path / cup_tool.FLASH_NOTE).exists()
    assert cup_tool.firmware_version(tmp_path) == "本機建置"
    cup_tool.read_flash_args(tmp_path)


def test_download_missing_referenced_file_raises(tmp_path: Path, monkeypatch):
    files = release_files(FLASH_ARGS_OTA, OTA_FILES)
    del files["ota_data_initial.bin"]
    calls = fake_github(monkeypatch, "v0.7.0", files)
    with pytest.raises(CupError, match="v0.7.0.*ota_data_initial.bin"):
        cup_tool.download_latest_release(tmp_path, lambda s: None)
    assert "https://dl/smart_cup_test.bin" not in calls      # 缺檔就不下載其他燒錄檔


def test_download_release_without_flash_args_raises(tmp_path: Path, monkeypatch):
    files = release_files(FLASH_ARGS_OTA, OTA_FILES)
    del files["flash_args"]
    fake_github(monkeypatch, "v0.7.0", files)
    with pytest.raises(CupError, match="缺少檔案：flash_args"):
        cup_tool.download_latest_release(tmp_path, lambda s: None)


@pytest.mark.parametrize("line", ["0x0 ../evil.bin", "0x0 sub/bootloader.bin", "0x0 ..", "0x0 a\\b.bin"])
def test_download_rejects_paths_in_flash_args(tmp_path: Path, monkeypatch, line):
    """flash_args 的檔名只能是同一層的檔案，不能寫到下載資料夾外面"""
    fake_github(monkeypatch, "v0.7.0", release_files(FLASH_ARGS_OLD + line + "\n", OLD_FILES))
    with pytest.raises(CupError, match="不合法的檔名"):
        cup_tool.download_latest_release(tmp_path, lambda s: None)
    assert not (tmp_path.parent / "evil.bin").exists()


def test_download_flash_args_without_files_raises(tmp_path: Path, monkeypatch):
    fake_github(monkeypatch, "v0.7.0", release_files("--flash-mode dio\n", []))
    with pytest.raises(CupError, match="沒有要燒的檔案"):
        cup_tool.download_latest_release(tmp_path, lambda s: None)


def test_download_network_error_is_cup_error(tmp_path: Path, monkeypatch):
    fake_github(monkeypatch, "v0.7.0", release_files(FLASH_ARGS_OTA, OTA_FILES))
    real = cup_tool.urllib.request.urlopen

    def flaky(req, context=None, timeout=None):
        if req.full_url.endswith("smart_cup_test.bin"):
            raise OSError("connection reset")
        return real(req, context=context, timeout=timeout)

    monkeypatch.setattr(cup_tool.urllib.request, "urlopen", flaky)
    with pytest.raises(CupError, match="下載 smart_cup_test.bin 失敗"):
        cup_tool.download_latest_release(tmp_path, lambda s: None)
