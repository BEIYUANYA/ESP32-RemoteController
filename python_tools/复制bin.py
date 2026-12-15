import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SRC = PROJECT_ROOT / "build" / "ESP_yaokongqi.bin"
VOLUME_LABEL = "ESP_遥控器"
DST_SUBDIR = "firmware"


def find_drive_by_label(label: str) -> Path | None:
    try:
        result = subprocess.run(
            ["wmic", "logicaldisk", "where", f"VolumeName='{label}'", "get", "DeviceID"],
            capture_output=True, text=True, timeout=10,
        )
    except (subprocess.TimeoutExpired, FileNotFoundError):
        return None

    for line in result.stdout.splitlines():
        line = line.strip()
        if line.endswith(":"):
            return Path(line + "\\")
    return None


def main():
    if not SRC.exists():
        print(f"[错误] 源文件不存在: {SRC}")
        sys.exit(1)

    drive = find_drive_by_label(VOLUME_LABEL)
    if drive is None:
        print(f"[错误] 未找到卷标为 '{VOLUME_LABEL}' 的驱动器")
        sys.exit(1)

    dst_dir = drive / DST_SUBDIR
    if not dst_dir.exists():
        try:
            dst_dir.mkdir(parents=True, exist_ok=True)
            print(f"[信息] 已创建目标目录: {dst_dir}")
        except OSError as e:
            print(f"[错误] 无法创建目标目录 {dst_dir}: {e}")
            sys.exit(1)

    dst = dst_dir / SRC.name
    try:
        shutil.copy2(SRC, dst)
        size = SRC.stat().st_size
        print(f"[成功] 已复制: {SRC}")
        print(f"       -> {dst}")
        print(f"       大小: {size} 字节")
    except OSError as e:
        print(f"[错误] 复制失败: {e}")
        sys.exit(1)


if __name__ == "__main__":
    main()