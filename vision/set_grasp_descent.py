"""设置原料夹取下降量而不改变实测样本；先备份JSON，自动流程仍需同步固件参数并重新编译烧录。"""

import argparse
import json
import os
from pathlib import Path
import tempfile


def update(directory, descent_mm):
    if not isinstance(descent_mm, int) or not 20 <= descent_mm <= 135:
        raise ValueError("抓取下降量必须是20至135mm的整数")
    directory = Path(directory)
    changes = []
    for name, key, nested in (
        ("raw_calibration_settings.json", "grab_height_mm", False),
        ("calibration_workflow.json", "grasp_lift_mm", True),
    ):
        path = directory / name
        if not path.exists():
            continue
        data = json.loads(path.read_text(encoding="utf-8"))
        target = data.get("height_grasp") if nested else data
        if target is None:
            continue
        if not isinstance(target, dict):
            raise ValueError(name + " 中的抓取配置无效")
        if target.get(key) == descent_mm:
            continue
        target[key] = descent_mm
        changes.append((path, data))
    for path, data in changes:
        fd, temporary = tempfile.mkstemp(
            prefix="." + path.name + "-", dir=str(directory)
        )
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(data, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
            os.replace(temporary, path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
    return [path.name for path, _ in changes]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("descent_mm", type=int)
    args = parser.parse_args()
    print("已更新：" + ", ".join(update(args.directory, args.descent_mm)))
