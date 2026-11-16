"""独占夹爪相机的分档采集程序，由桌面入口暂停视觉服务后调用。"""
import argparse
import json
import os
from pathlib import Path
import time

import cv2
from vision_capture import Cameras
from archive_storage import ArchiveSpaceGuard


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--color", choices=["1", "2", "3", "4", "5", "6", "all"], required=True)
    parser.add_argument("--stage", choices=["overview", "precise", "empty"], required=True)
    parser.add_argument("--exposures", default="0,800,1500,2200,3000")
    parser.add_argument("--seconds", type=float, default=3)
    args = parser.parse_args()
    exposures = [int(value) for value in args.exposures.split(",")]
    if not exposures or any(value < 0 or value > 10000 for value in exposures):
        raise ValueError("曝光必须在 0～10000 微秒之间")
    if not 1 <= args.seconds <= 30:
        raise ValueError("每档时长必须为 1～30 秒")
    output = Path(args.output)
    space = ArchiveSpaceGuard(output)
    space.require()
    output.mkdir(parents=True, exist_ok=False)
    os.environ["SWUST_GRIPPER_PHASE_EXPOSURE"] = "1"
    camera = Cameras()
    count = 0
    try:
        capture = camera.material()
        for exposure in exposures:
            os.environ["SWUST_GRIPPER_EXPOSURE_US"] = str(exposure)
            os.environ["SWUST_GRIPPER_BLUE_EXPOSURE_US"] = str(exposure)
            camera.set_material_exposure(overview=exposure == 0, color=args.color)
            if camera.material_exposure_us != exposure:
                raise RuntimeError("相机曝光设置失败")
            # 自动曝光需要收敛，手动曝光也排空切换前缓存。
            warm_until = time.monotonic() + (2 if exposure == 0 else .5)
            while time.monotonic() < warm_until:
                ok, frame = capture.read()
                if not ok:
                    raise RuntimeError("相机读取失败")
            deadline = time.monotonic() + args.seconds
            next_save = 0.
            while time.monotonic() < deadline:
                ok, frame = capture.read()
                stamp = time.monotonic()
                if not ok:
                    raise RuntimeError("相机读取失败")
                if stamp < next_save:
                    continue
                next_save = stamp + .1
                name = "%06d" % count
                space.require(frame.nbytes+65536)
                if not cv2.imwrite(str(output / (name + ".jpg")), frame,
                                   [cv2.IMWRITE_JPEG_QUALITY, 97]):
                    raise RuntimeError("图像写入失败")
                record = dict(color=args.color, stage=args.stage,
                              requested_exposure_us=exposure,
                              exposure_mode="auto" if exposure == 0 else "manual",
                              unix_time=time.time(), monotonic_time=stamp,
                              shape=list(frame.shape), pose=None,
                              pose_source="operator_selected_stage",
                              image=name + ".jpg")
                (output / (name + ".json")).write_text(
                    json.dumps(record, ensure_ascii=False), encoding="utf8")
                count += 1
            print("CAPTURE exposure=%s frames=%s" % (exposure, count), flush=True)
    finally:
        camera.close_material()
    print("CAPTURE_COMPLETE %s" % count, flush=True)


if __name__ == "__main__":
    main()
