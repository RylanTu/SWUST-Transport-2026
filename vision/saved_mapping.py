"""只读已保存的相机校正数据，不提供重新拟合入口。"""

import copy
import json
from pathlib import Path
import cv2
import numpy as np


class SavedMapping:
    def __init__(self, path):
        path = Path(path)
        self.data = (
            json.loads(path.read_text(encoding="utf-8"))
            if path.exists()
            else {"height_grasp": None}
        )

    def snapshot(self):
        return copy.deepcopy(self.data)

    def correct(self, frame):
        lens = self.data.get("lens") if self.data.get("undistort") else None
        if lens:
            return cv2.undistort(
                frame, np.array(lens["matrix"]), np.array(lens["distortion"])
            )
        return frame.copy()
