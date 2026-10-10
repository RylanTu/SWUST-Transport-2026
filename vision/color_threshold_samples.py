"""Bounded per-colour sampling; each image region has equal weight."""
import copy
import numpy as np
from recognition import RecognitionError

class ColorThresholdSamples:
    MAX_REGIONS = 24

    def __init__(self):
        self.regions = {}

    def count(self, group, code):
        return len(self.regions.get((group, code), []))

    def clear(self, group, code):
        self.regions.pop((group, code), None)

    @staticmethod
    def estimate(calibration, group, code, points):
        draft = copy.deepcopy(calibration)
        draft.cancel()
        draft.begin()
        quality, coverage = draft.sample(group, code, points)
        return dict(bands=copy.deepcopy(draft.ranges(group, draft=True)[code]),
                    quality=quality, coverage=coverage)

    def add(self, calibration, group, code, points):
        if self.count(group, code) >= self.MAX_REGIONS:
            raise ValueError('最多采集24个位置，请清空该颜色采样后重来')
        row = self.estimate(calibration, group, code, points)
        # Store per-region percentile bands, not images or unbounded pixels.
        rows = self.regions.get((group, code), []) + [row]
        self.combine(rows, code)  # Reject incompatible hues before changing state.
        self.regions[(group, code)] = rows
        return self.count(group, code)

    @staticmethod
    def combine(rows, code):
        bands = [band for row in rows for band in row['bands']]
        low = np.min([band[0] for band in bands], axis=0).astype(int)
        high = np.max([band[1] for band in bands], axis=0).astype(int)
        if code == '5':
            intervals = [(0, 180)]
        else:
            # Find the smallest circular hue interval covering ALL regions.
            # A large ROI cannot drown out a smaller or darker sample region.
            occupied = np.zeros(180, dtype=bool)
            for lo, hi in bands:
                occupied[lo[0]:min(179, hi[0])+1] = True
            hues = np.flatnonzero(occupied)
            gaps = np.diff(np.r_[hues, hues[0]+180])
            gap = int(np.argmax(gaps))
            if 180-int(gaps[gap])+1 > 50:
                raise RecognitionError('CAL QUALITY')
            start, end = int(hues[(gap+1)%len(hues)]), int(hues[gap])
            intervals = [(start, end)] if start <= end else [(0, end), (start, 179)]
        return dict(bands=[[[a, int(low[1]), int(low[2])],
                            [b, int(high[1]), int(high[2])]] for a, b in intervals],
                    quality=min(row['quality'] for row in rows),
                    coverage=min(row['coverage'] for row in rows),
                    sample_count=len(rows), saved=False)

    def propose(self, group, code):
        rows = self.regions.get((group, code), [])
        if not rows:
            raise ValueError('请先添加至少一个颜色采样位置')
        return self.combine(rows, code)
