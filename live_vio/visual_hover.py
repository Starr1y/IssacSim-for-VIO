"""Keyframe-relative visual hold for rectified, downward-looking stereo."""

import cv2
import numpy as np


class VisualHover:
    """Track a stationary patch of terrain with predominantly planar features."""

    def __init__(self, camera):
        width, height = camera["resolution_wh"]
        self.focal = width * camera["focal_length_mm"] / camera["horizontal_aperture_mm"]
        self.center = np.array([width / 2, height / 2])
        self.baseline = camera["baseline_m"]
        self.flow = dict(winSize=(21, 21), maxLevel=2)
        self.reset()

    def reset(self):
        self.keyframe = self.points = self.depth = self.offset = None

    @staticmethod
    def _gray(image):
        if image.ndim == 2:
            return image
        return cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)

    @staticmethod
    def _row_match(source, target, x, y, direction):
        radius = 4
        limit = 180
        start = max(radius, x - limit) if direction < 0 else x
        end = x if direction < 0 else min(target.shape[1] - radius - 1, x + limit)
        if end - start < 5:
            return None
        patch = source[y-radius:y+radius+1, x-radius:x+radius+1]
        if float(patch.std()) < 7:
            return None
        span = target[y-radius:y+radius+1, start-radius:end+radius+1]
        scores = cv2.matchTemplate(span, patch, cv2.TM_CCOEFF_NORMED)[0]
        best = int(np.argmax(scores))
        competitor = np.abs(np.arange(scores.size) - best) > 2
        if scores[best] < .82 or scores[best] - np.max(scores[competitor]) < .04:
            return None
        if 0 < best < scores.size - 1:
            a, b, c = scores[best-1:best+2]
            curvature = 2 * b - a - c
            if curvature > 1e-6:
                return start + best + float(.5 * (c - a) / curvature)
        return float(start + best)

    def _spread(self, points):
        return len(points) >= 16 and np.all(np.ptp(points, axis=0) >= self.center * .27)

    def _lock(self, left, right):
        corners = cv2.goodFeaturesToTrack(
            left, maxCorners=160, qualityLevel=.015, minDistance=14, blockSize=5,
        )
        if corners is None:
            return None
        points, disparities = [], []
        h, w = left.shape
        for u, v in corners.reshape(-1, 2):
            x, y = round(float(u)), round(float(v))
            if not (20 <= x < w - 20 and 20 <= y < h - 20):
                continue
            match = self._row_match(left, right, x, y, -1)
            if match is None or not .9 <= x - match <= 170:
                continue
            back = self._row_match(right, left, round(match), y, 1)
            if back is not None and abs(back - x) <= 1:
                points.append((u, v))
                disparities.append(x - match)
        if len(disparities) < 16:
            return None
        points = np.asarray(points, dtype=np.float32)
        disparity = np.asarray(disparities)
        # Group consistent depths before estimating translation on a common plane.
        ordered = [np.abs(disparity - d) <= max(.25, .08 * d) for d in disparity]
        plane = max(ordered, key=np.count_nonzero)
        if np.count_nonzero(plane) < .45 * len(disparity) or not self._spread(points[plane]):
            return None
        self.depth = self.focal * self.baseline / float(np.median(disparity[plane]))
        self.keyframe = left.copy()
        self.points = points[plane]
        self.offset = np.zeros(2)
        return self._report(len(self.points), 1.)

    def _report(self, tracked, ratio):
        return dict(
            offset_body_m=self.offset.tolist(),
            reference_depth_m=round(self.depth, 2),
            inliers=int(tracked),
            inlier_ratio=round(ratio, 3),
        )

    def observe(self, left, right=None):
        left = self._gray(left)
        if self.keyframe is None:
            return self._lock(left, self._gray(right))
        current, valid, _ = cv2.calcOpticalFlowPyrLK(
            self.keyframe, left, self.points, None, **self.flow,
        )
        if current is None:
            return None
        back, reverse, _ = cv2.calcOpticalFlowPyrLK(left, self.keyframe, current, None, **self.flow)
        if back is None:
            return None
        good = (valid.ravel() != 0) & (reverse.ravel() != 0)
        good &= np.linalg.norm(self.points - back, axis=1) <= .6
        source, target = self.points[good], current[good]
        if not self._spread(source):
            return None
        model, mask = cv2.estimateAffinePartial2D(
            source, target, method=cv2.RANSAC, ransacReprojThreshold=.85,
            maxIters=300, confidence=.99,
        )
        if model is None or mask is None:
            return None
        inliers = mask.ravel().astype(bool)
        ratio = float(np.count_nonzero(inliers) / len(source))
        linear, shift = model[:, :2], model[:, 2]
        scale = np.linalg.norm(linear[0])
        if ratio < .7 or not self._spread(source[inliers]) or not .8 <= scale <= 1.2:
            return None
        # Translation at the principal point excludes image scaling and yaw.
        pixels = linear @ self.center + shift - self.center
        offset = np.array([-pixels[0], pixels[1]]) * self.depth / (self.focal * scale)
        if not np.all(np.isfinite(offset)) or np.linalg.norm(offset) > 4.:
            return None
        self.offset += .5 * (offset - self.offset)
        return self._report(np.count_nonzero(inliers), ratio)
