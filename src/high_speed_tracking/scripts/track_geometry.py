#!/usr/bin/env python
# -*- coding: utf-8 -*-

import cv2
import numpy as np
import yaml


class GroundHomography(object):
    def __init__(self, config, require_calibrated=True):
        if require_calibrated and not bool(config.get("calibrated", False)):
            raise ValueError("标定文件尚未完成现场标定（calibrated 不是 true）")
        self.source_points = self._points(config.get("source_points"), "source_points")
        self.destination_points = self._points(
            config.get("destination_points"), "destination_points")
        self.width = int(config["bev_width"])
        self.height = int(config["bev_height"])
        self.x_min = float(config["x_min_m"])
        self.x_max = float(config["x_max_m"])
        self.y_min = float(config["y_min_m"])
        self.y_max = float(config["y_max_m"])
        if self.width < 2 or self.height < 2:
            raise ValueError("BEV 图像宽高必须大于 1")
        if not (self.x_max > self.x_min and self.y_max > self.y_min):
            raise ValueError("BEV 坐标范围必须满足 max > min")
        if cv2.contourArea(self.source_points) < 1.0:
            raise ValueError("四个图像标定点共线或面积过小")
        destination_pixels = self.world_to_pixels(self.destination_points).astype(np.float32)
        if cv2.contourArea(destination_pixels) < 1.0:
            raise ValueError("四个地面标定点共线或面积过小")
        self.matrix = cv2.getPerspectiveTransform(self.source_points, destination_pixels)
        if not np.all(np.isfinite(self.matrix)) or abs(np.linalg.det(self.matrix)) < 1e-12:
            raise ValueError("透视矩阵无效")
        self.image_size = (int(config.get("image_width", 0)),
                           int(config.get("image_height", 0)))

    @staticmethod
    def _points(values, name):
        points = np.asarray(values, dtype=np.float32)
        if points.shape != (4, 2) or not np.all(np.isfinite(points)):
            raise ValueError("%s 必须包含四个有限二维坐标" % name)
        return points

    @classmethod
    def from_file(cls, path, require_calibrated=True):
        with open(path, "r") as config_file:
            config = yaml.safe_load(config_file)
        if not isinstance(config, dict):
            raise ValueError("标定文件为空或格式错误: %s" % path)
        return cls(config, require_calibrated)

    def world_to_pixels(self, points):
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        pixels = np.empty_like(points)
        pixels[:, 0] = ((points[:, 0] - self.x_min) /
                        (self.x_max - self.x_min) * (self.width - 1))
        pixels[:, 1] = self.height - 1 - ((points[:, 1] - self.y_min) /
                                          (self.y_max - self.y_min) * (self.height - 1))
        return pixels

    def pixels_to_world(self, points):
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        world = np.empty_like(points)
        world[:, 0] = (points[:, 0] / (self.width - 1) *
                       (self.x_max - self.x_min) + self.x_min)
        world[:, 1] = ((self.height - 1 - points[:, 1]) / (self.height - 1) *
                       (self.y_max - self.y_min) + self.y_min)
        return world

    def image_to_world(self, points):
        points = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
        pixels = cv2.perspectiveTransform(points, self.matrix).reshape(-1, 2)
        return self.pixels_to_world(pixels)

    def warp(self, image):
        if self.image_size[0] > 0 and self.image_size[1] > 0:
            actual = (image.shape[1], image.shape[0])
            if actual != self.image_size:
                raise ValueError("输入图像尺寸 %s 与标定尺寸 %s 不一致" %
                                 (actual, self.image_size))
        return cv2.warpPerspective(image, self.matrix, (self.width, self.height))

    def inside(self, points):
        points = np.asarray(points).reshape(-1, 2)
        return ((points[:, 0] >= self.x_min) & (points[:, 0] <= self.x_max) &
                (points[:, 1] >= self.y_min) & (points[:, 1] <= self.y_max))


def pair_boundaries(left, right, min_width, max_width, max_dy):
    left = np.asarray(left, dtype=np.float64).reshape(-1, 2)
    right = np.asarray(right, dtype=np.float64).reshape(-1, 2)
    if len(left) == 0 or len(right) == 0:
        return []
    candidates = []
    for left_index, left_point in enumerate(left):
        for right_index, right_point in enumerate(right):
            width = right_point[0] - left_point[0]
            dy = abs(right_point[1] - left_point[1])
            if min_width <= width <= max_width and dy <= max_dy:
                candidates.append((dy, left_index, right_index))
    candidates.sort(key=lambda item: item[0])
    used_left = set()
    used_right = set()
    pairs = []
    for _, left_index, right_index in candidates:
        if left_index in used_left or right_index in used_right:
            continue
        used_left.add(left_index)
        used_right.add(right_index)
        pairs.append((left[left_index], right[right_index]))
    pairs.sort(key=lambda pair: (pair[0][1] + pair[1][1]) * 0.5)
    return pairs


def fit_centerline(pairs, degree=2, residual_threshold=0.45, sample_count=50):
    if len(pairs) < 2:
        return None
    midpoints = np.asarray([(left + right) * 0.5 for left, right in pairs],
                           dtype=np.float64)
    kept = midpoints
    actual_degree = max(1, min(int(degree), len(kept) - 1))
    minimum_points = actual_degree + 1
    try:
        coefficients = np.polyfit(kept[:, 1], kept[:, 0], actual_degree)
    except (ValueError, np.linalg.LinAlgError):
        return None
    if residual_threshold > 0 and len(kept) > minimum_points:
        residuals = np.abs(kept[:, 0] - np.polyval(coefficients, kept[:, 1]))
        if np.any(residuals > residual_threshold):
            random = np.random.RandomState(0)
            best_score = None
            best_inliers = None
            for iteration in range(32):
                indices = (np.arange(minimum_points) if iteration == 0 else
                           random.choice(len(kept), minimum_points, replace=False))
                subset = kept[indices]
                if np.ptp(subset[:, 1]) < 1e-6:
                    continue
                try:
                    candidate = np.polyfit(subset[:, 1], subset[:, 0], actual_degree)
                except (ValueError, np.linalg.LinAlgError):
                    continue
                candidate_residuals = np.abs(
                    kept[:, 0] - np.polyval(candidate, kept[:, 1]))
                inliers = candidate_residuals <= residual_threshold
                count = int(np.count_nonzero(inliers))
                if count < minimum_points:
                    continue
                score = (count, -float(np.mean(candidate_residuals[inliers])))
                if best_score is None or score > best_score:
                    best_score = score
                    best_inliers = inliers
            if best_inliers is None:
                return None
            kept = kept[best_inliers]
            actual_degree = max(1, min(int(degree), len(kept) - 1))
            coefficients = np.polyfit(kept[:, 1], kept[:, 0], actual_degree)
    for _ in range(2):
        if len(kept) < 2:
            return None
        if residual_threshold <= 0 or len(kept) <= actual_degree + 1:
            break
        residuals = np.abs(kept[:, 0] - np.polyval(coefficients, kept[:, 1]))
        inliers = residuals <= residual_threshold
        if np.all(inliers):
            break
        if np.count_nonzero(inliers) < 2:
            return None
        kept = kept[inliers]
        actual_degree = max(1, min(int(degree), len(kept) - 1))
        coefficients = np.polyfit(kept[:, 1], kept[:, 0], actual_degree)
    y_min = float(np.min(kept[:, 1]))
    y_max = float(np.max(kept[:, 1]))
    if y_max - y_min < 0.2:
        return None
    count = max(2, int(sample_count))
    y_values = np.linspace(y_min, y_max, count)
    samples = np.column_stack((np.polyval(coefficients, y_values), y_values))
    if not np.all(np.isfinite(samples)):
        return None
    return {
        "coefficients": coefficients,
        "samples": samples,
        "midpoints": midpoints,
        "inlier_count": len(kept),
    }


def smooth_centerline(samples, previous, alpha):
    samples = np.asarray(samples, dtype=np.float64)
    if previous is None:
        return samples
    previous = np.asarray(previous, dtype=np.float64)
    if previous.ndim != 2 or previous.shape[1] != 2 or len(previous) < 2:
        return samples
    alpha = float(np.clip(alpha, 0.0, 1.0))
    previous_x = np.interp(samples[:, 1], previous[:, 1], previous[:, 0])
    result = samples.copy()
    result[:, 0] = alpha * samples[:, 0] + (1.0 - alpha) * previous_x
    return result
