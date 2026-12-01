"""Current-frame ArUco detection with a second scale for distant markers."""

import cv2
import numpy as np


def image_gray(message):
    """Decode an eight-bit ROS image while respecting padded row strides."""
    conversions = {
        'rgb8': (3, cv2.COLOR_RGB2GRAY),
        'bgr8': (3, cv2.COLOR_BGR2GRAY),
        'rgba8': (4, cv2.COLOR_RGBA2GRAY),
        'bgra8': (4, cv2.COLOR_BGRA2GRAY),
        'mono8': (1, None),
    }
    channels, conversion = conversions.get(message.encoding, (0, None))
    height, width, step = message.height, message.width, message.step
    if channels == 0 or height <= 0 or width <= 0 or step < width * channels:
        return None
    buffer = memoryview(message.data)
    if buffer.nbytes < height * step:
        return None
    rows = np.frombuffer(buffer, dtype=np.uint8, count=height * step).reshape(height, step)
    image = rows[:, :width * channels].reshape(height, width, channels)
    if conversion is None:
        return np.ascontiguousarray(image[:, :, 0])
    return cv2.cvtColor(image, conversion)


class MarkerDetector:
    def __init__(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            parameters = cv2.aruco.DetectorParameters()
        else:
            parameters = cv2.aruco.DetectorParameters_create()
        parameters.adaptiveThreshWinSizeMin = 3
        parameters.adaptiveThreshWinSizeMax = 43
        parameters.adaptiveThreshWinSizeStep = 10
        parameters.minMarkerPerimeterRate = 0.015
        parameters.minCornerDistanceRate = 0.035
        parameters.minDistanceToBorder = 2
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 3
        parameters.cornerRefinementMaxIterations = 20
        parameters.cornerRefinementMinAccuracy = 0.03
        parameters.errorCorrectionRate = 0.4
        self.dictionary = dictionary
        self.parameters = parameters
        self.detector = cv2.aruco.ArucoDetector(dictionary, parameters) if hasattr(cv2.aruco, 'ArucoDetector') else None

    def find(self, gray):
        if self.detector is not None:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)

    @staticmethod
    def accepted(corners, identifiers, scale=1.0):
        if identifiers is None:
            return set()
        found = set()
        for corner, identifier in zip(corners, identifiers.reshape(-1)):
            points = np.asarray(corner, dtype=np.float32).reshape(4, 2) / scale
            edges = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)
            if (0 <= identifier < 50 and np.isfinite(points).all()
                    and edges.min() >= 5.0 and cv2.contourArea(points) >= 30.0):
                found.add(int(identifier))
        return found

    def detect(self, gray):
        corners, identifiers, rejected = self.find(gray)
        found = self.accepted(corners, identifiers)
        # A small undecoded quadrilateral can become readable at a finer scale.
        small_candidate = any(20.0 <= cv2.contourArea(corner) <= 1600.0 for corner in rejected)
        small_detection = any(cv2.contourArea(corner) <= 1600.0 for corner in corners)
        if small_candidate or small_detection or not found:
            scale = 1.75
            enlarged = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            corners, identifiers, _ = self.find(enlarged)
            found.update(self.accepted(corners, identifiers, scale))
        return sorted(found)
