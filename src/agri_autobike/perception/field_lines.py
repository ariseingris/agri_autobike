import cv2
import numpy as np

from agri_autobike.camera.source import Frame
from agri_autobike.perception.models import LineDetection, LineDetectionStatus


class FieldLineDetector:
    def __init__(self, roi_start: float = 0.4, minimum_length: int = 30):
        if not 0 <= roi_start < 1:
            raise ValueError("roi_start must be in [0, 1)")
        if minimum_length < 1:
            raise ValueError("minimum_length must be positive")
        self._roi_start = roi_start
        self._minimum_length = minimum_length

    def process(self, frame: Frame) -> LineDetection:
        image = frame.image_bgr
        height = image.shape[0]
        roi_y = int(height * self._roi_start)
        roi = image[roi_y:, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 50, 150)
        detected = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi / 180,
            threshold=25,
            minLineLength=self._minimum_length,
            maxLineGap=20,
        )

        segments: list[tuple[int, int, int, int]] = []
        overlay = image.copy()
        if detected is not None:
            for line in detected[:, 0, :]:
                x1, y1, x2, y2 = (int(value) for value in line)
                if np.hypot(x2 - x1, y2 - y1) < self._minimum_length:
                    continue
                segment = (x1, y1 + roi_y, x2, y2 + roi_y)
                segments.append(segment)
                cv2.line(overlay, segment[:2], segment[2:], (0, 255, 0), 2)

        status = LineDetectionStatus.DETECTED if segments else LineDetectionStatus.UNAVAILABLE
        confidence = min(1.0, len(segments) / 8.0)
        return LineDetection(frame.sequence, status, overlay, tuple(segments), confidence)
