from dataclasses import dataclass
from enum import StrEnum

import numpy as np


class LineDetectionStatus(StrEnum):
    DETECTED = "detected"
    UNAVAILABLE = "unavailable"


@dataclass(frozen=True, slots=True)
class LineDetection:
    sequence: int
    status: LineDetectionStatus
    overlay_bgr: np.ndarray
    segments_px: tuple[tuple[int, int, int, int], ...]
    confidence: float
