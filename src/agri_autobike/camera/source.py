from dataclasses import dataclass
from typing import Protocol

import numpy as np


@dataclass(frozen=True, slots=True)
class Frame:
    image_bgr: np.ndarray
    timestamp_s: float
    sequence: int
    source_id: str


class FrameSourceError(RuntimeError):
    pass


class FrameSource(Protocol):
    def open(self) -> None: ...

    def read(self) -> Frame | None:
        """Return the next frame, or None when a recording reaches its end."""
        ...

    def close(self) -> None: ...
