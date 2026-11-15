from pathlib import Path
from time import perf_counter

import cv2

from agri_autobike.camera.source import Frame, FrameSourceError


class OpenCVFrameSource:
    def __init__(self, source: int | str | Path):
        self._source = str(source) if isinstance(source, Path) else source
        self._capture: cv2.VideoCapture | None = None
        self._sequence = 0
        self._is_camera = isinstance(source, int)
        self._source_id = f"camera:{source}" if self._is_camera else f"video:{self._source}"

    def open(self) -> None:
        self.close()
        self._capture = cv2.VideoCapture(self._source)
        if not self._capture.isOpened():
            self.close()
            raise FrameSourceError(f"Unable to open {self._source_id}")
        self._sequence = 0

    def read(self) -> Frame | None:
        if self._capture is None:
            raise FrameSourceError("Frame source is not open")
        ok, image = self._capture.read()
        if not ok:
            if self._is_camera:
                raise FrameSourceError(f"Camera stopped producing frames: {self._source_id}")
            return None
        if image is None or image.ndim != 3 or image.shape[2] != 3:
            raise FrameSourceError(f"Invalid BGR frame from {self._source_id}")
        frame = Frame(image, perf_counter(), self._sequence, self._source_id)
        self._sequence += 1
        return frame

    def close(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None
