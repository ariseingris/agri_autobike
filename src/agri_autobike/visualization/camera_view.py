import cv2
import numpy as np

from agri_autobike.camera.source import Frame
from agri_autobike.perception.models import LineDetection


class CameraView:
    def __init__(self, window_name: str = "Agri Autobike Perception"):
        self._window_name = window_name
        self._created = False

    def show(
        self,
        frame: Frame,
        detection: LineDetection,
        guidance_px: list[tuple[int, int]] | None = None,
    ) -> bool:
        view = detection.overlay_bgr.copy()
        if guidance_px and len(guidance_px) > 1:
            points = np.asarray(guidance_px, dtype="int32").reshape((-1, 1, 2))
            cv2.polylines(view, [points], False, (255, 180, 0), 2, cv2.LINE_AA)
        status = detection.status.value
        color = (0, 220, 0) if detection.segments_px else (0, 0, 255)
        cv2.putText(
            view,
            f"{status} | frame {frame.sequence} | {frame.source_id}",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            color,
            2,
            cv2.LINE_AA,
        )
        cv2.imshow(self._window_name, view)
        self._created = True
        return cv2.waitKey(1) & 0xFF not in (ord("q"), 27)

    def close(self) -> None:
        if self._created:
            cv2.destroyWindow(self._window_name)
            self._created = False
