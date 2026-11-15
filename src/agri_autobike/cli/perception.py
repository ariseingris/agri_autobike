import argparse
import sys

from agri_autobike.camera.opencv_source import OpenCVFrameSource
from agri_autobike.camera.source import FrameSourceError
from agri_autobike.perception.field_lines import FieldLineDetector
from agri_autobike.visualization.camera_view import CameraView


def _parse_source(value: str) -> int | str:
    if value.isdecimal():
        return int(value)
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description="Inspect field-line perception from a camera or video")
    parser.add_argument("source", help="webcam index (for example 0) or video file path")
    args = parser.parse_args()

    source = OpenCVFrameSource(_parse_source(args.source))
    detector = FieldLineDetector()
    view = CameraView()
    try:
        source.open()
        while (frame := source.read()) is not None:
            detection = detector.process(frame)
            if not view.show(frame, detection):
                break
    except FrameSourceError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        source.close()
        view.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
