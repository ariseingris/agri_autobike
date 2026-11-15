# Frame Source Contract

`FrameSource` is the boundary between camera acquisition and perception. Implementations expose `open()`, `read()`, and `close()` operations. `read()` returns either one `Frame` or an explicit end/error result; it must not return a previous frame when capture fails.

Each frame contains a uint8 BGR image, a monotonically increasing sequence number, a monotonic timestamp in seconds, and a source identifier. Webcam, video, and Webots adapters share this contract. Acquisition code owns device/file cleanup, including on user exit or exceptions.

Perception returns a result for the same frame sequence. A no-detection result has status `unavailable`, no current line geometry, and an unannotated or status-annotated copy of that frame. Image coordinates use top-left origin, +u right, +v down. Any map-to-image guidance requires calibrated intrinsics/extrinsics and the current camera/gimbal pose; without these inputs, the system must not draw a projected map path.
