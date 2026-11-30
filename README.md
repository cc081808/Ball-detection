# Ball detection

This robot was built to drive around on its own and pick up ping-pong balls. The distance sensor finds candidates, but it can pick up a chair leg as a candidate too. The camera gives the robot a second look before it drives forward.

## How the robot uses the camera

In slot 4, the distance sensor still handles navigation and aiming. Once the robot faces a candidate, it waits up to 1.5 seconds for two fresh detections near the middle of the frame. If both frames show a likely ball, the robot drives forward to collect it. Otherwise it skips the spot. The ball can disappear from view as it gets close to the rollers. Once the robot commits to a pickup, it finishes the move using the encoders and gyro. [Slot 4 setup and tuning](VEX_SERIAL_SETUP.md)

Slot 5 is a separate prototype that steers using the ball's position in the frame. The laptop runs the detector and sends coordinates to the robot over USB. When the ball gets close enough to disappear under the intake, the robot uses motor rotation and heading to finish the move. Software checks have run. A full firmware build and physical pickup test are still pending. [Slot 5 setup and calibration](CV_SLOT5_GUIDE.md) · [Validation notes](CV_SLOT5_VALIDATION.md)

## Try the detector on Windows

1. Run `1 - Setup.cmd` to install the dependencies and check that the included model loads. Python 3.12 is preferred.
2. Open Camo Studio and check its preview, or plug in a webcam.
3. Run `2 - Start detector.cmd` and choose the camera in the terminal. Press `Q` or `Esc` to quit.

In VS Code, open `Ball-detection.code-workspace` and run **Ball detector: camera** with `F5` after setup. To preview a phone feed over Wi-Fi without connecting the robot, follow the QR pairing steps in the [slot 5 guide](CV_SLOT5_GUIDE.md#phone-camera-with-cloudflare-and-a-qr-code).

If Camo shows video but the detector preview is black, restart the detector. It tries Media Foundation first, then DirectShow. Use `--camera-backend msmf` or `--camera-backend dshow` to try one directly.

## Source files

| Component | Main files | Role |
| --- | --- | --- |
| Slot 5 laptop CV | `cv_autonomy.py`, `cv_tracking.py`, `cv_serial.py` | Detection, target association, coordinate messages |
| Slot 5 Brain | `vex-cv/src/main.cpp`, `vex-cv/include/cv_control.h` | Motor control, searching, pickup completion, stop controls |
| Phone camera | `phone-web/`, `phone_camera.py`, `start_phone_camera.py` | Phone capture, authenticated frame transfer, Cloudflare QR pairing |
| Slot 4 integration | `vex-receiver/`, `detect_ball.py`, `serial_bridge.py` | Original distance-sensor navigation with optional CV confirmation |
| Original collector | `vex-receiver/reference/collector_v4_original.iqcpp` | Preserved source reference |

[Contributing and running tests](CONTRIBUTING.md)

## Check the model

```bat
.venv\Scripts\python.exe detect_ball.py --check
```

`Model inference passed` means the included weights loaded and ran on a blank image. It gives no measure of detection accuracy.

### Refresh the weights

The repository includes `downloaded_model/weights.pt`. To download the same model again, use Roboflow project `ping-pong-ball-detection-kjmcq-5fze6`, version 1, in workspace `ct-c-fwa4v`. Use a separate environment so the Roboflow SDK's OpenCV dependencies stay out of the detector setup.

```bat
py -3 -m venv .venv-download
.venv-download\Scripts\python.exe -m pip install roboflow
.venv-download\Scripts\python.exe download_model.py
```

Enter the API key at the prompt or supply it through `ROBOFLOW_API_KEY`. Keep the key out of source files.
