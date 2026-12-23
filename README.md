# navq95_vision

Vision processing on the NXP MR-NavQ95: the IMX219 camera on MIPI CSI1 is streamed over RTSP and ROS 2, and YOLOv8n object detection runs on the eIQ Neutron NPU of the i.MX 95.

It needs the basic setup from [navq95_setup](https://github.com/dk7xe/navq95_setup): ROS 2 Jazzy with `rmw_zenoh`, the environment file `~/.config/navq95/ros2.env.sh` and the workspace `~/ros2_ws`.

- [Quick start](#quick-start)
- [What you get](#what-you-get)
- [Camera](#camera)
- [Configuration](#configuration)
- [Operation](#operation)
- [How it works](#how-it-works)
- [Repository contents](#repository-contents)
- [Test state and limitations](#test-state-and-limitations)

## Quick start

From a Windows host, in this folder:

```powershell
powershell -ExecutionPolicy Bypass -File .\deploy.ps1
```

From a Linux host: `./deploy.sh`. Use `-Action status` / `status` or `uninstall` for the other actions.

On the board itself, in `~/navq95_vision`:

```bash
bash install.sh            # install
bash install.sh status
bash install.sh uninstall
```

Run the installer as the normal user. It asks for the `sudo` password, needs internet access (MediaMTX, model, packages) and is safe to run again.

The installer **disables `mipi-cam1_stream.service` and `neutron.service`** if present, because they use the same camera and NPU. `uninstall` enables them again.

## What you get

| Output | Content |
| --- | --- |
| `rtsp://<board>:8554/mipi-cam1` | Camera picture, H.264 |
| `rtsp://<board>:8554/neutron` | Camera picture with boxes, class and probability; top left the video frame rate (FPS) and the inferences per second (IPS) |
| `http://<board>:8889/mipi-cam1`, `.../neutron` | The same in a browser (WebRTC) |
| `/neutron/out/image/compressed` | Annotated picture, `sensor_msgs/CompressedImage` (JPEG) |
| `/neutron/out/detections` | Objects, `vision_msgs/Detection2DArray` |

There is no ROS image of the plain camera picture; it is available as the RTSP stream `mipi-cam1`. The annotated JPEG is only encoded while somebody subscribes.

Fields of each entry in `/neutron/out/detections`:

| Information | Field |
| --- | --- |
| Object class (COCO name, 80 classes) | `results[0].hypothesis.class_id` |
| Probability, 0 to 1 | `results[0].hypothesis.score` |
| Position: centre of the box in pixels, origin top left | `bbox.center.position.x`, `.y` |
| Size of the box in pixels | `bbox.size_x`, `bbox.size_y` |

Pixels refer to the camera picture (1920x1080 by default). One message is sent per processed frame, with an empty list if nothing is found. The message header uses the frame ID `mipi_cam1`.

```bash
ros2 topic echo /neutron/out/detections
```

## Camera

IMX219 (Raspberry Pi Camera Module 2) on the connector `CSI_B2B` (MIPI CSI1), with the device tree overlay selected in U-Boot as described in [NXP's camera application note](https://nxp-robotics.github.io/robotics-docs/platforms/mr-navq95/application-notes/camera/index.html). The installer does not change U-Boot. Check:

```bash
LIBCAMERA_PIPELINES_MATCH_LIST='nxp/neo,imx8-isi,uvcvideo' cam -l
```

## Configuration

`~/.config/navq95/vision.yaml` (not overwritten by the installer): resolution, frame rate, bit rate, image rate of the ROS topics, detection thresholds, stream addresses. Apply with:

```bash
sudo systemctl restart vision-bootup
```

MediaMTX: the installer installs the **latest release** to `/usr/local/bin/mediamtx` and links `~/mediamtx/mediamtx.yml` to `/usr/local/etc/mediamtx.yml`. The files that were there before are kept as `*.navq95.orig`. Running the installer again updates MediaMTX and keeps the configuration.

## Operation

```bash
systemctl status vision-bootup
journalctl -u vision-bootup -f     # every 30 s: inferences per second, object count
```

## How it works

```
libcamerasrc (NV12) -> tee
  -> VPU H.264 encoder -> MediaMTX "mipi-cam1"
  -> g2d scale to 640x640 RGB -> Neutron NPU -> decode -> /neutron/out/detections
  -> cairo overlay (latest boxes) -> VPU H.264 -> MediaMTX "neutron"
                                  -> VPU JPEG  -> /neutron/out/image/compressed
```

**Model.** NXP offers no ready-made YOLOv8n file for the Neutron NPU that we found. The installer downloads `yolov8n-det-int8-smart.imx95.tflite` from [EdgeFirst/yolov8-det](https://huggingface.co/EdgeFirst/yolov8-det) (a third party, fixed revision and checksum). It is **licensed AGPL-3.0** (Ultralytics YOLOv8); see [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) before using it in a product. This variant runs completely on the NPU; the box decoding and non-maximum suppression are done on the CPU (`yolov8_decode.hpp`).

The camera picture is stretched to the square model input; the boxes are scaled back per axis.

## Repository contents

| Path | Purpose |
| --- | --- |
| `deploy.ps1`, `deploy.sh` | Copy to the board and run the installer |
| `install.sh` | Board: runs every script in `modules/` |
| `modules/10-mediamtx.sh`, `files/mediamtx/` | Latest MediaMTX, configuration, link |
| `modules/20-model.sh` | Model download and class names |
| `modules/30-vision.sh`, `files/vision/` | Build, configuration, `vision-bootup.service` |
| `src/navq95_vision/` | ROS 2 package with `vision_node` |

## Test state and limitations

Tested on 2026-12-23 (Ubuntu 24.04.5, kernel 6.18.37-2.1.0, MediaMTX 1.23.0):

- Detection on a test picture of a person: `person` and `tie` found, 30 inferences per second; both RTSP streams, the detections and the annotated image delivered.
- 12 starts in a row with the annotated image subscribed: no stall. An earlier version with a second ROS image of the plain camera picture stalled when both images were subscribed; the cause was not fully found, and that topic was removed.
- With camera frames taken from a running H.264 stream: about 27 inferences per second. The scene was dark and no object was found.
- Installer: install, second run, status and uninstall on copies in `/tmp`.
- **Not yet tested:** the installation on the running system, the node reading the camera directly (`libcamerasrc`) and the start at boot.

Limitations:

- The model was compiled with neutron-compiler 3.2.3, the board has Neutron 3.2.1. A `Microcode version mismatch!` warning appears; the test above gave plausible results.
- If frames stop for 10 s, the node exits and systemd restarts it.
- The boxes in the `neutron` stream lag the picture by the inference time.
- RTSP and WebRTC have no authentication (MediaMTX default): everyone on the network can watch and publish.

## Contributors

- dk7xe - Gerald Peklar (author, copyright holder)
- Claude (Anthropic), AI assistant: co-wrote code, scripts and documentation

## License

BSD 3-Clause, see [LICENSE](LICENSE). Copyright (c) 2026, dk7xe - Gerald Peklar. The downloaded model has its own license: [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).
