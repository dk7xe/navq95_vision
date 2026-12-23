# navq95_vision

Vision processing on the NXP MR-NavQ95: the IMX219 camera on MIPI CSI1 is streamed over RTSP and ROS 2, and YOLOv8n object detection runs on the eIQ Neutron NPU of the i.MX 95.

It needs the basic setup from [navq95_setup](https://github.com/dk7xe/navq95_setup): ROS 2 Jazzy with `rmw_zenoh`, the environment file `~/.config/navq95/ros2.env.sh` and the workspace `~/ros2_ws`.

- [Quick start](#quick-start)
- [What you get](#what-you-get)
- [Box colours and tracking class](#box-colours-and-tracking-class)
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
| `rtsp://<board>:8554/neutron` | Camera picture with boxes, class and probability (the [tracking class](#box-colours-and-tracking-class) in dark red, by default `person`; all other classes in green); top left the video frame rate (FPS) and the inferences per second (IPS) |
| `http://<board>:8889/mipi-cam1`, `.../neutron` | The same in a browser (WebRTC) |
| `/neutron/out/image/compressed` | Annotated picture, `sensor_msgs/CompressedImage` (JPEG) |
| `/neutron/out/detections` | Objects, `vision_msgs/Detection2DArray` |

There is no ROS image of the plain camera picture; it is available as the RTSP stream `mipi-cam1`. The annotated JPEG is made by a process of its own (`image_node`), which reads the `neutron` stream from MediaMTX only while somebody subscribes. It cannot slow down the camera or the detection. Its header uses the time of publishing, not of the camera frame.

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

## Box colours and tracking class

`vision_node` draws the boxes of one class, the tracking class, in a highlight colour and all other boxes in a second colour. Both can be changed while the node runs; the streams keep running.

The class comes from the topic `/neutron/in/trackingclass` (`std_msgs/String`, COCO name). As long as nothing was received, it is `person`. An empty string selects `person` again.

```bash
ros2 topic pub --once /neutron/in/trackingclass std_msgs/msg/String "{data: car}"
```

The node keeps the last received class until it restarts. It does not get messages sent before its start, so a publisher has to send the class again after a restart of the node. A name that the model does not know is accepted with a warning in the journal; then no box is highlighted. The topic only selects the colour: `/neutron/out/detections` still lists all objects.

The colours are the parameters `highlight_color` (default `#8C0000`) and `default_color` (default `#1AFF1A`):

```bash
ros2 param set /vision_node highlight_color "#FFFF00"
```

Values set this way are lost at a restart; permanent values go into `vision.yaml` (see [Configuration](#configuration)).

## Camera

IMX219 (Raspberry Pi Camera Module 2) on the connector `CSI_B2B` (MIPI CSI1), with the device tree overlay selected in U-Boot as described in [NXP's camera application note](https://nxp-robotics.github.io/robotics-docs/platforms/mr-navq95/application-notes/camera/index.html). The installer does not change U-Boot. Check:

```bash
LIBCAMERA_PIPELINES_MATCH_LIST='nxp/neo,imx8-isi,uvcvideo' cam -l
```

## Configuration

`~/.config/navq95/vision.yaml` (not overwritten by the installer): resolution, frame rate, bit rate, image rate of the ROS topics, detection thresholds, stream addresses (sections `vision_node` and `image_node`). Apply with:

```bash
sudo systemctl restart vision-bootup vision-image-bootup
```

MediaMTX: only the RTSP and WebRTC services are enabled. The installer installs the **latest release** to `/usr/local/bin/mediamtx` and links `~/mediamtx/mediamtx.yml` to `/usr/local/etc/mediamtx.yml`. The files that were there before are kept as `*.navq95.orig`. Running the installer again updates MediaMTX and keeps the configuration.

## Operation

```bash
systemctl status vision-bootup
journalctl -u vision-bootup -f     # every 30 s: inferences per second, object count
systemctl status vision-image-bootup
```

## How it works

```
libcamerasrc (NV12) -> tee
  -> VPU H.264 encoder -> MediaMTX "mipi-cam1"
  -> g2d scale to 640x640 RGB -> Neutron NPU -> decode -> /neutron/out/detections
  -> cairo overlay (latest boxes) -> VPU H.264 -> MediaMTX "neutron"

image_node: MediaMTX "neutron" -> VPU H.264 decoder -> VPU JPEG -> /neutron/out/image/compressed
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
| `modules/30-vision.sh`, `files/vision/` | Build, configuration, `vision-bootup.service`, `vision-image-bootup.service` |
| `src/navq95_vision/` | ROS 2 package with `vision_node` and `image_node` |

## Test state and limitations

Tested on 2026-12-23 (Ubuntu 24.04.5, kernel 6.18.37-2.1.0, MediaMTX 1.23.0):

- Installed system, camera read directly (`libcamerasrc`): 30 inferences per second, objects found, both services' predecessors disabled.
- Detection on a test picture of a person: `person` and `tie` found.
- ROS image through `image_node`, tested with both nodes built in `/tmp` and the camera picture taken from the `mipi-cam1` stream: 8 times subscribed and unsubscribed, each time 10 images per second, detection unchanged at 30 per second.
- The earlier design encoded the JPEG inside `vision_node`. On the installed system the whole annotated branch stalled after the first image when somebody subscribed; that is why `image_node` is separate. The cause was not found.
- Installer: install, second run, status and uninstall on copies in `/tmp`.
- `image_node` as installed service: 7 short and one 60 s subscription, each 10 images per second; detection unchanged at 30 per second; both RTSP streams delivered afterwards, no restart of either service.
- Start at boot: both services start by themselves, with image topic (10 per second), detections (30 per second) and both RTSP streams.
- A ROS 2 node started without a router connected to a router started 150 s later (test on a separate port).
- Early start at boot: `vision-bootup` was active 10 s after boot and both RTSP streams delivered while the router was not yet running; the ROS topics arrived once it ran (about 2 minutes later), without a restart of the node.
- Tracking class and box colours, with a test instance beside the running service (camera picture from `mipi-cam1`): `person` dark red by default and `bottle` green; with the tracking class `chair` the person is green; `highlight_color` changed at runtime shows on the person; a colour of the wrong form is rejected; an unknown class name gives a warning.
- **Not yet tested:** long-term operation.

Limitations:

- The ROS 2 Zenoh router waits for `network-online.target`. On a board where the network-wait services time out (seen here: about 2 minutes), the RTSP streams start early, but the ROS topics only arrive once the router runs.
- The model was compiled with neutron-compiler 3.2.3, the board has Neutron 3.2.1. A `Microcode version mismatch!` warning appears; the test above gave plausible results.
- If frames stop for 10 s, a node exits and systemd restarts it.
- The boxes in the `neutron` stream lag the picture by the inference time.
- RTSP and WebRTC have no authentication (MediaMTX default): everyone on the network can watch and publish.

## Contributors

- dk7xe - Gerald Peklar (author, copyright holder)
- Claude (Anthropic), AI assistant: co-wrote code, scripts and documentation

## License

BSD 3-Clause, see [LICENSE](LICENSE). Copyright (c) 2026, dk7xe - Gerald Peklar. The downloaded model has its own license: [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).
