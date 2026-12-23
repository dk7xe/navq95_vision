# Third-party sources and licenses

This repository is licensed under the [BSD 3-Clause License](LICENSE). Checked 2026-12-23.

No third-party code and no model file is included.

## Sources used to write files in this repository

| Source | License | Used for |
| --- | --- | --- |
| [navq95_setup](https://github.com/dk7xe/navq95_setup), [navq95_ros2](https://github.com/dk7xe/navq95_ros2) | BSD-3-Clause, same author | `install.sh`, `deploy.sh`, `deploy.ps1` and the module layout |
| NXP detection application present on the development board | BSD-3-Clause (file headers, Copyright 2026 NXP) | Read to learn the GStreamer elements and the use of the Neutron delegate; no code copied |
| NXP application notes for MR-NavQ95 (camera, VPU, eIQ Neutron NPU) | NXP documentation | Camera environment variable, encoder settings, delegate path |

## Downloaded by the installer

| Item | License | Source of the statement |
| --- | --- | --- |
| `yolov8n-det-int8-smart.imx95.tflite` from [EdgeFirst/yolov8-det](https://huggingface.co/EdgeFirst/yolov8-det), based on Ultralytics YOLOv8 | **AGPL-3.0** (commercial licenses from Ultralytics) | Model card on Hugging Face |
| [MediaMTX](https://github.com/bluenviron/mediamtx) | MIT | `LICENSE` in the release archive |

## Software used at run time

Installed on the board; none of its code is included here.

| Software | License |
| --- | --- |
| `rclcpp`, `sensor_msgs`, `vision_msgs` | Apache-2.0 |
| TensorFlow Lite | Apache-2.0 |
| GStreamer and plugins | LGPL-2.1 or later |
| cairo | LGPL-2.1 or MPL-1.1 |
| eIQ Neutron delegate and firmware (board image) | NXP license of the board image |
