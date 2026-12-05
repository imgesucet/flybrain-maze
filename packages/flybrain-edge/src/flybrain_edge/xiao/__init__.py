"""XIAO ESP32-S3 Sense camera link.

The device runs ``firmware/xiao-esp32s3/fly_classify_cam`` and streams a colour feature (a
12-bin hue histogram) over USB serial, one ``FV,...`` line per frame. ``CameraStream`` reads
that stream in a background thread and hands the latest feature vector to a model.

This is the host side of the camera functionality; the device side is in ``firmware/``.
"""

from .camera import BleCameraStream, CameraStream, TcpCameraStream, parse_fv

__all__ = ["BleCameraStream", "CameraStream", "TcpCameraStream", "parse_fv"]
