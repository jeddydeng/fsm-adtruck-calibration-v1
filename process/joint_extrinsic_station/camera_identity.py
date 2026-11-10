"""Validate PCI camera ownership without relying on a stable PCI bus number.

Pure sysfs checks: importing this module neither needs ROS nor opens hardware.
The optional fixed address is retained for installations that deliberately pin it.
"""

from pathlib import Path
from typing import Any, Mapping


def check_pci_camera(path: Path, camera: Mapping[str, Any], sys_root: Path = Path("/sys")) -> None:
    """Require the video input and configured XDMA device to belong to one card."""
    expected_address = camera.get("expected_pci_address")
    expected_xdma = camera.get("expected_xdma_device")
    expected_id = camera.get("expected_pci_id")
    if not (expected_address or expected_xdma or expected_id):
        return

    identity = sys_root / "class/video4linux" / path.resolve().name / "device"
    if not identity.exists():
        raise RuntimeError(f"Missing PCI identity for {path}: {identity}")
    actual_device = identity.resolve()

    if expected_xdma:
        xdma_name = str(expected_xdma)
        if xdma_name in (".", "..") or Path(xdma_name).name != xdma_name:
            raise RuntimeError(f"Invalid XDMA device name: {xdma_name!r}")
        xdma_device = sys_root / "class/xdma" / xdma_name / "device"
        if not xdma_device.exists():
            raise RuntimeError(f"Missing XDMA device: {xdma_device}; initialize the GMSL driver")
        if actual_device != xdma_device.resolve():
            raise RuntimeError(f"{path} does not belong to XDMA device {xdma_name}")

    if expected_id:
        try:
            vendor = (actual_device / "vendor").read_text().strip().lower().removeprefix("0x")
            device = (actual_device / "device").read_text().strip().lower().removeprefix("0x")
        except OSError as error:
            raise RuntimeError(f"Cannot read PCI vendor/device ID for {path}: {error}") from error
        actual_id = f"{vendor}:{device}"
        if actual_id != str(expected_id).strip().lower():
            raise RuntimeError(f"{path} PCI ID is {actual_id}, expected {expected_id}")

    if expected_address and actual_device.name != str(expected_address):
        raise RuntimeError(f"{path} does not belong to PCI card {expected_address}")
