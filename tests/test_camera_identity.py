"""PCI-renumbering regression tests using fake sysfs, with no ROS or hardware."""

from pathlib import Path

import pytest
import yaml

from camera_identity import check_pci_camera


ROOT = Path(__file__).resolve().parents[1]
CAMERA = {"expected_xdma_device": "xdma0_user", "expected_pci_id": "10ee:9038"}


@pytest.fixture
def sysfs(tmp_path):
    card = tmp_path / "devices/pci0000:00/0000:03:00.0"
    card.mkdir(parents=True)
    (card / "vendor").write_text("0x10ee\n")
    (card / "device").write_text("0x9038\n")
    for category, name in (("video4linux", "video0"), ("xdma", "xdma0_user")):
        directory = tmp_path / "class" / category / name
        directory.mkdir(parents=True)
        (directory / "device").symlink_to(card, target_is_directory=True)
    return tmp_path, card


def test_accepts_bus_renumbering_without_disabling_identity_guard(sysfs):
    root, _ = sysfs
    check_pci_camera(Path("/dev/video0"), CAMERA, root)


def test_rejects_other_card_even_when_vendor_matches(sysfs):
    root, card = sysfs
    other = card.with_name("0000:04:00.0")
    other.mkdir()
    (other / "vendor").write_text("0x10ee\n")
    (other / "device").write_text("0x9038\n")
    identity = root / "class/video4linux/video0/device"
    identity.unlink()
    identity.symlink_to(other, target_is_directory=True)
    with pytest.raises(RuntimeError, match="does not belong to XDMA"):
        check_pci_camera(Path("/dev/video0"), CAMERA, root)


@pytest.mark.parametrize("field,value", [("vendor", "0x1234"), ("device", "0x5678")])
def test_rejects_wrong_pci_id(sysfs, field, value):
    root, card = sysfs
    (card / field).write_text(value)
    with pytest.raises(RuntimeError, match="PCI ID is"):
        check_pci_camera(Path("/dev/video0"), CAMERA, root)


@pytest.mark.parametrize(
    "relative", ["class/video4linux/video0/device", "class/xdma/xdma0_user/device"]
)
def test_missing_driver_identity_is_actionable(sysfs, relative):
    root, _ = sysfs
    (root / relative).unlink()
    with pytest.raises(RuntimeError, match="Missing"):
        check_pci_camera(Path("/dev/video0"), CAMERA, root)


def test_unreadable_vendor_attribute_is_an_error(sysfs):
    root, card = sysfs
    (card / "vendor").unlink()
    with pytest.raises(RuntimeError, match="Cannot read PCI vendor/device ID"):
        check_pci_camera(Path("/dev/video0"), CAMERA, root)


@pytest.mark.parametrize("name", ["../xdma0_user", "/dev/xdma0_user", ".", ".."])
def test_xdma_name_cannot_escape_sysfs(sysfs, name):
    root, _ = sysfs
    with pytest.raises(RuntimeError, match="Invalid XDMA device name"):
        check_pci_camera(Path("/dev/video0"), {**CAMERA, "expected_xdma_device": name}, root)


def test_explicit_fixed_address_remains_enforced(sysfs):
    root, card = sysfs
    check_pci_camera(Path("/dev/video0"), {"expected_pci_address": card.name}, root)
    with pytest.raises(RuntimeError, match="does not belong to PCI card"):
        check_pci_camera(Path("/dev/video0"), {"expected_pci_address": "0000:04:00.0"}, root)


def test_usb_without_pci_constraints_is_unchanged(tmp_path):
    check_pci_camera(Path("/dev/video99"), {"expected_usb_id": "1234:5678"}, tmp_path)


def test_black_profile_has_dynamic_card_identity_and_optional_traffic():
    config = yaml.safe_load((ROOT / "config/black_vehicle/station.yaml").read_text())
    assert len(config["usb_capture"]["cameras"]) == 6
    for camera in config["usb_capture"]["cameras"]:
        assert "expected_pci_address" not in camera
        assert all(camera[key] == value for key, value in CAMERA.items())
    assert config["traffic_camera"]["enabled"]
    assert not config["traffic_camera"]["installed"]
    assert not config["traffic_camera"]["required"]


def test_local_environment_example_matches_black_defaults():
    lines = (ROOT / "config/local.env.example").read_text().splitlines()
    settings = dict(line.split("=", 1) for line in lines if line and not line.startswith("#"))
    assert settings["ROS_DISTRO"] == "humble"
    assert settings["ROS_DOMAIN_ID"] == "0"
    assert settings["ROS_LOCALHOST_ONLY"] == "1"
