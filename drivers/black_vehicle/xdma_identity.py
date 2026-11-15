"""Resolve card-relative GMSL channels without relying on /dev/video numbering."""
from pathlib import Path


def resolve_xdma_channel(camera, sys_root=Path('/sys'), dev_root=Path('/dev')):
    channel = int(camera['xdma_channel'])
    card = sys_root / 'class/xdma' / camera.get('expected_xdma_device', 'xdma0_user') / 'device'
    if not card.exists():
        raise FileNotFoundError(f'XDMA card is unavailable: {card}')
    matches = []
    for video in (sys_root / 'class/video4linux').glob('video*'):
        if (video / 'device').resolve() != card.resolve():
            continue
        if int((video / 'index').read_text()) == channel:
            matches.append(dev_root / video.name)
    if len(matches) != 1:
        raise RuntimeError(f'Expected one XDMA channel {channel}, got {matches}')
    pci_id = ':'.join((card / key).read_text().strip().lower().removeprefix('0x')
                      for key in ('vendor', 'device'))
    if pci_id != camera.get('expected_pci_id', '10ee:9038').lower():
        raise RuntimeError(f'Unexpected XDMA PCI ID: {pci_id}')
    return matches[0]
