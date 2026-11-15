"""Hardware-profile regression checks; no devices are opened."""
import importlib.util
from pathlib import Path
import sys
import numpy as np
import pytest
import yaml

pytest.importorskip('rclpy')
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('black_station',ROOT/'process/joint_extrinsic_station/joint_capture_station.py')
station=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=station
spec.loader.exec_module(station)


def test_black_devices_and_ports():
    c=station.load_config(ROOT/'config/black_vehicle/station.yaml')
    assert c['expected_sensor_count']==15
    assert c['usb_capture']['pixel_format']=='UYVY'
    assert [x['xdma_channel'] for x in c['usb_capture']['cameras']]==[0,3,4,5,6,7]
    assert c['traffic_camera']['enabled'] is True
    assert c['traffic_camera']['required'] is False
    assert c['fisheye']['transport']=='usb'
    assert (c['fisheye']['width'],c['fisheye']['height'])==(800,600)
    assert [x['physical_role'] for x in c['fisheye']['cameras']]==['front','rear','left','right']
    assert all('/dev/v4l/by-path/' in x['device'] for x in c['fisheye']['cameras'])
    assert [(x['frame_id'],x['msop_port'],x['difop_port']) for x in c['lidars']['sensors']]==[
        ('velodyne_top_base_link',6700,7789),('velodyne_left_base_link',6701,7790),
        ('velodyne_right_base_link',6702,7791),('velodyne_rear_base_link',6699,7788)]
    assert c['lidars']['sensors'][3]['topic'].endswith('/rear/pointcloud_raw_all')
    assert all(x['expected_xdma_device']=='xdma0_user' and x['expected_pci_id']=='10ee:9038'
               for x in c['usb_capture']['cameras'])


def test_xdma_identity_survives_pci_renumbering_and_rejects_other_cards(tmp_path):
    card=tmp_path/'devices/0000:03:00.0'
    card.mkdir(parents=True)
    (card/'vendor').write_text('0x10ee\n')
    (card/'device').write_text('0x9038\n')
    video=tmp_path/'class/video4linux/video3'
    video.mkdir(parents=True)
    (video/'device').symlink_to(card)
    xdma=tmp_path/'class/xdma/xdma0_user'
    xdma.mkdir(parents=True)
    (xdma/'device').symlink_to(card)
    config=dict(expected_xdma_device='xdma0_user',expected_pci_id='10ee:9038')
    station.check_pci_camera(Path('/dev/video3'),config,tmp_path)
    (video/'device').unlink()
    other=tmp_path/'devices/0000:04:00.0'
    other.mkdir()
    (video/'device').symlink_to(other)
    with pytest.raises(RuntimeError,match='does not belong to XDMA'):
        station.check_pci_camera(Path('/dev/video3'),config,tmp_path)
    (video/'device').unlink()
    (video/'device').symlink_to(card)
    (card/'vendor').write_text('0x1234')
    with pytest.raises(RuntimeError,match='PCI ID is'):
        station.check_pci_camera(Path('/dev/video3'),config,tmp_path)


def test_black_tf_matches_deployed_autoware():
    top=station.load_top_transforms(ROOT/'config/black_vehicle/initial_extrinsics.yaml')
    deployed=yaml.safe_load((ROOT/'config/black_vehicle/sensor_kit_calibration.yaml').read_text())['sensor_kit_base_link']
    assert set(top)=={f'velodyne_{n}_base_link' for n in ('top','left','right','rear')}
    for frame,matrix in top.items():
        np.testing.assert_allclose(matrix[:3,3],[deployed[frame][k] for k in ('x','y','z')],atol=1e-9)
        np.testing.assert_allclose(matrix[:3,:3],station.rpy_matrix_deg([np.degrees(deployed[frame][k]) for k in ('roll','pitch','yaw')]),atol=1e-9)


def test_black_profile_does_not_reuse_white_intrinsics():
    c=station.load_config(ROOT/'config/black_vehicle/station.yaml')
    assert Path(c['intrinsics_dir']).resolve()==(ROOT/'config/black_vehicle/intrinsics').resolve()
    for path in Path(c['intrinsics_dir']).glob('*.yaml'):
        import json
        info=yaml.safe_load(path.read_text())
        report=json.loads((path.parent/path.stem/'report.json').read_text())
        assert report['real_capture'] and report['quality_pass'] and not report['synthetic']
        assert info['camera_name']==path.stem
        assert (info['image_width'],info['image_height'])==((800,600) if path.stem.startswith('fisheye_') else (1920,1080))


def test_optional_traffic_slot_never_blocks_capture_and_can_return(tmp_path):
    import time
    c=station.load_config(ROOT/'config/black_vehicle/station.yaml')
    c['station']['data_root']=str(tmp_path)
    kinds={x['name']:'lidar' for x in c['lidars']['sensors']}
    kinds.update({x['name']:'gmsl_camera' for x in c['usb_capture']['cameras']})
    kinds.update({x:'fisheye_camera' for x in c['fisheye']['sources'].values()})
    kinds['traffic_light_front']='traffic_camera'
    state=station.SharedState(c,kinds)
    for name,kind in kinds.items():
        if kind=='traffic_camera':continue
        payload=np.zeros((8,8,3),np.uint8)
        if kind=='lidar':
            payload=station.PointCloud2()
            payload.height=1;payload.width=1;payload.point_step=16;payload.row_step=16
            payload.fields=[station.PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','intensity'))]
            payload.data=np.zeros(4,dtype='<f4').tobytes()
        state.update_sample(station.Sample(name,kind,payload,time.monotonic_ns(),time.time_ns()))
    writer=station.CaptureWriter(c,state,ROOT/'config/black_vehicle/station.yaml',ROOT/'config/black_vehicle/initial_extrinsics.yaml')
    absent=writer.capture()
    assert absent['saved_sensor_count']==14 and absent['complete_required_sensor_set']
    assert absent['missing_optional_sensors']==['traffic_light_front']
    state.update_sample(station.Sample('traffic_light_front','traffic_camera',np.zeros((8,8,3),np.uint8),time.monotonic_ns(),time.time_ns()))
    present=writer.capture()
    assert present['saved_sensor_count']==15 and not present['missing_sensors']
    assert state.status()['sensors']['traffic_light_front']['online']


def test_xdma_channel_does_not_use_global_video_number(tmp_path):
    from xdma_identity import resolve_xdma_channel
    card=tmp_path/'devices/card0'
    card.mkdir(parents=True)
    (card/'vendor').write_text('0x10ee')
    (card/'device').write_text('0x9038')
    xdma=tmp_path/'class/xdma/xdma0_user'
    xdma.mkdir(parents=True)
    (xdma/'device').symlink_to(card)
    for name,index in [('video8',0),('video11',3)]:
        video=tmp_path/'class/video4linux'/name
        video.mkdir(parents=True)
        (video/'device').symlink_to(card)
        (video/'index').write_text(str(index))
    config=dict(xdma_channel=3,expected_xdma_device='xdma0_user')
    assert resolve_xdma_channel(config,tmp_path)==Path('/dev/video11')
    config['xdma_channel']=7
    with pytest.raises(RuntimeError,match='Expected one XDMA channel'):
        resolve_xdma_channel(config,tmp_path)


def test_direct_fisheye_has_distinct_verified_usb_ports():
    config=station.load_config(ROOT/'config/black_vehicle/station.yaml')
    assert len({x['device'] for x in config['fisheye']['cameras']})==4
    assert all(x['expected_usb_id']=='1bcf:0b09' for x in config['fisheye']['cameras'])


def test_rational_camera_tag_pose_near_image_corner():
    import cv2
    spec=importlib.util.spec_from_file_location('black_joint_solver',ROOT/'process/joint_extrinsic_station/solve_joint_extrinsics.py')
    solver=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=solver
    spec.loader.exec_module(solver)
    k=np.array([[1187.,0,960.],[0,1186.,770.],[0,0,1.]])
    d=np.array([.55,.024,0.,0.,0.,.98,.15,0.])
    size=.9;half=size/2
    objects=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],float)
    r=np.array([.1,.2,-.05]);t=np.array([4.5,-2.5,4.])
    pixels=cv2.projectPoints(objects,r,t,k,d)[0]
    center,normal=solver.estimate_tag_pose(pixels,size,k,d,'rational_polynomial')
    np.testing.assert_allclose(center,t,atol=1e-6)
    np.testing.assert_allclose(normal,cv2.Rodrigues(r)[0][:,2],atol=1e-6)


def test_fisheye_domain_rejects_high_order_turning():
    from robust_fisheye_intrinsics import fisheye_domain_check
    assert not fisheye_domain_check(np.array([-.1,0,0,-.01]))['monotonic']
    assert fisheye_domain_check(np.array([-.08,-.007,.0005,0]))['monotonic']
