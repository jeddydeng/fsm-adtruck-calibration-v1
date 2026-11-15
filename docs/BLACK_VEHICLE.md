# 对坐黑车：安装、采集与求解

仅适用于 black_vehicle 分支：Ubuntu 22.04 / ROS 2 Humble / Python 3.10。标定入口不启动 Autoware、CAN 或运动控制。保持安全驻车；移动板子时不要启动车辆。

## 首次安装与更新

1. 按 [README](../README.md)克隆指定分支，以普通用户安装。以下假定目录为 ~/projects/fsm-adtruck-calibration-v1。
2. 已有 ROS 和系统依赖：`PYTHON_BIN=/usr/bin/python3 ./install.sh --python-only`，再 `./scripts/build.sh`，再 `./install.sh --check`。每个 checkout 必须执行一次，不要在 conda 环境中安装。
3. 全新专用 Ubuntu 22.04：`PYTHON_BIN=/usr/bin/python3 ./install.sh --full`。它不会安装 Pi 发送端、改网卡 IP、替换内核或部署完整 Autoware。
4. 已有 ROS 但缺少系统依赖时，管理员可审核并安装清单，无需重装 ROS：

   ```bash
   sudo apt-get update
   sed '/^[[:space:]]*#/d; /^[[:space:]]*$/d' environment/apt.txt | xargs sudo apt-get install -y
   sudo apt-get install -y ros-humble-rmw-cyclonedds-cpp ros-humble-robot-state-publisher ros-humble-xacro ros-humble-cv-bridge ros-humble-rosbag2-storage-mcap
   PYTHON_BIN=/usr/bin/python3 ./install.sh --python-only
   ./scripts/build.sh
   ./install.sh --check
   ```

5. 成功标志：编译汇总 3 个包完成，检查最后显示 Repository verification passed。Mac 离线检查会跳过 ROS 测试，不能替代 Ubuntu 编译验收。

更新前检查 `git branch --show-current` 和 `git status --short`；本地改动先备份，不强制覆盖。工作区干净且分支正确才 `git pull --ff-only`，然后重新安装依赖、编译、检查。不把另一台机器的 .venv、ros_ws/build、install、log 当作当前运行环境。

一般无需 config/local.env。确需覆盖，从 config/local.env.example 复制并修改已确认的参数。默认 ROS_DOMAIN_ID=0、CycloneDDS、ROS_LOCALHOST_ONLY=1；不要套用白车 Jazzy/domain 92 配置。

## 每次开机后的检查

### GMSL

随库 SDK 在 drivers/black_vehicle/vendor/senyun_pcie_v4l2。模块支持内核 **5.15.105-0515105-generic**。用 `uname -r` 检查，其他内核必须向供应商取得匹配 SDK，通过 GMSL_SDK_BASH 指向其 bash/ 目录；不忽略 Kernel/module mismatch、不强制加载。厂商文件及许可未改。

```bash
cd ~/projects/fsm-adtruck-calibration-v1
./drivers/black_vehicle/gmsl_camera_init.sh
```

普通用户运行，按需输入 sudo 密码；脚本按 load_modules → pcie_init_card0 初始化并设置本用户权限。联合采集和 GMSL 内参入口也会自动调用。同一次开机通常无需再次初始化。--force 仅用于确认所有相机使用者已退出后的维修。

video0～7 节点存在不代表八路在线：**有效输入是 0、3、4、5、6、7**。新版核对 video 与 xdma0_user 的真实 PCI 设备归属和 10ee:9038 ID，允许总线 04 变 03；多卡或换卡时需重新确认 XDMA 映射，不关闭身份检查。

独立 GMSL ROS 发布入口为 `./drivers/black_vehicle/start_gmsl_ros.sh`，话题是 /sensing/camera/gmsl_videoN/image_raw/compressed。它不是标定前置条件，与直接 V4L2 标定互斥，先停止再切换。

### 网络与磁盘

- 雷达端口/型号以 config/black_vehicle/rslidar.yaml 为准，雷达发往的目的 IP 必须与工控机传感器网口匹配。安装不会配置现场网口。无点云时检查线缆、IP、UDP 端口、已有驱动；不要重复启动抢占端口。
- 当前四鱼眼直连工控机USB，使用800×600 MJPEG，不启动Pi网关。固定by-path映射见 `config/black_vehicle/station.yaml`：前9、后8.1、左14、右7。树莓派服务保留不改动。
- **仅采鱼眼内参时**，先用浏览器或 `curl -f http://127.0.0.1:8086/api/stream/status` 查看网关；不可达则另开终端运行 `./scripts/start_pi_receiver.sh fisheye` 并保持开启。已有服务不要重复启动。
- 不在工控机运行 drivers/pi_sender；全新 Pi 需另外按其目录说明配置发送端。
- 开始前 `df -h .` 检查空间。不假定 2 TB 盘在线。默认数据在项目 data/；改用大盘先确认已挂载，再在 config/local.env 设置 CALIBRATION_DATA_ROOT=/实际挂载目录/calibration，避免误写系统盘。

## A. 相机内参

1. ChArUco 板：12×8 方格，格长 70 mm，标记 50 mm，DICT_5X5_100；有效区 840×560 mm，外尺寸 900×620 mm。打印图案须匹配 config/boards.yaml，不是 Tag16h5 外参板。
2. 在工控机**桌面终端**运行 `./start_intrinsics.sh`，按键：

   | 键 | 相机名称 | 输入 |
   |---|---|---|
   | 1、2、3、4、5、6 | gmsl_video0、3、4、5、6、7 | /dev/video0,3,4,5,6,7，1920×1080 UYVY |
   | 7、8、9、0 | fisheye_front、rear、left、right | USB 800×600 |
   | - | traffic_light_front | 未安装，提示并跳过 |

3. 缓慢移板，覆盖中心、边缘、角落，改变距离和倾角，每个位置短暂停稳。避开模糊、反光、遮挡，观察合格图计数和覆盖格，不只看录像时长。尽量达到默认 70 张目标；普通相机求解至少 20 张，鱼眼另有覆盖和稳定性门限。
4. 点中预览窗口按 q/w/e/a/s/d/z/x/c 任一个键停止，或终端 Ctrl+C；最多 1200 秒。SSH 无显示器时可 `CAMERA_CAPTURE_HEADLESS=1 CAMERA_CAPTURE_DURATION_SEC=60 ./start_intrinsics.sh`，但不显示预览。
5. 记录终端打印的 data/camera_data/相机名_时间/。目录包括 raw_video_mjpg.avi、images/、capture.json。**状态码 2 是不足 20 张合格图，数据仍保留；不是崩溃，也不是标定完成。**
6. 不改变焦距/分辨率，用同一按键求解：

   ```bash
   ./solve_intrinsics.sh 1 /绝对路径/gmsl_video0_时间
   ./solve_intrinsics.sh 7 /绝对路径/fisheye_front_时间
   ```

普通相机结果在 output/intrinsics/相机名_时间.yaml 及报告；鱼眼在 output/intrinsics/fisheye_方向_时间/，含 camera_info.yaml、report.json、验证图。鱼眼求解状态码 3 表示质量不通过。审核重投影误差、覆盖、稳定性和去畸变图，低误差本身不是准确性的保证。

**审核后才安装内参**：复制各 CameraInfo YAML 到 config/black_vehicle/intrinsics/相机名.yaml，例如 gmsl_video0.yaml、fisheye_front.yaml。不要从 config/intrinsics/ 或 result/ 复制历史白车参数。BEV 还需要保留每颗同一次求解的报告，整理为：

```text
output/black_fisheye_intrinsics/
  fisheye_front/camera_info.yaml + report.json
  fisheye_rear/camera_info.yaml  + report.json
  fisheye_left/camera_info.yaml  + report.json
  fisheye_right/camera_info.yaml + report.json
```

不要手动篡改 quality_pass。安装后重启联合页面，新采集会保存内参快照。

## B. 四雷达与相机联合外参

### 采集

1. 先完成相机内参。四块 **900×900 mm Tag16h5 AprilGrid**：6 列×5 行，Tag 108 mm，横间距 30.4 mm，纵间距 65 mm，有效区 800×800 mm。布局以 config/boards.yaml 和 station.yaml 为准，不是单个 Tag 的任意方板。
2. 初始摆在前后左右，尽量让主雷达、待标定雷达及相机同时看到同一板。不要让板与墙融为一面；调整距离、高度和朝向，避免只露板边。
3. `./start_joint.sh`，打开 http://127.0.0.1:8765。确认 6 GMSL、4 鱼眼、4 雷达在线且画面更新。红绿灯槽缺席属预期。绿色边框表示检测通过；红色表示未通过或数据异常，**不会禁止保存**。
4. 每次摆好板，人员离开视线、等预览更新，再点保存一次。等保存完成后移动一块板，改变距离、横向位置、高度和倾角后重复。记录哪块板移动过，避免只有重复点击同一摆法的数据。有效数据应让传感器有共同板观测；求解要求至少 5 个观测且位置分布不退化，组数足够不等于几何条件足够。
5. `./stop.sh` 结束。每组 manifest.json 应显示 **14 路 = 4 PCD + 10 PNG**、complete_required_sensor_set=true、missing_optional_sensors 为 traffic_light_front。离线/过期设备跳过，其余保存；不齐全组不能当作完整标定数据。

PCD 保存完整帧字段，不用前端检测的降采样点云替代。每组另存接收时间、检测、配置、内参快照。先备份原始数据再筛选。

### 初值与求解

config/black_vehicle/initial_extrinsics.yaml **仅含四雷达的已有 Autoware 初值**。GMSL 朝向尚待现场确认，不伪造相机位姿。复制该文件，再按实测补充 gmsl_videoN/camera_link、fisheye_方向/camera_link。字段示例放在 transforms 下：

```yaml
# 零值只演示格式，必须替换为实测初值！
gmsl_video0/camera_link:
  parent: velodyne_top_base_link
  xyz_m: [0.0, 0.0, 0.0]
  rpy_deg: [0.0, 0.0, 0.0]
```

xyz_m 为相机原点在父系的位置（米），rpy_deg 为固定 XYZ 顺序角度（度）。camera_link 为 X 前/Y 左/Z 上，**不是** optical frame 的 X 右/Y 下/Z 前。缺少初值/本车内参会报告该相机无法求解，不自动当作合格。

```bash
./solve_joint.sh fixed-boards \
  --data-root /绝对路径/联合采集根目录 \
  --initial /绝对路径/补全相机后的本车初值.yaml \
  --output /绝对路径/新结果.yaml
```

黑车入口使用通用板观测求解器，以每组主雷达板观测作参考，不直接套白车 Part1/2 的名称和历史参数。结果相对主雷达；审核每项 quality 的 success、残差、观测数、重叠点云和投影。缺少有效观测要补采，不下调门限伪装通过。不会自动改 Autoware。

## C. 四鱼眼外参及 BEV

这是独立摆板流程，仍使用 `./start_joint.sh`。需要四鱼眼**当前 800×600**内参/报告、当前本车相机外参及主雷达相对车体的实测位姿。

1. 车停平整地面，不移动车。四块 AprilGrid 平放四角、板面朝上，让相邻鱼眼尽量同时看到各自角落板，避开车身遮挡。
2. 初始位置采 **3 组**；四块各向对应角落移，X、Y 分量各 0.45 m（右前为向前 0.45 m、向右 0.45 m，**不是斜向总长 0.45 m**），全部摆好后采 **6 组**；再同样移动一次后采 **5 组**。共 14 组，保留阶段顺序，不随意转板或移动车。
3. 建立 output/black_bev_groups.txt，每行一个实际采集目录名，按 3+6+5 顺序列 14 行，无注释/空行。不混入 B 类立板数据。
4. 整理 A 步鱼眼内参目录后运行下面四阶段。中文路径均需替换为实际绝对路径；X,Y,Z,R,P,YAW 必须填**主雷达在选定车体/地面系中的实测平移（米）和旋转（度）**，不采用历史白车默认值：

   ```bash
   ./solve_bev.sh detect --data-root /采集根目录 --group-list /14组列表.txt \
     --intrinsics-root /四鱼眼内参根目录 --output /检测目录
   ./solve_bev.sh absolute --data-root /采集根目录 --detections /检测目录/board_detections.jsonl \
     --intrinsics-root /四鱼眼内参根目录 --camera-extrinsics /本车相机外参.yaml \
     --vehicle-roof-xyz-rpy X,Y,Z,R,P,YAW --output /BEV基线目录
   ./solve_bev.sh relative --data-root /采集根目录 --selected /14组列表.txt \
     --raw-index /检测目录/raw_image_index.txt --baseline /BEV基线目录 --output /相对BEV目录
   ./solve_bev.sh verify --data-root /采集根目录 --package /相对BEV目录 --baseline /BEV基线目录
   ```

5. 检查报告、验证图和拼接预览。输出含四路 512×512 **目标 BEV 到源图** remap；有效采样须在 800×600 源图内，不拉伸到 1600×1200。相对地面拼接通过不等于绝对车体外参通过；缺乏实测车体基准时不得当作高精度绝对坐标。

## 网页、退出与排障

网页仅监听本机。Mac 远程访问黑车，另开终端并保持隧道：

```bash
ssh -N -L 8765:127.0.0.1:8765 cityu02@100.93.32.20
```

然后 Mac 浏览器打开 http://127.0.0.1:8765。未自动弹浏览器不代表后端未运行；查看启动输出的日志路径。不把采集 API 暴露到公网。

- `./stop.sh` 停止本项目管理的后台采集及其新建子进程，仅在显式使用旧Pi图传模式时恢复其模式，不强杀外部已有服务。内参在本窗口按停止键或 Ctrl+C；手动开的 Pi/GMSL 发布终端也用 Ctrl+C。
- 切换模式先停止当前采集；等文件保存完成再关机，不拔电结束录像。
- 缺少环境/包：核对 pwd、分支、当前 .venv/bin/python 和 ros_ws/install/setup.bash，按首次安装重建，不使用 sudo pip。
- PCI 身份错误：自定义旧 station.yaml 若还写 expected_pci_address，就仍严格锁地址。确认设备归属后按新默认改 expected_xdma_device: xdma0_user 与 expected_pci_id: '10ee:9038'，不移除所有检查。
- Missing XDMA / 无 video：检查初始化、内核匹配、卡连接；不能靠关闭身份保护解决。
- 相机占用：正常结束自己的录制或 ROS 发布；stop.sh 不会结束别人启动的 Autoware。
- 四鱼眼离线：检查USB线、固定物理端口及by-path节点，关闭其他占用相机的程序。
- 雷达离线：核对网口/目的 IP、top 6700/7789、left 6701/7790、right 6702/7791、rear 6699/7788；不修改板算法掩盖断流。
- 无板短录像状态 2：看 capture.json；画面在线和可标定是两回事。

## 红绿灯预留与测试

保留 enabled=true、installed=false、required=false；ROS 话题 /sensing/camera/traffic_light_front/image_raw/compressed、`./traffic_cam_start.sh`、内参键 -、`./solve_joint.sh traffic` 全保留。未安装不阻塞 14 路。以后安装改 installed=true，验证发布者/ROS 网络/内参/位姿；不要提前启动不存在的第五相机。

```bash
./install.sh --check                  # 代码/配置，不启动设备
./scripts/smoke_station.sh            # 需要 ROS，隔离域 193 模拟消息
./scripts/validate_black_workflows.sh # 三项离线模拟，标注 SYNTHETIC
./scripts/validate_black_capture.sh   # 会启动真实设备，仅在空闲时现场执行
```

[验证记录](BLACK_VALIDATION.md)明确区分现场历史证据、本次本机测试、模拟精度。模拟结果不会安装为本车参数；实车精度需实拍复核。

## 已发布的黑车实测参数

10相机实测内参在 `config/black_vehicle/intrinsics/`；联合外参、Autoware格式候选与验证摘要在 [`config/black_vehicle/extrinsics/20261113/`](../config/black_vehicle/extrinsics/20261113/README.md)。目录说明包含坐标方向、度/弧度区别、14传感器清单和后续采集初值的选择方法。实时Autoware参数不自动覆盖。
