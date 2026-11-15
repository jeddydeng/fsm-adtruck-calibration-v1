# fsm-adtruck-calibration-v1 · 黑车标定工具

这里是 **black_vehicle 分支**：相机内参、四雷达/相机联合外参、四鱼眼外参及 BEV 拼接。黑车环境为 **Ubuntu 22.04 + ROS 2 Humble + 系统 Python 3.10**。标定入口不启动 Autoware、CAN 或车辆控制。

## 已同步的实车内外参

2026-11-12 的10相机实测内参和2026-11-13 的联合外参已入库，见[参数、坐标约定与离线验证](config/black_vehicle/extrinsics/20261113/README.md)。外参覆盖10相机和4雷达（车顶为固定参考），不包含缺席红绿灯相机。此提交不替换工控机正在运行的 Autoware 配置。

## 1. 第一次安装（只做一次）

在工控机桌面打开终端，以普通用户执行，**不要整段使用 sudo**：

```bash
mkdir -p ~/projects
cd ~/projects
git clone --branch black_vehicle --single-branch https://github.com/jeddydeng/fsm-adtruck-calibration-v1.git
cd fsm-adtruck-calibration-v1
git branch --show-current   # 必须输出 black_vehicle
```

如果目录已存在，不要覆盖：进入原目录，检查分支和 `git status`；确认没有本地改动后再 `git pull --ff-only`。不要在 main 上运行黑车。**每个新克隆目录都要自己安装 .venv、编译 ros_ws，其他目录安装过不算。**

黑车原工控机已有 ROS 和系统依赖：

```bash
PYTHON_BIN=/usr/bin/python3 ./install.sh --python-only
./scripts/build.sh
./install.sh --check
```

全新专用 Ubuntu 22.04：用下面这一条代替上面三条（请求管理员密码，安装系统依赖、ROS、Python 环境并编译）：

```bash
PYTHON_BIN=/usr/bin/python3 ./install.sh --full
```

完成后注销并重新登录。已有 ROS 但缺少系统依赖时，见[详细安装说明](docs/BLACK_VEHICLE.md#首次安装与更新)。清单：[requirement.txt](requirement.txt)、[environment/apt.txt](environment/apt.txt)。不要复制别处的 .venv / build / install。

**硬件前提：** 随库 GMSL 模块只支持内核 `5.15.105-0515105-generic`，其他内核需供应商提供匹配模块；脚本不会自动换内核或绕过检查。还需要正确的雷达网络配置和4路直连USB鱼眼。见[开机检查](docs/BLACK_VEHICLE.md#每次开机后的检查)。

## 2. 每次采集怎么操作

进入项目目录，关闭其他占用相机的程序；三种流程不要同时运行。

| 工作 | 运行命令 | 操作与结束 |
|---|---|---|
| 单相机内参 | `./start_intrinsics.sh` | 按数字选相机，移动 ChArUco 板；点中预览窗口按 q 停止，最长 20 分钟 |
| 四雷达 + 全部相机外参 | `./start_joint.sh` | 打开 `http://127.0.0.1:8765`，确认在线/新鲜度后点击保存；结束运行 `./stop.sh` |
| 四鱼眼 BEV | `./start_joint.sh` | 同一页面，按[四角地面板 14 组方案](docs/BLACK_VEHICLE.md#c-四鱼眼外参及-bev)摆板、保存；结束运行 `./stop.sh` |

GMSL 会自动初始化，首次可能要求 sudo 密码；也可先运行 `./drivers/black_vehicle/gmsl_camera_init.sh`，不再依赖其他工程的脚本。鱼眼默认直连USB，保持800×600，不启动Pi图传或本地网关。

内参按键：**1/2/3/4/5/6 → GMSL video0/3/4/5/6/7；7/8/9/0 → 前/后/左/右鱼眼**。`-` 为未来红绿灯相机预留，当前未安装，选择后提示并退出。

默认内参数据：`data/camera_data/相机名_时间/`；联合/BEV：`data/raw_extrinsic_data/时间/`。离线/过期设备跳过，其余照常保存。**保存成功不代表齐全或标定合格**：当前应有 4 份 PCD + 10 张图片，检查 manifest.json 的 `complete_required_sensor_set` 为 true。

## 3. 采完怎么计算

```bash
# 按采集时的按键选择相机；替换为终端显示的实际采集目录
./solve_intrinsics.sh 1 /绝对路径/GMSL采集目录
./solve_intrinsics.sh 7 /绝对路径/前鱼眼采集目录
```

内参结果在 output/intrinsics/，审核报告和去畸变图后才安装到黑车内参目录。本次联合外参已单独入库，可按参数说明选作后续求解初值；BEV 需四鱼眼内参及车体/地面坐标约定。请按[完整中文操作说明](docs/BLACK_VEHICLE.md)继续，不要套用历史车辆参数。[英文维护与操作说明](docs/OPERATIONS_EN.md)供其他开发者/agent 使用。

## 黑车设备与目录

| 设备 | 当前配置 |
|---|---|
| 四雷达 | top RSHELIOS_16P；left/right RSHELIOS；rear RSE1；端口及初值在 config/black_vehicle/ |
| 六 GMSL | XDMA card0通道0/3/4/5/6/7，动态解析video节点；1920×1080 UYVY。0左后、3正后、4正前60°、5左前、6右前、7右后；其余100° |
| 四鱼眼 | 工控机直连USB，MJPEG **800×600**；前/后/左/右固定USB端口9/8.1/14/7 |
| 红绿灯相机 | 未安装；保留第 15 个槽及采集/求解入口，缺席不阻塞其余 14 路 |

- config/vehicle.env：黑车默认值；config/local.env.example：可选本机覆盖示例（Humble/domain 0）。
- config/black_vehicle/：设备映射、雷达端口、已有 Autoware 初值、10相机实测内参及独立存放的联合外参。
- drivers/black_vehicle/：GMSL 初始化及 ROS 发布、雷达启动；厂商许可声明保留。
- drivers/pi_capture、pi_gateway、pi_sender：鱼眼 SDK、工控机接收与树莓派发送程序。工控机不要运行 Pi sender。
- ros_ws/src/：rslidar_sdk、rslidar_msg、camera_usb_pkg 三个 ROS 包。
- data/、output/：采集与求解输出，不入 Git；result/：历史回归样本，**不是黑车标定结果**。

## 常见问题与验证

- 找不到 .venv/bin/python 或 ROS 包：在**当前目录**重新完成第 1 步，不要复制旧编译文件。
- 没有 /dev/video：运行本项目 GMSL 初始化；模块/内核不匹配时停止，联系供应商。
- `does not belong to ...`：新版核对视频设备与 xdma0_user 的归属和 PCI ID 10ee:9038，允许总线号变化。不要删除身份检查；检查自定义配置是否仍残留旧 expected_pci_address。
- 不弹网页：手动打开本机 http://127.0.0.1:8765；远程访问用 SSH 隧道，见详细说明。
- 内参采集 status 2：不足 20 张合格板图，录像仍保留；不是崩溃，也不是标定完成。

软件检查：`./install.sh --check`；三流程模拟：`./scripts/validate_black_workflows.sh`。[验证记录及边界](docs/BLACK_VALIDATION.md)。模拟通过不等于实车精度通过，结果不会自动写入 Autoware。
