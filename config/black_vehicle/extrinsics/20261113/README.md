# 对坐黑车实测内外参（2026-11-12 / 2026-11-13）

内参来自本车十路独立ChArUco采集。联合标定使用716组真实采集，固定车顶雷达，求解10相机与其余3雷达的外参。红绿灯相机未安装，保留逻辑槽位。

| 文件 | 用途与单位 |
|---|---|
| `../../intrinsics/<camera>.yaml` | 默认内参；与 `<camera>/camera_info.yaml` 内容一致 |
| `extrinsics_all_14.yaml` | 统一结果、逐传感器检查状态、4×4矩阵；平移米，固定XYZ欧拉角为**度**，四元数xyzw |
| `autoware_sensor_kit_calibration_candidate.yaml` | Autoware格式候选；平移米，roll/pitch/yaw为**弧度**；含link→optical固定变换 |
| `summary_final.json` / `.csv` | 各传感器分组复算稳定性与误差 |
| `bundle_cross_validation_curated.json` | GMSL/雷达整组板观测留出验证 |
| `fisheye_recovery_validation_curated.json` | 鱼眼相对参考相机/板位姿的验证 |
| `review_integrity.json` | 数量、矩阵、TF树无环和两种格式重建一致性检查 |

`p_parent = R_parent_from_sensor @ p_sensor + t_parent_from_sensor`。参考为 `velodyne_top_base_link`；optical轴为x右、y下、z前，不可当作camera_link。车顶相对sensor_kit_base_link的单位变换继承现有坐标约定，不是新测得的车体或地面绝对位姿。

GMSL通道0左后、3正后、4正前、5左前、6右前、7右后。正前60°为plumb_bob五项畸变，其余100°为rational_polynomial八项，适用1920×1080。四鱼眼为equidistant四项，800×600；前/后最高阶k4固定为0。逻辑通道不等于Linux全局video节点。

## 检查与限制

13个待求外参通过清理后数据的离线检查，车顶为固定参考。GMSL留出像素P95约1.56–2.67px，鱼眼约1.48–2.89px。阈值：分组位置差<7cm、旋转差<0.7°、像素P95<3px、平面一致性P95<10cm、法向P95<10°；鱼眼至少6种有效板位姿。

先排除固定内参单图自检不稳、角点支持不足65%和法向不可观测的板观测；部分标记恢复也遵守剔除规则。真实像素展开只用于重新解码，不插入预测或合成角点。原始数据、完整剔除记录、代码和叠加图保留于独立备份及本地审阅包，不将17GB原始采集放入Git。

这是本批数据的内部一致性检查，不是外场独立测量真值。固定ICP先验、重复板位置限制验证独立性；鱼眼误差不包含参考相机的全部不确定度。右鱼眼恰有6种有效位姿，建议重点实车验收。

## 读取与部署

默认黑车内参目录已安装上述内参。`config/black_vehicle/initial_extrinsics.yaml` 保留已有Autoware初值；需要把本次结果用于后续标定时，在本机 `config/local.env` 添加或修改此项，保留其他设置：

```bash
CALIBRATION_INITIAL_EXTRINSICS=config/black_vehicle/extrinsics/20261113/extrinsics_all_14.yaml
```

`local.env` 不入库。此提交不覆盖工控机正在运行的Autoware文件，也不自动发布另一套TF。实车验收后再由部署流程使用Autoware格式候选，避免重复发布TF。
