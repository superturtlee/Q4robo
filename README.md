# Q4 四足机器人 · 运动学尺寸修正版

现已包含本地 INO 物理仿真：运行 `simulation/start.sh`，打开 <http://127.0.0.1:8765>。支持上传 `.ino`、MuJoCo 动力学、可调地面摩擦、串口输入及运行日志。详见 [仿真使用说明](simulation/README.md)。

依据提供的参考图片和“四足机器人资源包”运动学代码建立。四腿保持俯视四条对称轴，脚端为收拢尖足，带圆钝锥形橡胶缓冲套。

## 主要文件

- `exports/quadruped_assembly.step`：最新机械 CAD 装配，202 个命名、着色实体。
- `preview/overview.png`：修正后的立体、俯视和正视图。
- `preview/kinematic_dimensions.png`：运动链尺寸与坐标基准图。
- `preview/viewer.html`：离线三维查看器，可旋转、缩放、隐藏上盖、显示对称轴和分解展示。
- `DIMENSION_CHANGES.md`：尺寸依据、源码位置、修正前后对照及校核范围。
- `exports/joint_coordinates.json`：四条腿的髋、肩、膝、橡胶接触点坐标及测得长度。
- `exports/validation.json`：STEP 实体回读、对称性、CAD 运动链检查。
- `exports/source_kinematics_validation.json`：实际运行原始 Arduino 正逆解的桌面校核报告。
- `exports/part_sources/`：每类零件的代表 STEP 实体，保留装配坐标；完整实例位于装配文件中。
- `exports/bom.csv`：简化零件族和数量清单。
- `exports/quadruped_preview.glb`：展示网格，长度坐标沿用毫米；机械 CAD 请使用 STEP。
- `Q4_quadruped_CAD.zip`：本版完整交付包。

## 尺寸和坐标

尺寸单位为毫米。腿根关节中心在 `(±55,±55,0)`，组成 110 × 110 正方形；髋至肩水平偏置 36.5，肩至膝轴距 100，膝至橡胶接触足尖 123。

CAD 使用与程序相同的躯干坐标系。当前姿态取自 `move_body.ino` 的示例：四足分别位于 `(±150,±150,−50)`，采用 α 分支逆解，模型关节角为 `(0°,44.509840°,−122.050293°)`。当前装配包围尺寸约 322.57 × 322.57 × 134.10；这是当前姿态与参考壳体的外廓，不是运动学参数。

110 是腿根中心距，不能作为底盘外廓尺寸。板形、3 mm 板厚、上下板 43 mm 间距、舵机壳体、紧固件和孔位仍是参考构造。需要实际器件尺寸图才能继续形成制造模型。

## 修改和重建

运动学尺寸由 `kinematics.py` 读取 `parameters.json` 中 `dimension_source` 指定的源码快照；姿态目标读取 `pose_source` 指定的 `move_body.ino`。`parameters.json` 中其余参数用于参考外形。这样连杆长度和姿态不会再由另一组手工估算值覆盖。

```bash
cd /home/wyb/Documents/quadruped_robot_cad
./.venv/bin/python build_model.py
./.venv/bin/python verify_source_kinematics.py
./.venv/bin/python make_preview.py
./.venv/bin/python package_model.py
```

换一台电脑可使用 Python 3.11 创建虚拟环境并安装 `requirements.txt`；运行源码对照检查还需要 `g++`。校核程序不连接或控制机器人。当前 CAD 生成器支持正方形腿根布局、四腿相同关节角且零偏航的对称姿态；一般非对称行走姿态需要扩展装配生成逻辑。

## 来源、版本和限制

`reference/kinematics/` 保存本次使用的代码快照及原路径、SHA-256。用户提供的资源包没有改动。上一版估算模型已在本地备份为 `history/Q4_estimated_dimensions_v1.zip`，该历史备份不纳入最新交付压缩包。

STEP 保留独立实体，但没有 CAD 原生特征树或活动关节配合；参数化来源为 Python 脚本。源码数值校核用于确认几何运动链，不代表机械加工精度。未校核全运动范围干涉、受力、扭矩、橡胶压缩和动态接触。
# Q4robo
