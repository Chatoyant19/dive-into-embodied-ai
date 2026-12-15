[English](README.en.md)

# MuJoCo 远程无头仿真 + 浏览器实时可视化

在只能通过 SSH 访问、没有图形桌面的 Linux 服务器上运行 MuJoCo，并在本地浏览器里实时查看和操作 3D 仿真。

[MuJoCo 快速上手](../../../../docs/foundations/simulation/3.mujoco.md) 和 [MuJoCo 仿真入门](../../../../docs/practices/robot-arm/mujoco-arm-pick-place/index.md) 中使用的 `mujoco.viewer` 需要本地显示器；X11 Forwarding 虽然能用，但远程时通常非常卡顿。本工具把计算和显示拆开：

| 组件 | 运行位置 | 职责 |
| --- | --- | --- |
| MuJoCo | 远程服务器 | 物理仿真与动力学计算 |
| Viser | 远程服务器 | Web 服务，通过 WebSocket 同步 geom 位姿、接收界面操作 |
| SSH 端口转发 | 本地 ↔ 远程 | 安全地把服务器端口映射到本地 |
| 浏览器 | 本地电脑 | 渲染 3D 场景、鼠标旋转/缩放/平移视角 |

服务器端不需要 X11、桌面环境，也不需要 OpenGL 渲染上下文。

## 功能

- 读取任意 MJCF 场景，自动显示 plane、sphere、ellipsoid、capsule、cylinder、box 和 mesh 类型的 geom（暂不支持 hfield 和 sdf）。
- 默认只显示 geom group 0、1、2，与 MuJoCo 自带查看器一致；很多机器人模型把碰撞体放在 group 3，因此不会被显示。
- 控件：Run、Pause、Step（单步）、Reset、Speed（0.1×～2.0×）和仿真时间显示。
- 模型中有执行器时，自动为每个执行器生成 `ctrl` 滑块，可以直接拖动控制机械臂关节。
- 物理按 XML 中的固定 `timestep` 推进，浏览器默认以 30 FPS 刷新。

## 目录

```text
mujoco-remote-viewer/
├── mujoco_viser.py     # 仿真 + Web 可视化
├── requirements.txt
└── models/
    ├── ball.xml        # 小球自由落体，用于验证环境
    └── arm.xml         # 3 个位置执行器的简易机械臂和一个可推动的方块
```

## 快速开始

### 1. 在服务器上安装依赖

```bash
conda create -n embodied-ai python=3.10 -y
conda activate embodied-ai
cd codes/foundations/simulation/mujoco-remote-viewer
python -m pip install -r requirements.txt
python -c "import mujoco, viser; print(mujoco.__version__, viser.__version__)"
# 3.17.0 1.1.1
```

### 2. 在服务器上启动仿真

```bash
python mujoco_viser.py                         # 默认 models/ball.xml
python mujoco_viser.py --model models/arm.xml  # 机械臂示例
```

保持程序运行。Viser 默认只监听服务器的 `127.0.0.1:8080`，外部网络无法直接访问。

### 3. 在本地电脑建立 SSH 端口转发

另开一个本地终端：

```bash
ssh -N -L 8080:127.0.0.1:8080 user@server-ip
```

`-N` 表示只转发端口、不打开远程 shell。保持该连接运行。使用 VS Code Remote-SSH 时，也可以在 “端口” 面板中转发 8080。

### 4. 在本地浏览器访问

打开 <http://localhost:8080>。

## 验证步骤

用 `models/ball.xml`：

1. 点击 Reset，小球回到 1 m 高度。
2. 把 Speed 设为 0.1，点击 Run，小球缓慢下落。
3. 点击 Pause，仿真停止；再点 Run，仿真继续。
4. 点击 Step，每次前进一个物理步长。
5. 把 Speed 设为 2.0，观察加速效果。
6. 用鼠标旋转、缩放、平移视角。

用 `models/arm.xml`：点击 Run 后拖动 Actuators 中的 `shoulder_yaw`、`shoulder_pitch`、`elbow` 滑块，机械臂会转向目标角度并可以推动绿色方块。

## 命令行参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--model` | `models/ball.xml` | MJCF 场景文件 |
| `--host` | `127.0.0.1` | 监听地址。改成 `0.0.0.0` 会把页面暴露给能访问服务器的所有人，建议始终配合 SSH 转发使用默认值 |
| `--port` | `8080` | 端口。多人共用一台服务器时请各自换一个端口，并同步修改 `ssh -L` 中的端口 |
| `--fps` | `30` | 浏览器刷新频率，不影响物理步长 |
| `--groups` | `0,1,2` | 要显示的 geom group，例如 `0,1,2,3` 会同时显示碰撞体 |

## 常见问题

- **`Address already in use`**：端口被占用，换一个端口，例如 `--port 8081`，并使用 `ssh -N -L 8081:127.0.0.1:8081 ...`。
- **浏览器打不开页面**：确认服务器上的程序仍在运行、本地 SSH 转发窗口没有退出，且两边端口一致。
- **模型显示为灰色或没有贴图**：当前只使用 geom 或材质的 RGBA 颜色，不加载纹理。
- **场景里缺少地形**：hfield 和 sdf 类型的 geom 会被跳过，程序启动时会打印被跳过的 geom 名称。

## 下一步

- 把自己的控制逻辑写进 `MujocoViserViewer._apply_controls()`，例如 PD 控制或策略网络输出。
- 用 `--model` 加载其他 MJCF 模型，例如 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) 中的机械臂、四足和人形机器人，或本仓库的 [Unitree G1 模型](../../../practices/humanoid/unitree-g1-web/scene.xml)。
