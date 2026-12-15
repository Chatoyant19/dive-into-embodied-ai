[中文](README.md)

# Headless MuJoCo on a Remote Server with Live Browser Visualization

Run MuJoCo on a Linux server that you can only reach over SSH and that has no desktop, then watch and control the 3D simulation in a local browser.

The `mujoco.viewer` used in [MuJoCo Quick Start](../../../../docs/foundations/simulation/3.mujoco.md) and [Getting Started with MuJoCo](../../../../docs/practices/robot-arm/mujoco-arm-pick-place/index.md) needs a local display, and X11 forwarding is usually too slow for remote use. This tool separates computation from display:

| Component | Runs on | Role |
| --- | --- | --- |
| MuJoCo | Remote server | Physics simulation and dynamics |
| Viser | Remote server | Web server; streams geom poses and receives UI input over WebSocket |
| SSH port forwarding | Local ↔ remote | Maps the server port to your machine securely |
| Browser | Local machine | Renders the 3D scene; rotate, zoom, and pan with the mouse |

The server needs no X11, desktop session, or OpenGL rendering context.

## Features

- Loads any MJCF scene and displays plane, sphere, ellipsoid, capsule, cylinder, box, and mesh geoms (hfield and sdf are not supported yet).
- Shows geom groups 0, 1, and 2 by default, matching MuJoCo's own viewer. Many robot models put collision geoms in group 3, so those stay hidden.
- Controls: Run, Pause, Step (one physics step), Reset, Speed (0.1× to 2.0×), and a simulation time readout.
- Adds one `ctrl` slider per actuator when the model has actuators, so you can drive arm joints directly.
- Advances physics at the fixed `timestep` from the XML; the browser updates at 30 FPS by default.

## Layout

```text
mujoco-remote-viewer/
├── mujoco_viser.py     # simulation + web visualization
├── requirements.txt
└── models/
    ├── ball.xml        # falling ball for checking the setup
    └── arm.xml         # simple arm with 3 position actuators and a cube to push
```

## Quick Start

### 1. Install dependencies on the server

```bash
conda create -n embodied-ai python=3.10 -y
conda activate embodied-ai
cd codes/foundations/simulation/mujoco-remote-viewer
python -m pip install -r requirements.txt
python -c "import mujoco, viser; print(mujoco.__version__, viser.__version__)"
# 3.17.0 1.1.1
```

### 2. Start the simulation on the server

```bash
python mujoco_viser.py                         # models/ball.xml by default
python mujoco_viser.py --model models/arm.xml  # arm example
```

Keep it running. By default Viser listens only on the server's `127.0.0.1:8080`, so it is not reachable from the network directly.

### 3. Forward the port from your local machine

In a new local terminal:

```bash
ssh -N -L 8080:127.0.0.1:8080 user@server-ip
```

`-N` forwards the port without opening a remote shell. Keep the connection open. With VS Code Remote-SSH you can forward port 8080 from the Ports panel instead.

### 4. Open the page locally

Go to <http://localhost:8080>.

## Checking the Setup

With `models/ball.xml`:

1. Click Reset; the ball returns to a height of 1 m.
2. Set Speed to 0.1 and click Run; the ball falls slowly.
3. Click Pause; the simulation stops. Click Run again; it continues.
4. Click Step; the simulation advances one physics step per click.
5. Set Speed to 2.0 and watch it speed up.
6. Rotate, zoom, and pan the view with the mouse.

With `models/arm.xml`: click Run, then drag the `shoulder_yaw`, `shoulder_pitch`, and `elbow` sliders under Actuators. The arm moves toward the target angles and can push the green cube.

## Command-Line Options

| Option | Default | Description |
| --- | --- | --- |
| `--model` | `models/ball.xml` | MJCF scene file |
| `--host` | `127.0.0.1` | Bind address. `0.0.0.0` exposes the page to anyone who can reach the server; keep the default and use SSH forwarding |
| `--port` | `8080` | Port. When several people share a server, pick different ports and match them in `ssh -L` |
| `--fps` | `30` | Browser update rate; does not change the physics timestep |
| `--groups` | `0,1,2` | Geom groups to show; for example, `0,1,2,3` also shows collision geoms |

## Troubleshooting

- **`Address already in use`**: The port is taken. Use another one, such as `--port 8081`, with `ssh -N -L 8081:127.0.0.1:8081 ...`.
- **The page does not load**: Check that the program is still running on the server, the local SSH forwarding session is still open, and both use the same port.
- **Models look gray or have no textures**: Only geom or material RGBA colors are used; textures are not loaded.
- **Terrain is missing**: hfield and sdf geoms are skipped, and their names are printed at startup.

## Next Steps

- Put your own control logic in `MujocoViserViewer._apply_controls()`, such as a PD controller or policy network output.
- Load other MJCF models with `--model`, such as arms, quadrupeds, and humanoids from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), or this repository's [Unitree G1 model](../../../practices/humanoid/unitree-g1-web/scene.xml).
