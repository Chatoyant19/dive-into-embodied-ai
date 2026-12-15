"""Run a MuJoCo simulation on a headless server and view it in a browser.

MuJoCo steps the physics on the server. Viser serves a web page, streams
geom poses over WebSocket, and the local browser renders the 3D scene.
No X11, desktop session, or server-side OpenGL context is required.

Usage:
    python mujoco_viser.py                       # models/ball.xml
    python mujoco_viser.py --model models/arm.xml
    python mujoco_viser.py --model /path/to/scene.xml --port 8081

Then, on the local machine:
    ssh -N -L 8080:127.0.0.1:8080 user@server
and open http://localhost:8080
"""

from __future__ import annotations

import argparse
import re
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import viser

HERE = Path(__file__).resolve().parent
DEFAULT_MODEL = HERE / "models" / "ball.xml"

# MuJoCo's own viewer shows geom groups 0, 1, and 2 by default. Many robot
# models put collision-only geoms in group 3, so they stay hidden here too.
DEFAULT_GROUPS = (0, 1, 2)
# MuJoCo uses this geom rgba when none is set; a material color wins then.
MJ_DEFAULT_RGBA = np.array([0.5, 0.5, 0.5, 1.0], dtype=np.float32)
INFINITE_PLANE_HALF_SIZE = 5.0


# ==========================================
# Mesh generation for MuJoCo primitive geoms
# ==========================================


def lathe(profile: list[tuple[float, float]], segments: int = 32):
    """Revolve (radius, z) points, listed top to bottom, around the z axis."""
    angles = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    cos, sin = np.cos(angles), np.sin(angles)
    vertices = np.array(
        [(r * c, r * s, z) for r, z in profile for c, s in zip(cos, sin)],
        dtype=np.float32,
    )
    faces = []
    for i in range(len(profile) - 1):
        for j in range(segments):
            a = i * segments + j
            b = (i + 1) * segments + j
            c = (i + 1) * segments + (j + 1) % segments
            d = i * segments + (j + 1) % segments
            faces += [(a, b, c), (a, c, d)]
    return vertices, np.array(faces, dtype=np.uint32)


def arc(radius: float, z_offset: float, start: float, stop: float, n: int):
    """Points on a quarter/half circle in the (radius, z) half-plane."""
    return [
        (radius * np.sin(t), z_offset + radius * np.cos(t))
        for t in np.linspace(start, stop, n)
    ]


def sphere_mesh(radii, rings: int = 16):
    vertices, faces = lathe(arc(1.0, 0.0, 0.0, np.pi, rings + 1))
    return vertices * np.asarray(radii, dtype=np.float32), faces


def capsule_mesh(radius: float, half_length: float, rings: int = 8):
    profile = arc(radius, half_length, 0.0, np.pi / 2, rings + 1)
    profile += arc(radius, -half_length, np.pi / 2, np.pi, rings + 1)
    return lathe(profile)


def cylinder_mesh(radius: float, half_length: float):
    # Corner points are duplicated so caps and side get separate normals.
    h = half_length
    return lathe([(0, h), (radius, h), (radius, h), (radius, -h), (radius, -h), (0, -h)])


def box_mesh(half_sizes):
    vertices, faces = [], []
    for axis in range(3):
        for sign in (1.0, -1.0):
            u = np.eye(3)[(axis + 1) % 3]
            v = np.eye(3)[(axis + 2) % 3]
            if sign < 0:
                u, v = v, u  # keep u x v pointing outward
            center = sign * np.eye(3)[axis]
            base = len(vertices)
            vertices += [center - u - v, center + u - v, center + u + v, center - u + v]
            faces += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    vertices = np.array(vertices, dtype=np.float32) * np.asarray(half_sizes, dtype=np.float32)
    return vertices, np.array(faces, dtype=np.uint32)


def plane_mesh(half_x: float, half_y: float):
    hx = half_x or INFINITE_PLANE_HALF_SIZE
    hy = half_y or INFINITE_PLANE_HALF_SIZE
    vertices = np.array([(-hx, -hy, 0), (hx, -hy, 0), (hx, hy, 0), (-hx, hy, 0)], dtype=np.float32)
    return vertices, np.array([(0, 1, 2), (0, 2, 3)], dtype=np.uint32)


def geom_mesh(model: mujoco.MjModel, geom_id: int):
    """Return (vertices, faces) in the geom frame, or None if unsupported."""
    gtype = model.geom_type[geom_id]
    size = model.geom_size[geom_id]
    G = mujoco.mjtGeom
    if gtype == G.mjGEOM_PLANE:
        return plane_mesh(size[0], size[1])
    if gtype == G.mjGEOM_SPHERE:
        return sphere_mesh((size[0],) * 3)
    if gtype == G.mjGEOM_ELLIPSOID:
        return sphere_mesh(size[:3])
    if gtype == G.mjGEOM_CAPSULE:
        return capsule_mesh(size[0], size[1])
    if gtype == G.mjGEOM_CYLINDER:
        return cylinder_mesh(size[0], size[1])
    if gtype == G.mjGEOM_BOX:
        return box_mesh(size[:3])
    if gtype == G.mjGEOM_MESH:
        mesh_id = model.geom_dataid[geom_id]
        v0, nv = model.mesh_vertadr[mesh_id], model.mesh_vertnum[mesh_id]
        f0, nf = model.mesh_faceadr[mesh_id], model.mesh_facenum[mesh_id]
        return (
            model.mesh_vert[v0 : v0 + nv].astype(np.float32),
            model.mesh_face[f0 : f0 + nf].astype(np.uint32),
        )
    return None  # hfield, sdf, ...


def geom_rgba(model: mujoco.MjModel, geom_id: int) -> np.ndarray:
    rgba = model.geom_rgba[geom_id]
    mat_id = model.geom_matid[geom_id]
    if mat_id >= 0 and np.allclose(rgba, MJ_DEFAULT_RGBA):
        rgba = model.mat_rgba[mat_id]
    return rgba


def xmat_to_wxyz(xmat: np.ndarray) -> np.ndarray:
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, xmat)
    return quat


def safe_name(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9_-]", "_", text)


# ==========================================
# Viewer
# ==========================================


class MujocoViserViewer:
    def __init__(self, model, data, server, groups, render_fps):
        self.model = model
        self.data = data
        self.server = server
        self.render_interval = 1.0 / render_fps

        self.lock = threading.Lock()
        self.running = False
        self.reset_requested = False
        self.step_requested = False

        self.geom_handles: dict[int, viser.MeshHandle] = {}
        self._build_scene(groups)
        self._build_gui()

    def _build_scene(self, groups):
        model, scene = self.model, self.server.scene
        scene.set_up_direction("+z")
        scene.add_grid("/grid", width=4.0, height=4.0, position=(0.0, 0.0, 0.001))

        skipped = []
        for geom_id in range(model.ngeom):
            rgba = geom_rgba(model, geom_id)
            if model.geom_group[geom_id] not in groups or rgba[3] == 0:
                continue
            mesh = geom_mesh(model, geom_id)
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            if mesh is None:
                skipped.append(name or f"geom {geom_id}")
                continue
            vertices, faces = mesh
            gtype = model.geom_type[geom_id]
            self.geom_handles[geom_id] = scene.add_mesh_simple(
                f"/mujoco/geom_{geom_id}_{safe_name(name)}",
                vertices,
                faces,
                color=tuple(int(round(c * 255)) for c in rgba[:3]),
                opacity=float(rgba[3]) if rgba[3] < 1.0 else None,
                flat_shading=gtype == mujoco.mjtGeom.mjGEOM_BOX,
                side="double" if gtype == mujoco.mjtGeom.mjGEOM_PLANE else "front",
                position=self.data.geom_xpos[geom_id],
                wxyz=xmat_to_wxyz(self.data.geom_xmat[geom_id]),
            )

        # Geoms on bodies welded to the world never move; skip their updates.
        self.dynamic_geoms = [
            g for g in self.geom_handles if model.body_weldid[model.geom_bodyid[g]] != 0
        ]
        print(f"Visible geoms: {len(self.geom_handles)} ({len(self.dynamic_geoms)} moving)")
        if skipped:
            print(f"Skipped unsupported geoms (hfield/sdf): {', '.join(skipped)}")

        center, extent = model.stat.center, model.stat.extent

        @self.server.on_client_connect
        def _(client: viser.ClientHandle):
            client.camera.position = tuple(center + extent * np.array([1.5, -1.5, 1.0]))
            client.camera.look_at = tuple(center)

    def _build_gui(self):
        gui = self.server.gui
        run_button = gui.add_button("Run")
        pause_button = gui.add_button("Pause")
        step_button = gui.add_button("Step")
        reset_button = gui.add_button("Reset")
        self.speed_slider = gui.add_slider("Speed", min=0.1, max=2.0, step=0.1, initial_value=1.0)
        self.time_display = gui.add_number("Simulation Time (s)", initial_value=0.0, disabled=True)

        @run_button.on_click
        def _(_event):
            with self.lock:
                self.running = True

        @pause_button.on_click
        def _(_event):
            with self.lock:
                self.running = False

        @step_button.on_click
        def _(_event):
            with self.lock:
                self.running = False
                self.step_requested = True

        @reset_button.on_click
        def _(_event):
            with self.lock:
                self.running = False
                self.reset_requested = True

        # One slider per actuator; values are written to data.ctrl each step.
        self.ctrl_sliders = []
        if self.model.nu:
            with gui.add_folder("Actuators"):
                for i in range(self.model.nu):
                    name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or f"actuator {i}"
                    if self.model.actuator_ctrllimited[i]:
                        low, high = (float(x) for x in self.model.actuator_ctrlrange[i])
                    else:
                        low, high = -1.0, 1.0
                    self.ctrl_sliders.append(
                        gui.add_slider(
                            name,
                            min=low,
                            max=high,
                            step=(high - low) / 200,
                            initial_value=float(np.clip(0.0, low, high)),
                        )
                    )

    def _apply_controls(self):
        for i, slider in enumerate(self.ctrl_sliders):
            self.data.ctrl[i] = slider.value

    def _reset(self):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        for slider in self.ctrl_sliders:
            slider.value = float(np.clip(0.0, slider.min, slider.max))

    def _sync_scene(self):
        with self.server.atomic():
            for geom_id in self.dynamic_geoms:
                handle = self.geom_handles[geom_id]
                handle.position = self.data.geom_xpos[geom_id]
                handle.wxyz = xmat_to_wxyz(self.data.geom_xmat[geom_id])
            self.time_display.value = round(self.data.time, 3)

    def run_forever(self):
        physics_dt = self.model.opt.timestep
        last_wall_time = time.perf_counter()
        last_render_time = last_wall_time
        sim_accumulator = 0.0

        while True:
            now = time.perf_counter()
            # Cap the step so a stall does not trigger a long catch-up burst.
            wall_dt = min(now - last_wall_time, 0.1)
            last_wall_time = now

            with self.lock:
                running = self.running
                reset, self.reset_requested = self.reset_requested, False
                single_step, self.step_requested = self.step_requested, False

            if reset:
                self._reset()
                sim_accumulator = 0.0
            if running:
                # Convert wall time to simulation time, then step at a fixed dt.
                sim_accumulator += wall_dt * self.speed_slider.value
                self._apply_controls()
                while sim_accumulator >= physics_dt:
                    mujoco.mj_step(self.model, self.data)
                    sim_accumulator -= physics_dt
            else:
                sim_accumulator = 0.0
                if single_step:
                    self._apply_controls()
                    mujoco.mj_step(self.model, self.data)

            now = time.perf_counter()
            if reset or single_step or now - last_render_time >= self.render_interval:
                self._sync_scene()
                last_render_time = now

            time.sleep(0.001)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL, help="MJCF scene file")
    parser.add_argument("--host", default="127.0.0.1", help="bind address (default: localhost only)")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--fps", type=float, default=30.0, help="browser update rate")
    parser.add_argument(
        "--groups",
        default=",".join(map(str, DEFAULT_GROUPS)),
        help="comma-separated geom groups to show (default: 0,1,2)",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    groups = {int(g) for g in args.groups.split(",") if g.strip()}
    server = viser.ViserServer(host=args.host, port=args.port)
    viewer = MujocoViserViewer(model, data, server, groups, args.fps)
    # Viser silently moves to the next free port when the requested one is taken.
    port = server.get_port()

    print("===================================")
    if port != args.port:
        print(f"WARNING: port {args.port} is in use (another viewer still running?); using {port} instead")
    print("MuJoCo + Viser Simulation Started")
    print(f"Model: {args.model}")
    print(f"Physics timestep: {model.opt.timestep} s")
    print(f"Visualization FPS: {args.fps}")
    print(f"Web interface: http://{args.host}:{port}")
    print(f"Local machine: ssh -N -L {port}:127.0.0.1:{port} user@server")
    print("===================================")

    try:
        viewer.run_forever()
    except KeyboardInterrupt:
        print("\nSimulation stopped")
    finally:
        server.stop()


if __name__ == "__main__":
    main()
