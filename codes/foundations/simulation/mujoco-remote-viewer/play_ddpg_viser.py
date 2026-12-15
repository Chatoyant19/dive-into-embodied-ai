"""Play back a trained DDPG actor from the dive-into-embodied-ai tutorial in a browser.

The Gymnasium environment runs the physics; the actor picks every action and Viser
mirrors the MuJoCo scene. Untick "Use policy" to watch the pole fall without control.

Usage:
    python play_ddpg_viser.py --checkpoint ~/practice/ddpg-ip/artifacts/ddpg_invertedpendulum_v5_actor.pt
    python play_ddpg_viser.py --checkpoint ... --env-id InvertedPendulum-v5 --port 8080
"""

import argparse
import importlib.util
import time
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
import viser

from mujoco_viser import DEFAULT_GROUPS, MujocoViserViewer

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[3]
DEFAULT_TRAIN_SCRIPT = (
    REPO_ROOT / "docs/practices/robot-arm/ddpg-mujoco/invertedpendulum-v5/train_ddpg_invertedpendulum_v5.py"
)


def load_actor_class(train_script: Path):
    """Import Actor from the tutorial script so the network definition stays in one place."""
    spec = importlib.util.spec_from_file_location("ddpg_train", train_script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Actor


class PolicyViewer(MujocoViserViewer):
    def __init__(self, env, actor, server, groups, render_fps, seed):
        self.env = env
        self.actor = actor
        self.seed = seed
        self.episode = 0
        self.obs, _ = env.reset(seed=seed)
        self.episode_return = 0.0
        self.episode_steps = 0
        super().__init__(env.unwrapped.model, env.unwrapped.data, server, groups, render_fps)

    def _build_gui(self):
        gui = self.server.gui
        run_button = gui.add_button("Run")
        pause_button = gui.add_button("Pause")
        reset_button = gui.add_button("Reset")
        self.policy_checkbox = gui.add_checkbox("Use policy", initial_value=True)
        self.speed_slider = gui.add_slider("Speed", min=0.1, max=2.0, step=0.1, initial_value=1.0)
        self.time_display = gui.add_number("Simulation Time (s)", initial_value=0.0, disabled=True)
        self.action_display = gui.add_number("Action", initial_value=0.0, disabled=True)
        self.return_display = gui.add_number("Episode return", initial_value=0.0, disabled=True)
        self.last_return_display = gui.add_number("Last episode return", initial_value=0.0, disabled=True)

        @run_button.on_click
        def _(_event):
            with self.lock:
                self.running = True

        @pause_button.on_click
        def _(_event):
            with self.lock:
                self.running = False

        @reset_button.on_click
        def _(_event):
            with self.lock:
                self.reset_requested = True

    def _reset(self):
        self.episode += 1
        self.obs, _ = self.env.reset(seed=self.seed + self.episode)
        self.episode_return = 0.0
        self.episode_steps = 0
        self.return_display.value = 0.0

    @torch.no_grad()
    def _policy_action(self):
        if not self.policy_checkbox.value:
            return np.zeros(self.env.action_space.shape, dtype=np.float32)
        obs = torch.as_tensor(self.obs, dtype=torch.float32).unsqueeze(0)
        return self.actor(obs).numpy()[0]

    def _env_step(self):
        action = self._policy_action()
        self.obs, reward, terminated, truncated, _ = self.env.step(action)
        self.episode_return += float(reward)
        self.episode_steps += 1
        self.action_display.value = round(float(action[0]), 3)
        self.return_display.value = round(self.episode_return, 1)
        if terminated or truncated:
            reason = "fell" if terminated else "time limit"
            print(f"episode {self.episode}: return={self.episode_return:.1f} steps={self.episode_steps} ({reason})")
            self.last_return_display.value = round(self.episode_return, 1)
            self._reset()

    def run_forever(self):
        # One env.step advances frame_skip physics steps, so pace by env dt instead.
        env_dt = self.env.unwrapped.dt
        last_wall_time = time.perf_counter()
        last_render_time = last_wall_time
        sim_accumulator = 0.0

        while True:
            now = time.perf_counter()
            wall_dt = min(now - last_wall_time, 0.1)
            last_wall_time = now

            with self.lock:
                running = self.running
                reset, self.reset_requested = self.reset_requested, False

            if reset:
                self._reset()
                sim_accumulator = 0.0
            if running:
                sim_accumulator += wall_dt * self.speed_slider.value
                while sim_accumulator >= env_dt:
                    self._env_step()
                    sim_accumulator -= env_dt
            else:
                sim_accumulator = 0.0

            now = time.perf_counter()
            if reset or now - last_render_time >= self.render_interval:
                self._sync_scene()
                last_render_time = now

            time.sleep(0.001)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--checkpoint", type=Path, required=True, help="actor .pt saved by the training script")
    parser.add_argument("--env-id", default="InvertedPendulum-v5")
    parser.add_argument("--hidden-dim", type=int, default=256, help="must match training")
    parser.add_argument("--train-script", type=Path, default=DEFAULT_TRAIN_SCRIPT)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--host", default="127.0.0.1", help="bind address (default: localhost only)")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--fps", type=float, default=30.0, help="browser update rate")
    parser.add_argument("--groups", default=",".join(map(str, DEFAULT_GROUPS)))
    return parser.parse_args()


def main():
    args = parse_args()
    env = gym.make(args.env_id)
    obs_dim = int(np.prod(env.observation_space.shape))
    action_dim = int(np.prod(env.action_space.shape))
    low = env.action_space.low.astype(np.float32)
    high = env.action_space.high.astype(np.float32)

    Actor = load_actor_class(args.train_script)
    actor = Actor(obs_dim, action_dim, args.hidden_dim, low, high)
    actor.load_state_dict(torch.load(args.checkpoint.expanduser(), map_location="cpu", weights_only=True))
    actor.eval()

    groups = {int(g) for g in args.groups.split(",") if g.strip()}
    server = viser.ViserServer(host=args.host, port=args.port)
    viewer = PolicyViewer(env, actor, server, groups, args.fps, args.seed)
    port = server.get_port()

    print("===================================")
    if port != args.port:
        print(f"WARNING: port {args.port} is in use (another viewer still running?); using {port} instead")
    print(f"Env: {args.env_id}  (env dt = {env.unwrapped.dt} s)")
    print(f"Checkpoint: {args.checkpoint}")
    print(f"Web interface: http://{args.host}:{port}")
    print(f"Local machine: ssh -N -L {port}:127.0.0.1:{port} user@server")
    print("Click Run in the browser to start.")
    print("===================================")

    try:
        viewer.run_forever()
    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        server.stop()
        env.close()


if __name__ == "__main__":
    main()
