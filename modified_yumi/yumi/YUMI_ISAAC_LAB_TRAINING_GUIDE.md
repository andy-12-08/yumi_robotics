# How to Train the Yumi Robot in Isaac Lab (From Scratch)

This guide explains how to set up and train your **Yumi** dual-arm robot (`yumi.urdf`) in **Isaac Lab** for reinforcement learning (RL). It follows the same ideas as the [Zero-To-Hero Cart-Pole Guide](https://lycheeai-hub.com/isaac-lab/projects/zero-to-hero-cart-pole-guide-text) and the [Isaac Lab documentation](https://isaac-sim.github.io/IsaacLab/main/index.html).

---

## 1. Definitions: Scene vs Environment

- **Scene**  
  The **scene** is the **simulation world** at a given moment: what exists in the USD stage (ground, lights, robots, objects) and where they are. In Isaac Lab, the scene is defined by an **`InteractiveSceneCfg`**: it lists assets (ground plane, lights, your robot) and settings like `num_envs` and `env_spacing`.  
  So: **scene = “what is in the sim and how many copies of it”**.

- **Environment**  
  The **environment** is the **RL (Gym) environment**: the interface the learning algorithm uses. It includes:
  - The **scene** (physics + assets),
  - **Observations** (what the policy sees),
  - **Actions** (what the policy sends to the robot),
  - **Rewards** and **dones** (when to stop an episode and what to optimize).

So: **environment = scene + task logic (obs, actions, rewards, resets)**.  
You **design the scene** (robot + world), then **implement the environment** (task) on top of it.

---

## 2. Prerequisites

- **Isaac Lab** (and Isaac Sim) installed and working.  
  Your URDF lives under something like `c:\IsaacLab\urdfs\yumi\...`. The **training scripts and converters** must be run from the **root of the full Isaac Lab repository** (where `isaaclab.sh` / `isaaclab.bat` and `scripts/` live). If your `c:\IsaacLab` is only the `urdfs` tree, clone the full [Isaac Lab repo](https://github.com/isaac-sim/IsaacLab) and place or symlink your `urdfs/yumi` inside it.

- **Your Yumi URDF**  
  - Path used in this guide: `urdfs/yumi/yumi_description/urdf/yumi.urdf`  
  - Robot: 14 revolute arm joints (7 right + 7 left) + 2 gripper joints (right + left).  
  - Meshes are referenced as `../meshes/...` (relative to the URDF), so they must stay in `yumi_description/meshes/` (and optional `meshes/gripper/`, `meshes/coarse/` etc.) for the converter to find them.

---

## 3. Step-by-Step: From URDF to Training

### Step 1: Prepare the URDF (if needed)

Isaac Lab’s URDF importer does **not** support `<gazebo>`, `<transmission>`, or `<mimic>`. For a **first pass** you can:

- **Option A:** Use the existing `yumi.urdf` and see if the converter skips unsupported tags (sometimes it does).
- **Option B:** Copy `yumi.urdf` to e.g. `yumi_isaac.urdf` and temporarily remove:
  - All `<gazebo>...</gazebo>` blocks.
  - All `<transmission>...</transmission>` blocks.
  - The `<mimic joint="..."/>` line inside `gripper_r_joint_m` and `gripper_l_joint_m` (or the importer may ignore them).

Keep mesh paths as they are (`../meshes/...`) so they resolve when running the converter from the URDF directory or with correct working directory.

---

### Step 2: Convert URDF → USD

Isaac Sim uses **USD**; Isaac Lab provides a script to turn a URDF into a USD robot.

**From the Isaac Lab repo root** (e.g. where `isaaclab.bat` is on Windows):

```bat
isaaclab.bat -p scripts\tools\convert_urdf.py ^
  urdfs\yumi\yumi_description\urdf\yumi.urdf ^
  source\isaaclab_assets\data\Robots\Yumi\yumi.usd ^
  --fix-base ^
  --merge-joints ^
  --joint-stiffness 0.0 ^
  --joint-damping 0.0 ^
  --joint-target-type none ^
  --headless
```

- **`--fix-base`**: Yumi is fixed to the world (you have `world_joint`), so the base is not floating.
- **`--merge-joints`**: Merges fixed joints to simplify the articulation (recommended).
- **`--joint-stiffness 0.0 --joint-damping 0.0 --joint-target-type none`**: So the USD doesn’t add its own position/velocity control; you’ll drive the robot with Isaac Lab’s actuators (e.g. effort or position targets) for RL.
- **`--headless`**: No GUI; script exits after conversion.

If the converter reports errors (e.g. due to `<gazebo>` or `<transmission>`), use the cleaned `yumi_isaac.urdf` as the first argument. Ensure all mesh paths in the URDF are valid relative to the URDF file location.

After this step you have: **`source/isaaclab_assets/data/Robots/Yumi/yumi.usd`**.

---

### Step 3: Define the Robot Configuration (`ArticulationCfg`)

You need an **`ArticulationCfg`** that tells Isaac Lab how to spawn and control the Yumi USD.

Create a robot config module inside the Isaac Lab source tree, e.g.:

**`source/isaaclab_assets/isaaclab_assets/robots/yumi/yumi_cfg.py`** (or in your own extension):

```python
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.assets.articulation.articulation_cfg import RigidBodyPropertiesCfg, ArticulationRootPropertiesCfg
import isaaclab.sim as sim_utils

# Path relative to your extension or use absolute path to the USD you created
YUMI_USD_PATH = "path/to/IsaacLab/source/isaaclab_assets/data/Robots/Yumi/yumi.usd"

YUMI_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=YUMI_USD_PATH,
        rigid_props=RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=5.0,
        ),
        articulation_props=ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,  # set True if you need self-collision
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=1,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.1),  # match your world_joint in URDF
        joint_pos={
            "yumi_joint_1_r": 0.0, "yumi_joint_2_r": 0.0, "yumi_joint_3_r": 0.0,
            "yumi_joint_4_r": 0.0, "yumi_joint_5_r": 0.0, "yumi_joint_6_r": 0.0, "yumi_joint_7_r": 0.0,
            "yumi_joint_1_l": 0.0, "yumi_joint_2_l": 0.0, "yumi_joint_3_l": 0.0,
            "yumi_joint_4_l": 0.0, "yumi_joint_5_l": 0.0, "yumi_joint_6_l": 0.0, "yumi_joint_7_l": 0.0,
            "gripper_r_joint": 0.0, "gripper_l_joint": 0.0,
        },
    ),
    actuators={
        "arm_right": ImplicitActuatorCfg(
            joint_names_expr=["yumi_joint_.*_r"],
            effort_limit_sim=300.0,
            velocity_limit_sim=3.14,
            stiffness=400.0,
            damping=40.0,
        ),
        "arm_left": ImplicitActuatorCfg(
            joint_names_expr=["yumi_joint_.*_l"],
            effort_limit_sim=300.0,
            velocity_limit_sim=3.14,
            stiffness=400.0,
            damping=40.0,
        ),
        "gripper_right": ImplicitActuatorCfg(
            joint_names_expr=["gripper_r_joint"],
            effort_limit_sim=20.0,
            stiffness=100.0,
            damping=10.0,
        ),
        "gripper_left": ImplicitActuatorCfg(
            joint_names_expr=["gripper_l_joint"],
            effort_limit_sim=20.0,
            stiffness=100.0,
            damping=10.0,
        ),
    },
)
```

- **Joint names** must match the names in the **USD** (after conversion). If the converter renames joints, inspect the USD or the converter output and adjust `joint_names_expr` and `init_state.joint_pos` accordingly.
- You can start with only arms (omit gripper actuators) and add grippers later.

---

### Step 4: Define the Scene

The **scene** is where the robot and world assets live. In a **Direct RL** task you usually define it inside the **environment config** as `scene: InteractiveSceneCfg(...)`:

- **num_envs**: Number of parallel copies (e.g. 256, 1024, 4096 for training).
- **env_spacing**: Distance between environment origins so they don’t overlap.
- **replicate_physics**, **clone_in_fabric**: For performance (see Isaac Lab docs).

The actual **scene setup** (spawn ground, lights, add the articulation to the scene) is done in your env’s `_setup_scene()` (see Step 5).

---

### Step 5: Create a Direct RL Environment for Yumi

You need a **task**: observations, actions, rewards, dones, and reset. The minimal structure (similar to Cartpole) is:

1. **Config class** (e.g. `YumiEnvCfg(DirectRLEnvCfg)`):
   - `decimation`, `episode_length_s`, `action_scale`
   - `action_space`, `observation_space`, `state_space`
   - `sim: SimulationCfg`
   - `scene: InteractiveSceneCfg`
   - `robot_cfg: ArticulationCfg = YUMI_CFG.replace(prim_path="/World/envs/env_.*/Robot")`

2. **Env class** (e.g. `YumiEnv(DirectRLEnv)`):
   - **`_setup_scene(self)`**: Spawn ground plane, create articulation from `self.cfg.robot_cfg`, clone environments, add robot to `self.scene.articulations["yumi"]`, add lights.
   - **`_pre_physics_step(self, actions)`**: Store/clamp actions.
   - **`_apply_action(self)`**: e.g. `self.yumi.set_joint_position_target(actions)` or `set_joint_effort_target` for the joints you control.
   - **`_get_observations(self)`**: Return `{"policy": obs_tensor}` (e.g. joint positions and velocities for the controlled joints).
   - **`_get_rewards(self)`**: Return a 1D reward tensor per env.
   - **`_get_dones(self)`**: Return `(terminated, time_out)`.
   - **`_reset_idx(self, env_ids)`**: Reset root pose and joint state for `env_ids`.

Start with a **simple task** (e.g. “reach a target joint configuration” or “keep arms near zero”): obs = joint pos/vel, action = target joint pos or effort, reward = negative distance to target. Once that works, you can add grippers, objects, or more complex goals.

**Action space**: e.g. 14 (arms only) or 16 (arms + 2 grippers). **Observation space**: e.g. 14*2 + 2*2 = 32 if you use joint pos and vel for 14 arm + 2 gripper joints. Set `action_space` and `observation_space` in the config to match.

---

### Step 6: Register the Environment

In the same package where you defined `YumiEnv` and `YumiEnvCfg`, register the task with Gym, e.g. in `__init__.py`:

```python
import gymnasium as gym
from .yumi_env import YumiEnv, YumiEnvCfg

gym.register(
    id="Isaac-Yumi-Direct-v0",
    entry_point="your_package.yumi_env:YumiEnv",
    disable_env_checker=True,
    kwargs={"env_cfg_entry_point": YumiEnvCfg},
)
```

Use the same pattern as [Registering an Environment](https://isaac-sim.github.io/IsaacLab/main/source/tutorials/03_envs/register_rl_env_gym.html) (e.g. with `rl_games_cfg_entry_point`, `rsl_rl_cfg_entry_point` if you use those backends).

---

### Step 7: Train the Agent

From the **Isaac Lab repo root**:

**Stable-Baselines3 (SB3):**
```bat
isaaclab.bat -p scripts\reinforcement_learning\sb3\train.py --task Isaac-Yumi-Direct-v0 --num_envs 256 --headless
```

**RL-Games:**
```bat
isaaclab.bat -p scripts\reinforcement_learning\rl_games\train.py --task Isaac-Yumi-Direct-v0 --num_envs 1024 --headless
```

**Play back a trained policy:**
```bat
isaaclab.bat -p scripts\reinforcement_learning\sb3\play.py --task Isaac-Yumi-Direct-v0 --num_envs 32 --use_last_checkpoint
```

Logs and checkpoints are written under `logs/` (e.g. `logs/sb3/Isaac-Yumi-Direct-v0/`). You can monitor with TensorBoard if the script configures it.

---

## 4. Summary Checklist

| Step | What you do |
|------|------------------|
| 1 | (Optional) Clean URDF: remove `<gazebo>`, `<transmission>`, `<mimic>` if converter fails. |
| 2 | Run `convert_urdf.py` to get `yumi.usd`. |
| 3 | Define `YUMI_CFG` (`ArticulationCfg`) with spawn path, init state, and actuators. |
| 4 | In the env config, set `scene: InteractiveSceneCfg(...)`. |
| 5 | Implement `YumiEnv` (scene setup, actions, obs, rewards, dones, reset). |
| 6 | Register `Isaac-Yumi-Direct-v0` with Gym. |
| 7 | Train with `train.py --task Isaac-Yumi-Direct-v0 ...` and play with `play.py`. |

---

## 5. References

- [Zero-To-Hero Cart-Pole Guide (LycheeAI Hub)](https://lycheeai-hub.com/isaac-lab/projects/zero-to-hero-cart-pole-guide-text)
- [Training with an RL Agent — Isaac Lab](https://isaac-sim.github.io/IsaacLab/main/source/tutorials/03_envs/run_rl_training.html)
- [Adding a New Robot to Isaac Lab](https://isaac-sim.github.io/IsaacLab/main/source/tutorials/01_assets/add_new_robot.html)
- [Creating a Direct Workflow RL Environment](https://isaac-sim.github.io/IsaacLab/main/source/tutorials/03_envs/create_direct_rl_env.html)
- [Importing a New Asset (URDF → USD)](https://isaac-sim.github.io/IsaacLab/main/source/how-to/import_new_asset.html)
- [Modifying an existing Direct RL Environment](https://isaac-sim.github.io/IsaacLab/main/source/tutorials/03_envs/modify_direct_rl_env.html)

Once your Yumi USD is created and the robot config and a minimal env work in the simulator, you can refine the task (rewards, obs, curriculum) and scale up `num_envs` and training time for better policies.
