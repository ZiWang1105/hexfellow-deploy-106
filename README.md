# Hexfellow Deploy (handover copy)

Deployment runtime for the **Hexfellow Maver X4** mobile manipulator (swerve base, lift,
two 7-DoF arms, GP80 grippers, ZED 2i head camera): robot model, IK, control stack and a
MuJoCo simulator with mouse-draggable IK targets. The same controller drives the
simulator and the real robot; only the device adapters differ.

This is a snapshot of `main` of `ZiWang1105/hexfellow-deploy` (commit `ac7da9d`, 2026-10-17).
The original, more detailed README is in [docs/DETAILED_README.md](docs/DETAILED_README.md).

## Student guide

Work through these steps in order. Everything up to step 4 runs in simulation only.

1. **Install** on your own Ubuntu computer: [Quick start](#quick-start-simulation), then the
   robot SDK (see [Real robot](#real-robot)).
2. **Learn the robot**: [robot model](#1-robot-model-urdf), [hardware specifications](#hardware-specifications),
   [IK](#2-ik) and the [control stack](#3-control-stack). The control path is: paired left/right
   TCP pose targets -> IK -> joint references -> MIT motor commands. Simulation and the real robot
   share the same controller; only the device adapter differs.
3. **Drag the arms in simulation** with the [interactive simulator IK](#4-interactive-simulator-ik).
   Then plot `runs/<name>/control.jsonl` (reference vs. measured motion) to see how the arms track
   a target.
4. **Real robot** (only with a supervisor present for your first sessions):
   [Real robot](#real-robot). In this mode only the arms move: the lift holds its startup height,
   the base stays still and the grippers are braked.
5. **Read further**: IK in `src/hexfellow_deploy/robotics/control/ik_core.py` and
   `docs/GENERAL_IK.md`; architecture in `docs/ARCHITECTURE.md`; grippers in
   `docs/GRIPPER_CONTROL.md`.

### Safety rules for the real robot

* Someone must stand at the **physical E-stop** whenever the robot is powered and controlled.
  Space / R / Q in the viewer are software controls, not an E-stop.
* Clear the robot's motion area before launch. Never launch while a gripper holds an object.
* Drag slowly. The IK accepts targets up to 2.0 m/s and 4.0 rad/s; the mouse is not slowed down.
* The lift rises to its top position when the robot is powered on.
* Do not edit `configs/hardware/lab_robot/` or the robot code in `src/`. Any edit makes the
  preflight fail with "source binding mismatch"; that is intended. Never edit the binding or
  disable the check to get past it.
* Never exceed the manufacturer limits below.

## Quick start (simulation)

Ubuntu, with `build-essential`, `libeigen3-dev` and [`uv`](https://github.com/astral-sh/uv):

```bash
git clone https://github.com/ZiWang1105/hexfellow-deploy-106.git
cd hexfellow-deploy-106
./scripts/setup_sim.sh          # Python 3.10 .venv, simulation deps, builds the native extension
```

Then open the interactive IK simulator (see below). Nothing in the simulation commands
opens hardware.

## 1. Robot model (URDF)

`robot_resources/urdf/`

| File | What it is |
| --- | --- |
| `maver_x4_asm_asm.urdf` | Maver X4 as delivered: base, lift, two 7-DoF arms, no grippers |
| `maver_x4_gp80.urdf` | + a GP80 gripper on each arm |
| `maver_x4_gp80_zed.urdf`, `maver_x4_gp80_zed_<N>deg.urdf` | + the ZED 2i head camera at a pitch of N deg (32/40/42/55) |
| `vendor/hexfellow_gp80/xpkg_urdf_gp80.urdf` | the vendor's GP80 description |

Meshes are in `robot_resources/urdf/meshes/`. Notes:

* The GP80 is a **single rigid body** (`robot_base`, `robot2_base`); the URDF has no finger
  joints. The grippers are driven open/closed by the gripper controller (section 3).
* The URDF has **no TCP frame**: the IK adds it at load time from `tcp_offset_m` in the robot
  model config (`src/hexfellow_deploy/robotics/control/robot_model.py`).
* The default runtime config `configs/hardware/desktop.yaml` uses
  `maver_x4_gp80_zed_40deg.urdf`.

## Hardware specifications

Manufacturer values for the Maver X4. Joints are numbered 1-7 from the shoulder to the wrist.

**Arm joints**

| Joints | Max speed | Peak torque | Continuous torque | MIT kp | MIT kd |
| --- | --- | --- | --- | --- | --- |
| 1-2 | 6 rad/s | 52 Nm | 20 Nm | 250 | 10 |
| 3-4 | 6 rad/s | 28 Nm | 9 Nm | 200 | 5.0 |
| 5-7 | 12.56 rad/s | 6.8 Nm | 3 Nm | 150 | 2.5 |

The MIT kp/kd values are the manufacturer's recommendation with a GP80 gripper as the end
effector. Control the gripper itself through the gripper position-control interface
(`docs/GRIPPER_CONTROL.md`), not through MIT arm commands.

**Lift**: max speed 0.24 m/s, rated payload 25 kg.

**Chassis (base)**: max speed 2.9 m/s.

These are hardware ceilings. The deployment configs here run well below some of them (for example
the lab config limits the lift to 0.025 m/s and the base to 0.4 m/s).

## 2. IK

Differential IK with [Pink](https://github.com/stephane-caron/pink) on Pinocchio, solved as a
QP each control tick, with joint, velocity, acceleration, jerk, effort and self-collision
constraints. Default profile: `x7-gp80-general-trajectory-sim-v2` at 100 Hz (2.0 m/s,
4.0 rad/s target limits).

| Where | What |
| --- | --- |
| `src/hexfellow_deploy/robotics/control/ik_core.py` | the IK controller (entry point) |
| `.../control/qp_pipeline.py`, `posture.py`, `posture_policy.py` | QP tasks and posture regularisation |
| `.../control/self_collision.py`, `collision_kernel.cpp` | self-collision checks (native C++ kernel) |
| `.../control/motion_profile.py`, `target_timing.py` | target trajectories and timing |
| `configs/controller/` | controller profiles (`x7_general_trajectory_sim.yaml`, `umi_pink*.yaml`, ...) |
| `docs/GENERAL_IK.md`, `docs/IK_BENCHMARK.md` | design notes and benchmarks |

## 3. Control stack

```
policy / operator request (paired left/right TCP poses, grippers, base velocity)
  -> IK (PinkIK, above)            joint references
  -> MIT command                   position/velocity/torque + gains per joint
  -> backend process               validation, ownership, command health
  -> device adapter                MuJoCo simulator  |  Hexfellow SDK (real robot)
  <- feedback (encoders, camera)   checked for freshness, order and consistency
```

| Where | What |
| --- | --- |
| `src/hexfellow_deploy/robotics/control/` | MIT commands (`mit.py`, `mit_command.py`), limits (`command_limits.py`), following error, feedback policy, faults |
| `src/hexfellow_deploy/robotics/hardware/` | real robot: SDK endpoint (`hexfellow_endpoint.py`, `x7.py`), whole-body mapping (`whole_body.py`), realtime loop, sessions |
| `src/hexfellow_deploy/backend.py`, `native.py`, `actuation.py`, `control_topics.py` | the process/topic runtime between controller and devices |
| `src/hexfellow_deploy/sim/` | MuJoCo scene builder, sensors, simulated transport |
| `src/hexfellow_deploy/gripper_sdk.py`, `gripper_contract.py` | GP80 open/close control (`docs/GRIPPER_CONTROL.md`) |
| `configs/hardware/`, `configs/robot/`, `configs/scenes/` | runtime, robot and scene configs |
| `docs/ARCHITECTURE.md` | architecture and ownership rules |

## 4. Interactive simulator IK

A MuJoCo window with draggable red TCP targets; the arms follow through the same IK and
control path as the real robot (no policy, no API calls, no hardware):

![Interactive IK in simulation](docs/media/interactive_ik.gif)

*A scripted drag through the same request path as the mouse (red spheres: targets): both
hands up to a work pose, a 6 cm circle, a 30° rotation, both arms together and a fast 10 cm
flick. While a target moves the TCP lags it by up to ~3 cm and settles within ~3-5 mm; at
the end both targets are just beyond reach and the arms hold steadily ~28 mm short.*

To open the window:

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/hexfellow-deploy \
  --interactive-ik --no-camera \
  --output "runs/interactive_ik_$(date +%Y%m%d_%H%M%S)"
```

* **Double-click** a red sphere to select the left or right TCP.
* **Ctrl + right-drag** translates it, **Ctrl + left-drag** rotates it.
* **Space** or **R**: hold and reset the handles to the measured TCP poses.
* **Q** or close the window to quit.
* A web dashboard runs at <http://127.0.0.1:8765/>.
* `runs/<name>/interactive.jsonl` records the input, `control.jsonl` the measured and reference motion.

Code: `src/hexfellow_deploy/interactive.py`.

## Real robot

The same mouse dragging on the real robot is `src/hexfellow_deploy/hardware_interactive.py`,
documented in [docs/HARDWARE_INTERACTIVE_IK.md](docs/HARDWARE_INTERACTIVE_IK.md).
`configs/hardware/lab_robot/` is the lab robot's deployment config (robot addresses, grippers,
mapping, research binding). Every path in it points inside this repository, so it works from
a fresh clone on any Ubuntu computer.

One-time setup on your computer (after `./scripts/setup_sim.sh`):

```bash
uv pip install --python .venv/bin/python --no-build-isolation -e '.[hardware]'   # robot SDK
```

Connect your computer to the robot with an Ethernet cable, then find the name of that wired
interface (`ip -br link`, e.g. `enp3s0`, `eno1`, `enx...` for a USB adapter) and export it.
The robot uses IPv6 link-local addresses, which need this interface name:

```bash
export HEXFELLOW_NET_INTERFACE=enp3s0      # your wired interface
```

```bash
# 1. File-only check, opens no devices; must print "passed": true
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m hexfellow_deploy.cli \
  --interactive-ik --no-camera --preflight \
  --set deployment_config=configs/hardware/lab_robot/desktop.yaml \
  --set timing.control_period_s=0.01 \
  --output "runs/preflight_$(date +%Y%m%d_%H%M%S)"

# 2. Real robot: motion area clear, someone at the physical E-stop
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m hexfellow_deploy.cli \
  --interactive-ik --no-camera --execute --confirm-onsite-ready \
  --set deployment_config=configs/hardware/lab_robot/desktop.yaml \
  --set timing.control_period_s=0.01 \
  --output "runs/interactive_real_$(date +%Y%m%d_%H%M%S)"
```

The research binding (`configs/hardware/lab_robot/research_release.json`) hashes the robot
source and config files. Editing any of them makes preflight fail with "source binding
mismatch"; that is intended. Do not edit the binding or disable the check to get past it.
Simulation results do not qualify hardware safety.

## Tests

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest tests -q
```

## Licenses

Source lineage and preserved license terms: [NOTICE.md](NOTICE.md), `licenses/`.
