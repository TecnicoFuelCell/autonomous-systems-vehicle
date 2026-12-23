# Agent context: autonomous-systems-vehicle

This file gives AI coding agents enough project context to work in this repository without treating sibling repos or the `core` submodule as code owned here.

## Project identity

- **Team:** [Técnico Fuel Cell](https://github.com/TecnicoFuelCell) (TFC) — **student team** at Instituto Superior Técnico; the autonomy stack is developed by the **Autonomous Systems** group within the team.
- **Vehicle:** Battery-electric prototype autonomous car (Ackermann-style steering); monocular camera, no lidar.
- **This repository:** Real-car **vehicle setup** — hardware I/O on the car (CAN firmware + Jetson ROS 2 bridge). It is **not** the autonomy algorithms repo and **not** the simulator stack.
- **Simulation (elsewhere):** The team uses **Gazebo** for simulation. Code that talks to the simulator (worlds, plugins, virtual sensors/actuators, sim bringup) lives in **autonomous-systems-simulation**, not here.

### Actuators (two)

The car has two actuators this repo drives and reads back over CAN (via **PCToCAN** / **CANToPC** and the ROS bridge):

1. **Propulsion (drive motor)** — Controlled by a **VESC** (motor controller) on the CAN bus. A dedicated ESP32 node (`embedded/CAN/PedalToVESC/`) can also interact with the VESC (pedal input, local debug). The Jetson sends throttle/brake as UART lines to **PCToCAN** (`R2:` motor current, `L2:` brake current), which translates them into VESC CAN commands (`vesc_set_current`, `vesc_set_brake_current`). Telemetry (temperature, currents, duty cycle, RPM, input voltage, watt-hours) is published on the bus, aggregated by **CANToPC** as `VESC:` CSV lines, and exposed on ROS as **`/vesc_data`** (`car_msgs/VescData`) by `vesc_pub`. Wheel odometry in the core stack uses RPM from the VESC together with steering feedback.

2. **Steering (direction motor)** — A **stepper motor** on the front axle, driven by an ESP32-C3 in `embedded/CAN/Direction/` (step/dir outputs on `D5`/`D6`). **PCToCAN** accepts `Dir: <angle>` from the Jetson (from teleop or autonomy via `uart_writer` and `car_msgs/ImSpeed`), clamps the command, and sends the target on CAN; the Direction node steps the motor to match and periodically reports the current steering angle on CAN. **CANToPC** forwards feedback as `Dir:` UART lines; **`dir_pub`** publishes **`/dir_data`** (`car_msgs/Dir`, field `dir` as a signed steering value). Command and feedback use the CAN message layouts in `embedded/src/canIds.h` (steering angle is scaled on the bus; UART feedback is reported in the same units the ROS nodes expect).

Teleop today maps joystick axes to `Dir:` plus `R2:`/`L2:` lines; autonomy uses the same serial path for steering and drive commands.

## Sibling repositories

| Repository | Role |
|------------|------|
| [autonomous-systems-core](https://github.com/TecnicoFuelCell/autonomous-systems-core) | Autonomous core logic (SLAM, perception, MPC, etc.) |
| [autonomous-systems-io](https://github.com/TecnicoFuelCell/autonomous-systems-io) | Shared ROS 2 I/O contract (topics, messages) used by vehicle and simulation |
| [autonomous-systems-vehicle](https://github.com/TecnicoFuelCell/autonomous-systems-vehicle) | **This repo** — implements the I/O contract on physical sensors and actuators |
| [autonomous-systems-simulation](https://github.com/TecnicoFuelCell/autonomous-systems-simulation) | **Gazebo** simulation — ROS 2 code that interacts with the simulator and implements the same I/O contract on virtual sensors and actuators |

Do not implement core logic, simulation drivers, or the shared message package in this repo unless the user explicitly asks for a vehicle-side integration only. If the work belongs elsewhere, **tell the user to open and change the intended repository** instead of patching it here.

## `core/` submodule in this workspace

The `core/` directory is a **git submodule** pointing at autonomous-systems-core. It is included so this workspace can build against shared types (e.g. `car_msgs`) and align with the stack. Treat it as **read-only context** for vehicle work: do not refactor SLAM, YOLO, MPC, or bringup inside `core/` when the task is vehicle setup. Advise the user to clone or work in **autonomous-systems-core** and commit there.

### Reference consumer: the rebuilt core pipeline

The core stack is being rewritten. The future pipeline lives on branch **`feat/pipeline-rebuild`** of autonomous-systems-core, and its design is in that branch's **`docs/perception-architecture.md`** (stateless perception nodes, a custom ego state EKF in `state_estimation/ego_state`, and a fusion core). When deciding what a vehicle node should publish (topics, fields, covariances, stamps, frames), use that document and branch as the reference for how the data will be consumed. Do not design for, or check compatibility with, the current core code on `main` or in the `core/` submodule (`graph_slam_cpp`, the removed `odom` package, the `utils` benching and calibration tools): it is being replaced. The `core/` submodule is still needed to build against `car_msgs`.

`car_msgs` comes from **autonomous-systems-io**, which core contains as its own submodule at `core/io/` (the messages are in `core/io/ros2-io/car_msgs/`). The vehicle uses the io version that core pins. Clone with `git clone --recurse-submodules`, or run `git submodule update --init --recursive` after a pull. Do not add autonomous-systems-io a second time at the root of this repo: colcon would find `car_msgs` twice and stop with "Duplicate package names not supported".

## Hardware and data path (high level)

- Multiple **ESP32-C3** boards with **MCP2515** on a **CAN bus** (sensors and actuators: pedal/VESC, steering, IMU, magnetometer, deadman, etc.).
- The onboard computer is an **NVIDIA Jetson Orin (64 GB)**. It is **not** a CAN node. Two dedicated boards bridge UART and CAN:
  - **CANToPC** — read-only: CAN → UART text lines to the Jetson.
  - **PCToCAN** — write-only: UART commands from the Jetson → CAN (traction and steering).
- **Camera** and **GPS** connect to the Jetson over USB/serial; they do not use the CAN bridge for payload data.
- **Safety:** A deadman path on CAN can disarm command output when the watchdog signal goes stale.

## Onboard runtime (ROS 2)

- **Host OS:** Ubuntu **24.04 LTS** with GNOME desktop on the Jetson Orin.
- **ROS distribution:** **ROS 2 Jazzy** (target the Jazzy APIs and packages when changing `ros2-vehicle/` or `vehicle_bringup` launch files).
- **Execution model:** ROS 2 code from this repo is meant to run **on the car’s Jetson**, inside a **Docker container** that bundles ROS 2 and the project dependencies/libraries. Treat device paths (e.g. `/dev/ttyACM*`, `/dev/video0`) as passed through from the host into the container unless the user says otherwise.

Embedded firmware (`embedded/`) is flashed to ESP32 boards and does **not** run in this container.

## Software path (high level)

Inside the onboard container, ROS 2 nodes in this repo:

1. Read UART from CANToPC and fan out raw lines (e.g. `/vehicle_internal/serial/*`).
2. Decode into typed sensor topics for the data I/O interface / core stack. Steps 1 and 2 (`uart_reader` plus the `deadman_pub`, `vesc_pub`, `dir_pub`, `imu_pub`, `mag_pub` decoders) are **ROS 2 components** (`rclcpp_components`) loaded into one container process (`serial_container`) with intra-process communication; a crash in one of them stops all of them. New decoders of `uart_reader` lines should follow the same pattern.
   - **IMU USB backup:** with `imu_source: "usb"` (`imu_usb_node` section of `vehicle_params.yaml`), `imu_pub`'s `imu_usb_node` reads the IMU ESP32 directly over USB (`imu_device_path`) and publishes the same `ACC:`/`GYRO:`/`MAG:` payloads on the same serial topics as `uart_reader`. Only use it when the IMU's CAN path is down, otherwise both sources publish. `GYRO` values are raw ICM-20600 counts (16.4 LSB/dps), converted to rad/s in `imu_node`.
3. Subscribe to motion commands (teleop on `/vehicle_internal/joystick/commands`, autonomy on `/mpc` from the core MPC; joystick input overrides the MPC) and write UART to PCToCAN.

Autonomy logic talks **ROS 2**, not CAN directly.

## Repository layout

Top-level directories (vehicle-owned work; excluding git metadata):

| Area | Path | Purpose |
|------|------|---------|
| Embedded firmware | `embedded/` | ESP32 sketches per CAN node under `embedded/CAN/` (e.g. `PCToCAN`, `CANToPC`, `Direction`, `PedalToVESC`); shared bus layout in `embedded/src/` (see `canIds.h`); other boards under `embedded/USB/` |
| ROS 2 workspace | `ros2-vehicle/` | **Colcon** workspace: UART bridge (`uart_reader`, `uart_writer`), decode publishers (`*_pub`), teleop (`joystick_pub`), camera (`webcam_pub`: `webcam_node` is a managed lifecycle node that tunes exposure and loads the calibration files during configure, and once active publishes each image with a matching `CameraInfo` plus the camera extrinsics), **`vehicle_bringup`** (`launch/vehicle_launch.xml` — on-car graph), **`vehicle_calibration`** (calibrator nodes and `launch/*.launch.xml` for bench workflows) |
| Runtime parameters | `ros2-vehicle/vehicle_bringup/config/` | **`vehicle_params.yaml`** — vehicle I/O node params (installed with `vehicle_bringup`). Its `/**` section defines every topic name and shared file/device path once (see **ROS 2 parameters** for the naming convention); nodes read them under those exact names, and they must not be repeated elsewhere. Core stack uses **`core_params.yaml`** in **autonomous-systems-core** `ros2-core/src/core_bringup/config/` |
| Calibration parameters | `ros2-vehicle/vehicle_calibration/config/` | **`calibration_params.yaml`** — calibration-only settings (chessboard, fitting, plots). Calibration launches load it together with `vehicle_params.yaml` |
| Calibration outputs | `calibration/` | **Gitignored** JSON (and legacy NPZ/YAML) written by calibrators; directory may not exist until the first run on the car. Odom model JSON from **autonomous-systems-core** `calibrate_odom_model` uses the same default folder when run from the vehicle workspace |
| Docs | `docs/` | Reference notes on vehicle hardware and drivers for humans and agents (e.g. `gps.md`: GPS receiver, `gps_pub` topics, how the core should use them) |
| Core submodule | `core/` | Read-only **autonomous-systems-core** checkout (full stack tree for local builds, with `car_msgs` in its `io/` submodule); do not commit vehicle changes here |
| CI | `.github/workflows/` | GitHub Actions (colcon build of `ros2-vehicle/` and `core/io/ros2-io/car_msgs` on Jazzy, submodules checked out recursively) |

Package folder names under `ros2-vehicle/` match ROS package names. The component packages (`uart_reader` and its decoders) build a shared library registered with `rclcpp_components_register_node`, which also installs the old standalone executable (e.g. `ros2 run mag_pub mag_node`) for debugging. For who starts with whom on the car, see `vehicle_bringup/launch/vehicle_launch.xml`; for bench calibration, `ros2 launch vehicle_calibration <launch>.launch.xml`.

## Agent rules

### Audience (student maintainers)

Contributors are **engineering students** on a mixed team: some with a **computer science** background, some from **electrical / electrotechnical** engineering, and others with **little or no formal informatics training**. When you explain changes in chat, define acronyms and stack concepts briefly (ROS 2, CAN, UART, nodes/topics) instead of assuming everyone has the same baseline. In code and comments, favor clarity over cleverness so both software- and hardware-oriented teammates can follow the change. Do not talk down; keep explanations proportional to the task.

### Language

- Use **English** in chat with the user.
- Write **all code in English**: identifiers, string literals meant for logs/docs, and **comments**.
- Do not add Portuguese (or other languages) in new code or comments unless the user explicitly requests it (legacy firmware may contain Portuguese; do not spread it in new changes).

### Commit messages

- Write **all commit messages in English** (subject and body).
- Use **[Conventional Commits](https://www.conventionalcommits.org/)**: `type(optional scope): short imperative summary` (e.g. `feat(joystick_pub): remap teleop topics under /vehicle_internal`, `fix(uart_writer): clamp steering command`). Common types: `feat`, `fix`, `docs`, `refactor`, `chore`, `ci`, `test`.
- Keep the subject line concise; add a body when the change needs context (motivation, safety notes, breaking changes). Agents should suggest messages in this format when the user asks for a commit.

### Git workflow

- Do **not** commit or push changes directly to **`main`**. Create a **feature branch** for the work, push that branch, and open a **pull request** to merge into `main`.
- Agents should create or use a named branch before making code changes when possible, and use a PR (not a direct merge to `main`) unless the user explicitly requests otherwise.
- **Branch names** must be **English**, short, and readable (use **kebab-case** for the description). Use a **type prefix** aligned with [Conventional Commits](https://www.conventionalcommits.org/): `type/short-description` (e.g. `feat/joystick-internal-topics`, `fix/uart-writer-steering-clamp`, `docs/agents-md-layout`, `refactor/move-vehicle-bringup`, `ci/jazzy-colcon-build`). Same common types as commits: `feat`, `fix`, `docs`, `refactor`, `chore`, `ci`, `test`. Do not use opaque names, personal nicknames, or non-English slugs.

### Code style and comments

- **No emojis** in source code, comments, or log messages.
- Comments should be **concise**, **technical**, and **easy for a student** to follow (see **Audience** above): explain non-obvious intent, hardware quirks, or safety behavior — not restate what the code already says.
- **Avoid big blocks of comments** (long file headers, multi-paragraph explanations, conventions restated in config files). They go out of date as the code changes and then mislead. Keep comments to a line or two next to the code they explain; put repository conventions in this file and usage instructions in the README.
- Match existing conventions in the file and package (naming, ROS 2 patterns, Arduino style). Keep diffs minimal unless the task requires broader change.

### ROS 2 topics (internal vs stack-facing)

- Topics that exist **only inside this repo** (UART fan-out, decode pipelines, teleop wiring, debug between vehicle nodes) must use the **`/vehicle_internal`** prefix so they are not confused with the shared stack contract (e.g. `/vehicle_internal/serial/vesc`, `/vehicle_internal/serial/dir`, `/vehicle_internal/joystick/raw`, `/vehicle_internal/joystick/commands`). Follow existing names under `uart_reader`, `joystick_pub`, and the `*_pub` nodes.
- Topics intended for **autonomous-systems-io**, core logic, or recording bags should match that contract (e.g. `/vesc_data`, `/dir_data`) — do not publish stack-facing data only on `/vehicle_internal/...` unless you are deliberately adding an internal stage with a separate public publisher.

### ROS 2 parameters

Runtime parameters live in `vehicle_bringup/config/vehicle_params.yaml` (calibration-only settings: `vehicle_calibration/config/calibration_params.yaml`).

- **Shared `/**` section:** applied to every node that loads the file. A node only uses the keys it declares, so the publisher and the subscribers of a topic read the same entry and cannot drift apart.
- **Topic names are parameters, never hard-coded.** Every node declares each topic it publishes or subscribes as a parameter named **`<data>_topic`**, after the data it carries (e.g. `serial_mag_topic`, `mag_topic`, `camera_image_topic`). Never encode direction in the key (`input_`, `output_`, `in`, `out`): direction depends on the node reading it, and publisher and subscribers must read the **same** key. Keep the current topic as the code default.
- **Files and devices** shared between nodes follow the same rule as **`<thing>_path`** (e.g. `camera_device_path`, `magnetometer_coefficients_path`).
- **Define once:** each `_topic` and `_path` key is defined exactly once, in the `/**` section, with a short `# publisher -> subscribers` comment. Never repeat it in a node section. Calibration-only topics go in the `/**` section of `calibration_params.yaml`.
- **Node sections** hold only the parameters specific to that node (rates, thresholds, feature switches).
- **No configuration in launch files:** settings and switches (e.g. which data source to use) are parameters in the YAML config, not launch `<arg>`s, so all configuration lives in one place. Launch arguments are only for what a parameter cannot do: choosing the parameter file itself and log levels of executables we do not own. A node that may be switched off reads its switch parameter and stays idle, instead of being skipped by a launch condition.
- **Log level:** every node must have a way to configure its log level. Nodes in this repo declare a `log_level` parameter (`debug`, `info`, `warn`, `error`, `fatal`) and apply it to their logger at startup; new nodes must do the same. The default lives in `/**`, and a node section may override it (the one exception to the define-once rule). Executables we do not own (e.g. `joy_node`, the component container) get their level from the launch file with `--ros-args --log-level <logger>:=<level>`.
- Every launch that starts a node must pass it `vehicle_params.yaml`, otherwise it silently falls back to code defaults.

### Planning before large changes

For **non-trivial work** (multi-file or multi-package changes, new nodes or launch graphs, CAN/UART or topic contract changes, refactors, or anything that affects on-car behavior), **present a short plan in chat and wait for user approval before implementing**.

The plan should:

- **Summarize** scope in a few bullets (what will change, what will not).
- **Highlight** important or risky items (safety, deadman, actuators, breaking topic/message renames, cross-repo impact).
- Propose a **minimal** approach when possible.
- If the work **restructures the repository** (folder renames, moving launch/calibration into packages, renames of top-level trees), the plan must include updating **`AGENTS.md`** and **`README.md`** in the **same change** so agent and human docs stay accurate.

Small, obvious fixes (typos, single-line bugfixes the user already requested) do not require a formal plan unless they touch safety or bus protocol.

### Scope and accuracy

- Do not invent CAN IDs, UART line formats, or ROS topic names; verify in `embedded/`, `uart_reader`, and sibling `autonomous-systems-io` / `car_msgs` as needed.
- **Do not change CAN IDs** (`embedded/src/canIds.h` or per-sketch definitions) as a shortcut to fix unrelated bugs (timing, parsing, wiring, ROS topics, deadman logic, etc.). IDs are shared across every node on the bus; renumbering breaks firmware, bridges, and any recorded traces. Fix the root cause instead, and only change IDs when the user explicitly requests a coordinated bus-wide update (all affected sketches and decoders updated together).
- Do not add runbooks (install, launch commands, device paths) to this file; the README and launch files are the human entry points unless the user asks for documentation.
- Do not implement SLAM, neural detectors, MPC, or Gazebo simulation in this repo.
- Do not commit secrets (keys, tokens, `.env` with credentials).

### Cross-repository changes

If the requested change clearly belongs in another repo, **do not implement it in this workspace** (including edits under `core/`). Instead:

1. **Name the correct repository** (core, io, simulation, or another sibling).
2. **Explain why** it belongs there (e.g. shared message definitions → **autonomous-systems-io**; SLAM/MPC → **autonomous-systems-core**; Gazebo worlds, plugins, or sim I/O → **autonomous-systems-simulation**).
3. **Advise the user** to make the change in that repository’s clone and follow that repo’s workflow. Only add or change code **here** when it is genuinely vehicle I/O (firmware, UART bridge, Jetson nodes, vehicle bringup/calibration).

Exception: a small vehicle-only adapter (e.g. subscribing to an existing io topic) is fine in this repo when the user explicitly wants vehicle integration.

### When unsure

- Ask the user before changing the CAN/UART protocol, **CAN ID assignments**, deadman behavior, or anything that affects on-car safety.
- If ownership of a change is unclear, ask which repo should own it before editing.

## Human-oriented docs

- **README.md** — short introduction, stack diagram, and structure for visitors.
- **docs/** — detailed reference per subsystem (e.g. `docs/gps.md`); read it before changing that subsystem and update it in the same change.
- **Firmware** — `embedded/src/canIds.h` and sketches are the source of truth for on-bus message layout; agents should read them rather than duplicating full tables in docs.

## Maintaining this file

**Humans and agents:** keep `AGENTS.md` in sync when this repository changes in ways that affect how people (or tools) should work here. Update it in the **same pull request / commit series** as the code change — do not leave `main` with a wrong layout or contracts.

Update when any of the following change:

- **Top-level layout** — folder renames, merges, or moves (e.g. bringup or calibration into a ROS package; renaming the onboard ROS tree).
- **Contracts** — `/vehicle_internal/...` usage, UART line formats, or which topics are stack-facing vs internal-only.
- **Runtime** — Jetson model, host OS, ROS distro, or Docker execution model.
- **Stack boundaries** — sibling repo names/roles, Gazebo/sim ownership, or what belongs in **core** / **io** / **simulation**.

Guidelines:

- Prefer describing **roles** (embedded firmware, onboard bridge, bringup) over hard-coding paths; when paths change, update the **Repository layout** table and any path examples, then search this file (and `README.md`) for stale directory names.
- Do **not** paste full package lists or CAN ID tables here — link to README, launch files, or `canIds.h` instead.
- After structural edits, quickly verify that sections **Repository layout**, **Software path**, **ROS 2 topics**, **ROS 2 parameters**, and **Onboard runtime** still match the tree.

If you are an agent and you just performed a restructure, include `AGENTS.md` (and `README.md` if diagrams or structure sections are affected) in the same work unless the user explicitly asked to skip documentation.
