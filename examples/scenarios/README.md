# Scenarios: like_keras for common robotics jobs

Nine runnable files, each one common robotics job written the way the API was decided (Nov 28-29):

- **Inside:** each input has its own `on_<input>` callback, and each output is a `*Out` NamedTuple. Every component nests a frozen `Config`, read as `self.config.x`, and a `State` dataclass, read as `self.state.x`. Anything else on `self` is a resource that `activate()` opens.
- **Outside:** a typed S1 system, `class PickCell(lk.System)`, with `__call__(self, tick: Header) -> PickCellOut`.
- **Hardware:** everything wires to a hardware interface, and `hardware="twin" | "real"` swaps that whole interface without changing the wiring.
- **Ports:** names say what they carry (`joint_feedback`, `grasp_target`, `overhead_image`), and the types come from robot_msgs.

Run one from anywhere:

| File | The scenario | Run |
|---|---|---|
| [pd_joint_servo.py](pd_joint_servo.py) | A PD + friction-feedforward shoulder servo loop: a 30° step, settled with feedforward and held off by friction without it | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.pd_joint_servo` |
| [teleop_joystick_arm.py](teleop_joystick_arm.py) | Gamepad teleop: a Twist from the sticks is turned into joint setpoints through the Jacobian of a two-joint arm, which holds at the reach limit | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.teleop_joystick_arm` |
| [pick_place_cell.py](pick_place_cell.py) | A pick-and-place cell: camera → detector → grasp planner → sequencer → arm and gripper, two items placed in the bin | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.pick_place_cell` |
| [mobile_base_nav.py](mobile_base_nav.py) | A mobile base written like gym (`observation = base.update(base_velocity=action)`): lidar landmarks correct odometry from 5.8 cm off to 0.6 cm | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.mobile_base_nav` |
| [sensor_fusion_fan_in.py](sensor_fusion_fan_in.py) | Three cameras write into one fuser input. It is written first as a live `with` block for scratch work, then as the kept S1 class, and both give the same estimates | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.sensor_fusion_fan_in` |
| [twin_vs_real_hwi.py](twin_vs_real_hwi.py) | Twin vs real: the whole interface is swapped with one fingerprint, state is carried over across the swap, and a comparison wires two interfaces side by side | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.twin_vs_real_hwi` |
| [calibrate_new_config.py](calibrate_new_config.py) | `calibrate()`: an inline excitation, then a pure fit, then a NEW Config (it recovers the hidden 0.30 Nm). The same graph is then printed as a dora dataflow | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.calibrate_new_config` |
| [nested_cell_robot.py](nested_cell_robot.py) | Nested systems: a sorting cell holds a `PickRobot` system and a `Perception` system. It shows the step-in and step-out views, and one snapshot keyed by leaf path | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.nested_cell_robot` |
| [live_update_tiers.py](live_update_tiers.py) | Live updates on a servo loop that never stops (real time, 200 Hz): T0 new gains (`set_config`), T1 the twin restarted from a chosen state (`set_state`), T2 the controller swapped for another class with its renamed State field migrated and reported (`live.replace`), T3 a monitor added and connected (`live.add`, `live.connect`) | `env -u VIRTUAL_ENV uv run --directory ~/like_keras python -m examples.scenarios.live_update_tiers` |

All of them in one go: `cd ~/like_keras && unshare -rn .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_scenarios.py`.

**Sim only.** No file here opens a device. Each `Real*Hwi` raises `BackendUnavailable` in `activate()`. The twins are stand-ins, and each file labels its own.

**Where the choices come from:**
- Config/State: `~/like_keras_agent/proposals/config-state/` (C1).
- The S1 system: `proposals/system/`.
- Hardware as a whole-interface binding, and a comparison as two interfaces: `feedback/2026-11-29-top-level-wiring.md`.
- Live updates (get/set Config and State, migration, live topology): CONTRACT §15 A56, from Zach's Daily Note 2026-11-29.
