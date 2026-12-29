# Gazebo simulation (firmware-in-the-loop)

The pendulum in Gazebo Harmonic (gz-sim 8), driven by the **unmodified firmware**, with a live
dashboard next to the 3D view: pendulum angle α, arm angle θ, motor voltage, motor current and
pendulum energy against simulation time, with the swing-up and balance phases shaded.

```bash
./gazebo/run.sh                 # build the plugin, open Gazebo (left) + dashboard (right), run
./gazebo/run.sh --paused        # wait for "Run" in the dashboard (or ▶ in Gazebo)
./gazebo/run.sh --lang en --window 30
./gazebo/run.sh --check         # headless: Gazebo plant vs SIL plant, prints OVERALL: PASS/FAIL
```

The firmware presses START 1 s (sim time) after boot. Swing-up takes about 2.5 s, then the LQR
balances. In the dashboard:

- **Run / Pause**: Gazebo's play/pause. **Reset**: world reset (pendulum hanging, firmware rebooted,
  START again after 1 s).
- **START / STOP**: the two board buttons (held 100 ms, debounced by the firmware). The firmware
  accepts START only while |θ| < 10° (`APP_START_WINDOW_DEG`), so after a STOP wait for the arm to
  settle.
- **UART>**: a command line for the firmware (`status`, `get`, `set kE 1200`, `tlm 10`, ...). The
  reply shows below it.
- **Save PNG+CSV**: writes the current figure and all received samples to `sim/out/gazebo_*.png/.csv`.

## Requirements

- Gazebo Harmonic: the ROS 2 Jazzy vendor packages (`source /opt/ros/jazzy/setup.bash`) or the
  system `gz-harmonic` packages, with the dev headers (`libgz-sim8-dev`) to build the plugin.
- For the dashboard: a Python with the Gazebo bindings (`gz.transport13`, `gz.msgs10`), numpy and
  matplotlib. That is the system `/usr/bin/python3`, not the repo `.venv` (set `RIP_PYTHON` to use
  another interpreter).
- On Wayland, Gazebo runs through XWayland (`QT_QPA_PLATFORM=xcb`, set by `run.sh`). The two windows
  are placed side by side with `xprop`/`xwininfo` (package `x11-utils`); without them they still
  open, just not arranged.

## How it works

```
 Gazebo / DART (3D rigid bodies, 0.5 ms step)
   │ joint positions/velocities                    ▲ joint torque kv·V − be·dθ (bridge on)
   ▼                                               │
 RipFirmwareSystem plugin (gazebo/src/rip_firmware_system.cc), every 1 ms of sim time:
   encoder counts + IS ADC → host/sil/bsp_sim.c → app control tick + app_background → PWM → V
   │
   ├─ /rip/state    gz.msgs.Double_V   truth + firmware status, 100 Hz ──► rip_dashboard.py
   ├─ /rip/uart_tx  gz.msgs.Bytes      raw UART: telemetry frames, replies ─► rip_dashboard.py
   ├─ /rip/lcd      gz.msgs.StringMsg  LCD rows (5 Hz)
   ◄─ /rip/uart_rx  gz.msgs.StringMsg  command line for the firmware
   ◄─ /rip/button   gz.msgs.StringMsg  "start" / "stop"
```

The signal path is the one of the SIL bench (`host/sil/sil_main.c`), with Gazebo instead of the RK4
plant. The plugin compiles the hardware-independent firmware (`firmware/App/{app,control,drivers,services}`)
and the simulated BSP into one shared library. The firmware keeps its state in globals, so there is
one pendulum per Gazebo process.

The topics work from the command line too:

```bash
gz topic -e -t /rip/state                                       # watch the data
gz topic -t /rip/uart_rx -m gz.msgs.StringMsg -p 'data: "status"'
gz topic -t /rip/button -m gz.msgs.StringMsg -p 'data: "stop"'
```

`/rip/state` layout (`StateField` in the plugin, `FIELDS` in the dashboard): t, θ, α (wrapped,
0 = upright), dθ, dα, V applied, I motor, E (truth), app state, mode (0 swing-up, 1 balance,
2 open loop, 255 off), faults, I measured by the firmware (0 while duty < 10 %), E estimated by the
firmware. The dashboard plots the Gazebo truth for the angles, current and energy: the firmware's IS
measurement drops to 0 at small duty, which is most of the balance phase.

With `RIP_GZ_LOG_DIR=<dir>` the plugin also writes `gz_truth.csv` and `gz_uart.bin`, in the formats
of `rip_sil`.

## Model

`models/rotary_pendulum/model.sdf` is **generated** from `sim/rip_sim/params.py`
(`sim/01_verify_design.py --write-headers`, checked by `--check-headers` in CI), so Gazebo uses the
same masses and inertias as the Python model and the SIL plant. The joint axes are chosen so that the
3D dynamics equal eqs. (3.43)/(3.44): arm axis +z (θ positive counter-clockwise seen from above),
pendulum axis along the arm, pointing outward (joint position = α − π, 0 = hanging). The motor
(kv, be) and the current model come from `host/sil/sil_plant_autogen.h`.

`./gazebo/run.sh --check` runs both plants with START at 1 s:

| plant | catch (\|α\| < 20°) |
|---|---|
| SIL, RK4 0.2 ms | 3.513 s |
| Gazebo, 1 ms step | 3.524 s |
| Gazebo, 0.5 ms step (default) | 3.519 s |
| Gazebo, 0.2 ms step | 3.515 s |

The remaining difference is DART's semi-implicit Euler integrator; it shrinks with the step.

### Looks from SolidWorks

The links show meshes made from the SolidWorks assembly (`Minhve3D/Minhvelap3D.STEP`, not in git):
`step_to_gazebo.py` reads the STEP (part names, face colours, placements), sorts the parts into base /
arm / pendulum (`RULES` at the top of the script), finds the main axis and the pendulum axis from the
two shafts, converts SolidWorks' y-up frame to Gazebo's z-up frame and writes `meshes/{base,arm,pendulum}.glb`
(binary glTF with the SolidWorks colours) and `meshes/meshes.json`. `codegen.py` then puts the meshes
and the CAD pivot height (221 mm above the base plate) into `model.sdf`. Without `meshes.json` the model
falls back to simple shapes. The bench stands at the edge of a table in the world, because the pendulum
hangs 116 mm below the base plate.

After a CAD change (export the assembly again as STEP AP214 from SolidWorks):

```bash
.venv/bin/python -m pip install -r gazebo/requirements-cad.txt     # once: cadquery-ocp
.venv/bin/python gazebo/step_to_gazebo.py Minhve3D/Minhvelap3D.STEP
.venv/bin/python sim/01_verify_design.py --write-headers           # model.sdf
```

The meshes change only the looks. The script also prints the CAD mass properties for comparison.
The STEP file has no materials, so the densities are assumptions: aluminium rod and weight block,
steel shafts, screws and bearings, PLA otherwise. With these the CAD agrees with Table 3.15:

| | CAD | `params.py` |
|---|---|---|
| Lr | 216.00 mm | 216 mm |
| mp (rod, weight block, screw) | 0.1243 kg | 0.1234 kg |
| lp | 155.2 mm | 156 mm |
| Jp0 about the pivot | 4.079e-3 kg m² | 4.071e-3 kg m² |
| Jr | 2.2e-3 kg m² | 1.042e-2 kg m² |

`Jr` differs on purpose: the identified value also holds the motor rotor and gearbox seen through the
1:38 drive (u²·J_rotor), which the CAD does not model.

Same limits as the SIL plant: no Coulomb friction, no motor inductance, nominal 12 V bus, E-stop
always closed. The rotation directions are those of the model; on the real board they still depend
on the `[VERIFY]` items in `board_config.h`.

## Files

| file | what |
|---|---|
| `run.sh` | build + launch (Gazebo, dashboard, window layout), `--check` |
| `src/rip_firmware_system.cc`, `CMakeLists.txt` | the gz-sim system plugin (firmware inside) |
| `worlds/rotary_pendulum.sdf` | world: physics 0.5 ms, gravity, light, table, the pendulum + plugin settings |
| `models/rotary_pendulum/` | generated model (`model.sdf`), `model.config`, CAD meshes (`meshes/`) |
| `step_to_gazebo.py`, `requirements-cad.txt` | SolidWorks STEP to `meshes/` (needs cadquery-ocp) |
| `gui.config` | Gazebo GUI: full-window 3D view, play/pause, stats, screenshot button |
| `rip_dashboard.py` | live dashboard (matplotlib + gz-transport) |
| `check_vs_sil.py` | Gazebo vs SIL comparison used by `run.sh --check` |
