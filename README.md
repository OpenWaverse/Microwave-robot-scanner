# Robot S-matrix dataset

MATLAB code that moves a target with an x-y robot over a mesh inside a tank
and, at every mesh node, measures the full antenna S-matrix with a VNA and two
SP8T switches. All measurements of one dataset are saved in one HDF5 (`.h5`) file.

## Hardware

- Keysight VNA (VISA, e.g. `TCPIP0::localhost::hislip0::INSTR`)
- Keysight N7551A ECal (optional), on the same port of both switches
- 2 x Mini-Circuits USB SP8T solid-state switches (switch A -> VNA port 1, switch B -> VNA port 2)
- x-y robot: Arduino Uno + stepper motors + distance sensors for homing

## Software

- MATLAB (tested with R2024b)
- Instrument Control Toolbox
- Partial Differential Equation Toolbox (only for the triangular mesh)
- Keysight IO Libraries (VISA) and the VNA software
- Windows (the switch driver `mcl_SolidStateSwitch_NET45.dll` is .NET)

## Files

| File | What it is |
|---|---|
| `RobotDataset/robot_dataset.m` | **The script to run** |
| `robot_config.m` | Robot settings: COM port, steps/mm, travel limits, park position |
| `robot_*.m` | Robot communication (open, home, move, close...) |
| `movingdevice3_0.m`, `movingdevice_mesh3_0.m` | Robot calibration window |
| `build_calibration_mesh.m`, `calibration_outline.m`, `prepare_mesh_boundary.m`, `fit_calibration_rigid2d.m`, `check_calibration_rigid2d.m`, `highlight_calibration_extrema.m` | Calibration and mesh helpers |
| `mcl_SolidStateSwitch_NET45.dll` | Mini-Circuits switch driver |
| `calibration_circle.mat`, `calibration_circle_182.mat` | Reference geometries (tank outline) for the calibration |
| `firmware/Controller/Controller.ino` | Arduino Uno firmware of the robot (2 steppers + homing sensors) |

Keep the folder structure: `robot_dataset.m` must stay in `RobotDataset/`,
because it loads the other files from the folder above.

## Before the first run

1. Upload `firmware/Controller/Controller.ino` to the Arduino Uno with the
   Arduino IDE (board: Arduino Uno). The wiring is described at the top of the file.
   The travel limits `MAX_TRAVEL_STEPS` in the firmware must match
   `cfg.limit_mm` in `robot_config.m` (x = 240 mm, y = 200 mm).
2. `robot_config.m`: set `cfg.port` to the COM port of the Arduino.
3. `RobotDataset/robot_dataset.m`, block **SETTINGS**:
   - `visaAddress` of the VNA
   - switch serial numbers and which antenna is on each port (`SW_A`, `SW_B`)
   - `calPort` (switch port of the ECal)
   - default sweep, mesh and ECal values (they can also be changed in the window)

## How to use

1. Run `RobotDataset/robot_dataset.m` in MATLAB. The VNA and the switches are connected first.
2. **Calibration window**: choose *Load existing*, pick the `.mat` of the
   geometry (e.g. `calibration_circle.mat`), write the reference point IDs,
   click *Start control* (the robot homes and parks), move the robot to each
   reference point, press Enter, then *Continue*.
3. **Dataset window** (opens when the calibration passes):
   1. *Generate mesh*: square grid (spacing X/Y) or triangular (Hmax), with a wall margin.
   2. *Measure background*: without the target in the tank. This creates the `.h5` file.
   3. Put the target in, click *Start dataset*, check the trajectory and accept it.
      The robot visits every node and measures. *Stop* pauses; *Start dataset* continues.
   4. *New dataset* closes the file; the next background opens a new one.
   - **VNA and ECal** panel: sweep (points, start, stop; only between datasets)
     and ECal every N measurements, or ECal off.
   - **Plot** panel: S or ΔS (S minus the first background), diagonal blank or
     not, colorbar auto or manual.
   - **Move robot by clicking the map**: when ON, a click moves the target to that point (it asks first).
4. Close the window to finish (VNA output OFF, switches disconnected).

## Output

Files are saved in `RobotDataset/data/dataset_<date>_<time>.h5`:

| Dataset | Content |
|---|---|
| `/freq` | frequencies (Hz) |
| `/background/S_real`, `/background/S_imag` | background S-matrices |
| `/dataset/S_real`, `/dataset/S_imag` | S-matrix at every node |
| `/dataset/pos_old_xy` | target position of each measurement (mm, geometry frame) |
| `/dataset/node`, `/dataset/time`, `/dataset/ecal`, `/dataset/background` | node index, time, ECal done, background used |
| `/mesh/...` | mesh nodes, triangles, outline, path |

In MATLAB the S arrays are `N x N x numPoints x nMeas`; in Python (h5py) the
dimensions are reversed. `S(i,j,f)`: i = receiving antenna, j = transmitting
antenna; NaN = pair not measured (both antennas on the same switch).
All settings (VNA, switches, calibration) are stored as attributes of the file.
The full list is at the top of `robot_dataset.m`.
