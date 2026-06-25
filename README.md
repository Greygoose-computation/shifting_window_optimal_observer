# SPAX — Space-Domain Vehicle Dynamics Optimizer

A MATLAB-based Model Predictive Control (MPC) framework for optimizing longitudinal acceleration along a driven path, using a nonlinear bicycle vehicle model and real steering angle data.

---

## Overview

SPAX computes an optimal longitudinal acceleration profile for a vehicle traversing a recorded route. Given a sequence of steering inputs (sampled per meter of travel), it solves a receding-horizon optimization at each segment to minimize speed-tracking error and control effort while enforcing constraints on lateral dynamics, yaw rate, and longitudinal speed.

The pipeline runs entirely in the spatial (distance) domain — dynamics are expressed as `dx/ds` rather than `dx/dt` — which gives uniform step sizes independent of vehicle speed.

---

## Repository Structure

```
.
├── spax_main.m          # Entry point: loads data, runs the MPC loop
├── mdl_params.m         # Vehicle and horizon parameters
├── vehicle_model.m      # Nonlinear bicycle model (space-domain)
├── cost_functions.m     # Quadratic cost: speed tracking + control effort
├── mdl_constraints.m    # Inequality constraints: speed, yaw rate, lateral accel
├── data_prep.m          # Pads steering data to a multiple of N
├── mdl_simulation.m     # Post-processing: trajectory reconstruction and plots
├── car_simulation.m     # Animated playback of the optimized run
└── data/
    └── Steering_distance_data_steady_state_42.mat   # Input steering data
```

---

## Vehicle Model

A linearized planar bicycle model is used, integrated in the space domain.

**States:** `x = [vx, vy, r]`
- `vx` — longitudinal velocity (m/s)
- `vy` — lateral velocity (m/s)
- `r` — yaw rate (rad/s)

**Input:** `ax` — longitudinal acceleration (m/s²), optimized per segment

**Tire forces** use a linear (brush) tire model:
```
alpha_f = (vy + f*r)/vx - delta
alpha_r = (vy - b*r)/vx
Fy_f = -C12 * alpha_f
Fy_r = -C34 * alpha_r
```

**Default vehicle parameters** (`mdl_params.m`):

| Parameter | Value | Description |
|-----------|-------|-------------|
| `m` | 1800 kg | Vehicle mass |
| `Jz` | 3100 kg·m² | Yaw inertia |
| `f` | 1.2 m | CG to front axle |
| `b` | 1.6 m | CG to rear axle |
| `C12` | 180 000 N/rad | Front axle cornering stiffness |
| `C34` | 170 000 N/rad | Rear axle cornering stiffness |

---

## Optimization

The optimizer uses `fmincon` with the SQP algorithm, solving one segment of length `N` steps at a time (receding horizon).

**Horizon:** `N = 50` steps (each step = 1 m of travel)

**Cost function** (`cost_functions.m`):
```
J = Σ [ 0.1·(vx - vx_ref)² + 0.1·ax² ] · ds
```
- Speed tracking toward `vx_ref = 30 m/s`
- Penalizes control effort (acceleration magnitude)

**Constraints** (`mdl_constraints.m`):
- Longitudinal speed: `10 ≤ vx ≤ 50` m/s
- Yaw rate: `|r| ≤ 0.5` rad/s
- Lateral acceleration: `|ay| ≤ 3` m/s²
- Acceleration bounds: `-4 ≤ ax ≤ 4` m/s²

**Warm starting:** each segment is initialized with the solution from the previous segment.

---

## Usage

### Requirements

- MATLAB R2020b or later
- Optimization Toolbox (`fmincon`)

### Running the optimizer

1. Place your steering data MAT file in the `data/` folder.
2. Edit `spax_main.m` to point to your data file and set the initial vehicle state:
   ```matlab
   x_current = [30; 0; 0];  % [vx (m/s); vy (m/s); yaw_rate (rad/s)]
   ```
3. Run the main script:
   ```matlab
   run('spax_main.m')
   ```

### Visualizing results

After optimization completes, run the simulation/plotting script:
```matlab
run('mdl_simulation.m')
```

This produces:
- Longitudinal and lateral velocity profiles
- Yaw rate and heading angle
- Steering input
- Tire slip angles (front and rear)
- Lateral acceleration
- Top-down vehicle trajectory with direction arrows
- Section-boundary state continuity plots
- Console summary statistics

### Animated playback

For a segment-by-segment animation of the optimized run:
```matlab
car_simulation()
```

The function pulls required variables from the workspace automatically. If they are not present, it attempts to load them from `optimization_results.mat`.

---

## Data Format

Input data is expected as a MATLAB table `T_final` with a `SteeringAngle` column (in degrees). The script slices a sub-range (`T_final.SteeringAngle(100:850)` by default) and converts to radians before optimization.

`data_prep.m` pads the steering array to the next multiple of `N` by linearly tapering the final value to zero (approximating a straight-ahead finish).

---

## Output Variables

After `spax_main.m` completes, the following are available in the workspace:

| Variable | Size | Description |
|----------|------|-------------|
| `ax_all` | `N·total_index × 1` | Optimal acceleration at each meter |
| `x_trajectory` | `3 × (total_index+1)` | Vehicle state at each segment boundary |
| `pad_data` | `N·total_index × 1` | Padded steering angles (radians) |

---

## Tuning Notes

- **Speed target:** change `vx_ref` in `cost_functions.m`
- **Aggressiveness:** increase the speed-tracking weight (currently `0.1`) or reduce the control-effort weight
- **Smoothness:** the jerk term `(ax(k) - ax(k-1))²` is present but zeroed out — set its coefficient above `0` to penalize jerky acceleration
- **Constraint tightness:** lateral acceleration and yaw rate limits are in `mdl_constraints.m`; loosen or tighten to match your target envelope
- **Solver tolerance:** `OptimalityTolerance` and `ConstraintTolerance` in `spax_main.m` trade solution quality for speed; tighten for production use