# CSV Format Reference

Trajectory files written by `CsvLogger` (`space_vde/src/dynamics_engine/CsvLogger.cpp`) contain **28 columns** in UTF-8 comma-separated format: 25 6-DOF trajectory columns followed by 3 loop-timing verification columns. The active file defaults to `space_vde/logs/simulation_trajectory.csv`.

---

## 1. Exact CSV Header

```csv
timestamp_s,cycle_count,chaser_pos_x_m,chaser_pos_y_m,chaser_pos_z_m,chaser_quat_w,chaser_quat_x,chaser_quat_y,chaser_quat_z,target_pos_x_m,target_pos_y_m,target_pos_z_m,target_quat_w,target_quat_x,target_quat_y,target_quat_z,rel_pos_x_m,rel_pos_y_m,rel_pos_z_m,rel_vel_x_mps,rel_vel_y_mps,rel_vel_z_mps,rel_yaw_deg,rel_pitch_deg,rel_roll_deg,wall_time_s,cycle_period_us,cycle_overrun
```

---

## 2. Column Reference (`0`–`27`)

| Col | Column Name | Type / Precision | Units | Description |
|---|---|---|---|---|
| `0` | `timestamp_s` | `double` (`6` dec) | `s` | Simulated elapsed physics time (`stepCount * 0.001`). |
| `1` | `cycle_count` | `uint64` (integer) | ticks | Cumulative `1 kHz` physics cycle index. |
| `2`–`4` | `chaser_pos_{x,y,z}_m` | `double` (`6` dec) | `m` | Chaser 3D position (`X` starts at `0.100000`). |
| `5`–`8` | `chaser_quat_{w,x,y,z}` | `double` (`8` dec) | unitless | Chaser attitude quaternion (scalar-first `w, x, y, z`). |
| `9`–`11` | `target_pos_{x,y,z}_m` | `double` (`6` dec) | `m` | Target 3D position (`X` starts at `0.650000`). |
| `12`–`15` | `target_quat_{w,x,y,z}` | `double` (`8` dec) | unitless | Target attitude quaternion (scalar-first `w, x, y, z`). |
| `16`–`18` | `rel_pos_{x,y,z}_m` | `double` (`6` dec) | `m` | Relative separation ($\vec{r}_{\text{chaser}} - \vec{r}_{\text{target}}$; `-0.550` start, `0.000` contact plane). |
| `19`–`21` | `rel_vel_{x,y,z}_mps` | `double` (`6` dec) | `m/s` | Relative closing velocity ($\vec{v}_{\text{chaser}} - \vec{v}_{\text{target}}$). |
| `22` | `rel_yaw_deg` | `double` (`4` dec) | `deg` | Relative Yaw ($\psi$, $Z$ axis) computed from $q_{\text{rel}}$. |
| `23` | `rel_pitch_deg` | `double` (`4` dec) | `deg` | Relative Pitch ($\theta$, $Y$ axis). |
| `24` | `rel_roll_deg` | `double` (`4` dec) | `deg` | Relative Roll ($\phi$, $X$ axis). |
| `25` | `wall_time_s` | `double` (`6` dec) | `s` | Real-world `steady_clock` seconds elapsed since run start/reset. |
| `26` | `cycle_period_us` | `double` (`1` dec) | `us` | Measured wall period between cycle starts (`0.0` on cycle 1; target `1000.0`). |
| `27` | `cycle_overrun` | `int` (`0`/`1`) | flag | `1` if `cycle_period_us > 1100.0 us` (`> 10%` overrun), else `0`. |

### Sample Row (Cycle 1 at Default Config)
```csv
0.001000,1,0.100050,0.000000,0.000000,1.00000000,0.00000000,0.00000000,0.00000000,0.650000,0.000000,0.000000,1.00000000,0.00000000,0.00000000,0.00000000,-0.549950,0.000000,0.000000,0.050000,0.000000,0.000000,0.0000,0.0000,0.0000,0.000000,0.0,0
```

---

## 3. Replay & Analysis Compatibility

- **Fixed Column Mapping:** `ReplayPlayer::open()` skips line 1 and reads columns `0..24` by index (`25` numeric fields minimum). Columns `25..27` are ignored by replay, keeping older 25-column files compatible.
- **Euler Order Note:** Columns `22`, `23`, `24` are written in intrinsic **`Yaw, Pitch, Roll`** order; `ReplayPlayer` reorders them back into `{roll, pitch, yaw}` in radians on load.
- **Monotonic Time:** `timestamp_s` must be non-decreasing because replay uses `std::lower_bound` binary search.
- **Non-Logged Channels:** Load-cell forces (`vde.moving`/`overhead`) and guidance thruster commands (`ngc`) are not saved in the trajectory CSV and read zero during CSV playback.
