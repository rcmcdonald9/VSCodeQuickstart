# Pinch diagnostics (python -m rnd.pinch --diag)

Where each tier-1 fail of the gate is: the worst 20 mm cell of the row (the checker's own sweep, probe and W32a / W33c aggregation), its gap per step (`*`: reachable by the probe at that step), and its three nearest reachable samples at the closing step, placed at the reference pose (roll / yaw: roll-module frame, rnd/parts/roll.py; else robot frame). Diagnostics only: the gate is pinch.md.

## full range

### roll: roll_yaw_block × roll_ferrule_m (2.4 … 12.2 mm)

Worst cell (r): 2.4 … 12.2 mm. Per step: -15° 2.4 (vband_clamp), 0° 12.2* (gim_housing), 5° 12.1* (gim_housing), 15° 12.2* (gim_housing), 30° 12.1* (gim_housing), 45° 12.2* (gim_housing), 60° 12.2* (gim_housing), 75° 12.2* (gim_housing), 90° 12.1* (gim_housing), 100° 12.1* (gim_housing)

Nearest reachable samples at -15° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| 3.4, 24.0, -56.0 | -0.00, -1.00, -0.00 | 2.4 | roll_vband_clamp |
| 1.6, 24.0, -56.0 | -0.00, -1.00, -0.00 | 2.4 | roll_vband_clamp |
| 1.0, 24.0, -55.7 | -0.00, -1.00, -0.00 | 2.5 | roll_vband_clamp |

### roll: roll_yaw_band × roll_ferrule_m (3.2 … 28.6 mm)

Worst cell (r): 3.2 … 28.6 mm. Per step: -15° 3.2* (vband_clamp), 0° 23.3* (vband_clamp), 5° 28.6* (gim_housing), 15° 28.6* (link), 30° 28.5* (gim_housing), 45° 28.6* (gim_housing), 60° 28.6* (link), 75° 28.5* (link), 90° 28.5* (gim_housing), 100° 28.5* (link)

Nearest reachable samples at -15° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| -1.3, 21.5, -63.3 | -0.00, -1.00, -0.00 | 3.2 | roll_vband_clamp |
| -4.7, 21.5, -62.7 | -0.00, -1.00, -0.00 | 3.2 | roll_vband_clamp |
| 3.3, 21.5, -63.1 | -0.00, -1.00, -0.00 | 3.3 | roll_vband_clamp |

### roll: roll_cover_yaw × roll_roll_link (4.1 … 21.0 mm)

Worst cell (l): 4.1 … 21.0 mm. Per step: -15° 4.1* (link), 0° 13.8* (link), 5° 18.1* (link), 15° 21.0* (gim_housing_plate), 30° 21.0* (gim_housing_plate), 45° 21.0* (gim_housing_plate), 60° 21.0* (gim_housing_plate), 75° 21.0* (gim_housing_plate), 90° 20.9* (gim_housing_plate), 100° 20.9* (gim_housing_plate)

Nearest reachable samples at -15° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| -44.0, 21.5, -32.9 | -0.00, -1.00, -0.00 | 4.1 | roll_roll_link |
| -44.3, 21.5, -33.8 | -0.00, -1.00, -0.00 | 4.5 | roll_roll_link |
| -45.7, 21.5, -33.5 | -0.00, -1.00, -0.00 | 5.5 | roll_roll_link |

### roll: roll_cover_yaw × roll_ferrule_m (11.6 … 34.7 mm)

Worst cell (r): 11.6 … 34.7 mm. Per step: -15° 11.6* (vband_clamp), 0° 17.7* (vband_clamp), 5° 21.0* (vband_clamp), 15° 28.7* (vband_clamp), 30° 34.7* (gim_housing_plate), 45° 34.7* (gim_housing_plate), 60° 34.7* (gim_housing_plate), 75° 34.7* (gim_housing_plate), 90° 34.7* (gim_housing_plate), 100° 34.7* (gim_housing_plate)

Nearest reachable samples at -15° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| -60.2, 21.5, -23.9 | -0.00, -1.00, -0.00 | 11.6 | roll_vband_clamp |
| -61.8, 21.5, -23.9 | -0.00, -1.00, -0.00 | 12.6 | roll_vband_clamp |
| -63.0, 21.5, -24.8 | -0.00, -1.00, -0.00 | 13.2 | roll_vband_clamp |

## people near (D25)

### roll: roll_cover_yaw × roll_roll_link (7.6 … 14.0 mm)

Worst cell (r): 7.6 … 14.0 mm. Per step: 5° 8.5* (link), 15° 7.6* (link), 30° 9.3* (link), 45° 13.9* (link), 60° 14.0* (gim_housing_plate), 75° 14.0* (gim_housing_plate), 90° 14.0* (gim_housing_plate), 100° 14.0* (gim_housing_plate)

Nearest reachable samples at 15° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| -45.7, 21.5, 14.0 | -0.00, -1.00, -0.00 | 7.6 | roll_roll_link |
| -46.6, 21.5, 14.5 | -0.00, -1.00, -0.00 | 7.7 | roll_roll_link |
| -43.2, 21.5, 13.3 | 0.07, -1.00, 0.00 | 7.7 | roll_roll_link |

### roll: roll_cover_yaw × roll_ferrule_m (12.0 … 32.0 mm)

Worst cell (r): 12.0 … 32.0 mm. Per step: 5° 17.1* (link), 15° 14.5* (link), 30° 12.0* (vband_clamp), 45° 14.9* (vband_clamp), 60° 23.7* (vband_clamp), 75° 32.0* (gim_housing_plate), 90° 31.9* (gim_housing_plate), 100° 31.9* (gim_housing_plate)

Nearest reachable samples at 30° (roll-module frame, reference pose):

| Point (mm) | Normal | Gap (mm) | Static part |
|---|---|---|---|
| -57.6, 21.7, 20.7 | -0.00, -0.98, 0.21 | 12.0 | roll_vband_clamp |
| -58.1, 22.1, 21.9 | -0.00, -0.94, 0.35 | 12.4 | roll_vband_clamp |
| -58.5, 22.1, 21.9 | -0.00, -0.94, 0.35 | 12.5 | roll_vband_clamp |

