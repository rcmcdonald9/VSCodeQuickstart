# Forearm for the ORCA hand

- `forearm_orca.stl`: lies as it should print (side plate on the bed). Tree supports, 4 walls, 40 % infill. **First a PLA or PETG fit check** (2 walls, 10 %), then ASA once the motor and elbow parts have been tried in it.
- `orca_plate.step`: Ø63 × 8 plate for a machine shop, 6061-T6. Tap 2 × M4 (r 17) and 4 × M3 in the rim, 5 mm deep. **Don't order until the fit check passes.**
- `orca_plate_fitcheck.stl`: the same plate to print for the fit check only. Not for use: ORCA advises against a printed plate.

Screws: 4 × M3 × 8 (motor rear), 6 × M3 × 8 (plate to motor), 1 × M3 × 5 (hard stop, front hole on the side away from the side plate), 4 × M3 and 2 × M4 (ORCA to plate), 2 × M5 (elbow clamp).

**Fit-check file:** `F1_forearm_fitcheck.3mf` = F1-1 forearm + F1-2 plate on one P2S plate. PLA, 0.20 mm, 2 walls, 10 % infill, tree supports, 5 mm outer brim: about 165 g, 5 h (ESTIMATE from a trial slice). M3 × 8 only in the motor's back (4 mm deep holes, 5 mm wall).
