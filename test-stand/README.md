# Single-Axis PID Test Stand

A test rig I designed in **Fusion 360** and 3D printed to tune the drone's PID controller safely, **one axis at a time**, before free flight.

The drone is mounted on a rod that runs through two ball bearings. The bearings let the drone rotate freely around a single axis (roll *or* pitch) while every other movement is locked. This makes it possible to watch how the controller reacts to disturbances on that one axis, adjust the gains, and repeat, without the risk of a crash.

## Design

The rig consists of two separate fixtures, one for each axis. Both mount underneath the drone.

| Fixture | Bearing orientation | What it tests |
|---|---|---|
| **Roll fixture** | Two bearings aligned with the drone's **roll** axis (front–back) | The drone tilts left/right; the roll PID loop is tuned |
| **Pitch fixture** | Same design with the bearings **rotated 90°**, aligned with the **pitch** axis (left–right) | The drone tilts forward/backward; the pitch PID loop is tuned |

A rod passes through the bearings and is held in place, so the drone can only rotate around the selected axis.

```
            Side view (roll fixture)

        ┌───────────── drone frame ─────────────┐
        └──────────────────┬────────────────────┘
                     ┌─────┴─────┐
                     │  fixture  │   ← 3D-printed, mounted under the drone
             ═══════(●)═════════(●)═══════   ← rod through 2 ball bearings
                     └───────────┘
                    rotation around the rod axis only
```

### Designed for printing without supports

Each fixture holds its bearings in recessed seats. Printed as one solid piece, those recesses would need support material, which wastes filament and leaves rough surfaces where the bearings sit.

To avoid this, I **split each fixture into two halves** in Fusion 360. Each half prints flat on the build plate with the bearing seat facing up, so no supports are needed. The two halves are then assembled together and mounted under the drone.

I also considered a single combined part with four bearings (two at the ends and two in the middle) to cover both axes in one fixture. I chose two separate fixtures instead, because the combined part could not be split cleanly and would have required supports inside the bearing seats.

## How it is used for tuning

1. Mount the **roll fixture** under the drone and hold the rod in place.
2. Run the [diagnostic flight-controller build](../drone/) and watch the Serial output (roll angle, target rate and each P, I and D term).
3. Disturb the drone by hand and observe how the angle and the PID terms respond.
4. Adjust the roll gains and repeat until the response is stable.
5. Swap to the **pitch fixture** and repeat for the pitch axis.

## Files

Printable STL files for the fixture halves and photos of the rig in use will be added to this folder.

## Tools

- **CAD:** Autodesk Fusion 360
- **Printing:** FDM 3D printer
- **Hardware:** ball bearings and a rod
