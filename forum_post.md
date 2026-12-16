## Proof of concept: `dual_head_mesh` – mesh compensation for an IDEX second head with its own Z axis

> **Note:** This module was written with the help of AI (Claude by Anthropic), based on my machine description and the current Klipper source code. I have not reviewed the code in detail yet, and it has not been tested on real hardware. Code review and feedback are very welcome.

The module does exactly what I asked about above: one mesh (probed with the sensor on the left head), the left head is compensated by the normal `[bed_mesh]`, and the right head's own Z axis continuously follows

    dZ = Mesh(X2, Y2) - Mesh(X1, Y1)

so both nozzles keep the same distance to the bed in COPY and MIRROR mode.

**Machine assumptions**
- IDEX on X (`[dual_carriage]`), both carriages on the same gantry.
- Left head: fixed height on the X gantry (reference tool).
- Right head: has its own Z stepper relative to the gantry.
- Mesh probed once with the left-head probe.

**How it works**
- The right-head Z stepper is a `[manual_stepper z2]` registered as an extra G-code axis `U` (`MANUAL_STEPPER ... GCODE_AXIS=U`, needs a recent Klipper).
- The module registers as a move transform in front of `bed_mesh` (same chaining mechanism as `skew_correction` / `z_thermal_adjust`).
- The X position of the right head is read directly from the dual carriage (`COPY` and `MIRROR`). In PRIMARY/single-head mode the correction is 0 because `bed_mesh` already handles the active head.
- Moves are split every `move_check_distance` (default 5 mm), and a new segment is emitted when dZ changes by more than `split_delta_z` (default 0.01 mm).
- Respects `bed_mesh` fade, and limits the correction to `max_adjust` (default 1 mm) as a safety clamp.
- Warns (once per mesh) when the right head leaves the probed mesh area, because outside the mesh Klipper only repeats the edge values and dZ would be wrong.
- `DUAL_HEAD_MESH [MODE=AUTO|FIXED|OFF] [OFFSET_X=] [OFFSET_Y=] [MAX_ADJUST=]` reports and changes the state at runtime. `FIXED` mode is for two heads on one carriage with a fixed spacing.

**Status:** tested only in a simulation with a mocked, tilted mesh (copy and mirror gave the expected dZ). Not yet tested on real hardware.

---

### Installation

1. Copy `dual_head_mesh.py` to `~/klipper/klippy/extras/`.
2. Put `dual_head_mesh_example.cfg` next to `printer.cfg`, set the pins of `[manual_stepper z2]` and add to `printer.cfg`:

   ```ini
   [include dual_head_mesh_example.cfg]
   ```

   It contains `[manual_stepper z2]`, `[dual_head_mesh]`, `[bed_mesh]`, `[respond]` and the macros (`HOME_Z2`, `MODE_LEFT`, `MODE_RIGHT`, `MODE_COPY`, `MODE_MIRROR`, `DUAL_ADAPTIVE_MESH`, `DHM_STATUS`). The `[bed_mesh]` section and `max_adjust: 3.0` in this file are set for my 240 × 240 mm test rig without a probe. On a real printer replace them with your own `[bed_mesh]` and use `max_adjust: 1.0`. `[exclude_object]` stays in `printer.cfg`.
3. Module options (in `[dual_head_mesh]`):

   ```ini
   [dual_head_mesh]
   gcode_axis: U
   carriage: dual_carriage
   mode: auto
   #split_delta_z: 0.01
   #move_check_distance: 5
   max_adjust: 1.0      # 3.0 on the test rig
   #mesh_tolerance: 2
   ```

4. Optional test rig without a probe (240 × 240 mm): add `[include dual_head_mesh_test_240.cfg]` **below** the first include. It adds three synthetic mesh profiles (`dhm_tilt_x`, `dhm_tilt_y`, `dhm_wave_x`) with a table of expected values and the `DHM_FAKE_HOME` and `DHM_TEST` macros. Nothing from the base file is repeated or overridden.
5. Restart Klipper: `sudo systemctl restart klipper`.

Notes:
- The manual stepper can only be homed while it is **not** registered as a G-code axis (see the `HOME_Z2` macro). After re-registering, the module resets its correction to 0.
- Set `LIMIT_VELOCITY` / `LIMIT_ACCEL` on the U axis high enough (e.g. 20 mm/s, 500 mm/s²), otherwise fast XY moves get slowed down by the U axis.
- If `[skew_correction]` is used, place `[bed_mesh]` above it in `printer.cfg`.

### Adaptive mesh

`BED_MESH_CALIBRATE ADAPTIVE=1` only probes the area of the sliced objects. In COPY/MIRROR mode that is the left-head (T0) zone only, so the right head would print outside the mesh.

The example config contains a `DUAL_ADAPTIVE_MESH` macro that probes one rectangle covering the objects under **both** heads:

- `DUAL_ADAPTIVE_MESH MODE=COPY SPACING=500` – object area + the same area shifted by SPACING
- `DUAL_ADAPTIVE_MESH MODE=MIRROR` – object area + its mirror around the bed centre
- `DUAL_ADAPTIVE_MESH MODE=SINGLE` – normal `ADAPTIVE=1`

It reads the object polygons from `[exclude_object]` (enable "Label objects" in the slicer), adds a margin, clamps to `mesh_min`/`mesh_max`, and scales `probe_count` to the area. Requires `[exclude_object]` and `[respond]`. Note: in COPY mode the rectangle also covers the gap between the two zones, so on X the saving is small – it mainly saves probing in Y.

### Slicer (OrcaSlicer)

The compensation itself needs no slicer settings – it runs entirely in Klipper and the slicer never uses the U axis. For COPY/MIRROR printing:

- **OrcaSlicer 2.5+ IDEX parallel printing:** put the macro calls into the mode G-code (e.g. `MODE_COPY SPACING=500` / `MODE_MIRROR`). Leave the option that shifts the G-code for the other carriages **disabled** – Klipper repeats T0's moves itself.
- **Zones must match the firmware:** the `SPACING` in `MODE_COPY` must match the zones configured in Orca. Place the model in the T0 (left head) zone only.
- **Start G-code order:** `G28` → `HOME_Z2` → `DUAL_ADAPTIVE_MESH MODE=...` (or full `BED_MESH_CALIBRATE` / `BED_MESH_PROFILE LOAD=...`) → `G1 U0` → then the COPY/MIRROR mode. Do **not** use plain `BED_MESH_CALIBRATE ADAPTIVE=1` for COPY/MIRROR.
- **Do not clear the mesh:** the usual advice for Klipper COPY/MIRROR is `BED_MESH_CLEAR` before printing. With this module the mesh must stay active, otherwise there is nothing to compensate from.
- **T0/T1 macros:** make sure they don't move the U axis or unregister it (`MANUAL_STEPPER ... GCODE_AXIS=`), otherwise the correction resets to 0.

Other settings stay as for any Klipper printer (G-code flavor Klipper, relative E, etc.).

### Testing procedure

1. **Direction check:** home everything, run `HOME_Z2`, then `G1 U1`. The right nozzle must move **away** from the bed, the same as +Z. If it moves the other way, invert `dir_pin` of `[manual_stepper z2]`. A wrong direction doubles the error instead of correcting it.
2. **Zero the nozzle heights:** at the bed centre, jog U until both nozzles touch the same paper or feeler gauge, then `G92 U0`.
3. **Mesh:** `BED_MESH_CALIBRATE`, then `BED_MESH_OUTPUT` to see how big the differences are.
4. **Dry run in COPY mode:** `MODE_COPY SPACING=500`, then move with no extrusion at Z0.2 to several points (corners, centre). At each point:
   - run `DUAL_HEAD_MESH` and check that `current_adjust` matches Mesh(X+500,Y) − Mesh(X,Y) from the mesh output;
   - check the gap under both nozzles with paper or a feeler gauge.
5. **Dry run in MIRROR mode:** same as step 4 with `MODE_MIRROR`.
6. **First-layer test:** print a single-layer square in each corner in COPY mode and compare the first layer of both heads. Compare with `DUAL_HEAD_MESH MODE=OFF` to see the difference.
7. **Fade check (if `fade_end` is set):** above `fade_end`, `current_adjust` should go to 0.

Files: `dual_head_mesh.py`, `dual_head_mesh_example.cfg`, `dual_head_mesh_test_240.cfg` (attached / link).
