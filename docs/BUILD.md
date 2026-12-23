# Build notes

How to print and put together one tool changer: the master on the arm, one tool (the FR1 fin-ray gripper) and one dock. Part and screw numbers in brackets, like (#19), are the callouts on the exploded drawing below. Quantities and buy links are in [BOM.md](BOM.md).

![Exploded view, numbered](diagrams/changer_exploded.png)

## 1. What you need

- **Printed parts:** BOM section A (master, tool coupler, dock, R1 dock kit) and section D (FR1 tool). About 645 g of PLA for section A plus ~92 g of PLA and ~20 g of TPU for FR1 (plus 1.2 g of TPU pads in section A).
- **Bought parts:** 9 steel dowels 3 x 12, 3 steel balls 5/32 in, 3 springs 5 x 0.7 x 10, 15 M3 heat-set inserts (about 5.7 mm long, into 4.0 mm holes), M3 screws (table below), 1-2 C-clamps (to fix the dock frame to the table edge), double-sided tape, PTFE grease, CA gel. Optional: two N52 magnets, 6 x 3 mm, one in the tool's neck and one in the dock floor, turned so they pull together. They're meant to keep a parked tool from sliding when the arm leaves. They play no part in the lock. Our tested dock has none, and we haven't tested the pair.
- **Tools:** 2 mm and 2.5 mm hex keys, a soldering iron for the inserts (a printed stand keeps the iron straight), flush cutters, a printer that also prints TPU.
- **An SO-101 follower arm.** The master replaces the stock gripper body; the gripper servo moves into the master's cage.

## 2. Print

All parts were printed on a Bambu P1S, 0.4 mm nozzle, textured PEI plate.

| | PLA parts | TPU parts (fin rays, 2 small pads) | R1 dock kit |
|---|---|---|---|
| Layer height | 0.2 mm | 0.2 mm | 0.2 mm |
| Walls | 4 | 3 | 3 |
| Infill | 40 % gyroid | 100 % | 20 % gyroid |
| Top / bottom layers | 5 / 4 | 4 / 4 | 5 / 4 |
| Nozzle / bed | 220 / 55 °C | 225 / 35 °C | 220 / 55 °C |
| Supports | none, except the gripper body, jaws, coupling plate, floating rotor and drive shaft (tree, build plate only) | none | none |

The STLs are saved in the assembled position, not lying on the bed. Orient them like this ("as saved" = the file's +Z up; "flip" = turn upside down, 180° about X):

| File | Qty | On the bed | Notes |
|---|---|---|---|
| `stl/master_v4/master_hub_v4.stl` | 1 | as saved (horn face up) | |
| `stl/master_v4/master_cage_v4.stl` | 1 | as saved | |
| `stl/master_v4/master_strap_v4.stl` | 1 | as saved (flat) | |
| `stl/master_v4/master_carrier_v4.stl` | 1 | flip | |
| `stl/master_v4/master_ring_v4q.stl` | 1 | as saved | **pause after the layer at Z 6.0 mm** and drop the 6 dowels into the V slots, then resume |
| `stl/master_v4/master_skirt_v4.stl` | 1 | as saved | |
| `stl/master_v4/master_plunger0_v4b.stl` | 3 (+3 spare) | flip (head down) | the plunger1/2 files are the same part at the other seats; print a group of 6, small parts print better together |
| `stl/master_v4/master_backpad_TPU_v4.stl` | 1 | flip | TPU (a PLA version is in the folder) |
| `stl/master_v4/master_farpad_TPU_v4.stl` | 1 | flip | TPU (a PLA version is in the folder) |
| `stl/tool_fr1/plate.stl` | 1 | as saved | tool coupler, same on every tool |
| `stl/tool_fr1/rotor.stl` | 1 | as saved | tool coupler |
| `stl/tool_fr1/shaft.stl` | 1 | flip | tool coupler |
| `stl/tool_fr1/body.stl` | 1 | as saved (neck up) | |
| `stl/tool_fr1/cover.stl` | 1 | flip | |
| `stl/tool_fr1/pinion.stl` | 1 | as saved | |
| `stl/tool_fr1/jaw1.stl` | 2 | flip (rack face down) | the second jaw is the same file |
| `stl/tool_fr1/finray1.stl` | 2 | lying on its side (90° about X) | TPU 95A, no brim |
| `stl/dock_v5/dock_post_asbuilt.stl` | 1 | as saved (foot down) | 140 mm tall: use an outer brim. This is the post that ran the Nov 2 test. (`stl/master_v4/dock_post_v4.stl` is a later design with a sealed magnet pocket and a print pause; it hasn't been printed.) |
| `stl/master_v4/db_frame.stl` | 1 | as saved | |
| `stl/master_v4/db_bar_front.stl`, `db_bar_back.stl` | 1 each | flip | |
| `stl/dock_v5/cradle_col_L.stl`, `cradle_col_R.stl` | 1 each | as saved | R1 kit |
| `stl/dock_v5/stop_pad.stl` | 2 | on its edge (90° about Y) | R1 kit |

Don't print `master_dowels_v4.stl`, `tool_fr1/pins.stl` or `tool_gt1/gt_pins.stl`: those are the steel dowels, shown for reference. `stl/tool_gt1/` is the earlier gripper and `stl/heads_*` are designs.

## 3. Heat-set inserts

All 15 are M3 inserts about 5.7 mm long, pressed into 4.0 mm holes 6.7 mm deep. Press each one in square with the soldering iron and let it sit flush. The master's bores have a small relief at the mouth so the melt doesn't lift the face.

| Part | Inserts | Side |
|---|---|---|
| Coupling ring (#14) | 3 | top face, one beside each spring pocket |
| Cage, strap bosses (#11) | 2 | from the top |
| Hub (#4) | 2 | mouth down |
| Tool neck (FR1 body) (#25) | 4 | neck face |
| Dock frame (#41) | 4 | under the clamp bars |

## 4. Fasteners

Every screw is M3. The dock frame is C-clamped to the table edge, not screwed (see step 7.3).

| Screw | Qty | Where | Key |
|---|---|---|---|
| M3 x 6 button head (#2) | 4 | hub to the arm's wrist-roll horn | 2 mm |
| M3 x 5 button head (#22) | 4 | blade carrier to the gripper servo horn | 2 mm |
| M3 x 8 button head (#10, #13) | 5 | strap to cage (2), cage floor to ring (3) | 2 mm |
| M3 x 40 socket head (#5) | 2 | up through the cage ears into the hub | 2.5 mm |
| M3 x 10 countersunk (#29) | 4 | coupling plate to the tool neck | 2 mm |
| M3 x 10 countersunk (#44) | 4 | dock clamp bars to the dock frame | 2 mm |
| M3 x 8 button head + M3 washer (#32) | 1 | FR1 shaft screw | 2 mm |
| M3 x 8 button head (#38) | 4 | FR1 cover to body (self-tapping) | 2 mm |
| M3 x 25 button head + M3 nut (#36, #37) | 2 | FR1: clamps each fin ray's root in its jaw | 2 mm |

Nothing on the master threads into bare plastic: every screw that carries the spring load goes into brass or into a servo horn.

## 5. Master (arm side)

The order below comes from the CAD notes (to confirm against the built arm).

![Twist-lock sequence](diagrams/twist_lock_sequence.png)

1. **Ring.** The 6 dowels (#18) went in at the print pause. If you printed without the pause, glue them into the V grooves with CA gel, fully seated.
2. **Plungers.** CA one steel ball (#17) into the cup of each printed plunger (#16). Drop a plunger into each of the ring's 3 pockets, ball end first through the narrow guide, then a spring (#15) on top of its head; the cage floor (step 7) closes the pocket over the spring.
3. **Hub.** Take the stock gripper parts off the wrist-roll horn. Screw the hub (#3) onto the horn with 4x M3 x 6 from below, through the deep wells; this is done on the bench before the servo goes in, because the servo covers the wells.
4. **Servo into the cage.** Seat the gripper servo (#7) in the cage (#12) with the TPU back pad (#6) at the near end. Put the TPU shim (#9) over the far end, then the strap (#8), and screw the strap down with 2x M3 x 8 into the cage-boss inserts. Plug the servo cable in; the hub has a plug well beside it.
5. **Blade carrier.** Screw the carrier (#21) onto the gripper servo horn with 4x M3 x 5.
6. **Cage to hub.** 2x M3 x 40 up through the cage ears into the hub inserts. Do this before the ring goes on, because the ring blocks the way for these two screws.
7. **Ring to cage.** Hold the ring, with its plungers and springs in place, up against the cage floor. Put 3x M3 x 8 in from above, outside the cage walls, into the ring's inserts. Turn the wrist so you can reach each one. Glue the lead-in skirt (#20) on with CA gel. (to confirm: which printed skirt is on the arm.)
8. Put a light coat of PTFE grease on the ramps and V-seats.

## 6. Tool (FR1)

FR1 is panel C of the exploded drawing at the top of this page (parts #23-#38).

1. **Inserts.** 4 inserts (#25) into the neck of the body (#23).
2. **Magnet (#26).** Optional: two N52 magnets, 6 x 3 mm, one in the tool's neck and one in the dock floor, turned so they pull together. They're meant to keep a parked tool from sliding when the arm leaves. They play no part in the lock. Our tested dock has none, and we haven't tested the pair. Let the two magnets snap together and mark the two faces that touch. Both marked faces have to point out of their pockets. Press the first magnet into the pocket in the neck underside, in through its open side, and add a drop of CA gel. Press the second one into the round pocket in the floor of the dock's tool slot, and glue it the same way.
3. **Shaft and jaws.** Put the shaft (#31) into the neck from the top, then both jaws (#34) onto their racks, fully open (the second jaw is the first one turned 180°).
4. **Pinion.** Put the pinion (#33) onto the shaft, in its pocket, then the shaft screw from below: M3 x 8 with a washer (#32). Hold the pinion while you tighten it, snug.
5. **Cover.** Move the jaws in until the shoes are 8 to 12 mm apart, then put the cover (#24) on with 4x M3 x 8 (#38; they self-tap).
6. **Rotor and coupling plate.** Put the rotor (#30) on top of the shaft, then the coupling plate (#27) onto the neck with 4x M3 x 10 countersunk (#29). Don't clamp the rotor, it floats on purpose (about 1 mm). The plate fits four ways, but only one is right. Hold the tool with the plate on top and the round pocket in the neck facing you. One dowel hole has to sit just left of the pocket's middle, about 3.6 mm. If it sits to the right, or clearly further to the left, the plate is turned wrong. Check this before you glue the dowels in. Turn the rotor by hand from stop to stop. It has to move freely.
7. **Steel pins.** CA the 3 steel dowels (#28) into the plate (#27). Only now, because one screw sits under a pin.
8. **Fin rays.** Open the jaws. Push each fin ray's (#35) root block up into its jaw's shoe, put the M3 x 25 (#36) across the cheeks through the TPU into the nut (#37) in the hex trap, and tighten until snug only.

Each extra tool needs one more coupler: plate, rotor, shaft, 3 dowels, 4 inserts and 4 M3 x 10 countersunk (BOM section B). The magnet is optional.

## 7. Dock

![Dock v5 retrofit](diagrams/dock_v5_retrofit.png)

1. 4 inserts (#41) into the dock frame (#40). Set the dock post's (#39) foot into the frame (it sits on the table, not on the frame) and clamp it with the front and back bars (#42, #43), 2x M3 x 10 countersunk (#44) each.
2. **Place it.** The seated coupling face should be about **264 mm from the arm's pan axis**, facing the arm. No aiming jig is needed: re-teach the P11 paths for wherever you place the dock (section 8). An optional T-gauge template is in BOM section C; the tested build didn't use it.
3. Fix the frame to the table: C-clamp it to the table edge (as used for the Nov 2 run; 1-2 clamps, count to confirm). Optional alternatives: double-sided (VHB or carpet) tape, or 4 wood screws (M4 or No. 6, not M3) through the countersunk corner holes (BOM row `tc-dock-table-fix`).
4. **R1 kit.** Stick the 2 stop pads (#45) to the dock wall with the tape discs (#46), and the 2 cradle columns (#47) to the dock foot with the tape strips (#48).
5. The dock post has a pocket for an optional magnet in the floor; the tested build leaves it empty.

## 8. Run it

Set up and run the cycle code with [swap/RUNNER.md](../swap/RUNNER.md). The P11 paths are taught for one dock pose on one bench, so re-teach them for yours. These scripts in `swap/` set the gripper motor limit (0.132 N.m) themselves: `nudge_web.py` (which `cycle.py` and `programs.py` use), `run_swap.py`, `seat.py`, `tc_teleop.py` and `jog.py` (for moves with `grip`). The other scripts don't set it. If you use one of them, set the limit yourself first. If you use your own LeRobot code, call `tool_session.apply_session_limits(bus, 0.132)` after every connect and every tool swap, before you close the jaws. 0.132 N.m was the lowest setting that closed the jaws on my arm. It can squeeze harder than the fins were designed for, so stop closing and turn the gripper motor off as soon as the jaws stop moving. They stay where they are.

Design notes and the lock numbers: [DESIGN_v4.md](DESIGN_v4.md). Bench procedure: [RUNBOOK.html](RUNBOOK.html).

## 9. Known file notes

- `stl/dock_v5/dock_post_asbuilt.stl` and `stl/master_v4/dock_post_v4.stl` are two different dock posts (open vs. sealed magnet pocket), not the same part.
- Every printed part in BOM sections A and D has a STEP in `step/` next to its STL folder (same frame as the STL, volumes within 0.1 %). `step/tool_fr1/fr1.step` is the whole FR1 tool assembled. The FR1 fin rays are the v3 ladder profile that was printed (6 ribs leaning toward the root, small barbs near the tip); `cad/tools/build_fr1.py` rebuilds them. The two pads have one STEP each (`master_backpad_v4.step`, `master_farpad_v4.step`): PLA or TPU is a slicer choice.
- `stl/dock_v5/head_R2.stl` (R2 head option) is a design only: never printed or fit-tested. Its skin and flanges are now joined to the wall (one solid), but the back skin still overlaps the as-built post's sloped back below the cut line by about 0.1 cm3, so check the fit before printing it.
