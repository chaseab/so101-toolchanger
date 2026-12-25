# Bill of materials

**One tool changer = 18 printed parts (21 pieces, about 633 g of filament: 632 g PLA + 1.2 g TPU) plus the hardware below.** That is the arm-side master + one tool coupler + one dock (v5, with the R1 retrofit kit). Older versions, alternates, test coupons, the optional R2 head and T-gauge, the FR1 tool (section D) and the future tools are not counted.

How to read it: "Exact (what we used)" is the listing we actually bought (Amazon /dp link). Where we do not have the exact listing it says "none found" and only the Generic search link is given. Links go through a Logic Frame Co redirect (affiliate links may be used). Price is the pack price from our order line, or `~` if unknown. Printed-part grams are approximate (CAD volume x solid PLA density). The same data is in `BOM.csv` (with `exact_url`, `generic_url`, `search_q`).

The SO-101 arm itself is TheRobotStudio's design: https://github.com/TheRobotStudio/SO-ARM100. No bearings are used. The tool body (the part with the neck that holds four inserts and has a pocket for the optional magnet) is whatever tool you build; the built example is the FR1 gripper in `stl/tool_fr1/` (section D); the earlier GT1 gripper is in `stl/tool_gt1/`. The coupler parts in section A are the same on every tool; the STL links point at the FR1 copies.

## A. One tool changer (master + 1 coupler + 1 dock)

### Bought parts (quantities for one build)

| part_id | part | qty | used for | Exact (what we used) | Generic | spec |
|---|---|---|---|---|---|---|
| tc-so101-arm | SO-101 arm (follower), TheRobotStudio design | 1 | the arm the changer mounts on | [upstream repo](https://github.com/TheRobotStudio/SO-ARM100) |  | SO-ARM100 / SO-101 repo: printed parts, STS3215 servos, controller board |
| tc-dowel-3x12 | Steel dowel pin, plain cylindrical 3 mm x 12 mm (pack of 50) | 9 | steel V-seats on the arm-side ring (6) and the pins on the tool coupler plate (3) | [Exact (what we used)](https://logicframeco.com/go/tc-dowel-3x12/github) | [Generic](https://logicframeco.com/go/tc-dowel-3x12-search/github) | 3 mm dia x 12 mm, 304 stainless, unthreaded |
| tc-magnet-n52-6x3 | N52 neodymium disc magnet 6 mm x 3 mm (pack of 50) | 0 (2 optional) | Optional: two N52 magnets, 6 x 3 mm, one in the tool's neck and one in the dock floor, turned so they pull together. They're meant to keep a parked tool from sliding when the arm leaves. They play no part in the lock. Our tested dock has none, and we haven't tested the pair. | [The pack we bought](https://logicframeco.com/go/tc-magnet-n52-6x3/github) | [Generic](https://logicframeco.com/go/tc-magnet-n52-6x3-search/github) | 6 x 3 mm, N52 |
| tc-ball-5-32 | Chrome steel ball 5/32 in (3.97 mm), G25 (pack of 100) | 3 | tips of the three spring plungers on the arm side | [Exact (what we used)](https://logicframeco.com/go/tc-ball-5-32/github) | [Generic](https://logicframeco.com/go/tc-ball-5-32-search/github) | 5/32 in, G25 chrome steel |
| tc-spring-5x0.7x10 | Compression spring 5 mm OD x 0.7 mm wire x 10 mm free (pack of 10) | 3 | push the three plungers (and the tool plate back) in the twist-lock | [Exact (what we used)](https://logicframeco.com/go/tc-spring-5x0.7x10/github) | [Generic](https://logicframeco.com/go/tc-spring-5x0.7x10-search/github) | 5 mm OD, 0.7 mm wire, 10 mm free, 304 stainless; about 10 N at 8.05 mm |
| tc-m3x10-csk | M3 x 10 countersunk (flat head) hex socket screw, 90 deg (pack of 50) | 8 | hold the coupling plate to the tool neck (4) and the clamp bars to the dock frame (4) | [Exact (what we used)](https://logicframeco.com/go/tc-m3x10-csk/github) | [Generic](https://logicframeco.com/go/tc-m3x10-csk-search/github) | M3 x 10, 304 stainless, countersunk |
| tc-m3-heat-insert-4.0x6.7 | M3 brass heat-set insert, about 5.7 mm long, set into a 4.0 mm hole | 15 | threaded holes in the arm-side hub, ring and cage (7), the tool neck (4) and the dock frame (4) | none found | [Generic](https://logicframeco.com/go/tc-m3-heat-insert-4.0x6.7-search/github) | M3 thread, about 5.7 mm long; fits a 4.0 mm hole (outer diameter not measured) |
| tc-m3-button-master | M3 button-head socket screw, 5 to 8 mm (kit) | 13 | hold the arm-side parts together | none found | [Generic](https://logicframeco.com/go/tc-m3-button-master-search/github) | M3 ISO 7380 button head: 4x M3x6 (hub to roll horn), 5x M3x8 (ring to cage, strap), 4x M3x5 (carrier to gripper horn) |
| tc-m3x40-socket | M3 x 40 socket head cap screw | 2 | hold the servo cage up into the hub (2) | none found | [Generic](https://logicframeco.com/go/tc-m3x40-socket-search/github) | M3 x 40 hex socket |
| tc-vhb-tape-disc | Double-sided tape disc D10 x 0.4 mm | 2 | stick the dock stop pads to the dock wall | none found | [Generic](https://logicframeco.com/go/tc-vhb-tape-disc-search/github) | 10 mm dia x 0.4 mm, cut from 1 in tape |
| tc-vhb-tape-strip | Double-sided tape strip 23.6 x 14.8 x 0.4 mm | 2 | stick the dock cradle columns to the dock foot | none found | [Generic](https://logicframeco.com/go/tc-vhb-tape-strip-search/github) | 23.6 x 14.8 x 0.4 mm, cut from 1 in tape |
| tc-dock-table-fix | Dock frame to table: 1-2 C-clamps to the table edge (as used); optional alternatives: double-sided tape or 4 wood screws M4 or No. 6 (not M3) | 1 | fix the dock table frame to the table (C-clamped for the Nov 2 run; clamp count to confirm) | generic | [Generic](https://www.amazon.com/s?k=VHB+double+sided+mounting+tape) | 1-2 C-clamps on the table edge (as used); optional: tape under the frame, or 4x M4 or No. 6 countersunk wood screws through the corner holes (not M3) |
| tc-ptfe-grease | PTFE grease, 0.75 oz tube | 1 | light coat on the locking surfaces | none found | [Generic](https://logicframeco.com/go/tc-ptfe-grease-search/github) | all-purpose PTFE grease |
| tc-ca-glue | Cyanoacrylate gel glue | 1 | the plunger balls, the tool plate dowels, and the ring dowels if you printed without the pause | none found | [Generic](https://logicframeco.com/go/tc-ca-glue-search/github) | clear CA gel |
| tc-pla-black | PLA filament 1.75 mm, black (2 x 1 kg) | 1 | most arm-side and dock parts | [Exact (what we used)](https://logicframeco.com/go/tc-pla-black/github) | [Generic](https://logicframeco.com/go/tc-pla-black-search/github) | 1.75 mm PLA |
| tc-pla-white | PLA filament 1.75 mm, white | 1 | the FR1 gripper (body, cover, jaws), the coupling ring and the dock retrofit kit prints | none found | [Generic](https://logicframeco.com/go/tc-pla-white-search/github) | 1.75 mm PLA |
| tc-tpu-95a | TPU 95A filament 1.75 mm | 1 | the FR1 fin ray fingers and the two small pads on the arm-side servo cage | none found | [Generic](https://logicframeco.com/go/tc-tpu-95a-search/github) | 1.75 mm TPU 95A |

### Printed parts

| part_id | part | qty | grams each | filament | used for | STL |
|---|---|---|---|---|---|---|
| **Master (arm side)** | 8 distinct, 10 pieces, ~98.7 g | | | | | |
| tc-master-master-hub-v4 | Hub | 1 | 11.6 | PLA | arm side: bolts to the wrist-roll horn | [stl/master_v4/master_hub_v4.stl](../stl/master_v4/master_hub_v4.stl) |
| tc-master-master-cage-v4 | Servo cage | 1 | 35.6 | PLA | arm side: holds the gripper servo | [stl/master_v4/master_cage_v4.stl](../stl/master_v4/master_cage_v4.stl) |
| tc-master-master-strap-v4 | Hold-down strap | 1 | 2.4 | PLA | arm side: holds the servo in the cage | [stl/master_v4/master_strap_v4.stl](../stl/master_v4/master_strap_v4.stl) |
| tc-master-master-carrier-v4 | Blade carrier | 1 | 1.8 | PLA | arm side: the blade that turns the tool rotor | [stl/master_v4/master_carrier_v4.stl](../stl/master_v4/master_carrier_v4.stl) |
| tc-master-master-ring-v4q | Coupling ring | 1 | 45.5 | PLA | arm side: the three V-seats and windows of the twist-lock | [stl/master_v4/master_ring_v4q.stl](../stl/master_v4/master_ring_v4q.stl) |
| tc-master-master-backpad-tpu-v4 | Back pad | 1 | 1.0 | TPU | arm side: stops the servo lifting | [stl/master_v4/master_backpad_TPU_v4.stl](../stl/master_v4/master_backpad_TPU_v4.stl) |
| tc-master-master-farpad-tpu-v4 | Far pad shim | 1 | 0.2 | TPU | arm side: shim under the strap | [stl/master_v4/master_farpad_TPU_v4.stl](../stl/master_v4/master_farpad_TPU_v4.stl) |
| tc-master-master-plunger0-v4b | Ball plunger (3 identical; the other two STLs are the same part at the other seats) | 3 | 0.2 | PLA | arm side: carries the steel ball and spring | [stl/master_v4/master_plunger0_v4b.stl](../stl/master_v4/master_plunger0_v4b.stl) |
| **Tool coupler** (same on every tool; one set comes with the tool you build, FR1 in section D) | 3 distinct, 3 pieces, ~30.6 g | | | | | |
| tc-coupler-plate | Coupling plate | 1 | 25.3 | PLA | tool coupler, same on every tool: the plate with the three pins that locks into the ring | [stl/tool_fr1/plate.stl](../stl/tool_fr1/plate.stl) |
| tc-coupler-rotor | Floating rotor | 1 | 3.8 | PLA | tool coupler, same on every tool: the arm blade drives this | [stl/tool_fr1/rotor.stl](../stl/tool_fr1/rotor.stl) |
| tc-coupler-shaft | Drive shaft | 1 | 1.5 | PLA | tool coupler, same on every tool: carries the rotor turn into the tool | [stl/tool_fr1/shaft.stl](../stl/tool_fr1/shaft.stl) |
| **Dock** | 4 distinct, 4 pieces, ~455.8 g | | | | | |
| tc-dock-dock-post-asbuilt | Dock post (as built; master_v4/dock_post_v4 is a different post with a sealed magnet pocket) | 1 | 326.3 | PLA | dock: the slotted wall that parks the tool | [stl/dock_v5/dock_post_asbuilt.stl](../stl/dock_v5/dock_post_asbuilt.stl) |
| tc-dock-db-frame | Dock table frame | 1 | 86.9 | PLA | dock: base that clamps to the table | [stl/master_v4/db_frame.stl](../stl/master_v4/db_frame.stl) |
| tc-dock-db-bar-front | Front clamp bar | 1 | 25.1 | PLA | dock: clamps the post, arm side | [stl/master_v4/db_bar_front.stl](../stl/master_v4/db_bar_front.stl) |
| tc-dock-db-bar-back | Back clamp bar | 1 | 17.5 | PLA | dock: clamps the post, back side | [stl/master_v4/db_bar_back.stl](../stl/master_v4/db_bar_back.stl) |
| **Dock R1 kit** | 3 distinct, 4 pieces, ~47.8 g | | | | | |
| tc-dock-v5-cradle-col-l | R1 cradle column, left | 1 | 23.7 | PLA | dock R1 kit: guides the tool body into the dock | [stl/dock_v5/cradle_col_L.stl](../stl/dock_v5/cradle_col_L.stl) |
| tc-dock-v5-cradle-col-r | R1 cradle column, right | 1 | 23.7 | PLA | dock R1 kit: guides the tool body into the dock | [stl/dock_v5/cradle_col_R.stl](../stl/dock_v5/cradle_col_R.stl) |
| tc-dock-v5-stop-pad | R1 stop pad, D10 round (2 needed) | 2 | 0.2 | PLA | dock R1 kit: sets the plate gap to the wall | [stl/dock_v5/stop_pad.stl](../stl/dock_v5/stop_pad.stl) |
| **Total** | 18 distinct, 21 pieces, ~633 g | | | | | |

### Tools

- 2 mm hex key or driver (M3 button-head and countersunk screws) and 2.5 mm hex key (the 2 M3 x 40 socket-head screws).
- Soldering iron to set the 15 heat-set inserts.
- A printer that prints PLA and TPU (ours: a Bambu Lab P1S). The TPU parts are the two small cage pads here and the FR1 fin rays in section D.
- Tape measure (the dock sits 264 mm from the pan axis) and scissors or a knife to cut the tape discs and strips.

## B. Per extra tool

Each added tool needs its own coupler. Each extra tool also wants its own dock: repeat the dock rows of section A.

| part_id | part | qty | used for | Exact (what we used) | Generic | spec |
|---|---|---|---|---|---|---|
| tc-dowel-3x12 | Steel dowel pin, plain cylindrical 3 mm x 12 mm (pack of 50) | 3 | the three pins on the new tool's coupler plate | [Exact (what we used)](https://logicframeco.com/go/tc-dowel-3x12/github) | [Generic](https://logicframeco.com/go/tc-dowel-3x12-search/github) | 3 mm dia x 12 mm, 304 stainless, unthreaded |
| tc-magnet-n52-6x3 | N52 neodymium disc magnet 6 mm x 3 mm (pack of 50) | 0 (1 optional) | optional: one in the new tool's neck, see section A | [The pack we bought](https://logicframeco.com/go/tc-magnet-n52-6x3/github) | [Generic](https://logicframeco.com/go/tc-magnet-n52-6x3-search/github) | 6 x 3 mm, N52 |
| tc-m3x10-csk | M3 x 10 countersunk (flat head) hex socket screw, 90 deg (pack of 50) | 4 | hold the coupling plate to the new tool's neck | [Exact (what we used)](https://logicframeco.com/go/tc-m3x10-csk/github) | [Generic](https://logicframeco.com/go/tc-m3x10-csk-search/github) | M3 x 10, 304 stainless, countersunk |
| tc-m3-heat-insert-4.0x6.7 | M3 brass heat-set insert, about 5.7 mm long, set into a 4.0 mm hole | 4 | threaded holes in the new tool's neck | none found | [Generic](https://logicframeco.com/go/tc-m3-heat-insert-4.0x6.7-search/github) | M3 thread, about 5.7 mm long; fits a 4.0 mm hole (outer diameter not measured) |
| tc-coupler-plate | Coupling plate (printed, 25.3 g PLA) | 1 | tool coupler, same on every tool: the plate with the three pins that locks into the ring | [stl/tool_fr1/plate.stl](../stl/tool_fr1/plate.stl) | | |
| tc-coupler-rotor | Floating rotor (printed, 3.8 g PLA) | 1 | tool coupler, same on every tool: the arm blade drives this | [stl/tool_fr1/rotor.stl](../stl/tool_fr1/rotor.stl) | | |
| tc-coupler-shaft | Drive shaft (printed, 1.5 g PLA) | 1 | tool coupler, same on every tool: carries the rotor turn into the tool | [stl/tool_fr1/shaft.stl](../stl/tool_fr1/shaft.stl) | | |

## C. Optional and future

| part_id | part | qty | used for | Exact (what we used) | Generic | spec |
|---|---|---|---|---|---|---|
| tc-heat-insert-m3-5.0x4 | M3 brass heat-set insert, 5.0 OD x 4 L | 4 | attach the optional R2 dock head (4) | none found | [Generic](https://logicframeco.com/go/tc-heat-insert-m3-5.0x4-search/github) | M3 thread, 5.0 OD, 4 long |
| tc-m3x10-button | M3 x 10 button-head socket screw | 4 | attach the optional R2 dock head (4) | none found | [Generic](https://logicframeco.com/go/tc-m3x10-button-search/github) | M3 x 10 ISO 7380 |
| tc-dock-v5-t-gauge | Optional T-gauge (alignment template; not used in the tested build) (printed, 19.6 g PLA) | 1 | optional: a flat template that sits in the frame's front V-notch; the tested dock was placed and its paths taught without it | [stl/dock_v5/t_gauge.stl](../stl/dock_v5/t_gauge.stl) | | |
| tc-dock-v5-head-r2 | Optional R2 dock head (design only: not printed or fit-tested; needs one jigsaw cut) (printed, 80.1 g PLA) | 1 | optional dock head that replaces the old wall top | [stl/dock_v5/head_R2.stl](../stl/dock_v5/head_R2.stl) | | |
| tc-master-master-skirt-v4 | Lead-in skirt (not used in my build) (printed, 13.4 g PLA) | 1 | a collar that glues onto the coupling ring to guide the tool plate in | [stl/master_v4/master_skirt_v4.stl](../stl/master_v4/master_skirt_v4.stl) | | |


## D. FR1 fin-ray gripper tool (built, runs on the changer)

This is the tool that is built and running. Its coupler (plate, rotor, shaft, three dowels, four countersunk screws, four inserts, and the optional neck magnet) is the same on every tool and is counted in section A, not repeated here. The rows below are only what is specific to FR1: body, cover, jaws, pinion, fin rays and their screws. Hardware is from `cad/tools/build_fr1.py`. Grams are CAD volume x solid density (PLA 1.24, TPU 1.21 g/cm3), not weighed. Prices are the pack prices listed above, `~` where unknown.

### Hardware

| part_id | part | qty | used for | spec |
|---|---|---|---|---|
| fr1-m3x8-button-washer | M3 x 8 button-head socket screw + M3 washer | 1 | the shaft screw (M3 x 8 + washer) | M3 x 8 ISO 7380 + M3 washer |
| fr1-m3x8-cover | M3 x 8 button-head socket screw (self-taps) | 4 | hold the bottom cover to the body | M3 x 8 ISO 7380 |
| fr1-m3x25-button | M3 x 25 button-head socket screw | 2 | clamps each fin ray's root in its jaw shoe (through the TPU, into the M3 nut), snug only | M3 x 25 ISO 7380 |
| fr1-m3-nut | M3 nut | 2 | nut in the hex trap of each jaw shoe | M3 hex nut |

### Printed parts

| part_id | part | qty | grams each | filament | used for | STL |
|---|---|---|---|---|---|---|
| tc-fr1-body | Tool body (neck, slide, pinion pocket) | 1 | 49.2 | PLA | tool body: holds the four inserts and the gripper mechanism, with a pocket for the optional magnet | [stl/tool_fr1/body.stl](../stl/tool_fr1/body.stl) |
| tc-fr1-cover | Bottom cover | 1 | 9.8 | PLA | tool: closes the underside of the body | [stl/tool_fr1/cover.stl](../stl/tool_fr1/cover.stl) |
| tc-fr1-jaw1 | Jaw | 2 | 15.4 | PLA | tool: one STL, the second jaw is the same part rotated 180 deg | [stl/tool_fr1/jaw1.stl](../stl/tool_fr1/jaw1.stl) |
| tc-fr1-pinion | Pinion | 1 | 2.0 | PLA | tool: drives the two jaws | [stl/tool_fr1/pinion.stl](../stl/tool_fr1/pinion.stl) |
| tc-fr1-finray1 | TPU fin ray | 2 | 10.2 | TPU | tool: soft fin-ray finger on each jaw; one STL, the second is the same part rotated 180 deg | [stl/tool_fr1/finray1.stl](../stl/tool_fr1/finray1.stl) |
| **Total** | 5 distinct, 7 pieces, ~112 g | | | | | |

The other tool designs (JG2, HI5F, STAMP2) are concept designs and are not part of the changer BOM. The GT1 gripper is an earlier tool and is not listed. See [docs/future_tools](future_tools/README.md) and the `stl/heads_*` and `stl/tool_*` folders.
