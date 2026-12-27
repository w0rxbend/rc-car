# Production design spec

![Car](../img/car_hero.png)

**Status: every part is modelled and checked in CAD. Nothing here has been printed or tested.** Loads, masses and spring
rates are hand or script estimates. Dimensions live in [`cad/rc_cad/params.py`](../../cad/rc_cad/params.py); that file wins if the two disagree.

## 1. Idea

One calm white cabin and a small white nose on a dark chassis. **Orange is only an accent:** springs, the thin wheel rings and
the battery strap. The buggy character comes from big crawler tires, exposed wishbones, open side hoops, visible springs and
open windows, not from decoration. No logos, fake vents or stickers.

![Low front view](../img/car_low.png)

| | |
|---|---|
| Wheelbase / track | 250 / 210 mm |
| Length x width x height | about 360 x 256 x 120 mm |
| Tire | 100 x 44 mm on a 72 mm rim; fallback 88 x 40 mm |
| Clearance at rest | tub 30 mm, skid plates 27.6 mm |
| Mass | target 1.2 kg; **estimate 1.39 kg**, see section 12 |
| Top speed | at most 1.57 m/s (300 rpm, no load) |

## 2. Frames

- **Corner:** X forward, Y outboard, Z up, origin at the wheel centre.
- **Axle:** X forward, Y left, Z up, origin on the centreline at the axle.
- **Car:** X forward, Y left, Z up, origin midway between the axles. Front axle at x = +125.

The **rear axle is the front axle turned 180 degrees about Z**, so both use the same STLs. Left and right share the
upright, hub and shock. The arms come in two mirrored versions, so every wishbone and shock screw head faces rearwards at the front
axle and forwards at the rear axle. The far ear is closed, so no screw tip shows.

## 3. Architecture

1. **Tub**, 159.4 mm long, one piece. No joint at mid-car, where bending is highest.
2. **Two identical axle modules.** Each has two transverse ribs, a rack tunnel and a flange that meets the tub at x = +-80.
3. **Shock deck** on each module: one plate with two open side hoops. It carries the shocks, **closes the upper arm
   pivots** and holds the servo.
4. **Skid plate** under each module: **closes the lower arm pivots**.
5. **Shell**, one piece, not structural, removed without tools.
6. **TPU bumper** at each end, 5 mm ahead of the tires so that it meets a flat wall first, slid on from below without screws, **before** the skid plate, which then holds it.

### Decisions between the proposals

| Question | Choice | Why |
|---|---|---|
| Upright joint | **C-hub with hinge pins** | Each joint turns about one screw. Clearance to the rim is 2.9 mm, against 1.5 mm for the bead. Landing load is direct compression. Its interface is already tested in CAD by `bench_fork`. A bead joint has one part less per corner but relies on an accurate printed sphere |
| Inner pivots | **Captive printed journals** | No screws of their own; the deck and skid close them |
| Tire size | 100 x 44 mm | Asked for: a big crawler look and 10 mm more ground clearance. Costs about 90 g and a fifth of the drive force compared with 80 mm. `RC_TIRE=88x40` builds the smaller fallback |
| Wheelbase | 250 mm | Room for the servo inside the module with a one-piece tub |
| Shock position | Lower arm | More room for a visible spring |
| Shock tower | Two side hoops, no crossbar | The servo lifts straight out |
| Servo saver | TPU spring in the rack | More room than in the horn |
| Shell latch | Tongues in front, fingers at the back | No screws or tools |

## 4. Printed parts

Every part must fit 170 x 170 x 170 mm **including a 5 mm brim**.

| Part | Qty | Material | Print orientation |
|---|---|---|---|
| `upright` | 4 | PETG, charcoal | Inboard end down |
| `bushing` | 4 + spares | PETG | On its face, 0.12 mm layers |
| `motor_cap` | 4 | PETG | Flat |
| `coupler` | 4 + spares | PETG | Shaft axis vertical, 100% infill |
| `drive_plate` | 4 | PETG | Outboard face down; it is also the small centre cap |
| `rim` | 4 | PETG, charcoal | Outboard face down; support under the central housing only |
| `rim_ring` | 4 | PETG, orange | Outer face down |
| `tire` | 4 | TPU, black | Inboard side down, no support, 2 walls, 10% infill |
| `c_hub` | 4 | PETG | On its +X face; small support under the fork ends |
| `lower_arm`, `upper_arm` and their `_mirrored` versions | 2 of each | PETG | Flat |
| `shock_rod` | 4 | PETG | Lying on its flat |
| `shock_tube` | 4 | PETG | Standing, mouth down |
| `shock_spring` | 4 | TPU, orange | Flat, 100% infill, walls only |
| `tie_rod` | 4 | PETG | Flat |
| `rack`, `peg_carrier`, `horn_adapter` | 1 each | PETG | Flat |
| `saver_spring` | 1 | TPU | Flat, 100% infill |
| `toe_bar`, `toe_lock` | 1 each | PETG | Flat; they replace rack and servo at the rear |
| `axle_module` | 2 | PETG | Skid side down |
| `shock_deck` | 2 | PETG | Deck down; supports under the shock lugs and hoop feet |
| `skid_plate` | 2 | PETG | Outer face down |
| `servo_lid` | 1 | PETG, white | On its 45 degree front face, no support. The nose of the car |
| `toe_lid` | 1 | PETG | Top face down; rear only |
| `tub` | 1 | PETG | Floor down |
| `shell` | 1 | PETG, white | Standing on its tail, 160 mm tall; wide brim, support under the two fingers. A 3.4 mm bead round the tail and the tail slats give about 780 mm^2 of first layer |
| `battery_strap` | 1 | TPU, orange | On its edge |
| `signal_sled`, `power_sled` | 1 each | PETG | Standing on one end |
| `bumper` | 2 | TPU, black | Upside down |

PLA is acceptable for the shell and rims but may soften in a hot car. Do not use metal- or carbon-filled filament near the antenna.

## 5. Joints and fasteners

**M3 button head and one 2.0 mm hex key.** The only exception is 2x M2x8 per motor cap: M3 there would leave about
1.1 mm of wall on each side of the thread. The servo horn also keeps its own screw.

| Joint | How it works | Screws per car |
|---|---|---|
| Motor cap | Clamps the bushing; does not press on the motor | 8x M2x8 |
| Drive plate to rim | Three recessed screws in line with the spokes | 12x M3x12 |
| Kingpins | Static in the upright; the hub turns on them | 8x M3x12 |
| Wishbone to hub | One pin through both arm ears, threaded into the far ear | 8x M3x30 |
| Shock eyes | Double shear between two lugs | 8x M3x20 |
| Tie-rod ends | Threaded in the upright and rack; the rod end turns | 8x M3x12 |
| Shock deck to module | Also closes the upper pivots | 8x M3x12 |
| Skid to module | Also closes the lower pivots | 4x M3x12 |
| Servo lid | Clamps the ears, so ear hole spacing does not matter | 4x M3x12 |
| Tub to module | Two dovetails carry load; one screw from below stops them sliding back | 2x M3x12 |
| Shock rod to tube, rim ring, bumper, sleds, strap, shell | Bayonet, snap, slide or hook | 0 |
| **Total** | 46x M3x12, 8x M3x20, 8x M3x30, 8x M2x8 | **70** |

- **Two service openings.** A 3.6 mm hole through rim and tire, in a gap of the tread, reaches either kingpin. A slot in the
  upper arm reaches the inner tie-rod screws. Both take the key, not the screw head: they are for tightening only.
- **Tire:** hollow, 1.2 mm carcass with ribs under the tread. Twelve lug pairs, 6 mm deep, staggered left to right. The rim's
  centre groove holds it sideways; six barbed legs of the orange ring lock it to the rim and cover its edge.
- **Every pivot screw is threaded into one part and turns freely in the other.** Tighten until snug, then back off if the joint drags.
- **Tub joint:** the tub drops onto the modules. Weight and landing loads push the module up against a closed groove, not against the screw.
- **Shock bayonet:** pass the rod through the spring, push it into the tube at 90 degrees, close about 3 mm and turn. Once both eyes are bolted it cannot turn back.
- **Motor coupler:** a small hub on the D-shaft drives the plate through two lugs with 0.4 mm float per side. The bushing
  carries the wheel; the shaft carries torque only.

## 6. Suspension

Hardpoints in the axle frame, +Y side, at rest. The wheel centre is at y = 105 and the kingpin at y = 95.

| Point | x | y | z |
|---|---|---|---|
| Lower arm inner / outer | +-21.7 / +-15.25 | 20 / 71 | -16 / -18 |
| Upper arm inner / outer | +-21.7 / +-15.25 | 27 / 71 | +15 / +18 |
| Shock lower / upper | 0 | 56 / 31 | -9 / +58 |
| Tie rod inner / outer | -15.5 / -20 | 28 / 86 | +3 / +5 |

Travel is 14 mm bump and 7 mm droop, calculated with a linkage script:

| Wheel (mm) | Camber | Bump steer | Shock length | Shock mm per wheel mm |
|---|---|---|---|---|
| -7 | +1.0 deg | -0.29 deg | 76.0 | 0.646 |
| 0 | 0 | 0 | 71.5 | 0.644 |
| +5 | -0.8 deg | 0.00 deg | 68.3 | 0.643 |
| +10 | -1.8 deg | -0.15 deg | 65.1 | 0.641 |
| +14 | -2.6 deg | -0.37 deg | 62.5 | 0.637 |

**Clearances** are automated tests on the real solids, every screw and the electronics envelopes:

- **Overlap, whole car:** none above 0.05 mm^3 in 11 poses: rest, +14 and -7 mm, each straight and at full steering both
  ways, plus nose down and tail down. At rack overtravel only the steering stop touches.
- **Smallest gaps** in those poses:

| Pair | Gap |
|---|---|
| Hub / arms to wheel | 2.9 / 4.1 mm |
| Tie rod to spring | 1.55 mm at the steering stop |
| Upper arm to spring | 1.9 mm at full droop |
| Tie rod to upper arm / module | 3.0 / 2.2 mm |
| Shock to upper arm | 4.4 mm |
| Tie rod to wheel | 8.8 mm |
| Turning wheel to body, deck or bumper | 25 mm |

Every swinging pair keeps the 1.5 mm of `GAP_MOVING`. The tests use that number, with two exceptions that are not swinging
pairs: the wheel housing running round the upright, and the lower arm's end face, held 0.3 mm from the ribs.

The spring is modelled closing evenly; TPU bulging sideways is not included, so check these two gaps on the first axle.
The tie-rod eyes tilt up to 19 degrees. The skid is still 13.6 mm above the ground when the springs go solid, so the
shocks meet rigid plastic before the skid touches flat ground.

## 7. TPU shock

![Shock at rest, cut open, and its three parts](../img/shock.png)

**Form:** four stacked ovals in one flat-printed part, so the leaves bend within a layer instead of peeling layers apart. A
PETG rod and tube guide it. Gaps of 2.6, 3.2, 3.9 and 4.5 mm close one after another, so the rate rises near the end.

**Load:** the design value is 0.79 kg sprung, or 1.93 N per corner. The current mass estimate gives about 0.83 kg (most of the bigger
wheels is unsprung), so expect the car to sit about 0.3 mm lower, which is well inside the TPU uncertainty.

- Force at the shock: 1.93 / 0.644 = **3.0 N**
- Spring rate with E = 25 MPa and `SPRING_T` = 2.1: **0.68 N/mm**
- Wheel rate: 0.68 x 0.644^2 = **0.28 N/mm**, about 6 Hz ride frequency
- Closing at rest: 4.4 mm calculated, 4.5 mm needed for the intended ride height
- Total closing 14.2 mm. Force just before the spring goes solid: 11 N. Peak strain: about 18%

**The TPU modulus is the largest unknown.** Published values for 95A filaments differ by several times. Rate follows about
E x t^3, so there is **one tuning parameter, `SPRING_T`**:

| Real E (MPa) | 300 g closes the 2.1 mm coupon by | Use `SPRING_T` |
|---|---|---|
| 10 | about 11 mm | 2.8 |
| 25 | about 4.4 mm | 2.1 |
| 67 | about 1.6 mm | 1.55 |

In between: `new t = 2.1 x (closing / 4.4)^(1/3)`. The tube length follows from `SPRING_T`, so reprint it too.

### What it can absorb

- One spring stores about 68 mJ. That is a flat drop of only **about 15 mm** before all four are solid.
- After that the ovals act as a TPU block. It starts at the narrow nodes and spreads, so it stiffens progressively, and no
  rigid PETG stop is met for another 2.7 mm of shock travel.
- Treating block and tire together as about 28 N/mm at the wheel (a **rough guess**), the 160 N design load is reached at
  roughly 0.15 m. Treat that as a survival estimate, not a rating. **This is not a jumping car.**

TPU has little damping, so expect some bounce. It also creeps: ride height may fall by 1-3 mm over weeks. Store the car on
a stand. It gets softer in heat and stiffer in frost.

## 8. Steering

A rack slides across the front module. The SG90 sits above it, shaft down, with its supplied plastic horn captured in a
printed adapter.

| | |
|---|---|
| Rack travel | +-7.8 mm |
| Wheel angles | 25.1 deg inner, 20.6 deg outer |
| True Ackermann | 19.0 deg outer, so this is about 73% |
| Servo travel | asin(7.8 / 12) = 40.5 deg each way |
| Hard stop | Upright against hub at 22 deg outer, about 27.5 deg inner |

**Scrub radius is 11 mm** (10 with the 80 mm tire). Most of the extra width went outboard:
the tire runs from 21 mm inboard to 23 mm outboard of the wheel centre.

**Force:** 3.4 N per wheel x 0.8 friction x 11 mm scrub = 30 Nmm. Doubled for tire twist, over about 18 mm of arm, for two
wheels: **6.7 N at the estimated 1.39 kg**. A nominal 1.5 kg.cm servo gives 12 N at the 12 mm peg. That is
enough only if the rack slides freely.

**Servo saver:** a TPU spring sits between shoulders on the rack and on the peg carrier. It is preloaded by 4.4 mm, so it holds
up to about **10.3 N**, then gives 5 mm and reaches about **22 N**. That is 1.5 times the steering load and still below the servo's
12 N. **The margin is thin:** TPU relaxes under constant preload, and after losing a third it would hold only 6.9 N, about the
steering load at standstill. Steering while rolling needs less. A small finite-element model
([`springs.py`](../../cad/rc_cad/springs.py), plane stress, E = 25 MPa) gives these numbers. A kerb hit can push harder (about
110 N). The spring then goes solid and the servo is back-driven until the hub stop takes the load. The saver protects against knocks,
not every crash.

`SAVER_T` tunes it. Stand `coupon_saver` on end and press it with 1 kg:

| Real E (MPa) | 1 kg closes the 2.4 mm coupon by | Use `SAVER_T` |
|---|---|---|
| 15 | about 3.4 mm | 2.9 |
| 25 | about 2.0 mm | 2.4 |
| 40 | about 1.3 mm | 2.0 |
| 67 | about 0.8 mm | 1.6 |

The rack pocket follows `SAVER_T` and has room for 1.6 to 2.9 mm. Below about 15 MPa use a stiffer TPU. Reprint rack and carrier with the spring.

**Servo height:** SG90 clones are 29 to 31 mm tall overall, and a shorter one lifts the horn. The peg carrier is therefore 4.3 mm
deep: the horn peg stays in by 4.2 mm at 31 mm and **2.2 mm at 29 mm**, with no shims. Still measure the overall height and the horn before printing.

**Servo service:** remove two lid screws and lift the servo straight up. The arms, hubs and shocks stay in place. The pocket has
0.3 mm clearance per side so an MG90S should also fit.

**Rear:** a solid toe bar and lock use the same tunnel and pocket.

## 9. Strength checks

Assumed PETG strength: 45 MPa within layers, 25 MPa across layers. Design load is 160 N at one wheel (about **12 times the weight of the whole car**).

| Part | Estimate |
|---|---|
| Shock force | 160 / 0.644 = 248 N |
| Lower arm at the shock | 160 x 15 / 180 mm^3 = 13 MPa |
| Shock hoop, across layers | bending 12.8 + tension 1.5 = 14 MPa; the slimmer hoop costs 2 MPa |
| Rim barrel, 1.2 mm between beads | about 21 MPa, 34 MPa at the edge of the load patch: one-off finite-element check (0.6 mm grid), load spread over 24 mm of tread |
| Rim spokes, partly across layers | about 11 MPa, peaks 17 MPa, same check. Window corners are 3.5 mm. A finer grid may show higher peaks; inspect them after hard landings |
| Tub, all four wheels at the design load | about 10 MPa in bending |
| Horn peg, shortest servo, 12 N | about 7 MPa, across layers |
| Shock deck screws | 2 x 233 N / 4 = 116 N each |
| Skid screws | 73 N each |
| H-shaped skid at the design load | 20-30 MPa |
| Hub post, 30 N at the contact patch | 1500 / 150 mm^3 = 10 MPa |
| Coupler at an assumed 1 kg.cm stall | 31 MPa on the D-flat: the weakest drive part, cheap to replace |

A hard side hit should break an arm or hub, which are cheap, before the module or tub.

## 10. Layout and power

- **Battery** centred on the tub floor: cells low, lifted straight out. The TPU strap crosses all four cells. Low ribs end the bay 45 mm
  from the middle, so **4 mm stay free for tabs and wires at both ends of an 82 mm holder**, 5 mm at 80 mm. Small stops between the
  cells locate the holder. The interference tests include this wire space.
- **Front bay, signal:** ESP32-S3 across the car, both DRV8833 below. A slot in the right side of the tub reaches the USB ports.
- **Rear bay, power:** BMS, fuse, switch, two bucks, capacitor. The antenna stays far from the bucks and motors.
- **Air:** in through the windows, out through the open tail, at least 400 mm^2.
- **The pack must never connect directly to DRV8833 VM**: 16.8 V full against a 10.8 V limit. The pin map in
  [`docs/plan.md`](../plan.md) is unchanged; the servo is on GPIO 11.

## 11. Surfaces and colour

Three named radii in `params.py`: 8 mm for large forms, 3 mm for small ones, 0.8 mm for edge breaks. The few exceptions, forced by thin
walls or fits, are listed there. One constant 2.0 mm shadow gap between shell and chassis. Every opening in the tub has the same
3 mm corners and 45 degree edge on one common centre line. The white nose repeats the 45 degree windscreen plane of the cabin.

Screws are black, recessed and in symmetric pairs, with none on the shell. The nose hides two deck screws. Three screws stay visible
in each wheel and two beside the servo, because they are needed for service. Front and rear differ only by the nose and the rear cover.

| Colour | Parts |
|---|---|
| Warm white, matte | Shell, nose |
| Charcoal | Tub, modules, decks, arms, hubs, uprights, rims |
| Orange | Springs, rim rings, battery strap |
| Black TPU | Tires, bumpers |

## 12. Mass estimate

From the CAD volumes, with 1.2 mm skin (3 walls), 15% infill and solid springs, rods, bushings and couplers. Tires, shell,
bumpers, lids and sleds are counted with 2 walls and 10% infill. A slicer will be more accurate.
`uv run python -m rc_cad.export --files` prints the figure for every part.

| Group | 80 mm tires, g | Now, 100 mm tires, g |
|---|---|---|
| Wheels: tires 182, rims 120, drive plates, rings and couplers 37 | 257 | 339 |
| Uprights, bushings, motor caps, hubs, arms, tie rods | 160 | 160 |
| Shocks | 54 | 54 |
| Modules 105, decks 64, skids, nose and rear cover 30 | 195 | 199 |
| Tub 84, shell 43, bumpers 32 | 149 | 160 |
| Steering, rear toe parts, strap, sleds | 46 | 46 |
| **Printed** | **860** | **958** |
| 70 screws | 66 | 66 |
| Cells 195, holder 30, motors 40, servo 9, electronics and wiring 95 (partly guessed) | 369 | 369 |
| **Total** | **about 1295** | **about 1392** |

**The 1.2 kg target is missed by 16%. The big tires, and bumpers long enough to lead them, are the reason for the last 97 g.** The formula counts skin over the whole
surface and overstates walls thinner than two skins; a voxel count of the same parts gives about 1310 g. The table keeps the higher
figure. The 88 x 40 mm tire saves about 60 g. Keep 3 walls on rims, arms, hubs, uprights, modules, decks and tub.

**Can the motors move it?** Stall torque of 40-100 Nmm at a 50 mm radius is 0.8-2.0 N per wheel, 3-8 N in total, against a weight
of 13.7 N. That is **20% less than with 80 mm tires**, for 25% more speed. Continuous force should stay well below stall, perhaps a third:
1.1-2.7 N. Bushing friction takes 0.4-0.9 N, and rolling resistance (assumed coefficient 0.03-0.05; deep lugs may be worse) another
0.4-0.7 N. **With the weakest motors nothing is left**, so the corner drive test in section 14 decides before the large parts are printed.

## 13. Assembly order

[`assembly.py`](../../cad/rc_cad/assembly.py) holds this order as data. A test walks through it and checks the way in for every rigid part, every screw and its
key against everything fitted so far. Parts that stretch or snap (tire, strap, shell, last millimetres of rings and sleds) are not checked there.

**On the bench**

1. **Corner.** Slide the motor into the upright. Push the hub over it from inboard and fit both kingpins. **No wheel yet.**
2. **Wheel.** Stretch the tire over the rim with the key holes and ring slots in line, press in the orange ring until all six legs click, then
   push in the greased bushing from outside.
3. **Shock.** Assemble it as described in section 5.
4. **Rack.** Press the saver spring into the rack, then the peg carrier on top.
5. **Servo.** Set it to centre **before** fitting its horn with the adapter.

**Each axle**

6. **Module.** Slide the rack, or the toe bar at the rear, into the tunnel from the side.
7. **Inner tie-rod screws.** Fit both tie rods now: the deck covers these screws later.
8. **Upper arms and deck.** Drop in the arms, then screw on the deck.
9. **Bumper.** Slide it on from below.
10. **Lower arms and skid.** The skid closes the lower pivots and holds the bumper.
11. **Shocks.** Pass each one down through the upper arm, leaning outwards, and fit its two screws.
12. **Hubs.** Fit the two wishbone pins, then the outer tie-rod screw.
13. **Wheels.** Rim with bushing, motor cap, coupler, drive plate. **Check that each wheel spins freely.**
14. **Servo and lid.** The white nose is the lid. At the rear the toe lock and the flat cover take their places.

**The car**

15. **Bays.** Fit the electronics to the two sleds.
16. **Tub.** Lower it onto both modules and lock each with one screw from below.
17. **Sleds.** Click them in, connect the wires and push in the switch from outside.
18. **Battery.** Check every cell connection with a meter, then fit holder and strap.
19. **Shell.** Front tongues first, then press down the back.

**Service**

| To reach | Remove first |
|---|---|
| Kingpins, to tighten | Nothing: turn the wheel until its key hole is over the screw |
| Inner tie-rod screws, to tighten | Nothing at the front: steer by about 5 mm of rack travel. At the rear lift out the toe lock and slide the bar |
| Kingpins or outer tie-rod screw, to replace | Wheel |
| Tie rod, to replace | Wheel and deck |
| Bumper | Two skid screws; this also opens the lower arm pivots |

## 14. Test prints first

| Coupon | Shows |
|---|---|
| `coupon_screw` | Best M3 and M2 pilot diameter |
| `coupon_bushing` | Running clearance, three sizes |
| `coupon_pivot` | Arm journal clearance, three sizes, and a turning M3 hole |
| `coupon_spring` | The real shock spring: closing under 300 g |
| `coupon_saver` | The servo saver at double depth: closing under 1 kg |

**Go/no-go: one-corner drive test.** Print one corner and `bench_fork`, use the real motor at 6 V and grease the bushing. Hang the
wheel's 350 g share of the car from the middle of the tire on a smooth cord, and let the wheel run free. Then measure pull with a strap brake:
lay a second cord over the tire, tie one end to a luggage scale and hang a small weight from the other. Add weight until the wheel slows to
about half speed. **Pull = scale reading minus hanging weight, plus the drag of the first cord if you measured it.** Run 60 s each way,
then feel the motor. Do not stall it for more than a second or two.

| Pull | Per car | Decision |
|---|---|---|
| 100 g or more | 3.9 N, about a quarter of the weight as slope | **Go** |
| 50-100 g | 2-3.9 N, floor and gentle slopes | Go, but only if the motor stays cool to the touch |
| under 50 g | less than 2 N | **No-go:** fit the 6704 bearing or another motor, and test again |

The limits are estimates of force at the tread. At 50 mm radius 100 g needs 49 Nmm, a quarter more torque than with the 80 mm tire. If the
result is between the lines, **the 88 x 40 mm tire is the cheap fix**: it fits the same rim. Print it with `RC_TIRE=88x40` (see the CAD
README). It lowers the car by 6 mm.

**Print the modules, decks, tub and shell only after this test.** Then build one axle, and only then the tub and shell.

## 15. Risks and open points

1. **Bushing friction.** 3.4 N x friction 0.1-0.25 x 13.4 mm radius = 5-11 Nmm per wheel. N20 stall torque is only about 40-100
   Nmm, so a dry bushing can waste much of the useful torque. Grease it. The 6704 ball bearing remains a drop-in option, but is not part of the all-printed design.
2. **TPU stiffness and creep** decide ride height and saver threshold. The hollow tire is also untested: too soft and it squirms or
   rolls hard, too stiff and it only grips with a few lugs. `TIRE_WALL` and the infill tune it. Print one before four.
3. **Slack:** many joints of 0.1-0.2 mm add up at the wheel. Print one corner first.
4. **Unmeasured parts:** SG90, battery holder, ESP32 and electronics boards.
5. **Holder wiring is unverified.** Check every cell connection with a meter before connecting the BMS.
6. **The tall shell print may wobble.** Fallback: split at x = 0 with a deliberate groove.
7. **Mass** will probably be 1.3-1.4 kg, over the 1.2 kg target (section 12).
8. **Tight electronics bays:** the ESP32 has 0.2-0.5 mm of length to spare and the bucks have none beyond the nominal size. Measure before printing the sleds.
   Also measure where the holder's tabs are: more than 4 mm of tab needs a new `BATTERY_WIRE`.
9. **Snap fits** (shell fingers, rim rings, sleds, strap) are only hand-calculated.
10. **Tie-rod screws have no depth stop.** Tighten until snug, then back off until the rod swings freely.
11. **Steering margin** is thin with the big tires (section 8). If the saver gives way at standstill, print a thicker `SAVER_T`.
