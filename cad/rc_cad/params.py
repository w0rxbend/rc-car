"""All dimensions in mm. Values marked MEASURE are nominal, not checked on real parts.

Frames (see docs/design/spec.md):
  Corner frame: X forward, Y outboard, Z up. Origin = wheel centre at static ride.
  Axle frame:   X forward, Y left, Z up. Origin = car centreline at the axle.
                The rear axle is the front axle turned 180 deg about Z.
  Car frame:    X forward, Y left, Z up. Origin midway between the axles.
Hardpoints are for the +Y side at static ride; the -Y side is the mirror image.
"""
import os

# --- N20 gearmotor (published N20 drawing) ---
MOTOR_W = 12.0          # across X
MOTOR_H = 10.0          # across Z
GEARBOX_L = 9.0
CAN_L = 15.0
SHAFT_D = 3.0
SHAFT_FLAT = 2.5        # thickness across the D
SHAFT_L = 10.0
MOTOR_CLEAR = 0.3       # total pocket clearance

# --- 6704-2RS bearing ---
BRG_ID, BRG_OD, BRG_W = 20.0, 27.0, 4.0
BRG_Y0 = 0.0            # inboard face
BRG_Y1 = BRG_Y0 + BRG_W
SEAT_CLEAR = 0.05       # tune to your printer
BUSH_RUN_CLEAR = 0.3    # printed bushing: running clearance on diameter
BUSH_SIDE_CLEAR = 0.15  # printed bushing: gap to the wheel on each face

# --- Upright / motor holder ---
SHOULDER_D = 22.0
TUBE_Y_IN = -23.5       # flush with the steering arm, so both start on the bed
PIVOT_Y = -10.0         # steering axis; for the scrub radius see TIRE_Y
PIVOT_Z = 21.0          # upright half height
PIVOT_PILOT = 2.6       # M3 into plastic
STEER_ARM = (-20.0, -19.0)   # tie-rod hole X, Y
MAX_STEER = 25.0        # inner wheel

# --- Motor cap ---
CAP_T = 1.6
CAP_SCREW_Z = 7.5       # 2x M2

# --- Wheel / drive plate / tire ---
WHEEL_W = 36.0
RIM_OD = 72.0
RIM_ID = 67.0
# Tire size: the only two numbers to change. 88 x 40 is the fallback for weak motors; RC_TIRE=88x40 selects it for one run.
TIRE_OD, TIRE_W = (float(v) for v in os.environ.get("RC_TIRE", "100x44").split("x"))
# Wider than the rim mainly outboard. The middle of the tread is the contact patch: every mm further out is scrub radius.
TIRE_Y = (-WHEEL_W / 2 - (TIRE_W - WHEEL_W) * 3 / 8, WHEEL_W / 2 + (TIRE_W - WHEEL_W) * 5 / 8)
SCRUB = sum(TIRE_Y) / 2 - PIVOT_Y       # 11 mm
TIRE_LUGS = 12          # per side
HOUSING_OD = 39.0
RIM_WALL = 1.2          # barrel between its beads: 3 walls, about 20 MPa at the design load, see spec section 9
TIRE_WALL = 1.2         # TPU carcass between the lugs; ribs every 30 deg and the lug roots stiffen it
HOUSING_Y1 = 7.5        # drive plate seat
LIP_T = 1.5
LIP_ID = 24.6
PLATE_T = 3.5
PLATE_SCREW_R = 16.4    # 3x M3 (see PLATE_SCREW_N)
BOSS_Y1 = 15.5          # closed boss over the floating coupler


# ============================================================================
# Production design. Numbers below belong to one hardpoint set: do not mix.
# ============================================================================

# --- Car layout ---
WHEELBASE = 250.0
TRACK = 210.0
GROUND_Z = -TIRE_OD / 2

# --- Printer ---
MAX_PRINT = 170.0       # every part, brim included
BRIM = 5.0

# --- Fasteners: M3 button head, one 2.0 mm hex key. M2 only in the motor cap ---
M3_PILOT = 2.6          # thread cut in plastic; tune with the coupon
M3_CLEAR = 3.4          # screw passes and is static
M3_PIVOT = 3.2          # printed part turns on the screw
M3_HEAD_D = 5.7
M3_HEAD_H = 1.65
M3_CBORE_D = 6.4
M3_LENGTHS = (12.0, 20.0, 30.0)
M3_MIN_ENGAGE = 5.0

# --- General fits and finish ---
FIT_FIXED = 0.15        # per side, parts that do not move
FIT_SLIDE = 0.25        # per side, sliding parts
GAP_MOVING = 1.5        # minimum between parts that move past each other
# Visible radii: these three and the 9-12 mm roof edge in BODY_STATIONS. Anything else is forced by a thin wall or
# a fit: 2 mm on the hoop edges, lid tabs and lock tongue, 1.9 on the shell buttons, 1.5 on the switch (a bought part).
R_LARGE = 8.0           # hoops, windows, plan corners of the body
R_SMALL = 3.0           # openings, plates, lids, bumper
EDGE = 0.8              # edge break

# --- Corner changes ---
PLATE_SCREW_N = 3       # 3x M3x12 replaces 4x M2.5
RIM_WINDOWS = 6         # radial windows, spokes line up with the screws
CAP_FLOAT = 0.2         # cap recess over the motor face: the bushing takes the clamp
COUPLER_D = 9.0         # floating coupler on the D-shaft
COUPLER_Y = (6.1, 13.8)
COUPLER_LUG_Y = (7.8, 10.3)
COUPLER_LUG_R = 8.3
COUPLER_LUG_W = 5.0
COUPLER_FLOAT = 0.4     # per side, lug in drive plate
KINGPIN_KEY_D = 3.6     # one radial hole through rim and tire: tightens either kingpin with the wheel on
RING_LEGS = 6           # legs of the accent ring: each is a key between rim and tire and stops the tire creeping

# --- C-hub (corner frame) ---
HUB_FORK_Z = (PIVOT_Z + 0.5, PIVOT_Z + 5.5)     # fork arm, mirrored in Z
HUB_FORK_W = 10.0
HUB_POST_X = (5.0, 14.0)
HUB_POST_Y = (-38.0, -28.0)
HUB_BLOCK_HALF_X = 9.0  # hinge block between the wishbone ears
HUB_BLOCK_Y = (-39.0, -29.0)
HUB_BLOCK_Z = (13.5, 26.5)                      # mirrored in Z
HUB_STOP_DEG = 22.0     # outer wheel touches the hub: the hard steering stop

# --- Wishbone hardpoints (axle frame, Y and Z) ---
LOWER_INNER = (20.0, -16.0)
LOWER_OUTER = (71.0, -18.0)
UPPER_INNER = (27.0, 15.0)
UPPER_OUTER = (71.0, 18.0)
TRAVEL_BUMP = 14.0
TRAVEL_DROOP = 7.0
ARM_T = 6.0             # wishbone plate
EAR_X = (9.25, 15.25)   # outer ears each side of the hub block, M3x30 through both
EAR_D = 8.5
UPPER_WINDOW_HALF_X = 14.0      # clear opening for the shock
UPPER_WINDOW_Y = (32.0, 59.0)

# --- Captive inner pivots: journals on the arms, slots in the axle module ---
RIB_X = (22.0, 28.0)    # transverse ribs, mirrored in X
JOURNAL_X = (21.7, 27.7)
JOURNAL_D = 8.0
JOURNAL_FLAT = 7.0      # height over the print flats
JOURNAL_CLEAR = 0.3     # on diameter
ARM_BASE_HALF_X = 21.7  # arm between the ribs: 0.3 side clearance
PIVOT_BAR_R = 4.4       # arm must stay inside this radius near the inner axis

# --- TPU shock (axle frame, X = 0 plane) ---
SHOCK_LOWER = (56.0, -9.0)
SHOCK_UPPER = (31.0, 58.0)
SHOCK_LEN_DROOP = 76.0
SHOCK_LEN_STATIC = 71.5
SHOCK_LEN_BUMP = 62.5
SHOCK_OVERTRAVEL = 2.7  # extra closing allowed once the spring is solid
SHOCK_EYE_W = 6.0       # along X
SHOCK_EYE_D = 9.5
SHOCK_LUG_GAP = 6.4
SHOCK_LUG_T = 5.5       # M3x20 through both lugs
SHOCK_ROD_D = 6.4       # flats at |x| = 3 so it prints lying down
SHOCK_ROD_TIP = 53.0    # from the lower eye
SHOCK_PERCH = 10.0      # lower spring seat, from the lower eye
SHOCK_TUBE_ID = 6.9
SHOCK_TUBE_OD = 13.0
SHOCK_EAR_R = 5.0       # bayonet ears on the rod tip
SHOCK_BORE_END = 5.5    # end of tube bore, from the upper eye
SHOCK_ENVELOPE = (22.4, 20.0)   # X, and across the shock in the YZ plane

# TPU spring: stacked ovals. SPRING_T is the one tuning parameter.
SPRING_T = 2.1
SPRING_B = 20.0         # depth, print height
SPRING_A = 10.0         # leaf half span in X
SPRING_GAPS = (2.6, 3.2, 3.9, 4.5)
SPRING_NODE = 4.0       # fused width where ovals meet
SPRING_HOLE_W = 7.2     # rod passage in X
SPRING_HOLE_H = 13.5    # in depth, including its 45 deg roof
SPRING_PRELOAD = 0.5    # closing at full droop, stops rattle
SPRING_FREE = sum(SPRING_GAPS) + 2 * len(SPRING_GAPS) * SPRING_T
SHOCK_TUBE_MOUTH = SHOCK_PERCH + SPRING_FREE - SPRING_PRELOAD   # at droop, from the lower eye

# --- Steering (axle frame) ---
TIE_INNER = (-15.5, 28.0, 3.0)
TIE_OUTER = (STEER_ARM[0], TRACK / 2 + STEER_ARM[1], 5.0)
TIE_ROD_W = 3.0         # X; keeps GAP_MOVING to the spring even at the steering stop
TIE_ROD_H = 6.0         # Z
TIE_EYE_D = 8.0
TIE_EYE_T = 5.0
RACK_TRAVEL = 7.8       # each way, 25 deg inner / 20.6 deg outer
RACK_OVERTRAVEL = 8.4   # at the hub stop
RACK_X = (-21.5, -3.5)
RACK_Z = (-7.8, 1.5)
RACK_HALF_Y = 21.0      # body; tongues continue to the tie-rod eyes
CARRIER_X = (-21.5, -9.5)
CARRIER_Z = (1.7, 6.0)  # peg carrier slides on the rack; deep, so the horn peg stays in for every SG90 height
RACK_WINDOW_X = (RACK_X[0] - FIT_SLIDE, RACK_X[1] + FIT_SLIDE)
RACK_WINDOW_Z = (RACK_Z[0] - FIT_SLIDE, CARRIER_Z[1] + FIT_SLIDE)
CORE_WALL_Y = (11.0, 15.0)      # module side walls that guide the rack, mirrored in Y

# TPU servo saver in the rack. SAVER_T is its tuning parameter.
SAVER_T = 2.4
SAVER_A = 6.5
SAVER_H = 6.6
SAVER_GAPS = (3.12, 3.12, 3.12)
SAVER_PRELOAD = 4.36   # softer and longer than it needs to be: a high threshold without a high solid force
SAVER_FREE = sum(SAVER_GAPS) + 2 * len(SAVER_GAPS) * SAVER_T
SAVER_LEN = SAVER_FREE - SAVER_PRELOAD
SAVER_TRAVEL = sum(SAVER_GAPS) - SAVER_PRELOAD

# --- SG90 servo, output shaft down, lifts straight up (MEASURE, clones vary) ---
SERVO_AXIS = (-5.0, 0.0)
SERVO_BODY = (23.0, 12.2, 22.7)         # length, width, case height
SERVO_CLEAR = 0.3                       # per side; also takes an MG90S
SERVO_AXIS_INSET = 6.0                  # output axis to the near end of the case
SERVO_EAR_SPAN = 32.5
SERVO_EAR_T = 2.5
SERVO_EAR_DROP = 4.3                    # case face to the ear, along the output
SERVO_SPLINE_L = 8.3                    # case face to the spline tip, tallest clone (31 mm overall)
SERVO_HEIGHTS = (29.0, 30.0, 31.0)      # overall, clones vary; a shorter one lifts the horn and its peg
HORN_PEG_MIN = 2.0                      # least engagement of the peg in its carrier
SERVO_CASE_Z = 18.0                     # case face with the output, facing down
SERVO_BODY_X = (SERVO_AXIS[0] - SERVO_AXIS_INSET,
                SERVO_AXIS[0] - SERVO_AXIS_INSET + SERVO_BODY[0])
SERVO_EAR_Z = SERVO_CASE_Z + SERVO_EAR_DROP     # ears rest on this level
HORN_R = 12.0
HORN_PEG_D = 4.0
HORN_ADAPTER_Z = (6.6, 11.8)            # for the tallest servo; up to 2 mm higher for a short one
HORN_ARM_W = 7.6
HORN_SLOT_W = 8.4                       # slot in the deck that lets the arm lift out
HORN_HUB_D = 11.5

# --- Axle module and shock deck (axle frame) ---
MODULE_BACK_X = -45.0   # face against the tub
MODULE_BOTTOM_Z = -20.0
MODULE_TOP_Z = 19.6     # deck underside between the ribs; ribs and core end at z = 17, see chassis.DECK_Z0
RIB_HALF_Y = 34.5
SKID_T = 2.4
DECK_T = 4.0            # above MODULE_TOP_Z; the deck closes the upper pivots
DECK_EDGE_Y = 29.0      # between the ribs: clears the upper arm in bump
HOOP_TOP_Z = 64.0

# --- Tub (car frame) ---
TUB_HALF_X = 79.7       # 0.3 to the modules at x = +-80
TUB_BOTTOM_Z = -20.0
TUB_TOP_Z = 18.0
TUB_WALL = 2.0          # solid; about 10 MPa in bending when all four wheels take the design load
TUB_FLOOR = 1.6
JOINT_Y = 22.0          # tub-module dovetails, mirrored in Y
DOVETAIL_NECK = 8.0
DOVETAIL_DEPTH = 5.0
DOVETAIL_TOP_Z = 12.0

# --- Shell (car frame) ---
SHADOW_GAP = 2.0
SHELL_BASE_Z = TUB_TOP_Z + SHADOW_GAP
SHELL_WALL = 1.6
SHELL_TAIL_T = 3.4      # bead round the tail opening: the first layer of a 160 mm tall print
# x, half width at base (also the tub plan), half width at roof, roof z, roof edge radius
BODY_STATIONS = ((-80.0, 36.0, 26.0, 50.0, 10.0),
                 (-42.0, 44.0, 31.0, 65.5, 12.0),
                 (0.0, 44.0, 30.0, 70.0, 12.0),
                 (42.0, 44.0, 27.0, 58.5, 12.0),
                 (80.0, 36.0, 24.0, 38.0, 9.0))
WINDOW_XZ = ((-46.0, 28.0), (40.0, 28.0), (13.0, 55.0), (-34.0, 55.0))   # front edge 45 deg, like the nose
WINDOW_R = R_LARGE
FACE_ARC_X = 46.0               # crest of the arc that shapes the module face, axle frame
BUMPER_X = (28.3, 55.0)         # axle frame; must lead the 50 mm tire radius

# --- Battery and electronics (MEASURE all) ---
BATTERY = (80.0, 78.0, 21.0)    # 4x18650 holder, allow +-2
BATTERY_CLEAR = 1.0             # per side: takes a holder 2 mm larger
BATTERY_WIRE = 4.0              # free at each end for tabs and wires, even with the longest holder
BATTERY_CELL_Y = (-29.25, -9.75, 9.75, 29.25)   # cell axes; the holder ends rest on stops between them
ESP32 = (28.0, 63.0, 12.0)      # across the car in the front bay
DRV8833 = (18.0, 21.0, 5.0)
BMS = (20.0, 60.0, 5.0)
BUCK = (22.0, 44.0, 15.0)
CAPACITOR = (10.0, 20.0)        # diameter, length
SWITCH = (13.0, 20.0)           # panel cut-out, upright

# --- Loads used in the spec (N, kg) ---
MASS_TARGET = 1.2
WHEEL_LOAD_DESIGN = 160.0
