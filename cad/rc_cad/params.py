"""All dimensions in mm. Values marked MEASURE are nominal, not checked on real parts.

Corner frame: X forward, Y outboard, Z up. Origin = wheel centre.
"""

# --- N20 gearmotor (MEASURE all) ---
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
TUBE_Y_IN = -22.0
PIVOT_Y = -10.0         # steering axis; scrub radius = 10 mm
PIVOT_Z = 21.0          # upright half height
PIVOT_PILOT = 2.6       # M3 into plastic
STEER_ARM = (-18.0, -25.0)   # tie-rod hole X, Y
MAX_STEER = 25.0

# --- Motor cap ---
CAP_T = 1.6
CAP_SCREW_Z = 7.5       # 2x M2

# --- Wheel / drive plate / tire ---
WHEEL_W = 36.0
RIM_OD = 72.0
RIM_ID = 67.0
TIRE_OD = 80.0
HOUSING_OD = 39.0
HOUSING_Y1 = 7.5        # drive plate seat
LIP_T = 1.5
LIP_ID = 24.6
PLATE_T = 3.0
PLATE_SCREW_R = 16.4    # 4x M2.5
BOSS_Y1 = 14.3

# --- Concept car layout ---
WHEELBASE = 230.0
TRACK = 210.0
ARM_Z = 24.0
ARM_INNER_Y = 32.0
BATTERY = (80.0, 78.0, 21.0)   # MEASURE 4x18650 holder
