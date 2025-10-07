from controller import Robot, Motor, RangeFinder, GPS, InertialUnit
import math
import os, csv  # NEW

TIME_STEP = 64
SPEED = 4.0
MAX_SPEED = 10.0
FORWARD = -1

# === Results file (Excel-readable CSV) ===
RESULTS_FILE = "results.csv"
MOBILE_OBSTACLE = "No"     # this run has a moving obstacle
IMMOBILE_OBSTACLES = "Yes"  # walls/boxes present

def append_result_row(elapsed_s, mobile=MOBILE_OBSTACLE, immobile=IMMOBILE_OBSTACLES):
    new_file = not os.path.exists(RESULTS_FILE)
    with open(RESULTS_FILE, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["elapsed_time_s", "mobile_obstacle", "immobile_obstacles"])
        w.writerow([f"{elapsed_s:.3f}", mobile, immobile])

robot = Robot()

# === Motors ===
wheelsName = ['lfmotor', 'rfmotor', 'rbmotor', 'lbmotor']
wheels = [robot.getDevice(name) for name in wheelsName]
for wheel in wheels:
    wheel.setPosition(float('inf'))
    wheel.setVelocity(0.0)

# === Sensors ===
range_finder = robot.getDevice('range finder')
range_finder.enable(TIME_STEP)
rf_width = range_finder.getWidth()

gps = robot.getDevice('Global')
gps.enable(TIME_STEP)

imu = robot.getDevice('inertial unit')
imu.enable(TIME_STEP)

# === Goal position (horizontal only) ===
goal_x = 0.97
goal_z = 0.07

# === Rotation and avoidance state ===
turn_counter = 0
turn_left = True

def normalize_angle(angle):
    """Keep angle between -pi and pi."""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle

start_sim_time = None  # NEW

while robot.step(TIME_STEP) != -1:
    # --- Timekeeping (simulation time) ---
    sim_time = robot.getTime()
    if start_sim_time is None:
        start_sim_time = sim_time
    elapsed = sim_time - start_sim_time

    # --- Read current position and orientation ---
    pos = gps.getValues()
    yaw = imu.getRollPitchYaw()[2]
    x, y, z = pos[0], pos[1], pos[2]

    # --- Compute distance and direction to goal ---
    dx = goal_x - x
    dz = goal_z - z
    distance = math.sqrt(dx ** 2 + dz ** 2)
    goal_angle = math.atan2(dz, dx)
    heading_error = normalize_angle(goal_angle - yaw)

    # --- Stop if close to goal ---
    if distance < 0.05:  # stop within 5 cm
        for w in wheels:
            w.setVelocity(0.0)
        append_result_row(elapsed)  # NEW: write/append one line to results.csv
        print(f"✅ Reached goal! Time-to-goal = {elapsed:.3f} s. Appended to {RESULTS_FILE}")
        break

    # --- Move toward goal ---
    left_speed = FORWARD * SPEED
    right_speed = FORWARD * SPEED

    # Turn slightly toward the goal direction
    turn_gain = 3.0
    if abs(heading_error) > 0.05:
        left_speed -= turn_gain * heading_error
        right_speed += turn_gain * heading_error

    # --- Obstacle avoidance ---
    if turn_counter > 0:
        if turn_left:
            left_speed = -FORWARD * SPEED
            right_speed = FORWARD * SPEED
        else:
            left_speed = FORWARD * SPEED
            right_speed = -FORWARD * SPEED
        turn_counter -= 1
    else:
        left_dist = right_dist = mid_dist = 50
        img = range_finder.getRangeImage()

        for i in range(rf_width):
            dist = RangeFinder.rangeImageGetDepth(img, rf_width, i, 40)
            if i < rf_width / 3:
                left_dist = min(left_dist, dist)
            elif i > 2 * (rf_width / 3):
                right_dist = min(right_dist, dist)
            else:
                mid_dist = min(mid_dist, dist)

        if mid_dist < 4:
            turn_left = left_dist > right_dist
            turn_counter = 15
        elif right_dist < 6:
            turn_left = True
            turn_counter = 10
        elif left_dist < 6:
            turn_left = False
            turn_counter = 10

    # --- Limit speeds ---
    left_speed = max(-MAX_SPEED, min(MAX_SPEED, left_speed))
    right_speed = max(-MAX_SPEED, min(MAX_SPEED, right_speed))

    # --- Apply to motors ---
    wheels[0].setVelocity(left_speed)   # lfmotor
    wheels[3].setVelocity(left_speed)   # lbmotor
    wheels[1].setVelocity(right_speed)  # rfmotor
    wheels[2].setVelocity(right_speed)  # rbmotor

    print(f"Position: x={x:.3f}, z={z:.3f}, dist_to_goal={distance:.2f}")
