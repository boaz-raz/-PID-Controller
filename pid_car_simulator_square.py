import math
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# --- 1. PID Controller Class (Identical) ---
class PIDController:
    """Implements a standard PID controller."""

    def __init__(self, Kp, Ki, Kd, dt):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.integral = 0
        self.prev_error = None

    def update(self, error):
        if self.prev_error is None:
            self.prev_error = error
            derivative = 0
        else:
            derivative = (error - self.prev_error) / self.dt

        self.integral += error * self.dt
        output = (self.Kp * error) + (self.Ki * self.integral) + (self.Kd * derivative)
        self.prev_error = error
        return output

    def reset(self):
        self.integral = 0
        self.prev_error = None

# --- 2. Dubins Car Class (Identical) ---
class DubinsCar:
    """Represents the Dubins Car kinematics."""

    def __init__(self, x, y, theta, v, length=2.0):
        self.x = x
        self.y = y
        self.theta = theta
        self.v = v  # Constant linear speed
        self.L = length  # Car length (meters)

    def update(self, w, dt):
        # Clamp the steering rate to a max of 90 deg/s (pi/2 rad/s)
        max_steering_rate = math.pi / 2  # 90 deg/sec
        w = max(-max_steering_rate, min(max_steering_rate, w))

        # Original Kinematics
        self.x += self.v * math.cos(self.theta) * dt
        self.y += self.v * math.sin(self.theta) * dt
        self.theta += w * dt
        self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi

# --- 3. Path and Error Calculation (Identical) ---

def get_path_segments(path_type):
    """
    Defines the (x, y) waypoints for the path.
    """
    if path_type == "square":
        # A 40x40 square
        return [
            [(5, 5), (45, 5)],   # Bottom
            [(45, 5), (45, 45)],  # Right
            [(45, 45), (5, 45)],  # Top
            [(5, 45), (5, 5)]    # Left
        ]
    return []

def calculate_cross_track_error(car_x, car_y, segment):
    """Calculates the signed Cross-Track Error (CTE)."""
    p1, p2 = segment
    x1, y1 = p1
    x2, y2 = p2

    path_theta = math.atan2(y2 - y1, x2 - x1)

    # cte > 0 means car is "Left" of path
    # cte < 0 means car is "Right" of path
    cte = (car_y - y1) * math.cos(path_theta) - (car_x - x1) * math.sin(path_theta)

    # We use 'error = -cte' for the PID.
    # Left (cte>0) -> error<0 -> w<0 (steer Right) -> Correct
    # Right (cte<0) -> error>0 -> w>0 (steer Left) -> Correct
    return -cte

# --- 4. Matplotlib Simulation Setup ---

# --- Simulation Parameters ---
DT = 0.05  # Time step (50ms)

# --- Path Selection ---
current_path_type = "square"

# --- Initial State ---
# Start at (0,0) angled towards the first corner
car = DubinsCar(x=0, y=0, theta=math.pi/4, v=5.0) 
path_segments = get_path_segments(current_path_type)

# --- PID Controller Setup ---
# --- Gains tuned for the square path ---
# Needs a higher Kp to turn sharply at corners
# Needs a higher Kd to dampen oscillations after turning
# Ki should be very low to prevent "wind-up"
KP = 0.7
KI = 0.001
KD = 0.3

pid = PIDController(KP, KI, KD, DT)

# --- Matplotlib Figure Setup ---
fig, ax = plt.subplots()
ax.set_aspect('equal')
ax.grid(True)
plt.title(f"PID Control: {current_path_type.upper()} Path")

# Set fixed camera limits for the square path
ax.set_xlim(-10, 60)
ax.set_ylim(-10, 60)

# Draw the path (drawn once)
for segment in path_segments:
    x_vals = [segment[0][0], segment[1][0]]
    y_vals = [segment[0][1], segment[1][1]]
    ax.plot(x_vals, y_vals, 'k--', label="Path")

# Artists that will be animated
car_body, = ax.plot([], [], 'bo', markersize=8, label="Car")
car_heading, = ax.plot([], [], 'b-', linewidth=2)
info_text = ax.text(0.02, 0.98, "", transform=ax.transAxes, verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))

# History of car's path
path_history_x = []
path_history_y = []
car_path_line, = ax.plot([], [], 'b:', alpha=0.5)

# --- State Machine for Path Following ---
current_segment_index = 0
CORNER_THRESHOLD = 5.0 # How close to get to a corner before switching (in meters)

def init_animation():
    """Initializes the animation artists."""
    car_body.set_data([], [])
    car_heading.set_data([], [])
    car_path_line.set_data([], [])
    info_text.set_text("")
    return car_body, car_heading, info_text, car_path_line

def animate(frame_num):
    """Performs one step of the animation."""
    global error, w, current_segment_index

    # --- State Machine Logic ---
    # 1. Get the current target segment
    target_segment = path_segments[current_segment_index]

    # 2. Get the end-point of that segment
    end_point = target_segment[1]

    # 3. Calculate distance to the end-point
    dist_to_corner = math.sqrt((car.x - end_point[0])**2 + (car.y - end_point[1])**2)

    # 4. If close enough, switch to the next segment
    if dist_to_corner < CORNER_THRESHOLD:
        current_segment_index = (current_segment_index + 1) % len(path_segments)
        target_segment = path_segments[current_segment_index]
        pid.reset() # Reset integral term to prevent overshoot

    # --- PID Control Logic ---
    error = calculate_cross_track_error(car.x, car.y, target_segment)
    w = pid.update(error)
    car.update(w, DT)

    # --- Update Artists ---
    car_body.set_data([car.x], [car.y])

    head_x = car.x + car.L * math.cos(car.theta)
    head_y = car.y + car.L * math.sin(car.theta)
    car_heading.set_data([car.x, head_x], [car.y, head_y])

    path_history_x.append(car.x)
    path_history_y.append(car.y)
    car_path_line.set_data(path_history_x, path_history_y)

    info_str = (
        f"Kp: {KP:.2f}  Ki: {KI:.2f}  Kd: {KD:.2f}\n"
        f"Target Segment: {current_segment_index}\n"
        f"Pos: ({car.x:.1f}, {car.y:.1f}) m\n"
        f"Theta: {math.degrees(car.theta):.1f} deg\n"
        f"Error (CTE): {error:.3f} m\n"
        f"Control (w): {w:.3f} rad/s"
    )
    info_text.set_text(info_str)

    return car_body, car_heading, info_text, car_path_line

# --- Run the Animation ---
ani = animation.FuncAnimation(
    fig, 
    animate, 
    init_func=init_animation,
    frames=None,  # Run indefinitely
    interval=DT * 1000,  # Interval in milliseconds
    blit=True,
    repeat=False
)

plt.show()