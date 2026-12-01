"""wall_following_fuzzy_controller_dual_display."""
"""AUBAI ALKHABBAZ """
from controller import Robot, Display
import sys
import skfuzzy as fuzz
from skfuzzy import control

def calculate_motor_velocity(signal_percentage):
    """Convert the speed percentage signal into motor speed (rad/s)."""
    MAX_SPEED_RAD_PER_SEC = 6.28
    return (signal_percentage / 100.0) * MAX_SPEED_RAD_PER_SEC

def run_robot(robot):
    timestep = 64

    # Ultrasonic Sensor Initialization
    sensor_wall_following = []
    sensor_names = ['ps0', 'ps1', 'ps2']  # Front and right-side sensors
    for name in sensor_names:
        sensor = robot.getDevice(name)
        sensor_wall_following.append(sensor)
        sensor.enable(timestep)

    # Wheel Motor Initialization
    roda = []
    roda_names = ['left wheel motor', 'right wheel motor']
    for name in roda_names:
        motor = robot.getDevice(name)
        roda.append(motor)
        motor.setPosition(float('inf'))
        motor.setVelocity(0.0)

    # Initialize Webots Display Devices
    display = robot.getDevice('display')     # Display 1 (Triangular - Distance Error)
    display2 = robot.getDevice('display2')   # Display 2 (Trapezoidal - Speed Correction)
    
    disp_width = display.getWidth()
    disp_height = display.getHeight()
    
    disp2_width = display2.getWidth()
    disp2_height = display2.getHeight()

    # Fuzzy Control Constants
    SETPOINT_IDEAL = 130
    BASE_SPEED = 30  # Base Speed Percentage
    FAST_SPEED_PERCENTAGE = 100

    # Fuzzy Logic Controller Setup
    # 1. Antecedent: Distance Error (Triangular MFs)
    Distance_Error = control.Antecedent(universe=[-200, 200], label='Distance_Error')
    Distance_Error['NB'] = fuzz.trimf(Distance_Error.universe, [-200, -200, -50])
    Distance_Error['NS'] = fuzz.trimf(Distance_Error.universe, [-80, -40, 0])
    Distance_Error['ZE'] = fuzz.trimf(Distance_Error.universe, [-40, 0, 40])
    Distance_Error['PS'] = fuzz.trimf(Distance_Error.universe, [0, 40, 80])
    Distance_Error['PB'] = fuzz.trimf(Distance_Error.universe, [50, 200, 200])

    # 2. Consequent: Speed Correction (Trapezoidal MFs - fuzz.trapmf)
    Speed_Correction = control.Consequent(universe=[-100, 100], label='Speed_Correction')
    Speed_Correction['RL'] = fuzz.trapmf(Speed_Correction.universe, [-100, -100, -60, -20]) # Right Large
    Speed_Correction['RS'] = fuzz.trapmf(Speed_Correction.universe, [-60, -35, -15, 0])    # Right Small
    Speed_Correction['ZE'] = fuzz.trapmf(Speed_Correction.universe, [-15, 0, 0, 15])        # Zero
    Speed_Correction['LS'] = fuzz.trapmf(Speed_Correction.universe, [0, 15, 35, 60])        # Left Small
    Speed_Correction['LL'] = fuzz.trapmf(Speed_Correction.universe, [20, 60, 100, 100])     # Left Large

    # 3. Fuzzy Rules
    rules = [
        control.Rule(Distance_Error['NB'], Speed_Correction['RL']),
        control.Rule(Distance_Error['NS'], Speed_Correction['RS']),
        control.Rule(Distance_Error['ZE'], Speed_Correction['ZE']),
        control.Rule(Distance_Error['PS'], Speed_Correction['LS']),
        control.Rule(Distance_Error['PB'], Speed_Correction['LL'])
    ]

    wall_following_ctrl = control.ControlSystem(rules=rules)
    wall_following_sim = control.ControlSystemSimulation(wall_following_ctrl)

    print("E-puck Dual Display (Triangular & Trapezoidal) Started...")

    # Layout settings for Display 1 (Triangular)
    x_start1, x_end1 = 50, disp_width - 40
    y_bottom1, y_top1 = 220, 70

    def scale_x1(val):
        return int(x_start1 + (val - (-200)) / 400.0 * (x_end1 - x_start1))
    def scale_y1(mu):
        return int(y_bottom1 - mu * (y_bottom1 - y_top1))

    # Layout settings for Display 2 (Trapezoidal)
    x_start2, x_end2 = 50, disp2_width - 40
    y_bottom2, y_top2 = 220, 70

    def scale_x2(val):
        return int(x_start2 + (val - (-100)) / 200.0 * (x_end2 - x_start2))
    def scale_y2(mu):
        return int(y_bottom2 - mu * (y_bottom2 - y_top2))

    # Robot Control Main Loop
    while robot.step(timestep) != -1:
        normal_speed_percentage = BASE_SPEED

        # Read Sensor Values
        sensor_value = [s.getValue() for s in sensor_wall_following]
        ps0, ps1, ps2 = sensor_value

        average_sensor_rate = ps1
        error_value = SETPOINT_IDEAL - average_sensor_rate

        # Fuzzy Control Calculation
        wall_following_sim.input['Distance_Error'] = error_value
        wall_following_sim.compute()
        pid_control = wall_following_sim.output['Speed_Correction']

        # Limit Fuzzy Output
        max_pid_control_percentage = (FAST_SPEED_PERCENTAGE - normal_speed_percentage - 1)
        if pid_control >= max_pid_control_percentage:
            pid_control = max_pid_control_percentage
        elif pid_control <= -max_pid_control_percentage:
            pid_control = -max_pid_control_percentage

        # Motor Speed with Fuzzy Correction
        left_speed_percentage = normal_speed_percentage + pid_control
        right_speed_percentage = normal_speed_percentage - pid_control

        left_speed_percentage = max(min(left_speed_percentage, 100), 0)
        right_speed_percentage = max(min(right_speed_percentage, 100), 0)

        roda[0].setVelocity(calculate_motor_velocity(left_speed_percentage))
        roda[1].setVelocity(calculate_motor_velocity(right_speed_percentage))

        # ==========================================
        # DRAWING DISPLAY 1: Triangular MFs (Error)
        # ==========================================
        display.setColor(0xFFFFFF)
        display.fillRectangle(0, 0, disp_width, disp_height)

        display.setColor(0x000000)
        display.drawText("Display 1: Distance Error (Triangular)", 15, 10)
        display.drawText(f"Error: {error_value:+.1f}", 15, 30)

        display.setColor(0x444444)
        display.drawLine(x_start1, y_bottom1, x_end1, y_bottom1)
        display.drawLine(x_start1, y_top1 - 20, x_start1, y_bottom1)
        display.drawText("mu", 20, y_top1 - 25)
        display.drawText("1.0", 20, scale_y1(1.0) - 6)
        display.drawText("0.0", 20, y_bottom1 - 6)

        # Dashed line at mu = 1.0
        display.setColor(0xCCCCCC)
        for rx in range(x_start1, x_end1, 8):
            display.drawLine(rx, scale_y1(1.0), min(rx + 4, x_end1), scale_y1(1.0))

        mfs1 = [
            ("NB", [-200, -200, -50], 0xCC0000),
            ("NS", [-50, -25, 0],      0xDD6600),
            ("ZE", [-25, 0, 25],       0x009600),
            ("PS", [0, 25, 50],        0x0066CC),
            ("PB", [50, 200, 200],     0x6600CC)
        ]

        for name, (a, b, c), color in mfs1:
            display.setColor(color)
            x1, x2, x3 = scale_x1(a), scale_x1(b), scale_x1(c)
            y0, y1 = scale_y1(0.0), scale_y1(1.0)
            display.drawLine(x1, y0, x2, y1)
            display.drawLine(x2, y1, x3, y0)
            display.drawLine(x1, y0, x3, y0)
            display.drawText(name, x2 - 8, y1 - 15)

        # Current Error Marker on Display 1
        curr_x1 = scale_x1(error_value)
        display.setColor(0x000000)
        display.drawLine(curr_x1, y_top1 - 10, curr_x1, y_bottom1)
        display.drawText("v", curr_x1 - 4, y_top1 - 20)

        # ==========================================
        # DRAWING DISPLAY 2: Trapezoidal MFs (Output)
        # ==========================================
        display2.setColor(0xFFFFFF)
        display2.fillRectangle(0, 0, disp2_width, disp2_height)

        display2.setColor(0x000000)
        display2.drawText("Display 2: Speed Correction (Trapezoidal)", 15, 10)
        display2.drawText(f"Fuzzy Out: {pid_control:+.1f}", 15, 30)

        display2.setColor(0x444444)
        display2.drawLine(x_start2, y_bottom2, x_end2, y_bottom2)
        display2.drawLine(x_start2, y_top2 - 20, x_start2, y_bottom2)
        display2.drawText("mu", 20, y_top2 - 25)
        display2.drawText("1.0", 20, scale_y2(1.0) - 6)
        display2.drawText("0.0", 20, y_bottom2 - 6)

        # Dashed line at mu = 1.0
        display2.setColor(0xCCCCCC)
        for rx in range(x_start2, x_end2, 8):
            display2.drawLine(rx, scale_y2(1.0), min(rx + 4, x_end2), scale_y2(1.0))

        # Trapezoidal MFs points [a, b, c, d]
        mfs2 = [
            ("RL", [-100, -100, -75, -40], 0xCC0000),
            ("RS", [-60, -35, -15, 0],     0xDD6600),
            ("ZE", [-15, 0, 0, 15],        0x009600),
            ("LS", [0, 15, 35, 60],        0x0066CC),
            ("LL", [40, 75, 100, 100],     0x6600CC)
        ]

        for name, (a, b, c, d), color in mfs2:
            display2.setColor(color)
            xa, xb, xc, xd = scale_x2(a), scale_x2(b), scale_x2(c), scale_x2(d)
            y0, y1 = scale_y2(0.0), scale_y2(1.0)
            
            # Draw trapezoid shape
            display2.drawLine(xa, y0, xb, y1)  #Rising slope
            display2.drawLine(xb, y1, xc, y1)  #Top flat line
            display2.drawLine(xc, y1, xd, y0)  #Falling slope
            display2.drawLine(xa, y0, xd, y0)  #Base line
            
            # Label at top center
            display2.drawText(name, int((xb + xc)/2) - 8, y1 - 15)

        # Current Output Marker on Display 2
        curr_x2 = scale_x2(pid_control)
        display2.setColor(0x000000)
        display2.drawLine(curr_x2, y_top2 - 10, curr_x2, y_bottom2)
        display2.drawText("v", curr_x2 - 4, y_top2 - 20)
        # ==========================================

        # Logging to Terminal
        log_string = "S: ps0:{:05.2f}, ps1:{:05.2f}, ps2:{:05.2f} | M: left:{:.2f}, Right:{:.2f} | Err: {:05.2f}, FuzzyOut: {:05.2f}".format(
            ps0, ps1, ps2, left_speed_percentage, right_speed_percentage, error_value, pid_control
        )
        print(log_string)

if __name__ == "__main__":
    robot_instance = Robot()
    run_robot(robot_instance)