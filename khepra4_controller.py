from controller import Robot

MAX_SPEED = 47.6

# Infrared sensor names on Khepera IV
INFRARED_SENSOR_NAMES = [
    "rear left infrared sensor", "left infrared sensor", "front left infrared sensor", 
    "front infrared sensor", "front right infrared sensor", "right infrared sensor", 
    "rear right infrared sensor", "rear infrared sensor", 
    "ground left infrared sensor", "ground front left infrared sensor", 
    "ground front right infrared sensor", "ground right infrared sensor"
]

# Behavior Tree Classes
class BehaviorTreeNode:
    def run(self):
        raise NotImplementedError("run() must be implemented by subclasses")

class SequenceNode(BehaviorTreeNode):
    def __init__(self, children):
        self.children = children

    def run(self):
        for child in self.children:
            if not child.run():
                print(f"Child node {child} failed, but continuing sequence.")
        return True

class ActionNode(BehaviorTreeNode):
    def __init__(self, action):
        self.action = action

    def run(self):
        return self.action()

# Obstacle Avoidance Behavior
class ObstacleAvoidanceBehavior:
    def __init__(self, robot):
        self.robot = robot
        self.left_motor = robot.getDevice("left wheel motor")
        self.right_motor = robot.getDevice("right wheel motor")
        self.infrared_sensors = [robot.getDevice(name) for name in INFRARED_SENSOR_NAMES]

        # Enable motors in velocity mode
        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))

        # Enable IR sensors
        for sensor in self.infrared_sensors:
            sensor.enable(int(robot.getBasicTimeStep()))

    def detect_obstacle(self):
        front_value = self.infrared_sensors[3].getValue()
        front_left_value = self.infrared_sensors[2].getValue()
        front_right_value = self.infrared_sensors[4].getValue()

        speed_offset = 0.2 * (MAX_SPEED - 0.03 * front_value)
        speed_delta = 0.03 * front_left_value - 0.03 * front_right_value

        left_speed = speed_offset + speed_delta
        right_speed = speed_offset - speed_delta

        self.left_motor.setVelocity(left_speed)
        self.right_motor.setVelocity(right_speed)
        return True

    def detect_stuck(self):
        front_left_value = self.infrared_sensors[2].getValue()
        front_right_value = self.infrared_sensors[4].getValue()

        if abs(front_left_value - front_right_value) < 100.0 and front_left_value > 800.0:
            return True
        return False

    def recover(self):
        self.left_motor.setVelocity(MAX_SPEED / 2)
        self.right_motor.setVelocity(-MAX_SPEED / 2)
        self.robot.step(1024)  # Turn for about 1 second

        self.left_motor.setVelocity(MAX_SPEED / 2)
        self.right_motor.setVelocity(MAX_SPEED / 2)
        self.robot.step(1024)  # Move forward

    def avoid_obstacle(self):
        if self.detect_stuck():
            self.recover()
        else:
            self.detect_obstacle()
        return True

# Logging IR sensor values
def log_sensors(robot, infrared_sensors):
    print(f"time = {int(robot.getTime())} [s]")
    for sensor in infrared_sensors:
        print(f"- {sensor.getName()} = {sensor.getValue()}")
    return True

# Initialize Robot
robot = Robot()
time_step = int(robot.getBasicTimeStep())
obstacle_avoidance = ObstacleAvoidanceBehavior(robot)

# Behavior Tree Actions
def log_sensors_action():
    return log_sensors(robot, obstacle_avoidance.infrared_sensors)

def avoid_obstacle_action():
    return obstacle_avoidance.avoid_obstacle()

# Build Behavior Tree
behavior_tree = SequenceNode([
    ActionNode(log_sensors_action),
    ActionNode(avoid_obstacle_action)
])

# Main Loop
while robot.step(time_step) != -1:
    behavior_tree.run()
