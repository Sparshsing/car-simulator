import sys
import math

# Global variables for simulation parameters and car state
N, K, maxTurns = 0, 0, 0
baseline, maxAcceleration, deltaStep = 0.0, 0.0, 0.0
carRow, carCol = 0, 0
carX, carY, carAngle, leftWheelSpeed, rightWheelSpeed = 0.0, 0.0, 0.0, 0.0, 0.0
elapsedTime = 0
turn = 0

# A custom class to hold the result of command calculations (acceleration and steps)
class CommandResult:
    def __init__(self, acceleration, steps):
        self.acceleration = acceleration
        self.steps = steps

# Function to read a single value from standard input
def read_input():
    r = sys.stdin.readline().strip()
    return r

# Function to read the car's current position and state from standard input
def getPosition():
    global elapsedTime, carCol, carRow, carX, carY, carAngle, leftWheelSpeed, rightWheelSpeed
    try:
        elapsedTime = int(read_input())
        carCol, carRow =  map(int, read_input().split())
        carX, carY, carAngle = map(float, read_input().split())
        leftWheelSpeed, rightWheelSpeed = map(float, read_input().split())
        return True
    except (IOError, ValueError):
        return False

# Function to send a command to the car and receive the next state
# 'left' and 'right' are the acceleration values for the left and right wheels
def publishCommand(left, right):
    global turn
    turn += 1  # Increment the turn counter
    sys.stdout.write(f"{left:.20f} {right:.20f}\n")  # Send the command
    sys.stdout.flush()
    try:
        result = int(read_input())  # Read the result of the command
        getPosition()  # Update the car's position after the command is executed
        return result != -1  # Return True if the simulation is still running, False if it has ended
    except (IOError, ValueError):
        return False

# Calculates the required acceleration and number of steps to rotate the car to a target angle
def rotateTo(angle):
    global carAngle, baseline, maxAcceleration, deltaStep
    # Calculate the difference between the target angle and the car's current angle
    angle -= carAngle
    # Normalize the angle to be within the range [-pi, pi]
    if angle < -math.pi:
        angle += 2 * math.pi
    if angle > math.pi:
        angle -= 2 * math.pi
    # Calculate the time required for rotation and the number of steps
    rotationTime = math.sqrt(abs(angle) / (2 * maxAcceleration / baseline))
    rotation_step = math.ceil(rotationTime / deltaStep)
    # Calculate the rotation acceleration needed to achieve the rotation in the calculated steps
    if rotation_step == 0:
        rotationAcceleration = 0
    else:
        rotationAcceleration = baseline * angle / (deltaStep * rotation_step)**2 / 2
    return CommandResult(rotationAcceleration, int(rotation_step))

# Calculates the required acceleration and number of steps to move the car a certain distance
def moveDistance(distance):
    global maxAcceleration, deltaStep
    # Calculate the time required to move the distance and the number of steps
    forward_time = math.sqrt(distance / maxAcceleration)
    forward_step = math.ceil(forward_time / deltaStep)
    # Calculate the forward acceleration needed to cover the distance in the calculated steps
    if forward_step == 0:
        forwardAcceleration = 0
    else:
        forwardAcceleration = distance / (deltaStep * forward_step)**2
    return CommandResult(forwardAcceleration, int(forward_step))

def main():
    global N, K, maxTurns, baseline, maxAcceleration, deltaStep, carRow, carCol, carAngle, turn

    # Read simulation parameters from standard input
    N = int(read_input())
    K = int(read_input())
    baseline = float(read_input())
    maxAcceleration = float(read_input())
    deltaStep = float(read_input())
    maxTurns = int(read_input())

    # Read grid coordinates
    Y = [float(read_input()) for _ in range(N + 1)]
    X = [float(read_input()) for _ in range(N + 1)]

    # Read grid types and find the coordinates of the goal locations (type 2)
    type_grid = []
    CR = []
    CC = []
    for r in range(N):
        row = [int(read_input()) for _ in range(N)]
        type_grid.append(row)
        for c in range(N):
            if row[c] == 2:
                CR.append(r)
                CC.append(c)

    # Get the initial car position
    getPosition()

    # Main control loop for car movement
    k = 0  # Current goal index
    rotationAcceleration = 0.0
    forwardAcceleration = 0.0
    rotateLeft = 0
    rotateRight = 0
    backward = 0
    forward = 0

    # Loop until all goals are reached or max turns are exceeded
    while turn < maxTurns and k < K:
        # Execute pending movement commands
        if rotateLeft > 0:
            rotateLeft -= 1
            if not publishCommand(rotationAcceleration, -rotationAcceleration):
                break
        elif rotateRight > 0:
            rotateRight -= 1
            if not publishCommand(-rotationAcceleration, rotationAcceleration):
                break
        elif forward > 0:
            forward -= 1
            if not publishCommand(forwardAcceleration, forwardAcceleration):
                break
        elif backward > 0:
            backward -= 1
            if not publishCommand(-forwardAcceleration, -forwardAcceleration):
                break
        else:
            # No pending commands, decide on the next move
            # Check if the current goal has been reached
            if carRow == CR[k] and carCol == CC[k]:
                k += 1
            if k == K:
                continue  # All goals reached

            # Logic to determine the next movement based on the target goal and grid
            if carRow < CR[k] and type_grid[carRow + 1][carCol] != 1:  # Move South (down)
                # If the car is not pointing south, rotate it
                if abs(carAngle - math.pi * 0.5) > 1e-7:
                    cmd = rotateTo(math.pi * 0.5)
                    rotationAcceleration = cmd.acceleration
                    rotateLeft = cmd.steps
                    rotateRight = cmd.steps
                else:  # Car is pointing south, so move forward
                    cmd = moveDistance((Y[carRow + 2] - Y[carRow]) * 0.5)
                    forwardAcceleration = cmd.acceleration
                    forward = cmd.steps
                    backward = cmd.steps
            elif carRow > CR[k] and type_grid[carRow - 1][carCol] != 1:  # Move North (up)
                # If the car is not pointing north, rotate it
                if abs(carAngle + math.pi * 0.5) > 1e-7:
                    cmd = rotateTo(-math.pi * 0.5)
                    rotationAcceleration = cmd.acceleration
                    rotateLeft = cmd.steps
                    rotateRight = cmd.steps
                else:  # Car is pointing north, so move forward
                    cmd = moveDistance((Y[carRow + 1] - Y[carRow - 1]) * 0.5)
                    forwardAcceleration = cmd.acceleration
                    forward = cmd.steps
                    backward = cmd.steps
            elif carCol < CC[k] and type_grid[carRow][carCol + 1] != 1:  # Move East (right)
                # If the car is not pointing east, rotate it
                if abs(carAngle) > 1e-7:
                    cmd = rotateTo(0.0)
                    rotationAcceleration = cmd.acceleration
                    rotateLeft = cmd.steps
                    rotateRight = cmd.steps
                else:  # Car is pointing east, so move forward
                    cmd = moveDistance((X[carCol + 2] - X[carCol]) * 0.5)
                    forwardAcceleration = cmd.acceleration
                    forward = cmd.steps
                    backward = cmd.steps
            elif carCol > CC[k] and type_grid[carRow][carCol - 1] != 1:  # Move West (left)
                # If the car is not pointing west, rotate it
                if abs(carAngle + math.pi) > 1e-7 and abs(carAngle - math.pi) > 1e-7:
                    cmd = rotateTo(math.pi)
                    rotationAcceleration = cmd.acceleration
                    rotateLeft = cmd.steps
                    rotateRight = cmd.steps
                else:  # Car is pointing west, so move forward
                    cmd = moveDistance((X[carCol + 1] - X[carCol - 1]) * 0.5)
                    forwardAcceleration = cmd.acceleration
                    forward = cmd.steps
                    backward = cmd.steps
            else:
                # No valid moves, so skip to the next checkpoint
                k += 1

    # End of the simulation, send the termination command
    sys.stdout.write("-1\n")
    sys.stdout.flush()

if __name__ == "__main__":
    main()
