#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import (Motor, TouchSensor, ColorSensor,
                                 InfraredSensor, UltrasonicSensor, GyroSensor)
from pybricks.parameters import Port, Stop, Direction, Button, Color
from pybricks.tools import wait, StopWatch, DataLog
from pybricks.media.ev3dev import SoundFile, ImageFile, Font
import time, math

# Hunter Hamrick 730400223
# Alan Molina-Contreras 720473921

# Create your objects here.
ev3 = EV3Brick()
frontbump = TouchSensor(Port.S3)
leftbump = TouchSensor(Port.S2)
sonic = UltrasonicSensor(Port.S1)
gyro = GyroSensor(Port.S4)
leftmotor = Motor(Port.B)
rightmotor = Motor(Port.C)
sensormotor = Motor(Port.D, positive_direction=Direction.COUNTERCLOCKWISE)

wheel_rad = 2.75
wheel_dist = 12.725
measure_offset = 10

def main():
    # ev3.speaker.set_volume(80)
    # ev3.speaker.play_file('youthink.wav')
    # ev3.speaker.set_volume(70)
    # ev3.speaker.play_file('yeehaw_22050.wav')
    gyro.reset_angle(90)
    left_angle = leftmotor.angle()
    right_angle = rightmotor.angle()
    x = 50
    y = 0
    theta = math.pi / 2

    goal_x = 250
    goal_y = 250

    bug2(goal_x, goal_x, left_angle, right_angle, x, y, theta)

def bug2(goal_x: float, goal_y: float, left_ang: float, right_ang: float, x: float, y: float, theta: float):
    state = 'goal'

    start_x = x
    start_y = y

    while True:
        if state == 'goal':
            sensor_angle(0)
            time.sleep(0.2)
            # check if can go to goal, hit point, etc.
            left_ang, right_ang, x, y, theta, found_goal = follow_mline_until_obstacle(goal_x, goal_y, left_ang, right_ang, x, y, theta)

            if found_goal:
                return
            state = 'obstacle'
        elif state == 'obstacle':
            sensor_angle(90)
            time.sleep(0.2)
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            left_ang, right_ang, x, y, theta, found_goal = follow_obstacle_until_mline(goal_x, goal_y, start_x, start_y, left_ang, right_ang, x, y, theta)

            state = 'goal'

def follow_mline_until_obstacle(goal_x: float, goal_y: float, left_ang: float, right_ang: float, x: float, y: float, theta: float):
    base_speed = 250
    obstacle_dist = 10
    goal_tolerance = 15
    sleep_time = 0.1

    dx = goal_x - x
    dy = goal_y - y
    target_heading = math.atan2(dy, dx)
    heading_error = norm_angle(target_heading - theta)
    rotate(heading_error * 180 / math.pi)
    left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)

    while True:
        dx = goal_x - x
        dy = goal_y - y
        distance = math.sqrt((x - goal_x) ** 2 + (y - goal_y) ** 2)

        # stop in goal zone
        if distance < goal_tolerance:
            leftmotor.brake()
            rightmotor.brake()
            return left_ang, right_ang, x, y, theta, True

        # found obstacle
        dist = get_dist()
        print(dist)
        if dist < obstacle_dist + 10:
            base_speed = 100
        if dist < obstacle_dist:
            leftmotor.brake()
            rightmotor.brake()
            oriantate()
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            return left_ang, right_ang, x, y, theta, False
        if frontbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            move_forward(-7)
            rotate(-90)
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            return left_ang, right_ang, x, y, theta, False
        if leftbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            move_forward(-7)
            rotate(-45)
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            return left_ang, right_ang, x, y, theta, False

        # heading to goal and heading error
        target_heading = math.atan2(dy, dx)
        heading_error = norm_angle(target_heading - theta)

        # proportional controller
        kp = 250
        correction = kp * heading_error
        left_speed = max(min(base_speed - correction, 400), -400)
        right_speed = max(min(base_speed + correction, 400), -400)

        leftmotor.run(left_speed)
        rightmotor.run(right_speed)

        time.sleep(sleep_time)
        left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)


def follow_obstacle_until_mline(goal_x: float, goal_y: float, start_x: float, start_y: float, left_ang: float, right_ang: float, x: float, y: float, theta: float):
    # controller parameters
    wall_dist = 12
    base_speed = 250
    min_speed = 155
    max_speed = 400
    kP = 8
    kD = 4

    # corner delay parameters
    corner_detected = False
    corner_timer = 0
    corner_delay = 0.5
    last_corner_time = 0
    corner_cooldown = 1.5
    corner_threshold = 15

    mline_threshold = 15

    min_goal = 999
    prev_error = 0
    prev_dist = get_dist()
    exited_start = False
    sleep_time = 0.05

    while True:
        # bump handling
        if leftbump.pressed() or frontbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            # ev3.light.on(Color.RED)
            # ev3.speaker.set_volume(80)
            # ev3.speaker.play_file('oof.wav')
            move_forward(-7)
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            rotate(-45 if leftbump.pressed() else -90)
            left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)
            # ev3.light.off()
            continue
        
        dist = get_dist()
        delta = dist - prev_dist
        prev_dist = dist

        # detect corner
        if not corner_detected and delta > corner_threshold and time.time() - last_corner_time > corner_cooldown:
            corner_detected = True
            corner_timer = last_corner_time = time.time()


        # proportional + derivative control
        error = dist - wall_dist
        derivative = (error - prev_error) / sleep_time
        prev_error = error
        correction = kP * error + kD * derivative

        # corner delay ingnores correction
        if corner_detected:
            if time.time() - corner_timer < corner_delay:
                correction = 0
            else:
                corner_detected = False

        left_speed = max(min(base_speed - correction, max_speed), min_speed)
        right_speed = max(min(base_speed + correction, max_speed), min_speed)

        leftmotor.run(left_speed)
        rightmotor.run(right_speed)

        time.sleep(sleep_time)

        # odometry
        left_ang, right_ang, x, y, theta = update_odometry(left_ang, right_ang, x, y, theta)

        # calc dist to mline
        top = abs((goal_y - start_y) * x - (goal_x - start_x) * y + goal_x * start_y - goal_y * start_x)
        bottom = math.sqrt((goal_y - start_y) ** 2 + (goal_x - start_x) ** 2)
        distance_to_mline = top / bottom
        
        if distance_to_mline <= mline_threshold:
            # ensures it doesnt stop at the start
            if exited_start: # and abs(math.degrees(theta) % 360) < 30:
                # now inside goal zone
                if distance_to_mline <= min_goal:
                    min_goal = distance_to_mline
                # its now getting further from goal
                else:
                    leftmotor.brake()
                    rightmotor.brake()
                    return left_ang, right_ang, x, y, theta, False
        elif distance_to_mline >= mline_threshold + 5:
            exited_start = True


def norm_angle(a: float):
    return (a + math.pi) % (2 * math.pi) - math.pi


def print_info(x: float, y: float, theta: float):
    gy = gyro.angle()
    ev3.screen.clear()
    ev3.screen.set_font(Font('Lucida', 16))
    ev3.screen.print('X: {}\nY: {}\nTheta: {}\ngy: {},\ntravel: {}'.format(round(x, 3), round(y, 3), round(math.degrees(theta), 3), round(gy, 3), travled))


def update_odometry(prev_left_ang: float, prev_right_ang: float, x: float, y: float, theta: float):
    new_left_ang = leftmotor.angle()
    new_right_ang = rightmotor.angle()

    dL = (new_left_ang - prev_left_ang) * math.pi / 180 * wheel_rad
    dR = (new_right_ang - prev_right_ang) * math.pi / 180 * wheel_rad

    # straight line
    if abs(dR - dL) < 1e-6:
        x += dR * math.cos(theta)
        y += dR * math.sin(theta)
        return new_left_ang, new_right_ang, x, y, theta

    R = wheel_dist / 2 * (dR + dL) / (dR - dL)
    # use gryo to calculate wdt
    nTheta = gyro.angle() / 180 * math.pi
    wdt = nTheta - theta
    # wdt = (dR - dL) / wheel_dist

    ICCx = x - R * math.sin(theta)
    ICCy = y + R * math.cos(theta)

    nX = math.cos(wdt) * (x - ICCx) - math.sin(wdt) * (y - ICCy) + ICCx
    nY = math.sin(wdt) * (x - ICCx) + math.cos(wdt) * (y - ICCy) + ICCy
    # nTheta = theta + wdt

    return new_left_ang, new_right_ang, nX, nY, nTheta


def get_measuring_point(x: float, y: float, theta: float):
    mX = x + measure_offset * math.cos(theta)
    mY = y + measure_offset * math.sin(theta)

    return mX, mY


def sensor_angle(angle: float):
    gear_ratio = 1
    sensormotor.run_target(200, angle)


def forward_till_bump():
    leftmotor.run(400)
    rightmotor.run(400)
    while True:
        if get_dist() <= 15:
            leftmotor.run(200)
            rightmotor.run(200)
        if frontbump.pressed() or get_dist() < 7:
            leftmotor.brake()
            rightmotor.brake()
            # ev3.light.on(Color.RED)
            # ev3.speaker.set_volume(80)
            # ev3.speaker.play_file('oof.wav')
            # ev3.light.off()
            break
        time.sleep(0.01)


def move_forward(dist: float):
    angle = (180 * dist) / (wheel_rad * 3.14159)
    leftmotor.run_angle(200, angle, wait=False)
    rightmotor.run_angle(200, angle)


def rotate(angle: float):
    target_angle = gyro.angle() + angle

    if angle > 0:
        leftmotor.run(-100)
        rightmotor.run(100)
        while gyro.angle() <= target_angle:
            time.sleep(0.01)
    else:
        leftmotor.run(100)
        rightmotor.run(-100)
        while gyro.angle() >= target_angle:
            time.sleep(0.01)

    leftmotor.brake()
    rightmotor.brake()


def get_dist():
    return sonic.distance() / 10


def oriantate():
    min_dist = 999
    min_dist_angle = 0
    for i in range(-90, 90, 5):
        sensor_angle(i)
        dist = get_dist()
        if dist < min_dist:
            min_dist = dist
            min_dist_angle = i
        time.sleep(0.01)
    rotate(min_dist_angle - 90)

if __name__ == '__main__':
    main()