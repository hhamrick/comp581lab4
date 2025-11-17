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
    x = 0
    y = -measure_offset
    theta = math.pi / 2
    
    # find wall
    hit_dist = get_dist()
    forward_till_bump()
    left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)

    # ev3.speaker.beep()

    # back follow distance - 7
    move_forward(-5)
    sensor_angle(90)
    left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)

    try:
        # turn right
        rotate(-90)
        left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)
        time.sleep(0.2)

        # follow obstacle
        left_angle, right_angle, x, y, theta = follow_obstacle(12, x, y, theta)
        left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)

        # turn away from wall
        turn_angle = 270 - math.degrees(theta)  # convert to degrees
        while turn_angle > 180:
            turn_angle -= 360
        while turn_angle < -180:
            turn_angle += 360
        rotate(turn_angle)
        
        # move away
        sensor_angle(180)
        move_forward(hit_dist)
    finally:
        leftmotor.brake()
        rightmotor.brake()
        sensor_angle(0)
        time.sleep(0.5)
    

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
        if frontbump.pressed():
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
        leftmotor.run(-200)
        rightmotor.run(200)
        while gyro.angle() <= target_angle:
            time.sleep(0.01)
    else:
        leftmotor.run(200)
        rightmotor.run(-200)
        while gyro.angle() >= target_angle:
            time.sleep(0.01)

    leftmotor.brake()
    rightmotor.brake()


def get_dist():
    return sonic.distance() / 10


def follow_obstacle(wall_dist: float, x: float, y: float, theta: float):
    goal_x = x
    goal_y = y
    left_angle = leftmotor.angle()
    right_angle = rightmotor.angle()

    # controller parameters
    base_speed = 250
    min_speed = 155
    max_speed = 400
    kP = 8
    kD = 2

    # corner delay parameters
    corner_detected = False
    corner_timer = 0
    corner_delay = 0.4
    last_corner_time = 0
    corner_cooldown = 1.5
    corner_threshold = 15

    goal_threshold = 20

    prev_error = 0
    prev_dist = get_dist()
    exited_start = False
    min_goal = 999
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
            left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)
            rotate(-45 if leftbump.pressed() else -90)
            left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)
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

        # odometry and goal check
        prev_left_ang = left_angle
        prev_right_ang = right_angle
        left_angle, right_angle, x, y, theta = update_odometry(left_angle, right_angle, x, y, theta)
        distance_to_goal = math.sqrt((x - goal_x) ** 2 + (y - goal_y) ** 2)
        
        if distance_to_goal <= goal_threshold:
            # ensures it doesnt stop at the start
            if exited_start: # and abs(math.degrees(theta) % 360) < 30:
                # now inside goal zone
                if distance_to_goal <= min_goal:
                    min_goal = distance_to_goal
                # its now getting further from goal
                else:
                    leftmotor.brake()
                    rightmotor.brake()
                    return left_angle, right_angle, x, y, theta
        elif distance_to_goal >= goal_threshold + 5:
            exited_start = True


if __name__ == '__main__':
    main()