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

wheel_rad = 2.7
# wheel_dist = 12.725
wheel_dist = 11.8
measure_offset = 11
x = 50.0
y = -11
theta = math.pi / 2
left_ang = leftmotor.angle()
right_ang = rightmotor.angle()

def main():
    # ev3.speaker.set_volume(80)
    # ev3.speaker.play_file('youthink.wav')
    # ev3.speaker.set_volume(70)
    # ev3.speaker.play_file('yeehaw_22050.wav')
    goal_x = 250
    goal_y = 250

    bug2(x, y, goal_x, goal_y)

def bug2(start_x: float, start_y: float, goal_x: float, goal_y: float):
    state = 'goal'

    while True:
        if state == 'goal':
            sensor_angle(0)
            time.sleep(0.2)
            # check if can go to goal, hit point, etc.
            update_odometry()
            found_goal = follow_mline_until_obstacle(goal_x, goal_y)

            if found_goal:
                return
            state = 'obstacle'
        elif state == 'obstacle':
            sensor_angle(90)
            time.sleep(0.2)
            update_odometry()
            follow_obstacle_until_mline(goal_x, goal_y, start_x, start_y)

            state = 'goal'


def follow_mline_until_obstacle(goal_x: float, goal_y: float):
    global x, y, theta, left_ang, right_ang
    
    base_speed = 250
    kp = 100
    obstacle_dist = 15
    goal_tolerance = 1
    sleep_time = 0.05

    dx = goal_x - x
    dy = goal_y - y
    target_heading = math.atan2(dy, dx)
    heading_error = norm_angle(target_heading - theta) * 180 / math.pi
    if abs(heading_error) > 10: 
        rotate(heading_error)
    update_odometry()

    while True:
        mX, mY = get_measuring_point()
        dx = goal_x - mX
        dy = goal_y - mY
        distance = math.sqrt(dx ** 2 + dy ** 2)

        # stop in goal zone
        print(distance)
        if distance < 20:
            base_speed = 100
        if distance < goal_tolerance:
            print(mX)
            print(mY)
            print(theta)
            leftmotor.brake()
            rightmotor.brake()
            return True

        # found obstacle
        dist = get_dist()
        if dist < obstacle_dist + 10:
            base_speed = 100
        if dist < obstacle_dist:
            leftmotor.brake()
            rightmotor.brake()
            update_odometry()
            oriantate()
            return False
        if frontbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            left_ang = leftmotor.angle()
            right_ang = rightmotor.angle()
            update_odometry()
            move_forward(-7)
            rotate(-90)
            return False
        if leftbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            left_ang = leftmotor.angle()
            right_ang = rightmotor.angle()
            update_odometry()
            move_forward(-7)
            rotate(-45)
            return False

        # heading to goal and heading error
        target_heading = math.atan2(dy, dx)
        heading_error = norm_angle(target_heading - theta)

        # proportional controller
        correction = kp * heading_error
        left_speed = max(min(base_speed - correction, 400), -400)
        right_speed = max(min(base_speed + correction, 400), -400)

        leftmotor.run(left_speed)
        rightmotor.run(right_speed)

        time.sleep(sleep_time)
        update_odometry()


def follow_obstacle_until_mline(goal_x: float, goal_y: float, start_x: float, start_y: float):
    global x, y, theta, left_ang, right_ang
    # controller parameters
    wall_dist = 15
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
    start_time = time.time()
    warmup_dur = 2

    mline_threshold = 15
    goal_threshold = 15

    min_goal = 999
    improve_count = 0
    worsen_count = 0
    prev_error = 0
    prev_dist = get_dist()
    exited_start = False
    start_theta = theta
    sleep_time = 0.05
    start_dist = math.sqrt((goal_x - x) ** 2 + (goal_y - y) ** 2)
    error_time = -1

    while True:
        # bump handling
        if leftbump.pressed() or frontbump.pressed():
            leftmotor.brake()
            rightmotor.brake()
            # ev3.light.on(Color.RED)
            # ev3.speaker.set_volume(80)
            # ev3.speaker.play_file('oof.wav')
            # cancel movement for this frame
            left_ang = leftmotor.angle()
            right_ang = rightmotor.angle()
            move_forward(-7)
            rotate(-45 if leftbump.pressed() else -90)
            # ev3.light.off()
            continue
        
        dist = get_dist()
        delta = dist - prev_dist
        prev_dist = dist

        # detect corner
        curr_time = time.time()
        if curr_time - start_time > warmup_dur and not corner_detected and delta > corner_threshold and curr_time - last_corner_time > corner_cooldown:
            ev3.light.on(Color.RED)
            corner_detected = True
            corner_timer = last_corner_time = time.time()


        # proportional + derivative control
        error = dist - wall_dist

        # start following m-line again if lost for more than 5 secs
        if error > 25:
            error = 10
            if error_time == -1:
                error_time = time.time()
            elif time.time() - error_time > 5:
                update_odometry()
                return False
        else:
            error_time = -1

        derivative = (error - prev_error) / sleep_time
        prev_error = error
        correction = kP * error + kD * derivative

        # corner delay ingnores correction
        if corner_detected:
            if time.time() - corner_timer < corner_delay:
                correction = 0
            else:
                ev3.light.off()
                corner_detected = False

        left_speed = max(min(base_speed - correction, max_speed), min_speed)
        right_speed = max(min(base_speed + correction, max_speed), min_speed)

        leftmotor.run(left_speed)
        rightmotor.run(right_speed)

        update_odometry()
        time.sleep(sleep_time / 5)
        update_odometry()
        time.sleep(sleep_time / 5)
        update_odometry()
        time.sleep(sleep_time / 5)
        update_odometry()
        time.sleep(sleep_time / 5)
        update_odometry()
        time.sleep(sleep_time / 5)

        # odometry
        update_odometry()

        # calc dist to goal
        distance_to_goal = math.sqrt((goal_x - x) ** 2 + (goal_y - y) ** 2)
        if distance_to_goal < goal_threshold:
            leftmotor.brake()
            rightmotor.brake()
            return True

        # calc dist to mline
        top = abs((goal_y - start_y) * x - (goal_x - start_x) * y + goal_x * start_y - goal_y * start_x)
        bottom = math.sqrt((goal_y - start_y) ** 2 + (goal_x - start_x) ** 2)
        distance_to_mline = top / bottom
        
        if distance_to_mline <= mline_threshold and distance_to_goal <= start_dist:
            # ensures it doesnt stop at the start
            if exited_start: # and abs(math.degrees(theta) % 360) < 30:
                # now inside goal zone
                if distance_to_mline <= min_goal:
                    min_goal = distance_to_mline
                    improve_count += 1
                # its now getting further from goal
                else:
                    worsen_count += 1

                if worsen_count >= 3 and improve_count >= 2:
                    leftmotor.brake()
                    rightmotor.brake()
                    return False
        elif distance_to_mline >= mline_threshold + 5:
            exited_start = True

        if abs(theta - start_theta) > math.radians(45):
            exited_start = True


def norm_angle(a: float):
    return (a + math.pi) % (2 * math.pi) - math.pi


def update_odometry():
    global x, y, theta, left_ang, right_ang
    new_left_ang = leftmotor.angle()
    new_right_ang = rightmotor.angle()

    dL = (new_left_ang - left_ang) * math.pi / 180 * wheel_rad
    dR = (new_right_ang - right_ang) * math.pi / 180 * wheel_rad

    left_ang = new_left_ang
    right_ang = new_right_ang

    # straight line
    if abs(dR - dL) < 1e-6:
        x += dR * math.cos(theta)
        y += dR * math.sin(theta)
        return

    R = wheel_dist / 2 * (dR + dL) / (dR - dL)
    wdt = (dR - dL) / wheel_dist

    ICCx = x - R * math.sin(theta)
    ICCy = y + R * math.cos(theta)

    nX = math.cos(wdt) * (x - ICCx) - math.sin(wdt) * (y - ICCy) + ICCx
    nY = math.sin(wdt) * (x - ICCx) + math.cos(wdt) * (y - ICCy) + ICCy
    
    x = nX
    y = nY
    theta += wdt


def get_measuring_point():
    mX = x + measure_offset * math.cos(theta)
    mY = y + measure_offset * math.sin(theta)

    return mX, mY


def sensor_angle(angle: float):
    gear_ratio = 1
    sensormotor.run_target(200, angle)


def move_forward(dist: float):
    angle = (180 * dist) / (wheel_rad * 3.14159)
    leftmotor.run_angle(200, angle, wait=False)
    rightmotor.run_angle(200, angle)
    update_odometry()


def rotate2(angle_deg: float):
    target_angle = gyro.angle() + angle_deg

    if angle_deg > 0:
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

    update_odometry()

def rotate(angle_deg: float):
    global left_ang, right_ang, theta, x, y

    # convert degrees to radians
    angle_rad = math.radians(angle_deg)

    # wheel rotation needed: Δθ = (dR - dL) / wheel_dist
    # If we spin in place: dR = -dL = arc
    arc_length = angle_rad * (wheel_dist / 2)

    # convert linear arc length to motor degrees
    motor_degrees = arc_length / wheel_rad * (180 / math.pi)

    # choose direction
    if angle_deg > 0:
        # left wheel backward, right wheel forward
        leftmotor.run_angle(-150, motor_degrees, wait=False)
        rightmotor.run_angle(150, motor_degrees)
    else:
        # left wheel forward, right backward
        leftmotor.run_angle(150, -motor_degrees, wait=False)
        rightmotor.run_angle(-150, -motor_degrees)

    leftmotor.brake()
    rightmotor.brake()

    # update odometry
    update_odometry()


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