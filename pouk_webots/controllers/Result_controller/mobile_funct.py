from init_controller import robot, step, robot_node
import math

WHEEL_RADIUS = 0.05

translation_field = robot_node.getField("translation")
rotation_field = robot_node.getField("rotation")

wheels = []

def init_wheels():
    for i in range(4):
        w = robot.getDevice(f"wheel{i + 1}")
        if w is None:
            print(f"ОШИБКА: Не найдено колесо wheel{i + 1}")
            return False
        w.setPosition(float('inf'))
        w.setVelocity(0.0)
        wheels.append(w)
    return True

def set_wheel_speeds(v1, v2, v3, v4):
    for w, v in zip(wheels, (v1, v2, v3, v4)):
        w.setVelocity(v)

def normalize(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle

def move_forward(distance_m, speed):
    wheel_speed = speed / WHEEL_RADIUS
    duration = distance_m / speed
    start_time = robot.getTime()

    set_wheel_speeds(wheel_speed, wheel_speed, wheel_speed, wheel_speed)
    while robot.getTime() - start_time < duration:
        step()

    set_wheel_speeds(0.0, 0.0, 0.0, 0.0)
    step()
    print(f"Проехали {distance_m:.2f} м")
    return True

def get_yaw():
    R = robot_node.getOrientation()   # 9 чисел, матрица 3x3 по строкам
    return math.atan2(R[3], R[0])     # для оси Z вверх (ENU)

def turn_in_place(target_angle, speed):
    target_angle = normalize(target_angle)
    w = speed / WHEEL_RADIUS

    while True:
        step()
        diff = normalize(target_angle - get_yaw())
        if abs(diff) < 0.02:
            break

        if diff < 0:      # против часовой (CCW): левые назад, правые вперёд
            set_wheel_speeds(-w, w, -w, w)
        else:             # по часовой
            set_wheel_speeds(w, -w, w, -w)

    set_wheel_speeds(0, 0, 0, 0)
    step()

def to_point(x, y):
    position = translation_field.getSFVec3f()
    x_now = position[0]
    y_now = position[1]
    target_angle = math.atan2(y - y_now, x - x_now)
    print(target_angle)
    turn_in_place(target_angle, 0.5)
    position = translation_field.getSFVec3f()
    x_now = position[0]
    y_now = position[1]
    dist = ((x - x_now) ** 2 + (y - y_now) ** 2) ** 0.5
    move_forward(dist, 0.5)
