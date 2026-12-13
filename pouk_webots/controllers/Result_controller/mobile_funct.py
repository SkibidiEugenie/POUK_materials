from init_controller import robot, step, robot_node, translation_field, rotation_field
import math

class Mobile():

    def __init__(self):
    
        self.WHEEL_RADIUS = 0.05
        self.wheels = []

        for i in range(4):
            w = robot.getDevice(f"wheel{i + 1}")
            if w is None:
                return False
            w.setPosition(float('inf'))
            w.setVelocity(0.0)
            self.wheels.append(w)

    def set_wheel_speeds(self, v1, v2, v3, v4):
        for w, v in zip(self.wheels, (v1, v2, v3, v4)):
            w.setVelocity(v)

    def normalize(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def move_forward(self, distance_m, speed):
        wheel_speed = speed / self.WHEEL_RADIUS
        duration = abs(distance_m / speed)
        start_time = robot.getTime()

        if distance_m < 0:  wheel_speed *= -1
        self.set_wheel_speeds(wheel_speed, wheel_speed, wheel_speed, wheel_speed)
        while robot.getTime() - start_time < duration:
            step()

        self.set_wheel_speeds(0.0, 0.0, 0.0, 0.0)
        step()
        return True

    def get_yaw(self):
        R = robot_node.getOrientation()   # 9 чисел, матрица 3x3 по строкам
        return math.atan2(R[3], R[0])     # для оси Z вверх (ENU)

    def turn_in_place(self, target_angle, max_angular_speed=1.5):
        target_angle = self.normalize(target_angle)
        
        # Геометрия базы youBot (м)
        LX = 0.228
        LY = 0.158
        GEOMETRY_FACTOR = LX + LY  # ~0.386 м
        MAX_WHEEL_SPEED = 14.81    # макс. скорость моторов youBot (рад/с)

        while True:
            step()
            diff = self.normalize(target_angle - self.get_yaw())
            
            if abs(diff) < 0.02:
                break

            # П-регулятор: чем ближе к цели, тем плавнее поворот (коэффициент Kp = 3.0)
            omega = max(min(diff * 3.0, max_angular_speed), -max_angular_speed)
            
            # Минимальный порог скорости, чтобы преодолеть трение роликов в конце поворота
            if abs(omega) < 0.3:
                omega = 0.3 if omega > 0 else -0.3

            # Перевод угловой скорости платформы в угловую скорость колёс
            w = (omega * GEOMETRY_FACTOR) / self.WHEEL_RADIUS
            w = max(min(w, MAX_WHEEL_SPEED), -MAX_WHEEL_SPEED)

            # Для стандартной системы координат (CCW = +diff):
            # wheel1 (пер.прав) = +w, wheel2 (пер.лев) = -w,
            # wheel3 (зад.прав) = +w, wheel4 (зад.лев) = -w
            self.set_wheel_speeds(w, -w, w, -w)

        self.set_wheel_speeds(0, 0, 0, 0)
        step()

    
    def stop(self):
        self.set_wheel_speeds(0, 0, 0, 0)

    def location(self):
        position = translation_field.getSFVec3f()
        x_now = position[0]
        y_now = position[1]
        return x_now, y_now

    def to_point(self, x, y):
        x_now, y_now = self.location()
        target_angle = math.atan2(y - y_now, x - x_now)
        self.turn_in_place(target_angle, 0.2)
        x_now, y_now = self.location()
        dist = ((x - x_now) ** 2 + (y - y_now) ** 2) ** 0.5
        self.move_forward(dist, 0.5)
