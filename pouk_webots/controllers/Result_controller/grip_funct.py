import math
import numpy as np
from init_controller import robot, step, timestep

GRIP_CONN_DEF = "GRIP_CONN"
ITEM_CONN_DEF = "ITEM_CONN"


class Gripper:
    def __init__(self):
        self.r = robot.getDevice('finger::right')
        self.l = robot.getDevice('finger::left')
        self.r_sensor = robot.getDevice('finger::rightsensor')
        self.l_sensor = robot.getDevice('finger::leftsensor')
        self.connector = robot.getDevice("connector")
        if None in (self.r, self.l, self.r_sensor, self.l_sensor, self.connector):
            raise RuntimeError("ОШИБКА: не найдены устройства схвата")

        self.r.setVelocity(0.5)
        self.l.setVelocity(0.5)
        self.r_sensor.enable(timestep)
        self.l_sensor.enable(timestep)
        self.connector.enablePresence(timestep)

        # узлы для диагностики (через DEF)
        self.grip_node = robot.getFromDef(GRIP_CONN_DEF)
        self.item_node = robot.getFromDef(ITEM_CONN_DEF)

        self.locked = False

    # ---------- пальцы ----------
    def release(self, settle_steps=5):
        """Размыкает коннектор и ждёт, пока связь разорвётся."""
        self.connector.unlock()
        self.locked = False
        for _ in range(settle_steps):
            step()

    def open_Gripper(self, timeout_steps=200):
        self.release()                          # сначала отпускаем деталь
        self.r.setPosition(0.025)
        self.l.setPosition(0.025)
        for _ in range(timeout_steps):          # ждём раскрытия пальцев с таймаутом
            step()
            if self.r_sensor.getValue() >= 0.024 and self.l_sensor.getValue() >= 0.024:
                return True
        return False

    def close_Gripper(self):
        self.r.setPosition(0)
        self.l.setPosition(0)

    # ---------- коннектор ----------
    def grab(self, timeout_steps=100, debug=False):
        """Замыкает коннектор, когда пара в допусках. True при успехе."""
        self.close_Gripper()
        for i in range(timeout_steps):
            step()
            if debug and i % 10 == 0:
                self.debug_presence()
            if self.connector.getPresence() == 1:
                self.connector.lock()
                step()                    # даём физике создать связь
                self.locked = True
                return True
        self.debug_presence()
        return self.force_grab() 

    def release(self):
        if self.locked:
            self.connector.unlock()
            self.locked = False
            step()

    def detached(self):
        return self.locked

    # ---------- диагностика ----------
    def debug_presence(self):
        """Возвращает диагностику взаимного положения коннекторов (без вывода в консоль)."""
        if self.grip_node is None or self.item_node is None:
            return None
        pa, pb = self.grip_node.getPosition(), self.item_node.getPosition()
        Ra, Rb = self.grip_node.getOrientation(), self.item_node.getOrientation()
        za, zb = (Ra[2], Ra[5], Ra[8]), (Rb[2], Rb[5], Rb[8])
        ya, yb = (Ra[1], Ra[4], Ra[7]), (Rb[1], Rb[4], Rb[7])

        def ang(u, v):
            d = sum(i * j for i, j in zip(u, v))
            return math.acos(max(-1.0, min(1.0, d)))

        return {
            "dist": math.dist(pa, pb),
            "z_dev": math.pi - ang(za, zb),
            "y_angle": ang(ya, yb),
            "presence": self.connector.getPresence(),
        }

    def _mat_to_axis_angle(self, R):
        ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
        if ang < 1e-6:
            return [0, 0, 1, 0]
        if abs(ang - math.pi) < 1e-4:                      # поворот на π
            v = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
            return [float(v[0]), float(v[1]), float(v[2]), math.pi]
        ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        ax /= (2 * math.sin(ang))
        return [float(ax[0]), float(ax[1]), float(ax[2]), ang]

    def force_grab(self, item_def="detail_1", max_dist=0.3):
        item = robot.getFromDef(item_def)
        if item is None or self.grip_node is None or self.item_node is None:
            return False

        pg = np.array(self.grip_node.getPosition())
        Rg = np.array(self.grip_node.getOrientation()).reshape(3, 3)
        pc = np.array(self.item_node.getPosition())
        Rc = np.array(self.item_node.getOrientation()).reshape(3, 3)
        pi = np.array(item.getPosition())
        Ri = np.array(item.getOrientation()).reshape(3, 3)

        if np.linalg.norm(pg - pc) > max_dist:
            return False

        flip = np.diag([-1.0, 1.0, -1.0])                   # поворот на π вокруг Y: Z -> -Z, Y сохраняется
        Rc_new = Rg @ flip                                   # желаемая ориентация коннектора детали
        dR = Rc_new @ Rc.T                                   # поворот, который надо применить к детали
        Ri_new = dR @ Ri
        pi_new = pg - dR @ (pc - pi)                         # коннектор детали попадает в точку pg

        item.getField("rotation").setSFRotation(self._mat_to_axis_angle(Ri_new))
        item.getField("translation").setSFVec3f([float(x) for x in pi_new])
        item.resetPhysics()
        step()

        if self.connector.getPresence() == 1:
            self.connector.lock()
            step()
            self.locked = True
            return True
        self.debug_presence()
        return False
    
    def debug_lock(self):
        """Возвращает состояние полей коннектора (без вывода в консоль)."""
        if self.grip_node is None:
            return None
        fields = {}
        for name in ("isLocked", "autoLock"):
            f = self.grip_node.getField(name)
            fields[name] = f.getSFBool() if f is not None else None
        return fields