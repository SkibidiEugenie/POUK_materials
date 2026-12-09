from init_controller import robot, step, timestep
import numpy as np
import math

class Manipulator():
    
    def __init__(self):
        self.NEED_EPS = 0.02

        self.joints = []
        self.sensors = []

        self.Z1 = 0.077 + 0.07          # arm1 (z=0.077) + arm2 (z=0.07) -> высота оси плеча
        self.X1 = 0.033                 # вынос оси arm2 по x
        self.L2, self.L3 = 0.155, 0.135      # arm3, arm4
        self.L4 = 0.081 + 0.09          # arm5 + до основания пальцев (finger joint z=0.09)
        self.LIM = {1: (-2.9496, 2.9496), 2: (-1.13446, 1.5708), 3: (-2.63545, 2.54818),
            4: (-1.78024, 1.78024), 5: (-2.92343, 2.92343)}
        
        for i in range(5):
            j = robot.getDevice(f"arm{i + 1}")
            k = robot.getDevice(f"arm{i+1}sensor")
            if j is None:
                print(f"ОШИБКА: Не найден сустав arm{i + 1}")
                return False
            if k is None:
                print(f"ОШИБКА: Не найден энкодер сустав arm{i + 1}")
                return False
            j.setVelocity(0.5)
            self.joints.append(j)
            k.enable(timestep)
            self.sensors.append(k)

    def matmul(self, A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)]
                for i in range(4)]

    def trans(self, x, y, z):
        return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]

    def rot_z(self, a):
        c, s = math.cos(a), math.sin(a)
        return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]

    def rot_y(self, a):
        c, s = math.cos(a), math.sin(a)
        return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]

    def fk(self, q):
        q1, q2, q3, q4, q5 = q
        chain = [
            self.trans(0, 0, 0.077), self.rot_z(q1),
            self.trans(self.X1, 0, 0.07), self.rot_y(-q2),     # ось -y => self.rot_y(-q)
            self.trans(0, 0, self.L2),    self.rot_y(-q3),
            self.trans(0, 0, self.L3),    self.rot_y(-q4),
            self.trans(0, 0, 0.081), self.rot_z(q5),
            self.trans(0, 0, 0.09),
        ]
        M = chain[0]
        for N in chain[1:]:
            M = self.matmul(M, N)
        return M

    def wrap(self, a): return (a + np.pi) % (2 * np.pi) - np.pi

    def fk_pose(self, q):
        M = np.array(self.fk(q))
        return M[:3, 3], M[:3, 2]          # позиция и ось z инструмента

    def ik_num(self, x, y, z, pitch=np.pi, roll=0.0, q0=None,
            w_ori=0.3, tol_pos=1e-4, tol_ori=1e-3, max_iter=100, lam=1e-2):
        lo = np.array([self.LIM[i][0] for i in range(1, 6)])
        hi = np.array([self.LIM[i][1] for i in range(1, 6)])

        # желаемое направление оси инструмента (то же определение pitch, что в аналитике)
        phi = np.arctan2(y, x)
        d = np.array([np.sin(pitch) * np.cos(phi),
                    np.sin(pitch) * np.sin(phi),
                    np.cos(pitch)])
        target = np.array([x, y, z])

        def resid(q):
            p, a = self.fk_pose(q)
            return np.concatenate([p - target, w_ori * (a - d), [w_ori * (q[4] - roll)]])

        seeds = []
        if q0 is not None:
            seeds.append(np.clip(np.array(q0, float), lo, hi))
        seeds.append(np.array([phi, 0.5, -1.0, -0.5, roll]))   # запасные старты
        seeds.append(np.array([phi, 0.0, -0.5, -1.0, roll]))

        sols = []
        for q in seeds:
            q = np.clip(q, lo, hi)
            for _ in range(max_iter):
                r = resid(q)
                J = np.zeros((len(r), 5))
                for j in range(5):                      # конечные разности
                    dq = np.zeros(5); dq[j] = 1e-6
                    J[:, j] = (resid(q + dq) - r) / 1e-6
                step_q = -np.linalg.solve(J.T @ J + lam * np.eye(5), J.T @ r)
                step_q = np.clip(step_q, -0.3, 0.3)     # ограничение шага
                q = np.clip(q + step_q, lo, hi)         # лимиты суставов
                if np.linalg.norm(r) < 1e-7:
                    break
            p, a = self.fk_pose(q)
            if (np.linalg.norm(p - target) < tol_pos
                    and np.linalg.norm(a - d) < tol_ori
                    and abs(q[4] - roll) < tol_ori):
                if not any(np.allclose(q, s, atol=1e-3) for s in sols):
                    sols.append(q)
        return sols

    def set_pose(self, angs):
        for i in range(5):
            self.joints[i].setPosition(angs[i])

    def result_eps(self, M, target):
        eps = 0
        for i in range(3):
            eps += (M[i][3] - target[i]) ** 2
        eps = eps ** 0.5
        return eps

    def createPoints(self, now, target, count):
        div = []
        for i in range(3):
                delta = (target[i] - now[i][3]) / count
                div.append(delta)
        res = []
        res.append((now[0][3], now[1][3], now[2][3])) 
        for i in range(1, count):            
            res.append((now[0][3] + div[0]* i, now[1][3] + div[1]* i, now[2][3] + div[2]* i)) 
        res.append(target)
        return res

    def pick_closest(self, sols, current):
        cur = np.array(current, float)
        return min(sols, key=lambda q: np.linalg.norm(q - cur))

    def manipulatorMove(self, need):
        angles = [self.sensors[i].getValue() for i in range(5)]
        M = self.fk(angles)
        
        points = self.createPoints(M, need, 7)
        for target in points:
            angles = [self.sensors[i].getValue() for i in range(5)]
            sols = self.ik_num(*target, pitch=np.pi/2, roll=np.pi/2, q0=angles)
            if not sols:
                continue
            q = self.pick_closest(sols, angles)
            if len(q) != 0:
                self.set_pose(q)
                while (self.result_eps(M, target) > self.NEED_EPS):
                    angles = [self.sensors[i].getValue() for i in range(5)]
                    M = self.fk(angles)
                    step()
        
    def transportationPose(self):
        target = (-0.25, -0.05, 0.4)
        self.manipulatorMove(target)
        
    def takePlate(self, target):
        self.manipulatorMove(target)
        
    def placePlate(self, target):
        self.manipulatorMove((target[0], target[1] + 0.1, target[2]))
        self.manipulatorMove(target)
        
