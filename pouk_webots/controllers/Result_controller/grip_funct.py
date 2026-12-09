from init_controller import robot, step, timestep

class Gripper:
    def __init__(self):
        self.r = robot.getDevice('finger::right')
        self.l = robot.getDevice('finger::left')
        self.r_sensor = robot.getDevice('finger::rightsensor')
        self.l_sensor = robot.getDevice('finger::leftsensor')
        self.connector = robot.getDevice("connector")
        if self.r is None or self.l is None or self.r_sensor is None or self.l_sensor is None or self.connector is None:
            print("ОШИБКА: Не найден схват")
            return
        self.r.setVelocity(0.5)
        self.l.setVelocity(0.5)
        self.r_sensor.enable(timestep)
        self.l_sensor.enable(timestep)
        self.connector.enablePresence(timestep)

    def open_Gripper(self):
        self.r.setPosition(0.025)
        self.l.setPosition(0.025)
        self.connector.unlock()
        while self.r_sensor.getValue() < 0.024 or self.l_sensor.getValue() < 0.024:
            step()

    def close_Gripper(self):
        self.r.setPosition(0)
        self.l.setPosition(0)
    
    def detached(self):
        if self.connector.getPresence() == 1:
            self.connector.lock()
            return True
        else: return False