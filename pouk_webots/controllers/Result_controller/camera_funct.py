from init_controller import robot, step, robot_node, translation_field, rotation_field
import math

class Camera():
    def __init__(self):
        self.position = translation_field.getSFVec3f()
        
    def define_coords(self):
        item = robot.getFromDef("ITEM_CONN")          # DEF коннектора детали
        if item is None:
            raise RuntimeError("Нет DEF ITEM_CONN")

        p_item = item.getPosition()
        p_base = translation_field.getSFVec3f()       # текущая позиция робота
        R = robot_node.getOrientation()               # 3x3 по строкам, base -> world

        d = [p_item[i] - p_base[i] for i in range(3)]
        # перевод в систему робота: R^T * d
        local = [R[0]*d[0] + R[3]*d[1] + R[6]*d[2],
                R[1]*d[0] + R[4]*d[1] + R[7]*d[2],
                R[2]*d[0] + R[5]*d[1] + R[8]*d[2]]
        return local
    
    def distance(self):
        x, y, z = self.define_coords()
        dist = (x ** 2 + y ** 2) ** 0.5
        return dist
    
    def detected(self):
        return (self.distance() < 1) 
        