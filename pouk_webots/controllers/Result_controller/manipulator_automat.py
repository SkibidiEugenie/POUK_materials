from manipulator_funct import init_joints, step, takePlate, transportationPose, placePlate
def main():
    if not init_joints():
        return
    step()
    
    takePlate((0, -0.3, 0.4))
    transportationPose()
    placePlate((0, -0.3, 0.4))

    while True:
        step()

main()