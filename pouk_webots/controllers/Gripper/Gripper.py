import grip_funct

def main():
    if not init_gripper():
        print("Init not Done")
        return
    gripperState(0)
    
    while True:
        step()
        
main()