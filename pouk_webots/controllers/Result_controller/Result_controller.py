from init_controller import step
from camera_automat import CameraAutomat
from grip_automat import GripperAutomat
from item_automat import ItemAutomat
from manipulator_automat import ManipulatorAutomat
from mobile_automat import MobileAutomat

# --- параметры сцены ---
PRINTER_XY = (0.18, 1.32)
WARE_XY = (2.2, 0.64)                  
PLACE_TARGET = (0.2498368511865564, 0.05, 0.25)         

SCAN_STEPS = 200                        # сколько шагов ждём обнаружения детали
MAX_ATTEMPTS = 3                        # попыток захвата


def wait_coords(cam):
    """Опрашивает камеру, пока автомат не дойдёт до D. Возвращает координаты или None."""
    for _ in range(SCAN_STEPS):
        cam.scan()                      # Sr -> F (или lost)
        if cam.get_state() == 'F':
            coords = cam.get_coords()   # F -> D
            if cam.get_state() == 'D':
                return coords
        step()
    return None


def has_item(grip):
    return grip.get_state() == 'detached'


def pick_item(cam, grip, item, m):
    """Пытается взять деталь. True при успехе."""
    for attempt in range(1, MAX_ATTEMPTS + 1):
        coords = wait_coords(cam)
        if coords is None:
            cam.lost()
            continue
        grip.do_open()
        m.take_plate(coords)            # -> gripper_pose
        grip.do_close()                 # closed, при контакте -> detached
        step()

        if has_item(grip):
            item.taken()                # 3D -> Hn
            m.have_plate()              # -> cargo_pose
            return True

        m.lost_plate()                  # gripper_pose -> остаётся
        m.have_plate()                  # возврат в транспортную позу
        m.no_plate()                    # сброс манипулятора в исходное
        cam.lost()
    return False


def place_item(grip, item, m):
    """Укладывает деталь. True при успехе."""
    if not has_item(grip):              # потеряли по дороге
        item.lost()                     # Hn -> Fl
        m.lost_plate()                  # cargo_pose -> transportation_pose
        item.give_up()                  # Fl -> Un
        return False

    m.place_plate(PLACE_TARGET)         # -> place_pose
    grip.do_open()                      # отпускаем, connector разблокируется
    grip.grip.debug_lock()
    item.placed()                       # Hn -> St
    m.no_plate()                        # -> transportation_pose
    grip.do_close()
    return True


def main():
    cam = CameraAutomat()
    grip = GripperAutomat()
    item = ItemAutomat()
    m = ManipulatorAutomat()
    mob = MobileAutomat()

    # 1. едем к принтеру (base -> move_to_printer -> printer)
    mob.go_to(*PRINTER_XY)

    # 2. берём деталь
    if not pick_item(cam, grip, item, m):
        item.lost()                     # на 3D-состоянии игнорируется
        mob.interupted()                # printer -> игнорируется
        mob.go_to(*PRINTER_XY)          # no-op; ниже возвращаем на базу
        mob.moving_to_base()
        return

    # 3. везём на склад (printer -> move_to_ware -> ware)
    mob.go_to(*WARE_XY)

    # 4. укладываем
    place_item(grip, item, m)

    # 5. домой (ware -> move_to_base -> base)
    mob.moving_to_base()

    while True:                         # держим контроллер живым в Webots
        step()


main()