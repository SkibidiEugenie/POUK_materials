  def turn_in_place(self, target_angle, speed):
        target_angle = self.normalize(target_angle)
        w = speed / self.WHEEL_RADIUS

        while True:
            step()
            diff = self.normalize(target_angle - self.get_yaw())
            if abs(diff) < 0.02:
                break

            if diff < 0:      # против часовой (CCW): левые назад, правые вперёд
                self.set_wheel_speeds(-w, w, -w, w)
            else:             # по часовой
                self.set_wheel_speeds(w, -w, w, -w)

        self.set_wheel_speeds(0, 0, 0, 0)
        step()