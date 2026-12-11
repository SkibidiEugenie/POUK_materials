# -*- coding: utf-8 -*-
"""Автомат мини-миссии «подъехать к столу — взять объект» (ЛР4, часть Б)."""

IDLE = 'IDLE'
APPROACH_TABLE = 'APPROACH_TABLE'
ALIGN_BASE = 'ALIGN_BASE'
PRE_GRASP = 'PRE_GRASP'
DESCEND = 'DESCEND'
GRASP = 'GRASP'
VERIFY_GRASP = 'VERIFY_GRASP'
LIFT = 'LIFT'
DONE = 'DONE'
FAULT = 'FAULT'

STATES = (
    IDLE, APPROACH_TABLE, ALIGN_BASE, PRE_GRASP,
    DESCEND, GRASP, VERIFY_GRASP, LIFT, DONE, FAULT,
)

TRANSITIONS = {
    (IDLE, 'start'): APPROACH_TABLE,
    (DONE, 'start'): APPROACH_TABLE,
    (DONE, 'reset'): IDLE,

    (APPROACH_TABLE, 'base_arrived'): ALIGN_BASE,
    (APPROACH_TABLE, 'stop'): IDLE,

    (ALIGN_BASE, 'base_aligned'): PRE_GRASP,
    (ALIGN_BASE, 'stop'): IDLE,

    (PRE_GRASP, 'arm_reached'): DESCEND,
    (PRE_GRASP, 'stop'): IDLE,

    (DESCEND, 'arm_reached'): GRASP,
    (DESCEND, 'stop'): IDLE,

    (GRASP, 'gripper_closed'): VERIFY_GRASP,
    (GRASP, 'stop'): IDLE,

    (VERIFY_GRASP, 'grasp_ok'): LIFT,
    (VERIFY_GRASP, 'grasp_retry'): PRE_GRASP,
    (VERIFY_GRASP, 'stop'): IDLE,

    (LIFT, 'arm_reached'): DONE,
    (LIFT, 'stop'): IDLE,

    (FAULT, 'reset'): IDLE,
}


def next_state(state, event):
    if event == 'fault':
        return FAULT
    return TRANSITIONS.get((state, event))


class MissionCoordinator(object):
    def __init__(self, max_retries=2, step_timeout=15.0):
        self.max_retries = max_retries
        self.step_timeout = step_timeout
        self.state = IDLE
        self.message = 'ожидание миссии'
        self.retries = 0
        self._deadline = None

    def _go(self, event, message, now=None):
        new = next_state(self.state, event)
        if new is None:
            return False, 'событие %s недопустимо в состоянии %s' % (event, self.state)
        self.state = new
        self.message = message
        if now is not None and new not in (IDLE, DONE, FAULT):
            self._deadline = now + self.step_timeout
        else:
            self._deadline = None
        return True, self.message

    def start_mission(self, now, robot_ok):
        if not robot_ok:
            return False, 'робот не готов к миссии'
        if self.state not in (IDLE, DONE):
            return False, 'миссия уже выполняется (%s)' % self.state
        self.retries = 0
        return self._go('start', 'подъезд базы к столу', now)

    def stop(self):
        return self._go('stop', 'остановлено оператором')

    def reset(self, robot_ok):
        if self.state not in (FAULT, DONE):
            return False, 'сброс допустим только из FAULT или DONE'
        if self.state == FAULT and not robot_ok:
            return False, 'причина отказа не устранена'
        self.retries = 0
        return self._go('reset', 'готов к новой миссии')

    def on_event(self, event, now, robot_ok=True):
        if not robot_ok and self.state not in (IDLE, DONE, FAULT):
            return self._go('fault', 'отказ: потеряна готовность робота')
        if self.state == VERIFY_GRASP and event == 'grasp_failed':
            if self.retries < self.max_retries:
                self.retries += 1
                return self._go('grasp_retry', 'повторная попытка захвата (%d/%d)' % (self.retries, self.max_retries), now)
            return self._go('fault', 'отказ: исчерпаны попытки захвата (%d)' % self.max_retries)
        return self._go(event, 'переход по %s' % event, now)

    def tick(self, now, robot_ok, reason=''):
        if self.state in (IDLE, DONE, FAULT):
            return
        if not robot_ok:
            self._go('fault', 'отказ: %s' % (reason or 'робот не готов'))
            return
        if self._deadline is not None and now > self._deadline:
            self._go('fault', 'отказ: тайм-аут в состоянии %s' % self.state)