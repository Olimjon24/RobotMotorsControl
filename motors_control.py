#!/usr/bin/env python3
"""
Управление двигателями робота (дифференциальный привод, H-мост L298N/TB6612).

Возможности:
  * класс Motor: скорость -1.0..1.0, плавный разгон/торможение, мёртвая зона;
  * класс DriveBase: движение вперёд/назад, повороты, дуги, остановка;
  * автоматическая остановка по тайм-ауту (watchdog) — защита при потере управления;
  * режим симуляции, если gpiozero/GPIO недоступны;
  * простое управление с клавиатуры (w/a/s/d, пробел — стоп, q — выход).

Запуск:  python3 robot_motors.py
"""

import threading
import time

# ---------------------------------------------------------------- Конфигурация
# Номера пинов BCM. Измените под свою схему подключения.
LEFT_PINS = {"in1": 17, "in2": 27, "pwm": 18}    # левый мотор
RIGHT_PINS = {"in1": 22, "in2": 23, "pwm": 13}   # правый мотор

MAX_ACCEL = 2.0      # макс. изменение скорости в секунду (1.0 = полный диапазон)
DEADBAND = 0.15      # минимальный ШИМ, при котором мотор начинает вращаться
WATCHDOG_SEC = 0.5   # если команд нет дольше — моторы останавливаются
LOOP_HZ = 50         # частота цикла управления

# ------------------------------------------------------------------ Аппаратура
try:
    from gpiozero import DigitalOutputDevice, PWMOutputDevice
    HARDWARE = True
except Exception:  # нет библиотеки или не Raspberry Pi
    HARDWARE = False

    class DigitalOutputDevice:  # заглушка для симуляции
        def __init__(self, pin): self.pin = pin; self.value = 0
        def on(self): self.value = 1
        def off(self): self.value = 0
        def close(self): pass

    class PWMOutputDevice(DigitalOutputDevice):
        def __init__(self, pin, frequency=1000): super().__init__(pin)


def clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


class Motor:
    """Один DC-мотор за H-мостом: два пина направления и один ШИМ."""

    def __init__(self, in1, in2, pwm, name="motor", inverted=False):
        self.name = name
        self.inverted = inverted
        self._in1 = DigitalOutputDevice(in1)
        self._in2 = DigitalOutputDevice(in2)
        self._pwm = PWMOutputDevice(pwm, frequency=1000)
        self.target = 0.0    # желаемая скорость
        self.current = 0.0   # фактическая (после ограничения ускорения)
        self._apply(0.0)

    def set_speed(self, speed):
        self.target = clamp(speed)

    def stop(self, immediate=True):
        self.target = 0.0
        if immediate:
            self.current = 0.0
            self._apply(0.0)

    def update(self, dt):
        """Плавно приблизить current к target; вызывать в цикле."""
        step = MAX_ACCEL * dt
        diff = self.target - self.current
        self.current += clamp(diff, -step, step)
        self._apply(self.current)

    def _apply(self, speed):
        if self.inverted:
            speed = -speed
        mag = abs(speed)
        if mag < 0.01:
            self._in1.off(); self._in2.off()
            self._pwm.value = 0.0
            return
        # Компенсация мёртвой зоны: растягиваем (0..1] на [DEADBAND..1]
        duty = DEADBAND + (1.0 - DEADBAND) * mag
        if speed > 0:
            self._in1.on(); self._in2.off()
        else:
            self._in1.off(); self._in2.on()
        self._pwm.value = clamp(duty, 0.0, 1.0)

    def close(self):
        self.stop()
        for d in (self._in1, self._in2, self._pwm):
            d.close()


class DriveBase:
    """Дифференциальная платформа с фоновым потоком управления."""

    def __init__(self, left: Motor, right: Motor):
        self.left, self.right = left, right
        self._last_cmd = time.monotonic()
        self._running = True
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # --- команды высокого уровня (speed, turn: -1.0..1.0) ---
    def drive(self, speed, turn=0.0):
        """speed: вперёд(+)/назад(-); turn: вправо(+)/влево(-)."""
        left = speed + turn
        right = speed - turn
        peak = max(abs(left), abs(right), 1.0)   # нормализация, чтобы не выйти за 1.0
        with self._lock:
            self.left.set_speed(left / peak)
            self.right.set_speed(right / peak)
            self._last_cmd = time.monotonic()

    def forward(self, speed=0.6):  self.drive(abs(speed), 0)
    def backward(self, speed=0.6): self.drive(-abs(speed), 0)
    def turn_left(self, speed=0.5):  self.drive(0, -abs(speed))
    def turn_right(self, speed=0.5): self.drive(0, abs(speed))

    def stop(self):
        with self._lock:
            self.left.stop(); self.right.stop()
            self._last_cmd = time.monotonic()

    def timed(self, speed, turn, seconds):
        """Выполнить движение заданное время и остановиться."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.drive(speed, turn)
            time.sleep(1 / LOOP_HZ)
        self.stop()

    # --- фоновый цикл: разгон и watchdog ---
    def _loop(self):
        prev = time.monotonic()
        while self._running:
            now = time.monotonic()
            dt, prev = now - prev, now
            with self._lock:
                if now - self._last_cmd > WATCHDOG_SEC:
                    self.left.target = self.right.target = 0.0
                self.left.update(dt)
                self.right.update(dt)
            time.sleep(1 / LOOP_HZ)

    def close(self):
        self._running = False
        self._thread.join(timeout=1)
        self.left.close(); self.right.close()


# ------------------------------------------------------------ Управление с клавиатуры
def keyboard_control(robot: DriveBase):
    import sys, termios, tty, select

    print("w/s — вперёд/назад, a/d — влево/вправо, пробел — стоп, q — выход")
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    keymap = {
        "w": (0.7, 0.0), "s": (-0.7, 0.0),
        "a": (0.0, -0.6), "d": (0.0, 0.6),
    }
    try:
        tty.setcbreak(fd)
        while True:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                ch = sys.stdin.read(1).lower()
                if ch == "q":
                    break
                if ch == " ":
                    robot.stop()
                elif ch in keymap:
                    robot.drive(*keymap[ch])
            print(f"\rL={robot.left.current:+.2f}  R={robot.right.current:+.2f}   ",
                  end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()


def main():
    print("Режим:", "аппаратный (GPIO)" if HARDWARE else "СИМУЛЯЦИЯ")
    left = Motor(**LEFT_PINS, name="left")
    right = Motor(**RIGHT_PINS, name="right")   # при необходимости inverted=True
    robot = DriveBase(left, right)
    try:
        # Демо-последовательность:
        robot.timed(0.6, 0.0, 1.5)    # вперёд 1.5 с
        robot.timed(0.0, 0.6, 1.0)    # поворот вправо на месте
        robot.timed(-0.5, 0.0, 1.0)   # назад
        keyboard_control(robot)       # затем ручное управление
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.close()
        print("Моторы остановлены.")


if __name__ == "__main__":
    main()