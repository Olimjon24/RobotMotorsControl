#!/usr/bin/env python3
"""
Управление двигателями робота (дифференциальный привод, H-мост L298N/TB6612).

Что нового в этой ветке:
  * три профиля изменения скорости: none / linear / scurve
    (scurve — с ограничением рывка, без резких толчков и без перерегулирования);
  * разбор текстовых команд с валидацией (parse_command) и режим REPL;
  * клавиатура: WASD и стрелки, +/- меняют масштаб скорости, режим «удержания»;
  * аргументы командной строки, логирование, безопасное завершение по сигналам.

Запуск:
  python3 robot_motors.py keyboard [--ramp scurve] [--hold]
  python3 robot_motors.py repl
  python3 robot_motors.py demo
"""

import argparse
import logging
import math
import signal
import threading
import time
from dataclasses import dataclass
from typing import Optional

log = logging.getLogger("robot")

# ---------------------------------------------------------------- Конфигурация
LEFT_PINS = {"in1": 17, "in2": 27, "pwm": 18}    # BCM-пины левого мотора
RIGHT_PINS = {"in1": 22, "in2": 23, "pwm": 13}   # BCM-пины правого мотора

MAX_ACCEL = 2.0      # макс. ускорение, (ед. скорости)/с
MAX_JERK = 8.0       # макс. рывок, (ед. скорости)/с^2 — только для scurve
BRAKE_MARGIN = 0.5   # доля рывка, закладываемая в торможение (0..1)
DEADBAND = 0.15      # минимальный ШИМ, при котором мотор трогается
WATCHDOG_SEC = 0.5   # нет команд дольше — аварийная остановка
LOOP_HZ = 50
RAMP_MODES = ("none", "linear", "scurve")

# ------------------------------------------------------------------ Аппаратура
try:
    from gpiozero import DigitalOutputDevice, PWMOutputDevice
    HARDWARE = True
except Exception:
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


# ------------------------------------------------------------------------ Мотор
class Motor:
    """Один DC-мотор за H-мостом с настраиваемым профилем разгона."""

    def __init__(self, in1, in2, pwm, name="motor", inverted=False,
                 ramp="scurve", max_accel=MAX_ACCEL, max_jerk=MAX_JERK):
        self.name = name
        self.inverted = inverted
        self.max_accel = max_accel
        self.max_jerk = max_jerk
        self._in1 = DigitalOutputDevice(in1)
        self._in2 = DigitalOutputDevice(in2)
        self._pwm = PWMOutputDevice(pwm, frequency=1000)
        self.target = 0.0
        self.current = 0.0
        self._accel = 0.0
        self.ramp = "scurve"
        self.set_ramp(ramp)
        self._apply(0.0)

    def set_ramp(self, mode):
        if mode not in RAMP_MODES:
            raise ValueError(f"ramp must be one of {RAMP_MODES}, got {mode!r}")
        self.ramp = mode

    def set_speed(self, speed):
        self.target = clamp(speed)

    def stop(self, immediate=True):
        self.target = 0.0
        if immediate:
            self.current = 0.0
            self._accel = 0.0
            self._apply(0.0)

    def update(self, dt):
        """Продвинуть current к target согласно профилю; вызывать в цикле."""
        if self.ramp == "none":
            self.current = self.target
        elif self.ramp == "linear":
            step = self.max_accel * dt
            self.current += clamp(self.target - self.current, -step, step)
        else:
            self._update_scurve(dt)
        self._apply(self.current)

    def _update_scurve(self, dt):
        """Ограничение рывка: ускорение само нарастает/спадает плавно.

        Желаемое ускорение ~ sqrt(2*k*jerk*|ошибка|) приводит скорость к цели с
        нулевым ускорением. Коэффициент k < 1 закладывает запас по рывку на
        торможение, иначе из-за дискретизации по времени возникает перерегулирование.
        """
        err = self.target - self.current
        if abs(err) < 3e-3 and abs(self._accel) < 0.1:
            self.current, self._accel = self.target, 0.0
            return
        wanted = math.copysign(
            min(self.max_accel, math.sqrt(2.0 * BRAKE_MARGIN * self.max_jerk * abs(err))), err)
        max_da = self.max_jerk * dt
        self._accel += clamp(wanted - self._accel, -max_da, max_da)
        self.current = clamp(self.current + self._accel * dt)

    def _apply(self, speed):
        if self.inverted:
            speed = -speed
        mag = abs(speed)
        if mag < 0.01:
            self._in1.off(); self._in2.off()
            self._pwm.value = 0.0
            return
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


# --------------------------------------------------------------------- Платформа
class DriveBase:
    """Дифференциальная платформа с фоновым потоком и watchdog."""

    def __init__(self, left: Motor, right: Motor, watchdog=WATCHDOG_SEC):
        self.left, self.right = left, right
        self.watchdog = watchdog        # None — отключить
        self._last_cmd = time.monotonic()
        self._running = True
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def set_ramp(self, mode):
        with self._lock:
            self.left.set_ramp(mode)
            self.right.set_ramp(mode)

    def drive(self, speed, turn=0.0):
        """speed: вперёд(+)/назад(-); turn: вправо(+)/влево(-)."""
        left, right = speed + turn, speed - turn
        peak = max(abs(left), abs(right), 1.0)
        with self._lock:
            self.left.set_speed(left / peak)
            self.right.set_speed(right / peak)
            self._last_cmd = time.monotonic()

    def forward(self, speed=0.6):    self.drive(abs(speed), 0)
    def backward(self, speed=0.6):   self.drive(-abs(speed), 0)
    def turn_left(self, speed=0.5):  self.drive(0, -abs(speed))
    def turn_right(self, speed=0.5): self.drive(0, abs(speed))

    def stop(self, immediate=True):
        """immediate=False — плавное торможение по текущему профилю."""
        with self._lock:
            self.left.stop(immediate)
            self.right.stop(immediate)
            self._last_cmd = time.monotonic()

    def timed(self, speed, turn, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.drive(speed, turn)
            time.sleep(1 / LOOP_HZ)
        self.stop(immediate=False)

    def wait_until_stopped(self, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if abs(self.left.current) + abs(self.right.current) < 0.01:
                return True
            time.sleep(0.02)
        return False

    def _loop(self):
        prev = time.monotonic()
        while self._running:
            now = time.monotonic()
            dt, prev = now - prev, now
            with self._lock:
                if self.watchdog and now - self._last_cmd > self.watchdog:
                    self.left.target = self.right.target = 0.0
                self.left.update(dt)
                self.right.update(dt)
            time.sleep(1 / LOOP_HZ)

    def close(self):
        self._running = False
        self._thread.join(timeout=1)
        self.left.close(); self.right.close()


# ---------------------------------------------------------- Обработка ввода
@dataclass
class Command:
    action: str                       # drive | stop | ramp | scale | quit | help
    speed: float = 0.0
    turn: float = 0.0
    duration: Optional[float] = None
    arg: Optional[str] = None


HELP = """Команды:
  fwd|f [v] [сек]     вперёд          back|b [v] [сек]   назад
  left|l [v] [сек]    влево на месте  right|r [v] [сек]  вправо на месте
  drive <v> <t> [сек] скорость v и поворот t (-1..1)
  stop|s              стоп            ramp <none|linear|scurve>
  scale <0.1..1>      масштаб скорости   help | quit
  v — скорость 0..1 (по умолчанию 0.6), сек — длительность (0..60]"""


def _num(token, name, lo, hi):
    try:
        value = float(token)
    except ValueError:
        raise ValueError(f"{name}: '{token}' не число") from None
    if not (lo <= value <= hi) or math.isnan(value):
        raise ValueError(f"{name}: {value} вне диапазона [{lo}, {hi}]")
    return value


def parse_command(text: str, default_speed=0.6) -> Command:
    """Разобрать строку команды. Бросает ValueError с понятным сообщением."""
    parts = text.strip().lower().split()
    if not parts:
        raise ValueError("пустая команда (help — список команд)")
    name, args = parts[0], parts[1:]

    def dur(i):
        return _num(args[i], "сек", 1e-3, 60.0) if len(args) > i else None

    def spd(i):
        return _num(args[i], "скорость", 0.0, 1.0) if len(args) > i else default_speed

    if name in ("fwd", "f"):
        return Command("drive", speed=spd(0), duration=dur(1))
    if name in ("back", "b"):
        return Command("drive", speed=-spd(0), duration=dur(1))
    if name in ("left", "l"):
        return Command("drive", turn=-spd(0), duration=dur(1))
    if name in ("right", "r"):
        return Command("drive", turn=spd(0), duration=dur(1))
    if name == "drive":
        if len(args) < 2:
            raise ValueError("drive <скорость> <поворот> [сек]")
        return Command("drive", speed=_num(args[0], "скорость", -1, 1),
                       turn=_num(args[1], "поворот", -1, 1), duration=dur(2))
    if name in ("stop", "s"):
        return Command("stop")
    if name == "ramp":
        if not args or args[0] not in RAMP_MODES:
            raise ValueError(f"ramp <{'|'.join(RAMP_MODES)}>")
        return Command("ramp", arg=args[0])
    if name == "scale":
        if not args:
            raise ValueError("scale <0.1..1>")
        return Command("scale", speed=_num(args[0], "масштаб", 0.1, 1.0))
    if name in ("quit", "q", "exit"):
        return Command("quit")
    if name in ("help", "?"):
        return Command("help")
    raise ValueError(f"неизвестная команда '{name}' (help — список команд)")


def execute(robot: DriveBase, cmd: Command) -> None:
    if cmd.action == "drive":
        if cmd.duration:
            robot.timed(cmd.speed, cmd.turn, cmd.duration)
        else:
            robot.drive(cmd.speed, cmd.turn)
    elif cmd.action == "stop":
        robot.stop(immediate=False)
    elif cmd.action == "ramp":
        robot.set_ramp(cmd.arg)
    elif cmd.action == "help":
        print(HELP)


def repl(robot: DriveBase):
    """Текстовый режим: команда без длительности продолжается до `stop`."""
    robot.watchdog = None
    print(HELP)
    scale = 1.0
    while True:
        try:
            line = input("robot> ")
        except EOFError:
            break
        try:
            cmd = parse_command(line)
        except ValueError as e:
            print("Ошибка:", e)
            continue
        if cmd.action == "quit":
            break
        if cmd.action == "scale":
            scale = cmd.speed
            print(f"Масштаб скорости: {scale:.1f}")
            continue
        if cmd.action == "drive":
            cmd.speed *= scale
            cmd.turn *= scale
        execute(robot, cmd)


# Клавиши: (скорость, поворот). Стрелки приходят как ESC [ A/B/C/D.
KEYMAP = {
    "w": (1.0, 0.0), "s": (-1.0, 0.0), "a": (0.0, -1.0), "d": (0.0, 1.0),
    "\x1b[A": (1.0, 0.0), "\x1b[B": (-1.0, 0.0),
    "\x1b[D": (0.0, -1.0), "\x1b[C": (0.0, 1.0),
}


def tokenize_keys(data: str):
    """Разбить поток символов на клавиши, склеивая escape-последовательности."""
    i = 0
    while i < len(data):
        if data[i] == "\x1b" and data[i:i + 3] in KEYMAP:
            yield data[i:i + 3]; i += 3
        elif data[i] == "\x1b" and data[i:i + 2] == "\x1b[":
            i += 2                       # неизвестная CSI-последовательность:
            while i < len(data) and not ("@" <= data[i] <= "~"):
                i += 1                   # пропустить параметры
            i += 1                       # и завершающий символ
        else:
            yield data[i].lower(); i += 1


def keyboard_control(robot: DriveBase, hold=False, base_speed=0.7):
    """WASD/стрелки. +/- — масштаб, пробел — плавный стоп, x — аварийный, q — выход.

    hold=False: команда «залипает» до пробела (watchdog обновляется циклом).
    hold=True : робот едет, пока клавиша удерживается (сработает watchdog).
    """
    import os, sys, termios, tty, select

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    scale, cmd = 1.0, (0.0, 0.0)
    robot.watchdog = 0.7 if hold else WATCHDOG_SEC
    print("w/a/s/d или стрелки, +/- скорость, пробел стоп, x аварийный стоп, q выход")
    try:
        tty.setcbreak(fd)
        while True:
            if select.select([sys.stdin], [], [], 1 / LOOP_HZ)[0]:
                data = os.read(fd, 16).decode(errors="ignore")
                for key in tokenize_keys(data):
                    if key == "q":
                        return
                    if key == "x":
                        cmd = (0.0, 0.0); robot.stop(immediate=True)
                    elif key == " ":
                        cmd = (0.0, 0.0); robot.stop(immediate=False)
                    elif key in "+=":
                        scale = min(1.0, scale + 0.1)
                    elif key in "-_":
                        scale = max(0.1, scale - 0.1)
                    elif key in KEYMAP:
                        cmd = KEYMAP[key]
                        robot.drive(cmd[0] * base_speed * scale,
                                    cmd[1] * base_speed * scale)
            elif not hold and cmd != (0.0, 0.0):
                robot.drive(cmd[0] * base_speed * scale, cmd[1] * base_speed * scale)
            print(f"\rL={robot.left.current:+.2f} R={robot.right.current:+.2f} "
                  f"scale={scale:.1f} ramp={robot.left.ramp}   ", end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()


def demo(robot: DriveBase):
    robot.timed(0.6, 0.0, 1.5); robot.wait_until_stopped()
    robot.timed(0.0, 0.6, 1.0); robot.wait_until_stopped()
    robot.timed(-0.5, 0.0, 1.0); robot.wait_until_stopped()


# ------------------------------------------------------------------------ main
def main(argv=None):
    p = argparse.ArgumentParser(description="Управление моторами робота")
    p.add_argument("mode", choices=("keyboard", "repl", "demo"), nargs="?",
                   default="keyboard")
    p.add_argument("--ramp", choices=RAMP_MODES, default="scurve")
    p.add_argument("--hold", action="store_true",
                   help="ехать только пока удерживается клавиша")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(levelname)s %(message)s")
    log.info("Режим: %s", "GPIO" if HARDWARE else "СИМУЛЯЦИЯ")

    robot = DriveBase(Motor(**LEFT_PINS, name="left", ramp=args.ramp),
                      Motor(**RIGHT_PINS, name="right", ramp=args.ramp))

    # SIGTERM (systemd, kill) тоже должен останавливать моторы
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        {"keyboard": lambda: keyboard_control(robot, hold=args.hold),
         "repl": lambda: repl(robot),
         "demo": lambda: demo(robot)}[args.mode]()
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.close()
        log.info("Моторы остановлены.")


if __name__ == "__main__":
    main()
#New code