# RCJJ Rescue Line Entry / LEGO SPIKE Prime
# main.py ver.1.0.1-review
# 実機未検証。CFG内のTODO実測値を確認してから使用してください。
# SPIKE App 3の実行環境/API互換性も実機で確認してください。

import time
import math
from hub import port, motion_sensor, light, light_matrix, button
import motor
import color_sensor
import force_sensor
import color

MODE = "RUN"# RUN / DIAG_SENSOR / DIAG_MOTOR / DIAG_TURN


class CFG:
    VERSION = "1.0.1-review"
    DEBUG = False

    P_MR = port.A
    P_ML = port.B
    P_CS_R = port.C
    P_CS_L = port.D
    P_CS_C = port.E
    P_BUMP = port.F

    # TODO: 実機で必ず測定
    SIGN_L = 1
    SIGN_R = -1
    DEG_PER_MM = 3.8
    TRACK_MM = 130.0
    X_L = -20.0
    X_R = 20.0
    Y_C = 100.0

    LOOP_MS = 10
    V_LIMIT = 450
    V_LINE = 280
    V_SLOW = 170
    V_SEARCH = 160
    V_TURN = 140
    V_BACK = 140
    KH = 2.0
    KH_MAX = 70
    KP = 8.0
    KD = 0.30
    STEER_MAX = 220
    LOST_MS = 100
    LOST_ADVANCE_MM = 50
    SEARCH_DEG = 60
    TURN_TOL = 3.0
    TURN_TIMEOUT_MS = 5000

    WHITE = [70, 70, 70]
    BLACK = [10, 10, 10]
    SILVER = [85, 85, 85]
    SILVER_COUNT = 3
    LINE_FOUND_DARK = 0.45

    BUMP_CONFIRM_MS = 50
    BUMP_PITCH_LIMIT = 10
    BACK_MM = 50
    AVOID_SIDE_MM = 120
    AVOID_FORWARD_MM = 180
    AVOID_MAX_TRIES = 2

    ZONE_ENTER_MM = 150
    LANE_MM = 80
    LANE_LENGTH_MM = 700
    MAX_LANES = 8
    SEARCH_MAX_MS = 120000
    RUN_MAX_MS = 360000

    # 色判定は仮値。公式ルールと実測で要調整
    VICT_CONFIRM = 4
    VICT_RECHECK_N = 6
    VICT_RECHECK_OK = 4
    GREEN_G_RATIO = 0.40
    GREEN_G_OVER_R = 1.12
    RGB_MIN_SUM = 100
    BLACK_DARK = 0.68
    VICT_DEDUP_MM = 100

    EXIT_SEARCH_MM = 1000
    EXIT_CLEAR_MM = 180


def log(*args):
    if CFG.DEBUG:
        print(*args)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap180(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a


def ms():
    return time.ticks_ms()


def elapsed(t):
    return time.ticks_diff(time.ticks_ms(), t)


def pause(n):
    time.sleep_ms(int(n))


class RobotError(Exception):
    pass


def stop():
    for p in (CFG.P_ML, CFG.P_MR):
        try:
            motor.stop(p)
        except Exception:
            pass


def drive(left, right):
    left = clamp(left, -CFG.V_LIMIT, CFG.V_LIMIT)
    right = clamp(right, -CFG.V_LIMIT, CFG.V_LIMIT)
    motor.run(CFG.P_ML, int(left * CFG.SIGN_L))
    motor.run(CFG.P_MR, int(right * CFG.SIGN_R))


def set_lamp(value):
    try:
        if value == "R":
            light.color(light.POWER, color.RED)
        elif value == "G":
            light.color(light.POWER, color.GREEN)
        else:
            light.color(light.POWER, color.BLACK)
    except Exception:
        pass


def wait_button():
    while True:
        l = button.pressed(button.LEFT)
        r = button.pressed(button.RIGHT)
        if l or r:
            while button.pressed(button.LEFT) or button.pressed(button.RIGHT):
                pause(20)
            pause(100)
            return "L" if l else "R"
        pause(20)


class Calibration:
    def __init__(self):
        self.white = list(CFG.WHITE)
        self.black = list(CFG.BLACK)
        self.silver = list(CFG.SILVER)

    def dark(self, vals):
        result = []
        for i, v in enumerate(vals):
            span = max(5, self.white[i] - self.black[i])
            result.append(clamp(1 - (v - self.black[i]) / span, 0, 1))
        return result

    def is_silver(self, i, value):
        # 白と銀の差が小さすぎる場合は銀判定を無効にする
        if self.silver[i] <= self.white[i] + 3:
            return False
        return value >= (self.white[i] + self.silver[i]) / 2


class Sensors:
    def __init__(self, cal):
        self.cal = cal
        self.last = (50, 50, 50)
        self.fail = 0
        self.bump_t0 = None

    def read(self):
        try:
            vals = (
                color_sensor.reflection(CFG.P_CS_L),
                color_sensor.reflection(CFG.P_CS_C),
                color_sensor.reflection(CFG.P_CS_R),
            )
            if any(v < 0 or v > 100 for v in vals):
                raise ValueError("reflection range")
            self.last = vals
            self.fail = 0
        except Exception:
            self.fail += 1
            if self.fail >= 10:
                raise RobotError("COLOR_SENSOR_READ")
        return self.last

    def rgb(self, i):
        ports = (CFG.P_CS_L, CFG.P_CS_C, CFG.P_CS_R)
        try:
            r, g, b, _ = color_sensor.rgbi(ports[i])
            return r, g, b
        except Exception:
            return 0, 0, 0

    def bumper(self):
        try:
            pressed = force_sensor.pressed(CFG.P_BUMP)
        except Exception:
            raise RobotError("BUMPER_READ")
        if pressed:
            if self.bump_t0 is None:
                self.bump_t0 = ms()
            return elapsed(self.bump_t0) >= CFG.BUMP_CONFIRM_MS
        self.bump_t0 = None
        return False

    def victim_kind(self, vals):
        dark = self.cal.dark(vals)
        kinds = []
        for i in range(3):
            if dark[i] < 0.18:
                continue
            r, g, b = self.rgb(i)
            total = r + g + b
            if total >= CFG.RGB_MIN_SUM:
                if g / total >= 0.40 and g > r * CFG.GREEN_G_OVER_R:
                    kinds.append("G")
                    continue
            if dark[i] >= CFG.BLACK_DARK:
                kinds.append("K")
        if "G" in kinds and "K" in kinds:
            return None
        if "G" in kinds:
            return "G"
        if "K" in kinds:
            return "K"
        return None


class Pose:
    def __init__(self):
        self.heading = 0.0
        self.pitch = 0.0
        self.x = 0.0
        self.y = 0.0
        self.travel = 0.0
        self.gyro_ok = True
        self.last_yaw = None
        self.glitches = 0
        self.el = motor.relative_position(CFG.P_ML) * CFG.SIGN_L
        self.er = motor.relative_position(CFG.P_MR) * CFG.SIGN_R

    def update(self):
        nl = motor.relative_position(CFG.P_ML) * CFG.SIGN_L
        nr = motor.relative_position(CFG.P_MR) * CFG.SIGN_R
        dl = (nl - self.el) / CFG.DEG_PER_MM
        dr = (nr - self.er) / CFG.DEG_PER_MM
        self.el, self.er = nl, nr
        ds = (dl + dr) / 2
        dh = (dr - dl) / CFG.TRACK_MM * 57.29578

        if self.gyro_ok:
            try:
                yaw, pitch, _roll = motion_sensor.tilt_angles()
                yaw /= 10
                self.pitch = pitch / 10
                if self.last_yaw is None:
                    self.last_yaw = yaw
                else:
                    dg = wrap180(yaw - self.last_yaw)
                    self.last_yaw = yaw
                    if abs(dg) > 35:
                        self.glitches += 1
                        if self.glitches >= 4:
                            self.gyro_ok = False
                    else:
                        self.glitches = 0
                        dh = dg
            except Exception:
                self.gyro_ok = False

        self.heading += dh
        a = (self.heading - dh / 2) * math.pi / 180
        self.x += ds * math.cos(a)
        self.y += ds * math.sin(a)
        self.travel += ds


class Robot:
    def __init__(self):
        self.cal = Calibration()
        self.s = Sensors(self.cal)
        self.p = Pose()
        self.started = ms()
        self.zone_started = 0
        self.zone_heading = 0
        self.zone_origin = (0, 0)
        self.in_zone = False
        self.silver_count = 0
        self.line_count = 0
        self.victim_kind_now = None
        self.victim_count = 0
        self.victims = []

    def guard(self):
        if elapsed(self.started) > CFG.RUN_MAX_MS:
            raise RobotError("RUN_TIMEOUT")

    def straight(self, distance, velocity, heading=None, callback=None):
        if heading is None:
            heading = self.p.heading
        sign = 1 if distance >= 0 else -1
        target = abs(distance)
        self.p.update()
        start = self.p.travel
        t0 = ms()
        timeout = max(3000, int(target * CFG.DEG_PER_MM / max(40, velocity) * 3000))
        try:
            while abs(self.p.travel - start) < target:
                self.guard()
                self.p.update()
                if callback:
                    result = callback()
                    if result:
                        return result
                error = wrap180(heading - self.p.heading)
                correction = clamp(CFG.KH * error, -CFG.KH_MAX, CFG.KH_MAX)
                v = velocity * sign
                drive(v - correction, v + correction)
                if elapsed(t0) > timeout:
                    raise RobotError("STRAIGHT_TIMEOUT")
                pause(CFG.LOOP_MS)
            return "DONE"
        finally:
            stop()
            self.p.update()

    def turn_to(self, target):
        t0 = ms()
        stable = 0
        while True:
            self.guard()
            self.p.update()
            error = wrap180(target - self.p.heading)
            if abs(error) <= CFG.TURN_TOL:
                stable += 1
                stop()
                if stable >= 4:
                    return
            else:
                stable = 0
                speed = clamp(abs(error) * 4, 70, CFG.V_TURN)
                sign = 1 if error > 0 else -1
                drive(-speed * sign, speed * sign)
            if elapsed(t0) > CFG.TURN_TIMEOUT_MS:
                stop()
                raise RobotError("TURN_TIMEOUT")
            pause(CFG.LOOP_MS)

    def silver_or_line(self):
        vals = self.s.read()
        dark = self.cal.dark(vals)
        self.silver_count = self.silver_count + 1 if self.cal.is_silver(1, vals[1]) else 0
        if self.silver_count >= CFG.SILVER_COUNT:
            return "SILVER"
        self.line_count = self.line_count + 1 if max(dark) >= CFG.LINE_FOUND_DARK else 0
        return "LINE" if self.line_count >= 2 else None

    def line_follow(self):
        last_error = 0.0
        last_t = ms()
        lost_t0 = None
        while True:
            self.guard()
            self.p.update()
            vals = self.s.read()
            dark = self.cal.dark(vals)

            self.silver_count = self.silver_count + 1 if self.cal.is_silver(1, vals[1]) else 0
            if self.silver_count >= CFG.SILVER_COUNT:
                stop()
                return "SILVER"

            if abs(self.p.pitch) < CFG.BUMP_PITCH_LIMIT and self.s.bumper():
                stop()
                return "OBSTACLE"

            if max(dark) < 0.18:
                if lost_t0 is None:
                    lost_t0 = ms()
                elif elapsed(lost_t0) >= CFG.LOST_MS:
                    stop()
                    return "LOST"
            else:
                lost_t0 = None

            # 左右センサーの横位置を使用。中央センサーはx=0として分母に含める。
            total = dark[0] + dark[2] + 0.6 * dark[1]
            if total > 0.08:
                lateral = (CFG.X_L * dark[0] + CFG.X_R * dark[2]) / total
                error = -lateral
            else:
                error = last_error

            t = ms()
            dt = max(0.01, elapsed(last_t) / 1000)
            derivative = (error - last_error) / dt
            last_t = t
            steer = clamp(CFG.KP * error + CFG.KD * derivative,
                        -CFG.STEER_MAX, CFG.STEER_MAX)
            last_error = error
            velocity = CFG.V_LINE if abs(error) < 12 else CFG.V_SLOW
            if abs(self.p.pitch) > 6:
                velocity = min(velocity, CFG.V_SLOW)
            drive(velocity - steer, velocity + steer)
            pause(CFG.LOOP_MS)

    def recover_line(self):
        self.p.update()
        h = self.p.heading
        result = self.straight(CFG.LOST_ADVANCE_MM, CFG.V_SEARCH, h, self.silver_or_line)
        if result in ("LINE", "SILVER"):
            return result
        for direction in (1, -1):
            target = h + direction * CFG.SEARCH_DEG
            self.turn_to(target)
            self.line_count = 0
            t0 = ms()
            while elapsed(t0) < 2000:
                vals = self.s.read()
                dark = self.cal.dark(vals)
                if self.cal.is_silver(1, vals[1]):
                    self.silver_count += 1
                    if self.silver_count >= CFG.SILVER_COUNT:
                        return "SILVER"
                else:
                    self.silver_count = 0
                self.line_count = self.line_count + 1 if max(dark) >= CFG.LINE_FOUND_DARK else 0
                if self.line_count >= 2:
                    return "LINE"
                self.p.update()
                error = wrap180(target - self.p.heading)
                speed = clamp(abs(error) * 3, 60, CFG.V_TURN)
                sign = 1 if error > 0 else -1
                drive(-speed * sign, speed * sign)
                pause(CFG.LOOP_MS)
            stop()
            self.turn_to(h)
        raise RobotError("LINE_NOT_FOUND")

    def avoid_obstacle(self):
        h = self.p.heading
        for attempt in range(CFG.AVOID_MAX_TRIES):
            side = 1 if attempt == 0 else -1
            self.straight(-CFG.BACK_MM, CFG.V_BACK, h)
            self.turn_to(h + side * 90)
            self.straight(CFG.AVOID_SIDE_MM, CFG.V_SEARCH, h + side * 90)
            self.turn_to(h)
            result = self.straight(CFG.AVOID_FORWARD_MM, CFG.V_SEARCH, h,
                                lambda: "BUMP" if self.s.bumper() else None)
            if result != "BUMP":
                self.turn_to(h - side * 90)
                result = self.straight(CFG.AVOID_SIDE_MM + 100, CFG.V_SEARCH,
                                    h - side * 90, self.silver_or_line)
                self.turn_to(h)
                if result in ("LINE", "SILVER"):
                    return result
        raise RobotError("OBSTACLE_ROUTE_FAILED")

    def confirm_side_silver(self):
        vals = self.s.read()
        self.line_count = self.line_count + 1 if (
            self.cal.is_silver(0, vals[0]) or self.cal.is_silver(2, vals[2])
        ) else 0
        return "CONFIRMED" if self.line_count >= 2 else None

    def enter_zone(self):
        h = self.p.heading
        self.line_count = 0
        result = self.straight(60, CFG.V_SLOW, h, self.confirm_side_silver)
        if result != "CONFIRMED":
            return "LINE"
        self.straight(CFG.ZONE_ENTER_MM, CFG.V_SLOW, h)
        self.p.update()
        a = h * math.pi / 180
        self.zone_origin = (
            self.p.x - CFG.ZONE_ENTER_MM * math.cos(a),
            self.p.y - CFG.ZONE_ENTER_MM * math.sin(a)
        )
        self.zone_heading = h
        self.zone_started = ms()
        self.in_zone = True
        self.victims = []
        return "SEARCH"

    def victim_callback(self):
        if elapsed(self.zone_started) > CFG.SEARCH_MAX_MS:
            return "TIME"
        vals = self.s.read()
        kind = self.s.victim_kind(vals)
        if kind is None:
            self.victim_kind_now = None
            self.victim_count = 0
            return None
        if kind == self.victim_kind_now:
            self.victim_count += 1
        else:
            self.victim_kind_now = kind
            self.victim_count = 1
        return "VICTIM" if self.victim_count >= CFG.VICT_CONFIRM else None

    def sensor_world(self):
        a = self.p.heading * math.pi / 180
        return self.p.x + CFG.Y_C * math.cos(a), self.p.y + CFG.Y_C * math.sin(a)

    def handle_victim(self):
        stop()
        kind = self.victim_kind_now
        pause(200)
        votes = 0
        for _ in range(CFG.VICT_RECHECK_N):
            if self.s.victim_kind(self.s.read()) == kind:
                votes += 1
            pause(40)
        wx, wy = self.sensor_world()
        for vx, vy, _ in self.victims:
            if (vx - wx) ** 2 + (vy - wy) ** 2 < CFG.VICT_DEDUP_MM ** 2:
                self.victim_kind_now = None
                self.victim_count = 0
                return
        if votes >= CFG.VICT_RECHECK_OK:
            # 合図回数・色は2026公式ルールに合わせて要確認
            for _ in range(5):
                set_lamp("G" if kind == "G" else "R")
                pause(250)
                set_lamp(None)
                pause(250)
            self.victims.append((wx, wy, kind))
        else:
            self.victims.append((wx, wy, "?"))
        self.victim_kind_now = None
        self.victim_count = 0

    def scan(self, distance, heading):
        remaining = distance
        while remaining > 10:
            before = self.p.travel
            result = self.straight(remaining, CFG.V_SEARCH, heading, self.victim_callback)
            remaining -= abs(self.p.travel - before)
            if result == "VICTIM":
                self.handle_victim()
                continue
            if result == "TIME":
                return "TIME"
            return "DONE"
        return "DONE"

    def search_zone(self):
        if not self.in_zone:
            raise RobotError("NOT_IN_ZONE")
        h = self.zone_heading
        for lane in range(CFG.MAX_LANES):
            if elapsed(self.zone_started) > CFG.SEARCH_MAX_MS:
                break
            if self.scan(CFG.LANE_LENGTH_MM, h) == "TIME":
                break
            self.straight(-40, CFG.V_BACK, h)
            side = 1 if lane % 2 == 0 else -1
            self.turn_to(h + side * 90)
            if self.scan(CFG.LANE_MM, h + side * 90) == "TIME":
                break
            h += 180
            self.turn_to(h)
        return "EXIT"

    def exit_callback(self):
        vals = self.s.read()
        self.silver_count = self.silver_count + 1 if self.cal.is_silver(1, vals[1]) else 0
        return "TAPE" if self.silver_count >= 2 else None

    def exit_zone(self):
        h = self.zone_heading + 180
        self.turn_to(h)
        self.silver_count = 0
        result = self.straight(CFG.EXIT_SEARCH_MM, CFG.V_SEARCH, h, self.exit_callback)
        if result != "TAPE":
            raise RobotError("EXIT_TAPE_NOT_FOUND")
        self.straight(CFG.EXIT_CLEAR_MM, CFG.V_SLOW, h)
        return "DONE"

    def sample_reflection(self, p):
        values = []
        for _ in range(20):
            values.append(color_sensor.reflection(p))
            pause(15)
        return sum(values) / len(values)

    def calibrate(self):
        ports = (CFG.P_CS_L, CFG.P_CS_C, CFG.P_CS_R)
        for i, label in enumerate(("左", "中央", "右")):
            print(label, "センサーを白床へ。左=測定 / 右=スキップ")
            if wait_button() == "L":
                self.cal.white[i] = self.sample_reflection(ports[i])
            print(label, "センサーを黒ラインへ。左=測定 / 右=スキップ")
            if wait_button() == "L":
                self.cal.black[i] = self.sample_reflection(ports[i])
            print(label, "センサーを銀テープへ。左=測定 / 右=スキップ")
            if wait_button() == "L":
                self.cal.silver[i] = self.sample_reflection(ports[i])
        print("WHITE", self.cal.white)
        print("BLACK", self.cal.black)
        print("SILVER", self.cal.silver)

    def run(self):
        self.started = ms()
        state = "LINE"
        try:
            while state != "DONE":
                self.guard()
                log("STATE", state)
                if state == "LINE":
                    state = self.line_follow()
                elif state == "LOST":
                    state = self.recover_line()
                elif state == "OBSTACLE":
                    state = self.avoid_obstacle()
                elif state == "SILVER":
                    state = self.enter_zone()
                elif state == "SEARCH":
                    state = self.search_zone()
                elif state == "EXIT":
                    state = self.exit_zone()
                else:
                    raise RobotError("BAD_STATE:" + str(state))
            return "DONE"
        except RobotError as e:
            print("STOP:", e)
            return str(e)
        except Exception as e:
            print("EXCEPTION:", repr(e))
            return "EXCEPTION"
        finally:
            stop()
            set_lamp(None)


def diag_sensor():
    r = Robot()
    while True:
        vals = r.s.read()
        print("L/C/R", vals, "dark", r.cal.dark(vals),
            "RGB-C", r.s.rgb(1), "bump", force_sensor.pressed(CFG.P_BUMP))
        pause(250)


def diag_motor():
    print("左モーターを低速で短く動かします")
    motor.run(CFG.P_ML, int(120 * CFG.SIGN_L))
    pause(500)
    stop()
    pause(300)
    print("右モーターを低速で短く動かします")
    motor.run(CFG.P_MR, int(120 * CFG.SIGN_R))
    pause(500)
    stop()
    print("前進方向とSIGN_L/SIGN_Rを確認してください")


def diag_turn():
    r = Robot()
    for _ in range(4):
        r.turn_to(r.p.heading + 90)
        print("heading", r.p.heading, "gyro_ok", r.p.gyro_ok)
        pause(500)
    stop()


def main():
    stop()
    set_lamp(None)
    if MODE == "DIAG_SENSOR":
        diag_sensor()
        return
    if MODE == "DIAG_MOTOR":
        diag_motor()
        return
    if MODE == "DIAG_TURN":
        diag_turn()
        return

    robot = Robot()
    while True:
        print("RCJJ Rescue Line", CFG.VERSION)
        print("左=スタート / 右=校正")
        if wait_button() == "L":
            robot.calibrate()
        else:
            result = robot.run()
            print("RESULT:", result)
            print("左ボタンで再スタート")
            wait_button()


try:
    main()
finally:
    stop()
    set_lamp(None)
