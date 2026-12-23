#!/usr/bin/env python3
import time
import math
from ev3dev2.motor import *
from ev3dev2.sound import Sound
from ev3dev2.button import Button
from ev3dev2.sensor import *
from ev3dev2.sensor.lego import *
from ev3dev2.sensor.virtual import *

motorA = LargeMotor(OUTPUT_A)
motorB = LargeMotor(OUTPUT_B)
left_motor = motorA
right_motor = motorB
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)
steering_drive = MoveSteering(OUTPUT_A, OUTPUT_B)

spkr = Sound()
btn = Button()
radio = Radio()
obtr = ObjectTracker()

color_sensor_in1 = ColorSensor(INPUT_1)
ultrasonic_sensor_in2 = UltrasonicSensor(INPUT_2)
gyro_sensor_in3 = GyroSensor(INPUT_3)
gps_sensor_in4 = GPSSensor(INPUT_4)
pen_in5 = Pen(INPUT_5)

motorC = LargeMotor(OUTPUT_C)

from ev3dev2.Training_Wheels import Training_Wheels
training_wheels = Training_Wheels(gps_sensor_in4, gyro_sensor_in3, steering_drive)

tank = tank_drive
ultra = ultrasonic_sensor_in2
gyro = gyro_sensor_in3
gps = gps_sensor_in4
sound = spkr

time.sleep(0.5)
gyro.reset()
time.sleep(0.5)

TIMEOUT_MISII = 600
TIMEOUT_POVOROT = 10.0

SPEED_DRIVE = 90
SPEED_TURN = 55
SCAN_SPEED = 40
CM_PER_SEC_PER_PCT = 0.52

EXPECTED_OBJECTS = 10

RING_R = 21.0
CUR_R = RING_R
RING_SPEED = 45
RING_K = 5.0
RING_TOTAL_DEG = 365.0
RING_TIMEOUT = 25.0
OBJ_HALF = 5.0

PEN_WIDTH_DEFAULT = 3

CAPTURE_TOL_R = 2.5
RING_KI = 1.0
RING_INT_MAX = 8.0
CAPTURE_TOL_ANG = 12.0
RING_R_MAX = 34.0
BLOB_MARGIN = 20.0
MAX_BLOB_RELOC = 2
CAPTURE_TIMEOUT = 8.0

AVOID_R = 16.0
MIN_HITS_SCAN = 1

MIN_DRAW_ARC = 180.0

HIT_STOP = 25.0
HIT_IGNORE_NEAR_C = 14.0

WALL_EST_LIMIT = 93.0
ARENA_INNER = 95.0
ARENA_WALL = 110.0
ULTRA_CONE = 12.0
NEIGHBOR_CLEAR = 12.0
MAX_DEFER = 3

MERGE_DIST = 25.0
GHOST_DIST = 12.0
SEG_JUMP = 6.0
MIN_HITS = 2

LOCATE_SPAN = 50.0
MAX_RELOC = 6

SCAN_POINTS = [
    (0, 0), (-50, 50), (50, 50), (50, -50), (-50, -50),
    (0, 55), (55, 0), (0, -55), (-55, 0)
]

HEADING_OFFSET = 0.0
CALIB_INTERVAL = 90.0

start_time = time.time()
targets = []
ringed = []
ghosts = []
fail_count = {}
retries = {}
prefer_dir = {}
defer_count = {}
blobs = []
hazards = []
late_pts = []
ring_integ_mem = 3.0
last_calib_time = time.time()
impossible = []
arcs = []

def clamp(val):
    return max(-100.0, min(100.0, float(val)))


def normalize_angle_diff(target, current):
    return (target - current + 180.0) % 360.0 - 180.0


def mission_time_left():
    return TIMEOUT_MISII - (time.time() - start_time)


def gps_pos():
    return float(gps.x), float(gps.y)


def beep():
    try:
        sound.beep()
    except Exception:
        pass


def pen_up(tag=""):
    try:
        pen_in5.up()
    except Exception:
        pass
    print(f"[ПЕРО] підняте {tag}")


def pen_down(tag=""):
    pen_in5.down()
    x, y = gps_pos()
    print(f"[ПЕРО] ОПУЩЕНЕ у ({x:.1f}, {y:.1f}) {tag}")


def set_pen_width_default():
    try:
        pen_in5.setWidth(PEN_WIDTH_DEFAULT)
        print(f"[ПЕРО] Товщина {PEN_WIDTH_DEFAULT} (для всіх об'єктів)")
        return True
    except Exception as e:
        print(f"[ПЕРО] !!! setWidth({PEN_WIDTH_DEFAULT}) не працює: {e}")
        return False


def print_diag():
    for nm, obj in (("Pen", pen_in5), ("ObjectTracker", obtr)):
        try:
            names = [n for n in dir(obj) if not n.startswith("_")]
            print(f"[ДІАГ] {nm}: " + ", ".join(names[:60]))
        except Exception as e:
            print(f"[ДІАГ] {nm}: недоступно ({e})")


def key_of(p):
    return (
        int(round(p[0] / 10.0)),
        int(round(p[1] / 10.0))
    )


def cm_seconds(cm, speed):
    return abs(cm) / (CM_PER_SEC_PER_PCT * speed)


def move_for(speed, seconds):
    tank.on_for_seconds(
        SpeedPercent(clamp(speed)),
        SpeedPercent(clamp(speed)),
        seconds,
        brake=True
    )


def move_cm(cm, speed=25):
    sign = 1.0 if cm >= 0 else -1.0
    move_for(sign * speed, cm_seconds(cm, speed))


def read_stable_distance(samples=5, delay=0.03):
    vals = []
    for _ in range(samples):
        vals.append(float(ultra.distance_centimeters))
        time.sleep(delay)
    return min(vals)


def read_start_position():
    xs, ys = [], []
    for _ in range(5):
        xs.append(float(gps.x))
        ys.append(float(gps.y))
        time.sleep(0.1)

    xs.sort()
    ys.sort()
    return xs[2], ys[2]


def moved_since(p0, a0):
    p = gps_pos()
    return (
        math.hypot(p[0] - p0[0], p[1] - p0[1]) >= 2.0
        or abs(float(gyro.angle) - a0) >= 4.0
    )


def unjam():
    tank.off()
    p0 = gps_pos()
    a0 = float(gyro.angle)

    moves = (
        (-35, -35, 0.6),
        (35, 35, 0.5),
        (-40, 25, 0.5),
        (25, -40, 0.5),
        (-40, -40, 0.9),
        (45, -45, 0.6),
        (-45, 45, 0.6),
    )

    for lm, rm, sec in moves:
        if mission_time_left() <= 0:
            break

        tank.on_for_seconds(
            SpeedPercent(lm),
            SpeedPercent(rm),
            sec,
            brake=True
        )

        if moved_since(p0, a0):
            print("[РОЗБЛОКУВАННЯ] Рух відновлено.")
            return True

    print("[РОЗБЛОКУВАННЯ] Не вдалося зрушити з місця.")
    return False


def ensure_mobile():
    p0 = gps_pos()
    a0 = float(gyro.angle)

    tank.on_for_seconds(
        SpeedPercent(30),
        SpeedPercent(-30),
        0.5,
        brake=True
    )

    if moved_since(p0, a0):
        print("[СТАРТ] Робот реагує на команди.")
        return True

    print("[СТАРТ] Робот не реагує на повороти — розблоковуємо.")
    return unjam()


def turn_relative(delta_deg):
    start_angle = float(gyro.angle)
    goal = start_angle + float(delta_deg)
    start = time.time()

    while time.time() - start < TIMEOUT_POVOROT:
        if mission_time_left() <= 0:
            tank.off()
            return False

        err = goal - float(gyro.angle)

        if abs(err) <= 1.5:
            tank.off()
            time.sleep(0.1)
            err2 = goal - float(gyro.angle)
            if abs(err2) <= 2.5:
                return True
            continue

        direction = 1.0 if err > 0 else -1.0

        if abs(err) > 90:
            speed = 45.0
        elif abs(err) > 45:
            speed = 55.0
        else:
            speed = max(15.0, min(float(SPEED_TURN), abs(err) * 1.5))

        tank.on(
            SpeedPercent(clamp(direction * speed)),
            SpeedPercent(clamp(-direction * speed))
        )

        time.sleep(0.012)

    tank.off()
    print(f"[ПОВОРОТ] Таймаут. Кут: {gyro.angle}, ціль: {goal:.1f}")
    return False


def turn_to_heading(desired_heading):
    current = float(gyro.angle)
    delta = normalize_angle_diff(desired_heading, current)

    if abs(delta) <= 2.5:
        return True

    return turn_relative(delta)


def heading_vector(gyro_heading):
    rad = math.radians(gyro_heading + HEADING_OFFSET)
    return math.sin(rad), math.cos(rad)


def point_ahead(dist_val, pos=None, heading=None):
    if pos is None:
        pos = gps_pos()

    if heading is None:
        heading = float(gyro.angle)

    dx, dy = heading_vector(heading)

    return (
        pos[0] + dx * dist_val,
        pos[1] + dy * dist_val
    )


def gyro_heading_to(tx, ty):
    x, y = gps_pos()
    return math.degrees(math.atan2(tx - x, ty - y)) - HEADING_OFFSET


def pick_side_dir(dist=35.0):
    h = float(gyro.angle)
    best, best_score = 90, 1e9

    for s in (90, -90):
        px, py = point_ahead(dist, heading=h + s)
        score = math.hypot(px, py)

        if score < best_score:
            best_score = score
            best = s

    return best


def drive_with_gyro(seconds, heading, speed, obstacle_limit):
    t0 = time.time()

    while time.time() - t0 < seconds:
        if mission_time_left() <= 0:
            tank.off()
            return "timeout"

        if float(ultra.distance_centimeters) < obstacle_limit:
            tank.off()
            return "obstacle"

        err = normalize_angle_diff(heading, float(gyro.angle))
        corr = 0.0 if abs(err) < 1.5 else clamp(err * 0.7)

        tank.on(
            SpeedPercent(clamp(speed + corr)),
            SpeedPercent(clamp(speed - corr))
        )

        time.sleep(0.015)

    tank.off()
    return "ok"


def detour():
    tank.off()
    move_cm(-6, 30)
    turn_relative(pick_side_dir())
    drive_with_gyro(
        cm_seconds(25, 35),
        float(gyro.angle),
        35,
        12
    )


def calibrate_heading():
    global HEADING_OFFSET

    x0, y0 = gps_pos()
    h = float(gyro.angle)

    d0 = read_stable_distance()
    direction = 1.0 if d0 > 35 else -1.0

    t0 = time.time()

    while time.time() - t0 < 1.0:
        if direction > 0 and float(ultra.distance_centimeters) < 20:
            break

        tank.on(
            SpeedPercent(direction * 30),
            SpeedPercent(direction * 30)
        )

        time.sleep(0.02)

    tank.off()
    time.sleep(0.2)

    x1, y1 = gps_pos()
    dx, dy = x1 - x0, y1 - y0

    if math.hypot(dx, dy) >= 3.0:
        bearing = math.degrees(math.atan2(dx, dy))

        if direction < 0:
            bearing += 180.0

        HEADING_OFFSET = normalize_angle_diff(bearing, h)

        print(
            f"[КАЛІБРУВАННЯ] Зсув курсу = "
            f"{HEADING_OFFSET:.1f}°"
        )
    else:
        print(
            "[КАЛІБРУВАННЯ] Замало руху — зсув не оновлено "
            f"(лишаємо {HEADING_OFFSET:.1f}°)"
        )


def maybe_recalibrate():
    global last_calib_time
    if time.time() - last_calib_time > CALIB_INTERVAL:
        d = read_stable_distance()
        if d < 25.0:
            last_calib_time = time.time()
            return
        print("[КАЛІБРУВАННЯ] Періодична перекалібровка...")
        calibrate_heading()
        last_calib_time = time.time()


def is_known(p):
    for q in ringed + targets + impossible:
        if math.hypot(p[0] - q[0], p[1] - q[1]) < MERGE_DIST:
            return True

    for g in ghosts:
        if math.hypot(p[0] - g[0], p[1] - g[1]) < GHOST_DIST:
            return True

    return False


def add_target(p):
    if is_known(p):
        return False

    targets.append(p)
    beep()

    print(
        f"[ЗНАЙДЕНО] Об'єкт #{len(ringed) + len(targets)} "
        f"біля ({p[0]:.1f}, {p[1]:.1f})"
    )

    return True


def wall_dist_along(pos, bearing_deg):
    a = math.radians(bearing_deg)
    dx, dy = math.sin(a), math.cos(a)

    best = 1e9

    for lim, comp, d_comp in (
        (ARENA_WALL, pos[0], dx),
        (-ARENA_WALL, pos[0], dx),
        (ARENA_WALL, pos[1], dy),
        (-ARENA_WALL, pos[1], dy)
    ):
        if abs(d_comp) > 1e-9:
            t = (lim - comp) / d_comp

            if t > 0:
                best = min(best, t)

    return best


def looks_like_wall(pos, gyro_ang, d):
    b = gyro_ang + HEADING_OFFSET

    wmin = min(
        wall_dist_along(pos, b + k * 3.0)
        for k in range(
            -int(ULTRA_CONE / 3.0),
            int(ULTRA_CONE / 3.0) + 1
        )
    )

    if d < wmin - 8.0:
        return False

    if wmin < 25.0:
        return d >= wmin - 5.0

    return False


def segments_to_objects(samples, min_hits=MIN_HITS):
    objs = []
    cur = []

    def finalize(seg):
        if len(seg) < min_hits:
            return

        dmin = min(s[1] for s in seg)
        amid = (seg[0][0] + seg[-1][0]) / 2.0
        pos = seg[len(seg) // 2][2]

        objs.append(
            point_ahead(
                dmin + OBJ_HALF,
                pos=pos,
                heading=amid
            )
        )

    for s in samples:
        ang, d, pos = s
        valid = False

        if d < 250 and not looks_like_wall(pos, ang, d):
            ex, ey = point_ahead(
                d + OBJ_HALF,
                pos=pos,
                heading=ang
            )

            valid = (
                abs(ex) < WALL_EST_LIMIT
                and abs(ey) < WALL_EST_LIMIT
            )

        if (
            valid
            and cur
            and abs(d - cur[-1][1]) <= SEG_JUMP
            and ang - cur[-1][0] <= 8.0
        ):
            cur.append(s)

        elif valid:
            finalize(cur)
            cur = [s]

        else:
            finalize(cur)
            cur = []

    finalize(cur)

    return objs


def scan_360():
    tank.off()
    time.sleep(0.15)

    print("[СКАН] Оберт на 360° (+30° перекриття)")

    start = float(gyro.angle)
    t0 = time.time()
    samples = []
    stuck_checked = False

    while mission_time_left() > 0 and time.time() - t0 < 14.0:
        ang = float(gyro.angle)

        if not stuck_checked and time.time() - t0 > 2.0:
            stuck_checked = True

            if abs(ang - start) < 10.0:
                tank.off()
                print("[СКАН] Робот не обертається — розблоковуємо.")
                unjam()
                start = float(gyro.angle)
                t0 = time.time()
                samples = []
                continue

        if ang - start >= 390.0:
            break

        d = float(ultra.distance_centimeters)
        samples.append((ang, d, gps_pos()))

        tank.on(
            SpeedPercent(SCAN_SPEED),
            SpeedPercent(-SCAN_SPEED)
        )

        time.sleep(0.015)

    tank.off()
    time.sleep(0.15)

    found = 0

    for c in segments_to_objects(samples, MIN_HITS_SCAN):
        if add_target(c):
            found += 1

    print(f"[СКАН] Нових об'єктів: {found}")


def is_wall_hazard(hz):
    return (
        abs(hz[0]) >= WALL_EST_LIMIT
        or abs(hz[1]) >= WALL_EST_LIMIT
    )


def go_to(
    tx,
    ty,
    tol=4.0,
    speed=SPEED_DRIVE,
    guard=17.0,
    timeout=25.0
):
    t0 = time.time()
    last_chk = t0
    last_p = gps_pos()
    turn_pts = []

    while True:
        if mission_time_left() <= 0 or time.time() - t0 > timeout:
            tank.off()
            return "timeout", None

        x, y = gps_pos()
        dist = math.hypot(tx - x, ty - y)

        if dist <= tol:
            tank.off()
            return "ok", None

        for hz in hazards:
            if is_wall_hazard(hz):
                continue
            px, py = x, y
            vx, vy = tx - px, ty - py
            L2 = vx * vx + vy * vy
            if L2 > 1.0:
                t_proj = max(0.0, min(1.0, (
                    (hz[0] - px) * vx + (hz[1] - py) * vy
                ) / L2))
                proj_x = px + t_proj * vx
                proj_y = py + t_proj * vy
                d_perp = math.hypot(hz[0] - proj_x, hz[1] - proj_y)
                if d_perp < 12.0 and t_proj > 0.1:
                    tank.off()
                    return "blocked", hz

        desired = gyro_heading_to(tx, ty)
        err = normalize_angle_diff(
            desired,
            float(gyro.angle)
        )

        if abs(err) > 30:
            tank.off()
            turn_pts.append((x, y))

            if len(turn_pts) >= 3 and max(
                math.hypot(a[0] - b[0], a[1] - b[1])
                for a in turn_pts[-3:]
                for b in turn_pts[-3:]
            ) < 3.0:
                print("[ЗАСТРЯГАННЯ] Повторні повороти — розблоковуємо.")
                unjam()
                return "stuck", None

            if not turn_to_heading(desired):
                print("[ЗАСТРЯГАННЯ] Поворот не вдався — розблоковуємо.")
                unjam()
                return "stuck", None

            last_chk = time.time()
            last_p = gps_pos()
            continue

        d_now = float(ultra.distance_centimeters)

        if d_now < guard:
            tank.off()
            d2 = read_stable_distance()

            if d2 < guard:
                return "blocked", point_ahead(d2 + OBJ_HALF)

            last_chk = time.time()
            last_p = gps_pos()

        now = time.time()

        if now - last_chk >= 2.5:
            if math.hypot(x - last_p[0], y - last_p[1]) < 1.5:
                print("[ЗАСТРЯГАННЯ] Відходимо.")
                tank.off()

                hz = point_ahead(12.0)

                if not is_wall_hazard(hz):
                    hazards.append(hz)
                    if len(hazards) > 12:
                        hazards.pop(0)
                    print(
                        f"[ЗАСТРЯГАННЯ] Запам'ятали перешкоду біля "
                        f"({hz[0]:.0f}, {hz[1]:.0f})."
                    )

                move_cm(-8, 30)
                return "stuck", None

            last_p = (x, y)
            last_chk = now

        v = min(speed, max(22.0, dist * 1.5))

        if d_now < guard + 25.0:
            v = min(v, 35.0)

        corr = clamp(err * 1.0)

        tank.on(
            SpeedPercent(clamp(v + corr)),
            SpeedPercent(clamp(v - corr))
        )

        time.sleep(0.015)


def handle_blocked(est):
    if abs(est[0]) >= WALL_EST_LIMIT or abs(est[1]) >= WALL_EST_LIMIT:
        print("[СТІНА] Обходимо.")
        detour()
        return

    if add_target(est):
        return

    detour()


def seg_point_dist(P, Q, C):
    px, py = Q[0] - P[0], Q[1] - P[1]
    L2 = px * px + py * py

    if L2 < 1e-6:
        return math.hypot(C[0] - P[0], C[1] - P[1])

    t = max(
        0.0,
        min(
            1.0,
            (
                (C[0] - P[0]) * px
                + (C[1] - P[1]) * py
            ) / L2
        )
    )

    return math.hypot(
        C[0] - (P[0] + t * px),
        C[1] - (P[1] + t * py)
    )


def navigate_direct(
    tx,
    ty,
    tol=4.0,
    speed=SPEED_DRIVE,
    guard=17.0,
    timeout=25.0
):
    st, est = go_to(
        tx,
        ty,
        tol=tol,
        speed=speed,
        guard=guard,
        timeout=timeout
    )

    if st != "blocked" or est is None:
        return st, est

    px, py = gps_pos()
    vx, vy = tx - px, ty - py
    length = math.hypot(vx, vy)

    if length < 1.0:
        return "blocked", est

    nx, ny = -vy / length, vx / length
    clearance = max(22.0, guard + OBJ_HALF + 5.0)

    candidates = []

    for sign in (1.0, -1.0):
        wx = est[0] + nx * clearance * sign
        wy = est[1] + ny * clearance * sign

        wx = max(-ARENA_INNER, min(ARENA_INNER, wx))
        wy = max(-ARENA_INNER, min(ARENA_INNER, wy))

        candidates.append((wx, wy))

    candidates.sort(
        key=lambda p: math.hypot(tx - p[0], ty - p[1])
    )

    for waypoint in candidates:
        st1, est1 = go_to(
            waypoint[0],
            waypoint[1],
            tol=8.0,
            speed=min(speed, 45.0),
            guard=guard,
            timeout=15.0
        )

        if st1 != "ok":
            continue

        st2, est2 = go_to(
            tx,
            ty,
            tol=tol,
            speed=min(speed, 55.0),
            guard=guard,
            timeout=timeout
        )

        if st2 == "ok":
            return "ok", None

        if st2 == "blocked":
            est = est2

    return "blocked", est


def plan_route(P, Q):
    avoid = ringed + targets

    def violations(A, B):
        if math.hypot(B[0] - A[0], B[1] - A[1]) < 1.0:
            return []

        bad = []

        for o in avoid:
            if math.hypot(o[0] - B[0], o[1] - B[1]) < 12.0:
                continue

            if math.hypot(o[0] - A[0], o[1] - A[1]) < 10.0:
                continue

            d = seg_point_dist(A, B, o)

            if d < AVOID_R:
                bad.append((d, o))

        return bad

    path = [P, Q]
    max_waypoints = 1

    for _ in range(max_waypoints):
        inserted = False

        for i in range(len(path) - 1):
            A, B = path[i], path[i + 1]
            bad = violations(A, B)

            if not bad:
                continue

            o = min(bad, key=lambda t: t[0])[1]

            vx, vy = B[0] - A[0], B[1] - A[1]
            L = math.hypot(vx, vy)
            nx, ny = -vy / L, vx / L

            cands = []

            for sg in (1.0, -1.0):
                W = (
                    o[0] + nx * sg * (AVOID_R + 5.0),
                    o[1] + ny * sg * (AVOID_R + 5.0)
                )

                W = (
                    max(-ARENA_INNER, min(ARENA_INNER, W[0])),
                    max(-ARENA_INNER, min(ARENA_INNER, W[1]))
                )

                cands.append(W)

            cands.sort(
                key=lambda W: (
                    len(violations(A, W)) + len(violations(W, B)),
                    math.hypot(A[0] - W[0], A[1] - W[1])
                    + math.hypot(W[0] - B[0], W[1] - B[1])
                )
            )

            path.insert(i + 1, cands[0])
            inserted = True
            break

        if not inserted:
            break

    return path[1:]


def navigate_to(
    tx,
    ty,
    tol=4.0,
    speed=SPEED_DRIVE,
    guard=17.0,
    timeout=25.0
):
    maybe_recalibrate()

    route = plan_route(gps_pos(), (tx, ty))

    for W in route[:-1]:
        print(f"[МАРШРУТ] Обʼїзд через ({W[0]:.0f}, {W[1]:.0f})")

        st, est = navigate_direct(
            W[0],
            W[1],
            tol=8.0,
            speed=speed,
            guard=guard,
            timeout=15.0
        )

        if st != "ok":
            return st, est

    return navigate_direct(
        tx,
        ty,
        tol=tol,
        speed=speed,
        guard=guard,
        timeout=timeout
    )


def travel_to_standoff(S, C):
    Pr = gps_pos()

    if seg_point_dist(Pr, S, C) < CUR_R - 3.0:
        th_r = math.degrees(
            math.atan2(Pr[0] - C[0], Pr[1] - C[1])
        )

        th_s = math.degrees(
            math.atan2(S[0] - C[0], S[1] - C[1])
        )

        delta = normalize_angle_diff(th_r, th_s)
        half = delta / 2.0

        if abs(delta) > 150:
            half = 90.0 if delta > 0 else -90.0

        th_w = th_s + half
        rw = CUR_R + 12.0

        W = (
            C[0] + rw * math.sin(math.radians(th_w)),
            C[1] + rw * math.cos(math.radians(th_w))
        )

        W = (
            max(-ARENA_INNER, min(ARENA_INNER, W[0])),
            max(-ARENA_INNER, min(ARENA_INNER, W[1]))
        )

        st, est = navigate_to(
            W[0],
            W[1],
            tol=7.0,
            guard=17.0,
            timeout=20.0
        )

        if st != "ok":
            return st, est

    return navigate_to(
        S[0],
        S[1],
        tol=3.0,
        guard=11.0,
        timeout=25.0
    )


def inside_arena(p):
    return (
        abs(p[0]) <= ARENA_INNER
        and abs(p[1]) <= ARENA_INNER
    )


def point_allowed(p, others):
    if not inside_arena(p):
        return False

    for o in others:
        if math.hypot(p[0] - o[0], p[1] - o[1]) < NEIGHBOR_CLEAR:
            return False

    return True


def ring_point(C, theta_deg):
    a = math.radians(theta_deg)

    return (
        C[0] + CUR_R * math.sin(a),
        C[1] + CUR_R * math.cos(a)
    )


def plan_arc(C, others):
    n = 120

    ok = [
        point_allowed(ring_point(C, i * 3.0), others)
        for i in range(n)
    ]

    if all(ok):
        return True, 0.0, 360.0

    if not any(ok):
        return None, 0.0, 0.0

    blocked_arena = 0
    blocked_obj = 0
    for i in range(n):
        p = ring_point(C, i * 3.0)
        if not inside_arena(p):
            blocked_arena += 1
        else:
            for o in others:
                if math.hypot(p[0] - o[0], p[1] - o[1]) < NEIGHBOR_CLEAR:
                    blocked_obj += 1
                    break

    best_len = 0
    best_start = 0

    for i in range(n):
        if ok[i] and not ok[i - 1]:
            length = 0

            while length < n and ok[(i + length) % n]:
                length += 1

            if length > best_len:
                best_len = length
                best_start = i

    arc_len = best_len * 3.0
    print(
        f"[ДУГА] Заблоковано: арена={blocked_arena}, об'єкти={blocked_obj}, "
        f"найдовша дуга={arc_len:.0f}°"
    )

    return (
        False,
        best_start * 3.0 + 3.0,
        arc_len
    )


def choose_standoff(C, others):
    x, y = gps_pos()

    base = math.degrees(
        math.atan2(x - C[0], y - C[1])
    )

    first = None

    for off in (0, 45, -45, 90, -90, 135, -135, 180):
        p = ring_point(C, base + off)

        if first is None:
            first = p

        if point_allowed(p, others):
            return p

    return first


def ring_around(C, s, others, check_limit=True):
    global ring_integ_mem

    x, y = gps_pos()

    prev = math.degrees(
        math.atan2(x - C[0], y - C[1])
    )

    if not turn_to_heading(
        prev + s * 90.0 - HEADING_OFFSET
    ):
        pen_up("— поворот не виконано")
        return "turn_failed", 0.0, None

    pen_up("— вихід на коло")
    beep()

    print(
        f"[ОБВЕДЕННЯ] Центр=({C[0]:.1f},{C[1]:.1f}), "
        f"R={CUR_R:.0f} см, напрямок={s:+d}"
    )

    drawing = False
    stable = 0
    total = 0.0

    t0 = time.time()
    t_draw = t0

    status = "ok"
    bad_reads = 0
    hit_pt = None

    integ = max(
        -4.0,
        min(4.0, ring_integ_mem)
    )

    own_push = 0.0
    t_prev = time.time()

    try:
        while True:
            now = time.time()

            dt = min(
                0.2,
                max(0.0, now - t_prev)
            )

            t_prev = now

            if mission_time_left() <= 0:
                status = "timeout"
                break

            if drawing:
                if total >= RING_TOTAL_DEG:
                    break

                if now - t_draw > RING_TIMEOUT:
                    status = "timeout"
                    break

            elif now - t0 > CAPTURE_TIMEOUT:
                status = "capture_failed"
                print(
                    "[ОБВЕДЕННЯ] Не вдалося стабільно вийти "
                    "на коло. Перо не опускаємо."
                )
                break

            x, y = gps_pos()

            theta = math.degrees(
                math.atan2(x - C[0], y - C[1])
            )

            if drawing:
                total += s * normalize_angle_diff(theta, prev)

            prev = theta

            r = math.hypot(
                x - C[0],
                y - C[1]
            )

            d = float(ultra.distance_centimeters)
            own_push = 0.0

            if d < HIT_STOP:
                bad_reads += 1

                if bad_reads >= 2 or d < 8.0:
                    hit = point_ahead(d + OBJ_HALF)

                    hit_radius = math.hypot(
                        hit[0] - C[0],
                        hit[1] - C[1]
                    )

                    if hit_radius >= max(
                        HIT_IGNORE_NEAR_C,
                        CUR_R - 4.0
                    ):
                        if (
                            abs(hit[0]) >= WALL_EST_LIMIT
                            or abs(hit[1]) >= WALL_EST_LIMIT
                        ):
                            projected_safe = point_allowed(
                                ring_point(
                                    C,
                                    theta + s * 18.0
                                ),
                                others
                            )

                            if projected_safe:
                                bad_reads = 0
                            else:
                                hit_pt = hit
                                status = "wall"
                                print(
                                    f"[ОБВЕДЕННЯ] Стіна/край арени: "
                                    f"d={d:.1f}, r={r:.1f}, "
                                    f"кут={total:.0f}°"
                                )
                                break
                        else:
                            hit_pt = hit
                            status = "blocked"
                            print(
                                f"[ОБВЕДЕННЯ] Перешкода на колі: "
                                f"d={d:.1f}, "
                                f"гіт=({hit[0]:.1f},{hit[1]:.1f}), "
                                f"r={r:.1f}, кут={total:.0f}°"
                            )
                            break
                    else:
                        own_push = max(
                            0.0,
                            14.0 - d
                        )

            else:
                bad_reads = 0

            radial = max(
                -15.0,
                min(15.0, r - CUR_R)
            )

            if abs(radial) < 12.0:
                integ = max(
                    -RING_INT_MAX,
                    min(
                        RING_INT_MAX,
                        integ + radial * dt
                    )
                )

            radial_cmd = max(
                -15.0,
                min(
                    15.0,
                    r - 1.5 * own_push - CUR_R
                )
            )

            desired_world = (
                theta
                + s * 90.0
                + s * RING_K * (
                    radial_cmd + RING_KI * integ
                )
            )

            err = normalize_angle_diff(
                desired_world - HEADING_OFFSET,
                float(gyro.angle)
            )

            err_tan = normalize_angle_diff(
                theta + s * 90.0 - HEADING_OFFSET,
                float(gyro.angle)
            )

            if not drawing:
                if (
                    -1.5 <= (r - CUR_R) <= CAPTURE_TOL_R
                    and abs(err_tan) <= CAPTURE_TOL_ANG
                ):
                    stable += 1
                else:
                    stable = 0

                if stable >= 3:
                    safe_deg = 0.0
                    test_theta = theta
                    for _ in range(72):
                        test_theta += s * 5.0
                        if not point_allowed(ring_point(C, test_theta), others):
                            break
                        safe_deg += 5.0

                    if safe_deg < MIN_DRAW_ARC:
                        print(
                            f"[ОБВЕДЕННЯ] Безпечна дуга лише {safe_deg:.0f}° "
                            f"(< {MIN_DRAW_ARC:.0f}°). Перо не опускаємо."
                        )
                        status = "short_arc"
                        break

                    pen_down(
                        f"— початок кола, r={r:.1f}, "
                        f"кут={theta:.0f}°, безпечна дуга={safe_deg:.0f}°"
                    )

                    drawing = True
                    t_draw = now
                    total = 0.0

            if drawing and check_limit:
                next_point = ring_point(
                    C,
                    theta + s * 12.0
                )

                if not point_allowed(next_point, others):
                    status = "limit"
                    break

            elif not drawing and (
                abs(x) > ARENA_INNER + 4.0
                or abs(y) > ARENA_INNER + 4.0
            ):
                status = "limit"
                break

            corr = clamp(err * 0.8)
            corr = max(-20.0, min(20.0, corr))

            tank.on(
                SpeedPercent(
                    clamp(RING_SPEED + corr)
                ),
                SpeedPercent(
                    clamp(RING_SPEED - corr)
                )
            )

            time.sleep(0.015)

    finally:
        tank.off()

        ring_integ_mem = max(
            -RING_INT_MAX,
            min(RING_INT_MAX, integ)
        )

        pen_up("— кінець обведення")

    print(
        f"[ОБВЕДЕННЯ] Завершено: {status}, "
        f"намальовано {total:.0f}°"
    )

    return status, total, hit_pt


def centroid(pts):
    return (
        sum(p[0] for p in pts) / len(pts),
        sum(p[1] for p in pts) / len(pts)
    )


def get_blob(C):
    for b in blobs:
        c = centroid(b["pts"])

        if math.hypot(
            C[0] - c[0],
            C[1] - c[1]
        ) < MERGE_DIST:
            return b

    b = {
        "pts": [C],
        "reloc": 0
    }

    blobs.append(b)

    return b


def blob_radius(b):
    c = centroid(b["pts"])

    return max(
        math.hypot(
            p[0] - c[0],
            p[1] - c[1]
        )
        for p in b["pts"]
    )


def is_late(p):
    return any(
        math.hypot(
            p[0] - q[0],
            p[1] - q[1]
        ) < 20.0
        for q in late_pts
    )


def visit_object(C, allow_retry=True):
    global CUR_R

    for imp in impossible:
        if math.hypot(C[0] - imp[0], C[1] - imp[1]) < MERGE_DIST:
            print(f"[ОБ'ЄКТ] Вже позначено як неможливий. Пропускаємо.")
            return "skip", C

    blob = get_blob(C)

    if blob["reloc"] > 0:
        C = centroid(blob["pts"])

        CUR_R = max(
            RING_R,
            min(
                RING_R_MAX,
                blob_radius(blob) + BLOB_MARGIN
            )
        )

        print(
            f"[ОБ'ЄКТ] Велика перешкода: "
            f"{len(blob['pts'])} точок, "
            f"R кола = {CUR_R:.1f} см"
        )

    else:
        CUR_R = RING_R

    k = key_of(C)
    s = prefer_dir.get(k, 1)

    print(
        f"[ОБ'ЄКТ] Їдемо до "
        f"({C[0]:.1f}, {C[1]:.1f})"
    )

    others_arc = [
        p for p in ringed
        if math.hypot(p[0] - C[0], p[1] - C[1]) > 5.0
    ] + [
        h for h in hazards
        if not is_wall_hazard(h)
        and math.hypot(h[0] - C[0], h[1] - C[1]) > 5.0
    ]

    full, a_start, arc_len = plan_arc(C, others_arc)

    if full is False:
        S = ring_point(C, a_start)
        s = 1

        print(
            f"[ОБ'ЄКТ] Дуга доступна частково: "
            f"старт {a_start:.0f}°, "
            f"довжина {arc_len:.0f}°"
        )

        if arc_len < MIN_DRAW_ARC:
            kk = key_of(C)
            if retries.get(kk, 0) < 1:
                prefer_dir[kk] = -prefer_dir.get(kk, 1)
                retries[kk] = retries.get(kk, 0) + 1
                print(f"[ОБ'ЄКТ] Дуга коротка ({arc_len:.0f}°). Спробуємо з іншого боку.")
                return "partial", C
            print(
                f"[ОБ'ЄКТ] Дуга занадто коротка ({arc_len:.0f}° < {MIN_DRAW_ARC:.0f}°). "
                f"Позначаємо об'єкт як неможливий."
            )
            impossible.append(C)
            return "skip", C

    else:
        S = choose_standoff(C, others_arc)

    st, est = travel_to_standoff(S, C)

    if st == "blocked":
        px, py = gps_pos()

        near_S = math.hypot(
            px - S[0],
            py - S[1]
        ) < 14.0

        is_target = (
            est is not None
            and math.hypot(
                est[0] - C[0],
                est[1] - C[1]
            ) < MERGE_DIST
        )

        is_wall = (
            est is not None
            and (
                abs(est[0]) >= WALL_EST_LIMIT
                or abs(est[1]) >= WALL_EST_LIMIT
            )
        )

        if not (near_S and (is_wall or is_target)) and not is_target:
            kk = key_of(C)

            defer_count[kk] = (
                defer_count.get(kk, 0) + 1
            )

            if defer_count[kk] > MAX_DEFER:
                print(
                    "[ОБ'ЄКТ] Недосяжний після кількох "
                    "спроб. Пропускаємо."
                )

                impossible.append(C)
                return "skip", C

            if est is not None:
                handle_blocked(est)

            return "deferred", C

    elif (
        st == "stuck"
        and math.hypot(
            gps_pos()[0] - S[0],
            gps_pos()[1] - S[1]
        ) < 18.0
    ):
        print(
            "[ОБ'ЄКТ] Робот зупинився поруч із точкою, "
            "продовжуємо перевірку."
        )

    elif st != "ok":
        return "fail", C

    others_ring = [
        p for p in ringed + targets
        if math.hypot(p[0] - C[0], p[1] - C[1]) > 5.0
    ]

    full, a_start, arc_len = plan_arc(C, others_ring)

    if full is False:
        if arc_len < MIN_DRAW_ARC:
            kk = key_of(C)
            if retries.get(kk, 0) < 1:
                prefer_dir[kk] = -prefer_dir.get(kk, 1)
                retries[kk] = retries.get(kk, 0) + 1
                print(f"[ОБ'ЄКТ] Після уточнення дуга коротка ({arc_len:.0f}°). "
                      f"Спробуємо з іншого боку.")
                return "partial", C
            print(
                f"[ОБ'ЄКТ] Після уточнення дуга занадто коротка "
                f"({arc_len:.0f}°). Позначаємо як неможливий."
            )
            impossible.append(C)
            return "skip", C

        s = 1
        S2 = ring_point(C, a_start)
        pp = gps_pos()

        if math.hypot(
            S2[0] - pp[0],
            S2[1] - pp[1]
        ) > 10.0:

            print(
                f"[ОБ'ЄКТ] Переїзд до початку "
                f"безпечної дуги ({a_start:.0f}°)."
            )

            st2, est2 = travel_to_standoff(S2, C)

            if st2 != "ok":
                print(
                    "[ОБ'ЄКТ] Не вдалося дістатися "
                    "початку дуги."
                )

                return "deferred", C

    x, y = gps_pos()

    r = math.hypot(
        C[0] - x,
        C[1] - y
    )

    if r < CUR_R - 1.5:
        if not turn_to_heading(
            gyro_heading_to(C[0], C[1])
        ):
            return "fail", C

        move_cm(
            -(CUR_R - r),
            30
        )

    status, total, hit = ring_around(
        C,
        s,
        others_ring,
        check_limit=(full is not None)
    )

    if status == "short_arc":
        print(
            f"[ОБ'ЄКТ] Об'єкт біля ({C[0]:.1f}, {C[1]:.1f}) "
            f"неможливо обвести (коротка дуга). Пропускаємо."
        )
        impossible.append(C)
        return "skip", C

    if (
        status == "blocked"
        and hit is not None
        and blob["reloc"] < MAX_BLOB_RELOC
    ):
        if math.hypot(
            hit[0] - C[0],
            hit[1] - C[1]
        ) < MERGE_DIST + 6.0:

            blob["pts"].append(hit)
            blob["reloc"] += 1

            Cn = centroid(blob["pts"])
            late_pts.append(Cn)

            print(
                f"[ОБ'ЄКТ] Виявлено більший об'єкт/скупчення. "
                f"Центр уточнено до "
                f"({Cn[0]:.1f}, {Cn[1]:.1f}), "
                f"обробку відкладено."
            )

            return "partial", Cn

    if full is False:
        complete = (
            total >= 350.0
            or (
                status == "limit"
                and total >= max(15.0, arc_len - 25.0)
            )
            or (
                status == "limit"
                and total >= MIN_DRAW_ARC
            )
        )
    else:
        complete = total >= 350.0

    if (
        not complete
        and allow_retry
        and status not in (
            "timeout",
            "capture_failed",
            "turn_failed"
        )
    ):
        prefer_dir[key_of(C)] = -s

        retries[key_of(C)] = (
            retries.get(key_of(C), 0) + 1
        )

        print(
            f"[ОБ'ЄКТ] Дуга неповна ({total:.0f}°). "
            f"Одну повторну спробу виконаємо з іншого боку."
        )

        return "partial", C

    if not complete:
        print(
            f"[ОБ'ЄКТ] НЕ ЗАРАХОВАНО: "
            f"намальовано {total:.0f}°, статус={status}."
        )

        return "skip", C

    ringed.append(C)
    arcs.append((C, total))

    before = len(targets)

    targets[:] = [
        t for t in targets
        if math.hypot(
            t[0] - C[0],
            t[1] - C[1]
        ) >= MERGE_DIST
    ]

    if len(targets) != before:
        print(
            f"[ОБ'ЄКТ] Прибрано дублікатів: "
            f"{before - len(targets)}"
        )

    print(
        f"[ГОТОВО] Обведено "
        f"{len(ringed)} з {EXPECTED_OBJECTS}"
    )

    return "ok", C


pen_up("— старт (на всякий випадок)")
print_diag()

set_pen_width_default()

start_pos = read_start_position()

print(
    f"Виміряна стартова позиція GPS: "
    f"x={start_pos[0]:.1f}, y={start_pos[1]:.1f}"
)

print(
    "[СТАРТ] Координати зчитано. "
    "Класифікація стартової зони потребує "
    "відомих координат можливих стартів."
)

ensure_mobile()

calibrate_heading()
last_calib_time = time.time()

print("Місія розпочалася.")

try:
    scan_360()

    scan_points_left = list(SCAN_POINTS)
    extra_scans = 0

    while mission_time_left() > 3:

        if (
            len(ringed) + len(targets) < EXPECTED_OBJECTS
            and extra_scans < 1
            and len(ringed) >= 4
            and mission_time_left() > 220
            and scan_points_left
        ):
            extra_scans += 1

            x, y = gps_pos()

            P = min(
                scan_points_left,
                key=lambda p: math.hypot(p[0] - x, p[1] - y)
            )

            scan_points_left.remove(P)

            print(f"[СКАН] Додатковий скан: їдемо в точку {P}")

            st, est = navigate_to(
                P[0],
                P[1],
                tol=6.0,
                guard=17.0,
                timeout=25.0
            )

            if st == "blocked" and est is not None:
                handle_blocked(est)

            elif st == "ok":
                scan_360()

            continue

        if targets:
            x, y = gps_pos()

            pool = [
                p for p in targets
                if not is_late(p)
            ] or targets

            C = min(
                pool,
                key=lambda p: math.hypot(
                    p[0] - x,
                    p[1] - y
                )
            )

            targets.remove(C)

            allow_retry = (
                retries.get(key_of(C), 0) < 1
            )

            status, C = visit_object(
                C,
                allow_retry=allow_retry
            )

            if status in ("deferred", "partial"):
                targets.append(C)

            elif status in ("skip", "ghost", "ok"):
                pass

            elif status == "fail":
                kk = key_of(C)

                fail_count[kk] = (
                    fail_count.get(kk, 0) + 1
                )

                if fail_count[kk] < 2:
                    targets.append(C)

                else:
                    print(
                        "[ОБ'ЄКТ] Не вдалося дістатися. "
                        "Пропускаємо."
                    )
                    impossible.append(C)

            continue

        if len(ringed) >= EXPECTED_OBJECTS:
            print("[ГОТОВО] Усі об'єкти обведено.")
            break

        if not scan_points_left:
            print("[СКАН] Точки сканування закінчились.")
            break

        if mission_time_left() < 60:
            print("[ЧАС] Мало часу — завершуємо.")
            break

        x, y = gps_pos()

        P = min(
            scan_points_left,
            key=lambda p: math.hypot(
                p[0] - x,
                p[1] - y
            )
        )

        scan_points_left.remove(P)

        print(f"[СКАН] Їдемо в точку {P}")

        st, est = navigate_to(
            P[0],
            P[1],
            tol=6.0,
            guard=17.0,
            timeout=25.0
        )

        if st == "blocked":
            handle_blocked(est)

        elif st == "ok":
            scan_360()

    if mission_time_left() <= 3:
        print("[ЧАС] Час місії завершився.")

finally:
    tank.off()
    pen_up("— фінал")

    print("--------------------------------")
    print("Місію завершено.")
    print(f"Обведено перешкод: {len(ringed)}")
    print(f"Неможливих об'єктів: {len(impossible)}")
    print(f"Час місії: {time.time() - start_time:.0f} с")
    print(f"Старт (GPS): x={start_pos[0]:.1f}, y={start_pos[1]:.1f}")
    for C, deg in arcs:
        print(f"  коло ({C[0]:.0f}, {C[1]:.0f}): {deg:.0f}° = {min(100, deg / 3.6):.0f}%")
    print("--------------------------------")
