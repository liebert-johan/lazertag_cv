import cv2
import numpy as np
import serial
import time
import json   # НОВОЕ v4: память углов мишеней
import os

# === НАСТРОЙКИ ===
COM_PORT = "COM3"
CAM_INDEX = 1
MARKER_SIZE_CM = 6.2
SENSOR_ABOVE_CM = 8.0

START_X, START_Y = 85, 105      # Как в скетче (в скетче теперь тоже 85/105)
MIN_X, MAX_X = 50, 130         # Как в скетче
MIN_Y, MAX_Y = 60, 120

DIR_X = -1                     # Работают, пока нет калибровки
DIR_Y = -1
MAX_STEP = 25                  # ИЗМ v2: было 6. Большой шаг -> к цели одним прямым ходом, без «лесенки»
MIN_STEP = 0.3                 # НОВОЕ: меньше этого серва не сдвинется (мёртвая зона) -> «застревала»
MIN_AXIS = 0.3                 # НОВОЕ v2: мин. шаг по КАЖДОЙ оси, чтобы обе оси ехали вместе
KP = 0.03                      # Градусов на пиксель (без калибровки)
GAIN = 0.9                     # ИЗМ: было 0.5. Меряем после остановки, поэтому гасим почти всю ошибку
CAL_DEG = 4                    # На сколько градусов двигаем при калибровке
DEADZONE = 12                  # Допуск в пикселях (круг)

# НОВОЕ: режим «сдвинулся -> остановился -> посмотрел -> поправил» вместо непрерывной погони
SETTLE_S = 0.25                # Пауза после остановки сервы, пока дуло перестанет качаться
MEASURE_FRAMES = 4             # Сколько кадров усредняем для точки лазера
MEAS_SKIP = 2                  # ИЗМ v3: первые кадры замера пропускаем (могут быть старые из буфера камеры)
DONE_TIMEOUT = 3.0             # Если от Arduino нет DONE столько секунд — всё равно меряем
RECHECK_S = 0.5                # Как часто перепроверять, когда уже попали

LOST_TRIES = 3                 # ИЗМ: замеров подряд без лазера до остановки (было LOST_FRAMES)
GROW_LIMIT = 3                 # ИЗМ: поправок подряд, когда ошибка растёт, до остановки

EXPOSURE = -6                  # Меняется клавишами E/D
THRESHOLD = 60                 # Меняется клавишами T/Y
SMOOTH = 0.35                  # Теперь только для кружка и следа на экране
# ===== НОВОЕ v5: режим «ленты» (мишень определяется по свету ленты) =====
LED_MODE = False               # ИЗМ v6: False. True = ленты, False = метки ArUco
STRIP_OFFSET_MM = 40           # на сколько мм ЦЕНТР ЛЕНТЫ выше ЦЕНТРА ОКНА (измерь линейкой на щите)
STRIP_VISIBLE_MM = 72          # видимая длина куска ленты (для 5 светодиодов ~72 мм), нужна для масштаба
LED_DIFF_THR = 40              # порог разницы кадров «лента вкл» - «лента выкл»
MEMORY_FILE = "targets_memory.json"   # НОВОЕ v4: тут хранятся углы, на которых попали в каждую мишень

# ===== НОВОЕ v8: звук при попадании =====
# Положи звуковой файл В ТУ ЖЕ ПАПКУ, что и этот скрипт, и впиши сюда его имя.
# .wav играет сразу (встроенный winsound). Для .mp3 нужен pygame: pip install pygame
SOUND_FILE = "clideo_editor_7903994bca4b4d96a1271484179fd110.mp3"         # <<< ВСТАВЬ СЮДА ИМЯ СВОЕГО ФАЙЛА, например "hit.mp3"
SOUND_ONCE = True              # True: звук 1 раз на мишень (пока не выберешь другую); False: на каждый HIT
SOUND_COOLDOWN = 1.5           # если SOUND_ONCE = False — не чаще, чем раз в столько секунд

# ===== НОВОЕ v9: какой кусок ленты и какой датчик у какой мишени =====
# Индекс = id метки ArUco (мишень 0..4). Значение = номер куска по цепочке от D6 (0 = первый от Arduino).
# Как узнать: нажимай O — по очереди загорается кусок 0,1,2,3,4, на экране написан номер.
# Посмотри, над какой меткой он горит, и впиши. Пример: над меткой 0 горит кусок 2 -> LED_OF_TARGET[0] = 2
LED_OF_TARGET = [2, 4, 0, 1, 3]
# Номер датчика (A0..A4 = 0..4) у каждой мишени. При попадании в консоль пишется "HIT от датчика N".
SENSOR_OF_TARGET = [0, 1, 2, 3, 4]
HIT_ANY_SENSOR = True          # True: любой HIT пока целимся = попадание в текущую (надёжно, пока датчики не размечены)
TARGET_HOLD = True             # НОВОЕ v9: если метку не видно (лазер на ней) — берём её последнее место

ser = serial.Serial(COM_PORT, 115200, timeout=0)   # ИЗМ: timeout=0, читаем сами в буфер

cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)


def apply_exposure():
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_AUTO_WB, 0)


apply_exposure()
for _ in range(10):
    cap.read()

# ИЗМ v4: словарь 4X4_1000 — в нём те же id 0..49, что и в 4X4_50, плюс остальные.
detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000),
    cv2.aruco.DetectorParameters())
seen_ids = set()

angle_x, angle_y = float(START_X), float(START_Y)   # Что мы командовали
target_id = 0
tracking = False
laser_smooth = None
bg = None
clicked = {}
hits = 0
banner, banner_until = "", 0.0
lost = 0
prev_dist = None
grow = 0
J_inv = None                   # Матрица из калибровки

# НОВОЕ: состояние движения
servo_done = True              # Arduino сообщила, что доехала
expect_done = None             # Какой DONE ждём, в десятых градуса
cmd_time = 0.0
done_time = 0.0
last_check = 0.0
on_target = False
rx_buf = b""
cam_fails = 0                  # ИЗМ v3: подряд неудачных кадров
raw = None                     # НОВОЕ v2: последний чистый кадр
measuring = False              # НОВОЕ v2: замер идёт по кадрам основного цикла, без зависания
meas_pts, meas_frames = [], 0
trail = []                     # НОВОЕ v2: след лазера на экране (X — очистить)
first_move = False             # НОВОЕ v4: первый ход к новой мишени — по памяти/модели
pairs = []                     # НОВОЕ v4: пары (пиксель цели, углы) для общей модели


def load_memory():
    if os.path.exists(MEMORY_FILE):
        try:
            d = json.load(open(MEMORY_FILE))
            return {int(k): tuple(v) for k, v in d.get("angles", {}).items()}, d.get("pairs", [])
        except Exception:
            pass
    return {}, []


def save_memory():
    try:
        json.dump({"angles": {str(k): v for k, v in memory.items()}, "pairs": pairs[-40:]},
                  open(MEMORY_FILE, "w"))
    except Exception:
        pass


led_target = {}                # НОВОЕ v5: {id мишени: (x, y) куда стрелять в кадре}
led_debug = {}                 # прямоугольник ленты для рисования
memory, pairs = load_memory()   # {id мишени: (угол X, угол Y)}


# НОВОЕ v4: общая модель «пиксель -> углы» (аффинная) по всем удачным наведениям.
def predict_angles(tx, ty):
    if len(pairs) < 3:
        return None
    P = np.array(pairs[-40:], dtype=float)
    A = np.column_stack([P[:, 0], P[:, 1], np.ones(len(P))])
    if np.linalg.matrix_rank(A) < 3:
        return None
    cx, *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
    cy, *_ = np.linalg.lstsq(A, P[:, 3], rcond=None)
    return float(cx @ [tx, ty, 1]), float(cy @ [tx, ty, 1])


def add_pair(px, py, ax, ay):
    for q in pairs:                      # близкие точки не дублируем
        if abs(q[0] - px) < 15 and abs(q[1] - py) < 15:
            q[:] = [px, py, ax, ay]
            return
    pairs.append([px, py, ax, ay])


# ===== ИЗМ v10: проигрывание звука (mp3 и wav без установки чего-либо) =====
SOUND_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), SOUND_FILE)
_player = None
if not os.path.exists(SOUND_PATH):
    print("Звук: ФАЙЛ НЕ НАЙДЕН:", SOUND_PATH)
else:
    try:                                   # 1) pygame, если установлен
        import pygame
        pygame.mixer.init()
        _hit_snd = pygame.mixer.Sound(SOUND_PATH)
        _player = "pygame"
    except Exception as e:
        print("Звук: pygame нет или не смог открыть файл:", e)
    if _player is None:                    # 2) встроенный проигрыватель Windows (MCI) — mp3 и wav
        try:
            from ctypes import windll, create_unicode_buffer
            _mci = windll.winmm.mciSendStringW

            def mci(cmd):
                buf = create_unicode_buffer(256)
                err = _mci(cmd, buf, 254, 0)
                if err:
                    errbuf = create_unicode_buffer(256)
                    windll.winmm.mciGetErrorStringW(err, errbuf, 254)
                    print("Звук MCI ошибка:", err, errbuf.value, "| команда:", cmd)
                return err

            mci("close hitsnd")
            if mci(f'open "{SOUND_PATH}" type mpegvideo alias hitsnd') == 0:
                _player = "mci"
        except Exception as e:
            print("Звук: MCI не сработал:", e)
    if _player is None and SOUND_PATH.lower().endswith(".wav"):   # 3) winsound, только wav
        try:
            import winsound
            _player = "winsound"
        except Exception:
            pass
print("Звук:", SOUND_PATH, "->", _player or "НЕ ИГРАЕТ")
sound_played = False           # уже играли для текущей мишени
last_sound = 0.0


def play_hit_sound():
    global sound_played, last_sound
    if SOUND_ONCE and sound_played:
        return
    if not SOUND_ONCE and time.time() - last_sound < SOUND_COOLDOWN:
        return
    sound_played, last_sound = True, time.time()
    print("Звук: играю")
    try:
        if _player == "pygame":
            _hit_snd.play()                                   # не тормозит камеру
        elif _player == "mci":
            mci("play hitsnd from 0")                         # тоже не тормозит камеру
        elif _player == "winsound":
            winsound.PlaySound(SOUND_PATH, winsound.SND_FILENAME | winsound.SND_ASYNC)
    except Exception as e:
        print("Звук не сыграл:", e)


def light_target(k):
    """ИЗМ v9: зажечь бирюзовым кусок мишени k (по LED_OF_TARGET), остальные гаснут. k = -1 — погасить все."""
    n = LED_OF_TARGET[k] if 0 <= k < len(LED_OF_TARGET) else -1
    try:
        ser.write(f"S{n}\n".encode())
    except serial.SerialException:
        pass


def light_hit():
    """НОВОЕ v9: попали — горящий кусок перекрасить в зелёный."""
    try:
        ser.write(b"H\n")
    except serial.SerialException:
        pass


last_target = {}               # НОВОЕ v9: {id: последнее место метки в кадре}
led_probe = -1                 # НОВОЕ v9: какой кусок горит в проверке клавишей O


def show(text, sec):
    global banner, banner_until
    banner, banner_until = text, time.time() + sec
    print(text)


def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        clicked[target_id] = (x, y)


cv2.namedWindow("Laser Turret CV")
cv2.setMouseCallback("Laser Turret CV", on_mouse)


GREEN_BLOCK = 40   # НОВОЕ v6: глушим зелёный/бирюзовый диод (0 = не глушить, клавиша V)

# ===== НОВОЕ v7: только КРАСНОЕ (клавиша J вкл/выкл, W — окно «что видит скрипт») =====
RED_ONLY = True        # True: белое пятно считается лазером, только если вокруг есть красный ореол
RED_HUE = 12           # ширина красного по оттенку (0..12 и 168..180 в HSV OpenCV)
RED_SAT = 60           # мин. насыщенность красного (меньше -> бледно-розовое тоже красное)
RED_VAL = 60           # мин. яркость красного
RED_RING = 15          # на сколько пикселей вокруг красного ищем белую середину
show_score = False


def red_mask(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    m = (((h <= RED_HUE) | (h >= 180 - RED_HUE)) & (s >= RED_SAT) & (v >= RED_VAL)).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))


def make_score(frame):
    b, g, r = cv2.split(frame)
    red = cv2.subtract(r, cv2.max(g, b))
    core = cv2.subtract(cv2.min(r, cv2.min(g, b)), 180)
    if RED_ONLY:       # НОВОЕ v7
        rm = red_mask(frame)
        near = cv2.dilate(rm, np.ones((2 * RED_RING + 1, 2 * RED_RING + 1), np.uint8))
        red[rm == 0] = 0            # красный счёт — только по настоящему красному
        core[near == 0] = 0         # белая середина — только если рядом красный ореол
    score = cv2.GaussianBlur(cv2.max(red, core), (7, 7), 0)
    if GREEN_BLOCK > 0:   # НОВОЕ v6: пересвеченная середина диода не должна считаться лазером
        green = cv2.subtract(cv2.max(g, b), r)
        _, gmask = cv2.threshold(green, GREEN_BLOCK, 255, cv2.THRESH_BINARY)
        gmask = cv2.dilate(gmask, np.ones((25, 25), np.uint8))
        score[gmask > 0] = 0
    return score


def find_laser(frame):
    score = make_score(frame)
    if bg is not None:
        score = cv2.subtract(score, bg)
    _, peak, _, loc = cv2.minMaxLoc(score)
    if peak < THRESHOLD:
        return None
    mask = (score >= peak * 0.7).astype(np.uint8)
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask)
    best = None
    for i in range(1, n):
        if not 2 <= stats[i, cv2.CC_STAT_AREA] <= 400:
            continue
        d = (cents[i][0] - loc[0]) ** 2 + (cents[i][1] - loc[1]) ** 2
        if best is None or d < best[0]:
            best = (d, cents[i][0], cents[i][1])
    return None if best is None else (best[1], best[2])


# ИЗМ: читаем порт в свой буфер, обрывки строк больше не теряются
def poll_serial():
    global rx_buf
    try:
        n = ser.in_waiting
        if n:
            rx_buf += ser.read(n)
    except serial.SerialException:
        return []
    msgs = []
    while b"\n" in rx_buf:
        line, rx_buf = rx_buf.split(b"\n", 1)
        msgs.append(line.decode(errors="ignore").strip())
    return msgs


def handle_msg(msg):
    global hits, servo_done, done_time, tracking
    if msg.startswith("HIT:"):
        hits += 1
        show(f"HIT! Target {msg[4:]} (Total: {hits})", 2.0)
        try:                                   # ИЗМ v9: датчик -> мишень по SENSOR_OF_TARGET
            k = int(msg[4:])
            print(f"HIT от датчика {k} (A{k}), сейчас целимся в мишень {target_id}")
            if HIT_ANY_SENSOR or (0 <= target_id < len(SENSOR_OF_TARGET) and k == SENSOR_OF_TARGET[target_id]):
                light_hit()                    # кусок -> зелёный
                play_hit_sound()
        except ValueError:
            pass
    elif msg.startswith("DONE"):
        try:
            gx, gy = (int(v) for v in msg[5:].split(","))
        except ValueError:
            return
        if expect_done is None or (gx, gy) == expect_done:   # старые DONE игнорируем
            servo_done = True
            done_time = time.time()
    elif msg.startswith("Ready"):
        # НОВОЕ: Arduino перезагрузилась сама — почти всегда просадка питания от серв
        tracking = False
        show("ARDUINO RESET! check power / GND", 5.0)
        send_angles(angle_x, angle_y)
        light_target(target_id)                # НОВОЕ v8: после сброса снова зажечь нужную мишень


def send_angles(ax, ay):
    global servo_done, expect_done, cmd_time
    ax = max(MIN_X, min(MAX_X, ax))
    ay = max(MIN_Y, min(MAX_Y, ay))
    s = f"{ax:.1f},{ay:.1f}"
    try:
        ser.write((s + "\n").encode())
    except serial.SerialException:
        show("SERIAL ERROR", 3.0)
        return
    expect_done = (int(round(float(s.split(",")[0]) * 10)),
                   int(round(float(s.split(",")[1]) * 10)))
    servo_done = False
    cmd_time = time.time()


def wait_done(timeout=DONE_TIMEOUT):
    end = time.time() + timeout
    while time.time() < end:
        for m in poll_serial():
            handle_msg(m)
        if servo_done:
            return True
        time.sleep(0.005)
    return False


# ИЗМ v3: как grab_laser в твоей версии (нужен только для калибровки K)
def measure_laser(n=8):
    for _ in range(5):
        cap.read()
    pts = []
    for _ in range(n):
        ok_, f = cap.read()
        if ok_:
            p = find_laser(f)
            if p is not None:
                pts.append(p)
    if len(pts) < n // 2:
        return None
    return np.median(np.array(pts), axis=0)


def move_and_measure(ax, ay):
    send_angles(ax, ay)
    wait_done()
    time.sleep(SETTLE_S)
    return measure_laser()


def calibrate(ax, ay):
    sx = 1 if ax + CAL_DEG <= MAX_X else -1
    sy = 1 if ay + CAL_DEG <= MAX_Y else -1
    p0 = move_and_measure(ax, ay)
    if p0 is None:
        return None
    p1 = move_and_measure(ax + sx * CAL_DEG, ay)
    move_and_measure(ax, ay)
    if p1 is None:
        return None
    p2 = move_and_measure(ax, ay + sy * CAL_DEG)
    move_and_measure(ax, ay)
    if p2 is None:
        return None
    add_pair(float(p0[0]), float(p0[1]), ax, ay)                 # НОВОЕ v4
    add_pair(float(p1[0]), float(p1[1]), ax + sx * CAL_DEG, ay)
    add_pair(float(p2[0]), float(p2[1]), ax, ay + sy * CAL_DEG)
    col_x = (p1 - p0) / (sx * CAL_DEG)
    col_y = (p2 - p0) / (sy * CAL_DEG)
    J = np.column_stack([col_x, col_y])
    if abs(np.linalg.det(J)) < 1.0:
        return None
    return J


# ИЗМ: ждём "Ready" вместо слепой паузы 2 с
t_end = time.time() + 4
while time.time() < t_end:
    if any(m.startswith("Ready") for m in poll_serial()):
        break
    time.sleep(0.02)
light_target(target_id)        # ИЗМ v9: при старте горит бирюзовым мишень 0

# ===== НОВОЕ v5: поиск ленты по разнице кадров «вкл» / «выкл» =====
def snap(n=4):
    for _ in range(n):
        cap.read()                     # сбрасываем старые кадры из буфера камеры
    ok_, f = cap.read()
    return f if ok_ else None


def wait_lit(timeout=1.5):
    end = time.time() + timeout
    while time.time() < end:
        for m in poll_serial():
            if m.startswith("LIT"):
                return True
            handle_msg(m)
        time.sleep(0.005)
    return False


def locate_strip(k):
    """Зажигает кусок k, сравнивает с погашенным кадром, возвращает точку центра ОКНА."""
    ser.write(b"T-1\n"); wait_lit(); time.sleep(0.25)
    off = snap()
    ser.write(f"T{k}\n".encode()); wait_lit(); time.sleep(0.25)
    on = snap()
    if off is None or on is None:
        return None
    d = cv2.cvtColor(cv2.absdiff(on, off), cv2.COLOR_BGR2GRAY)
    d = cv2.GaussianBlur(d, (5, 5), 0)
    mask = (d > LED_DIFF_THR).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnts = [c for c in cnts if cv2.contourArea(c) >= 30]
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    (cx, cy), (w, h), ang = cv2.minAreaRect(c)
    if w < h:                          # длинная сторона = вдоль ленты
        w, h, ang = h, w, ang + 90
    a = np.deg2rad(ang)
    nx, ny = -np.sin(a), np.cos(a)     # нормаль к ленте
    if ny < 0:                         # «вниз» в кадре
        nx, ny = -nx, -ny
    scale = max(w - 6, 10) / STRIP_VISIBLE_MM          # пикселей на мм на щите
    off_px = STRIP_OFFSET_MM * scale
    led_debug[k] = (cv2.boxPoints(((cx, cy), (w, h), ang)).astype(int), (cx, cy))
    return (cx + nx * off_px, cy + ny * off_px)


def select_target(k):
    global target_id, prev_dist, grow, on_target, first_move, trail, tracking
    global sound_played                # НОВОЕ v8
    target_id = k
    sound_played = False               # НОВОЕ v8: для новой мишени звук снова можно
    if not LED_MODE:
        light_target(k)                # ИЗМ v9: старый кусок гаснет, новый горит бирюзовым
    tracking = False                   # пока ищем ленту, башню не двигаем
    prev_dist, grow, on_target = None, 0, False
    first_move = True
    trail = []
    if LED_MODE:
        wait_done(); time.sleep(0.3)     # башня должна стоять, пока сравниваем кадры
        p = locate_strip(k)
        if p is None:
            led_target.pop(k, None)
            show(f"STRIP {k} NOT FOUND - check light/threshold (U/I)", 4.0)
        else:
            led_target[k] = p
            show(f"STRIP {k} found. Press G", 2.0)


# ИЗМ v2: все клавиши обрабатываются в одной функции и вызываются ВСЕГДА.
def handle_key(key):
    global tracking, grow, prev_dist, lost, on_target, angle_x, angle_y, J_inv
    global laser_smooth, target_id, EXPOSURE, THRESHOLD, bg, measuring, trail, first_move
    global LED_MODE, LED_DIFF_THR, GREEN_BLOCK, RED_ONLY, show_score   # ИЗМ v7
    global sound_played, led_probe       # НОВОЕ v8 / v9
    if key == 255:
        return True
    if key in (ord('q'), 27):
        return False
    elif key == ord('g'):
        tracking = not tracking
        grow, prev_dist, lost, on_target, measuring = 0, None, 0, False, False
        first_move = tracking            # НОВОЕ v4
        trail = []
    elif key == ord('h'):
        tracking = False
        measuring = False
        angle_x, angle_y = float(START_X), float(START_Y)
        send_angles(angle_x, angle_y)
    elif key == ord('k'):
        tracking = False
        measuring = False
        show("CALIBRATING...", 1.0)
        J = calibrate(angle_x, angle_y)
        laser_smooth = None
        grow, prev_dist, lost, on_target = 0, None, 0, False
        if J is not None:
            J_inv = np.linalg.inv(J)
            show("CALIBRATED", 3.0)
            print("J (px per deg):", J.tolist())
        else:
            show("CAL FAILED - laser not seen", 4.0)
    elif key == ord('r'):
        J_inv = None
    elif ord('0') <= key <= ord('4'):
        select_target(key - ord('0'))    # ИЗМ v5: в режиме лент сначала ищем ленту
    elif key == ord('l'):                # НОВОЕ v5: найти ленту текущей мишени заново
        select_target(target_id)
    elif key == ord('m'):                # НОВОЕ v5: ленты <-> метки ArUco
        show("v6: режим лент отключён, диоды зелёные сами", 2.0)   # ИЗМ v6
    elif key == ord('u'):                # НОВОЕ v5: порог ленты
        LED_DIFF_THR = max(5, LED_DIFF_THR - 5)
        show(f"LED thr={LED_DIFF_THR}", 1.0)
    elif key == ord('i'):
        LED_DIFF_THR += 5
        show(f"LED thr={LED_DIFF_THR}", 1.0)
    elif key == ord('o'):                # НОВОЕ v9: проверка кусков ленты по очереди
        led_probe = (led_probe + 1) % 5
        try:
            ser.write(f"S{led_probe}\n".encode())
        except serial.SerialException:
            pass
        show(f"LED PIECE {led_probe} (chain from D6). Target key 0-4 = back", 4.0)
    elif key == ord('c'):
        clicked.pop(target_id, None)
        last_target.pop(target_id, None)   # НОВОЕ v9: и забыть запомненное место метки
    elif key == ord('x'):
        trail = []
    elif key == ord('z'):                # НОВОЕ v4: забыть углы текущей мишени
        memory.pop(target_id, None)
        save_memory()
        show(f"FORGOT target {target_id}", 2.0)
    elif key == ord('e'):
        EXPOSURE -= 1
        apply_exposure()
    elif key == ord('d'):
        EXPOSURE += 1
        apply_exposure()
    elif key == ord('t'):
        THRESHOLD = max(5, THRESHOLD - 5)
    elif key == ord('y'):
        THRESHOLD += 5
    elif key == ord('b') and raw is not None:
        bg = make_score(raw)
    elif key == ord('n'):
        bg = None
    elif key == ord('v'):                # НОВОЕ v6.1: вкл/выкл глушение зелёного диода
        GREEN_BLOCK = 0 if GREEN_BLOCK > 0 else 40
        show(f"GREEN BLOCK = {GREEN_BLOCK}", 1.5)
    elif key == ord('j'):                # НОВОЕ v7: только красное вкл/выкл
        RED_ONLY = not RED_ONLY
        show(f"RED ONLY = {'on' if RED_ONLY else 'off'}", 1.5)
    elif key == ord('p'):                # НОВОЕ v8: проверить звук без попадания
        sound_played = False
        play_hit_sound()
    elif key == ord('w'):                # НОВОЕ v7: окно «что считается лазером»
        show_score = not show_score
        if not show_score:
            cv2.destroyWindow("score")
    return True


while True:
    ok, frame = cap.read()             # ИЗМ v3: снова читаем камеру прямо здесь, как у тебя
    if not ok or frame is None:
        cam_fails += 1
        if cam_fails > 30:
            show("CAMERA LOST", 1.0)
        if not handle_key(cv2.waitKey(1) & 0xFF):
            break
        continue
    cam_fails = 0
    raw = frame          # НОВОЕ: чистый кадр без рисунков (для фона B)
    frame = frame.copy()

    now = time.time()

    for m in poll_serial():
        handle_msg(m)

    laser = find_laser(raw)
    if laser is not None:
        if laser_smooth is None:
            laser_smooth = laser
        else:
            laser_smooth = (laser_smooth[0] + SMOOTH * (laser[0] - laser_smooth[0]),
                            laser_smooth[1] + SMOOTH * (laser[1] - laser_smooth[1]))
    else:
        laser_smooth = None
    if laser_smooth is not None:          # ИЗМ v4: след по сглаженной точке, меньше «шума»
        trail.append((int(laser_smooth[0]), int(laser_smooth[1])))
        trail = trail[-300:]

    corners, ids, _ = detector.detectMarkers(frame)
    target = None
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for i, m_id in enumerate(ids.flatten()):
            if int(m_id) not in seen_ids:     # НОВОЕ v4
                seen_ids.add(int(m_id))
                print("Вижу метку id =", int(m_id))
            if int(m_id) == target_id:
                pts = corners[i][0]
                cx, cy = pts[:, 0].mean(), pts[:, 1].mean()
                side = (np.linalg.norm(pts[0] - pts[1]) + np.linalg.norm(pts[1] - pts[2])) / 2
                target = (cx, cy - side * SENSOR_ABOVE_CM / MARKER_SIZE_CM)
                last_target[target_id] = target          # НОВОЕ v9: запомнили, где метка
    if target is None and TARGET_HOLD and target_id in last_target:
        target = last_target[target_id]                  # НОВОЕ v9: метку закрыл лазер — щит не двигается, берём старое место
        cv2.putText(frame, "marker hidden - using last position", (10, 110),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    if LED_MODE:                         # НОВОЕ v5: в режиме лент цель берём из света ленты
        target = led_target.get(target_id)
        if target_id in led_debug:
            box, ctr = led_debug[target_id]
            cv2.polylines(frame, [box], True, (0, 255, 0), 1)
    if target_id in clicked:
        target = clicked[target_id]

    if target is not None:
        cv2.circle(frame, (int(target[0]), int(target[1])), 10, (0, 255, 0), 2)
        cv2.circle(frame, (int(target[0]), int(target[1])), DEADZONE, (0, 120, 0), 1)
    if laser_smooth is not None:
        cv2.circle(frame, (int(laser_smooth[0]), int(laser_smooth[1])), 8, (255, 255, 0), 2)

    # ИЗМ: если DONE не пришёл (потерялся) — считаем, что доехали по таймауту
    if not servo_done and now - cmd_time > DONE_TIMEOUT:
        servo_done = True
        done_time = now

    # НОВОЕ v4: первый ход к мишени — одним движением по памяти или по общей модели
    if tracking and first_move and target is not None and servo_done and not measuring:
        first_move = False
        guess = memory.get(target_id) or predict_angles(target[0], target[1])
        if guess is not None:
            angle_x = max(MIN_X, min(MAX_X, guess[0]))
            angle_y = max(MIN_Y, min(MAX_Y, guess[1]))
            send_angles(angle_x, angle_y)
            show("JUMP " + ("by memory" if target_id in memory else "by model"), 1.0)

    # ИЗМ v2: регулятор без зависаний. Замер собирается из кадров основного цикла
    wait = RECHECK_S if on_target else SETTLE_S
    if tracking and not measuring and target is not None and servo_done \
            and now - done_time >= wait and now - last_check >= wait:
        measuring, meas_pts, meas_frames = True, [], 0
    elif measuring:
        meas_frames += 1
        if laser is not None and meas_frames > MEAS_SKIP:
            meas_pts.append(laser)

    if measuring and meas_frames >= MEASURE_FRAMES + MEAS_SKIP:
        measuring = False
        last_check = now
        p = np.median(np.array(meas_pts), axis=0) if len(meas_pts) >= max(2, MEASURE_FRAMES // 2) else None
        if not tracking or target is None:
            p = None
            lost = 0
        elif p is None:
            lost += 1
            if lost >= LOST_TRIES:
                tracking = False
                show("LASER LOST - STOP", 3.0)
        if p is not None:
            lost = 0
            ex = target[0] - p[0]
            ey = target[1] - p[1]
            dist = (ex * ex + ey * ey) ** 0.5
            if dist <= DEADZONE:
                if not on_target:
                    show(f"ON TARGET ({dist:.0f} px)", 1.5)
                    memory[target_id] = (round(angle_x, 1), round(angle_y, 1))   # НОВОЕ v4
                    add_pair(float(target[0]), float(target[1]), angle_x, angle_y)
                    save_memory()
                on_target = True
                prev_dist, grow = None, 0
            else:
                on_target = False
                if J_inv is not None:
                    d = GAIN * (J_inv @ np.array([ex, ey]))
                else:
                    step = min(MAX_STEP, dist * KP)
                    d = np.array([DIR_X * step * ex / dist, DIR_Y * step * ey / dist])
                mag = float(np.hypot(d[0], d[1]))
                if mag > MAX_STEP:
                    d = d * (MAX_STEP / mag)
                elif 0 < mag < MIN_STEP:
                    d = d * (MIN_STEP / mag)       # пробиваем мёртвую зону сервы
                # НОВОЕ v2: если по оси нужен маленький сдвиг — даём минимум
                for i in range(2):
                    if 0.05 < abs(d[i]) < MIN_AXIS:
                        d[i] = MIN_AXIS if d[i] > 0 else -MIN_AXIS
                new_x = max(MIN_X, min(MAX_X, angle_x + float(d[0])))
                new_y = max(MIN_Y, min(MAX_Y, angle_y + float(d[1])))

                if prev_dist is not None and dist > prev_dist + 3:
                    grow += 1
                else:
                    grow = 0
                prev_dist = dist

                if grow >= GROW_LIMIT:
                    tracking = False
                    grow = 0
                    show("WRONG DIR? PRESS K TO CALIBRATE", 4.0)
                elif (round(new_x, 1), round(new_y, 1)) == (round(angle_x, 1), round(angle_y, 1)):
                    tracking = False
                    show("AT LIMIT - target out of range", 4.0)
                else:
                    angle_x, angle_y = new_x, new_y
                    send_angles(angle_x, angle_y)

    # НОВОЕ v2: след лазера — видно, по какой траектории он реально ехал
    for i in range(1, len(trail)):
        cv2.line(frame, trail[i - 1], trail[i], (255, 0, 255), 1)

    state = "TRACKING" if tracking else "PAUSED (G start, H center, K calibrate, P sound, O leds)"
    cv2.putText(frame, f"{state} | Target {target_id} | Angles {angle_x:.1f},{angle_y:.1f} | Hits {hits}",
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    cv2.putText(frame, f"exp={EXPOSURE} thr={THRESHOLD} bg={'on' if bg is not None else 'off'} "
                       f"cal={'on' if J_inv is not None else 'off'} servo={'stop' if servo_done else 'move'} "
                       f"gb={GREEN_BLOCK} red={'on' if RED_ONLY else 'off'} mem={sorted(memory)} mode={'LED' if LED_MODE else 'ARUCO'}",
                (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    if time.time() < banner_until:
        cv2.putText(frame, banner, (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 3)

    if show_score and raw is not None:   # НОВОЕ v7: окно «что считается лазером»
        sc = make_score(raw)
        if bg is not None:
            sc = cv2.subtract(sc, bg)
        sc = cv2.cvtColor(cv2.convertScaleAbs(sc, alpha=2.0), cv2.COLOR_GRAY2BGR)
        if laser is not None:
            cv2.circle(sc, (int(laser[0]), int(laser[1])), 12, (0, 0, 255), 2)
        cv2.imshow("score", sc)

    cv2.imshow("Laser Turret CV", frame)
    if not handle_key(cv2.waitKey(1) & 0xFF):   # ИЗМ v2: клавиши в handle_key()
        break

try:
    ser.write(b"S-1\n")                  # ИЗМ v8: погасить диоды при выходе
except Exception:
    pass
cap.release()
ser.close()
cv2.destroyAllWindows()
