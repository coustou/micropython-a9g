# GPS-трекер для A9G на MicroPython (порт pulkin/micropython ports/gprs_a9).
# Реализует протокол device↔server (docs/protocol.md, gps-tracker/docs/api/):
#   1. допуск  POST /api/v1/devices/auth: ident-режим {app_id, self_number, ident(, date)}
#              по MASTER_KEY/self_number (спеки 027/031); номер — из USSD-пробы (спека 029);
#   2. канал   WebSocket (RFC 6455) с Authorization: Bearer <token>
#   3. кадры   location {lat, lon, spd[, stale]}, heartbeat {power_mode}, ack {revision}
#              settings → ack; error → журнал; ping → pong; переподключение 1,2,4…60 с
#   4. GPS     gps.get_location() (градусы ×100, порядок lon/lat — GPS_ORDER)
#   5. позиция /gps_tracker.pos («v1 <lat> <lon>», совместим с C-прошивкой)
# Запуск: импортируется как frozen-модуль (см. README порта) либо `import tracker`.
# Вывод: print() → stdout (в кастомной сборке — HST-UART 921600).

import time
import ujson as json
import uhashlib as hashlib
import ubinascii
import urandom
import socket
import cellular
import audio
import gps
import machine
import uos as os

import config
import identcalc
try:
    import config_local as cfg
except ImportError:
    cfg = config

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def log(msg):
    print("[tracker] " + msg)


def wd_reset():
    """Кормёжка watchdog + отметка живости главного цикла (не бросает
    исключений).

    machine.watchdog_liveness() — RAM-отметка для независимого кормильщика
    в порту: он кормит WDT только пока отметка обновляется. Двойная защита:
    прямой сброс работает как раньше, а короткие блокировки C-вызовов
    больше не убивают плату; зависание основного цикла (в т.ч. любой
    бесконечный цикл, не доходящий до этой функции) по-прежнему даёт
    сброс по WDT."""
    try:
        machine.watchdog_reset()
    except Exception:
        pass
    try:
        machine.watchdog_liveness()
    except Exception:
        pass


# Активный EventLog (устанавливается в run()); до этого phase_mark — no-op
_EVLOG = None

# Файл «последней фазы»: перезаписывается перед каждым потенциально
# блокирующим вызовом (темп ограничен PHASE_MIN_INTERVAL_S — износ flash
# минимален). Переживает перезагрузку: при старте читается и уходит в
# EventLog/на сервер строкой `phase <ts> froze <фаза>` — так следующий
# wdt-сброс укажет блокирующий вызов БЕЗ серийного захвата (F-0024).
PHASE_FILE = "/phase_now.txt"
PHASE_MIN_INTERVAL_S = 10  # износ flash: не чаще раза в 10 с (шторм = много фаз)

# Совместимость: на устройстве time = utime (ticks_*), на хосте (selftest,
# CPython) — stdlib time без ticks_*
try:
    _phase_ticks_ms = time.ticks_ms
    _phase_ticks_diff = time.ticks_diff
except AttributeError:
    _phase_ticks_ms = lambda: int(time.time() * 1000)
    _phase_ticks_diff = lambda a, b: a - b

_phase_last_ms = 0

# Отладочная трассировка (управляется кадром settings с сервера, чекбокс
# «Отладочная трассировка» в SPA). Выключена: фазовые метки/файл froze и
# UART-пары не пишутся — в обычной работе дебаг-инфы нет. Включена: каждая
# итерация помечается (cCrRgGfFpP + phase-файл/метки) — при зависании
# последний непарный символ/строка укажут вызов (F-0030/F-0031).
DEBUG_TRACE = False


def set_debug_trace(on):
    """Включить/выключить отладочную трассировку (кадр settings)."""
    global DEBUG_TRACE
    DEBUG_TRACE = bool(on)

# UART-трассировка вызовов рабочего цикла: пара символов на КАЖДЫЙ вызов
# (pre до, post после; hst_putc неблокирующий, 921600 бод — объём копеечный).
# Серийный захват: ПОСЛЕДНИЙ НЕПАРНЫЙ символ перед тишиной = зависший вызов:
#   c/C — cellular.poll_call(); r/R — ws.read_message(); g/G — gpsmon.poll()
#   (nmea_data); f/F — read_fix(); p/P — pos save; s/S — send_frame.
# UART-трассировка вызовов рабочего цикла: пара символов на КАЖДЫЙ вызов
# (pre до, post после; hst_putc неблокирующий, 921600 бод — объём копеечный).
# Серийный захват: ПОСЛЕДНИЙ НЕПАРНЫЙ символ перед тишиной = зависший вызов:
#   c/C — cellular.poll_call(); r/R — ws.read_message(); g/G — gpsmon.poll()
#   (nmea_data); f/F — read_fix(); p/P — pos save; s/S — send_frame.
_uart_last_ms = 0


def uart_mark(ch):
    """Напечатать открывающий символ ch. True — вызвать uart_raw(post)
    после вызова. Печатает только при включённой DEBUG_TRACE."""
    global _uart_last_ms
    if not DEBUG_TRACE:
        return False
    _uart_last_ms = _phase_ticks_ms()
    try:
        print(ch, end="")
    except Exception:
        pass
    return True


def uart_raw(ch):
    if not DEBUG_TRACE:
        return
    try:
        print(ch, end="")
    except Exception:
        pass


def phase_mark(name, force=False):
    """Метка фазы перед блокирующей операцией (диагностика wdt-сбросов).

    Работает только при включённой отладочной трассировке (DEBUG_TRACE,
    чекбокс в SPA). Никогда не бросает исключений. force=True — писать
    не смотря на ограничение темпа (редкие фазы переподключения)."""
    if not DEBUG_TRACE:
        return
    global _phase_last_ms
    ev = _EVLOG
    now_ms = _phase_ticks_ms()
    limited = _phase_ticks_diff(now_ms, _phase_last_ms) < PHASE_MIN_INTERVAL_S * 1000
    if ev is not None and (force or not limited):
        try:
            ts = get_utc_ts(False)
            ev.append("phase %d %s" % (ts, name) if ts else "phase pending %s" % name)
        except Exception:
            pass
    if force or not limited:
        _phase_last_ms = now_ms
        try:
            with open(PHASE_FILE, "w") as f:
                f.write("%d %s" % (get_utc_ts(False) or 0, name))
        except Exception:
            pass


# ----------------------------- светодиоды -----------------------------

class GpsMonitor(object):
    """«GPS получает данные?»: валидный фикс (RMC A / GSA fix>1) — True."""

    def __init__(self):
        self.active = False

    def poll(self):
        """Обновить признак; вызывать регулярно (не блокирует)."""
        try:
            n = gps.nmea_data()
            rmc = n[0] if n else None
            gsa = n[1] if n else None
            ok = False
            if rmc is not None and len(rmc) > 1 and rmc[1] in (True, "A", 1):
                ok = True
            if gsa is not None and len(gsa) > 1 and gsa[1] in (2, 3):
                ok = True
            self.active = ok
        except Exception:
            self.active = False
        return self.active


class Leds(object):
    """Индикация pudding board (неблокирующая, вызывать tick() часто).

    Синий GPIO27 — статус подключения (500/500 без сервера, 300/2000 при
    подключении) + тройной миг при отправке кадра.
    Зелёный GPIO28 — статус GPS: 300/300, если данных от спутников нет;
    горит постоянно, если GPS получает данные (валидный фикс).
    """

    def __init__(self, status_pin, gps_pin, cfg):
        self.enabled = False
        try:
            self.status = machine.Pin(status_pin, machine.Pin.OUT, value=0)
            self.gpsled = machine.Pin(gps_pin, machine.Pin.OUT, value=0)
            self.enabled = True
            self.on_disconnected = cfg.LED_ON_DISCONNECTED_MS
            self.off_disconnected = cfg.LED_OFF_DISCONNECTED_MS
            self.on_connected = cfg.LED_ON_CONNECTED_MS
            self.off_connected = cfg.LED_OFF_CONNECTED_MS
            self.tx_blinks = cfg.LED_TX_BLINKS
            self.tx_on = cfg.LED_TX_ON_MS
            self.tx_off = cfg.LED_TX_OFF_MS
            self.gps_no_data = cfg.LED_GPS_NO_DATA_MS
            self.cycle_start = time.ticks_ms()
            self.gps_cycle_start = time.ticks_ms()
            self.flash_until = time.ticks_ms()
            log("leds on gpio%d (status/tx), gpio%d (gps)" % (status_pin, gps_pin))
        except Exception as e:
            log("led init failed: %s" % e)

    def tick(self, connected, gps_active=False):
        """Обновить состояние светодиодов (не блокирует)."""
        if not self.enabled:
            return
        now = time.ticks_ms()
        # синий: тройной миг передачи перекрывает цикл статуса
        total = self.tx_blinks * (self.tx_on + self.tx_off)
        if time.ticks_diff(self.flash_until, now) > 0:
            seg = total - time.ticks_diff(self.flash_until, now)  # с начала вспышки
            period = self.tx_on + self.tx_off
            idx = seg // period
            if idx < self.tx_blinks and (seg % period) < self.tx_on:
                self.status.value(1)
            else:
                self.status.value(0)
        else:
            if time.ticks_diff(now, self.flash_until) > 3000:
                self.flash_until = now  # защита от переполнения после простоя
            if connected:
                on, off = self.on_connected, self.off_connected
            else:
                on, off = self.on_disconnected, self.off_disconnected
            phase = time.ticks_diff(now, self.cycle_start) % (on + off)
            self.status.value(1 if phase < on else 0)
        # зелёный: GPS получает данные — горит; нет — 300/300
        if gps_active:
            self.gpsled.value(1)
        else:
            phase = time.ticks_diff(now, self.gps_cycle_start) % (2 * self.gps_no_data)
            self.gpsled.value(1 if phase < self.gps_no_data else 0)

    def flash_tx(self):
        """Тройной миг синего: кадр уходит на сервер."""
        if not self.enabled:
            return
        total = self.tx_blinks * (self.tx_on + self.tx_off)
        self.flash_until = time.ticks_add(time.ticks_ms(), total)
        self.status.value(1)


# ----------------------------- сеть и допуск -----------------------------

def _poll_call_dispatch(voice):
    """Опросить событие звонка и передать его в voice (если передан).

    В офлайн-циклах `voice` ранее не был доступен (NameError) и события
    звонков ПОТЕРЯЛИСЬ — входящий с доверенного номера не отвечался, пока
    устройство было без канала (F-0028)."""
    try:
        evt = cellular.poll_call()
        if evt is not None and voice is not None:
            voice.on_call_event(evt)
        return evt
    except Exception as e:
        log("voice: poll error: %s" % e)
        return None


def wait_network(timeout_s=300, leds=None, connected=False, gpsmon=None, sdq=None, voice=None):
    """Ждать регистрацию в сети GSM. True — зарегистрированы."""
    t0 = time.time()
    last_log = 0.0
    last_fix = 0.0
    while time.time() - t0 < timeout_s:
        try:
            if cellular.is_sim_present() and cellular.is_network_registered():
                return True
        except OSError:
            pass
        if leds:
            leds.tick(connected, gpsmon.poll() if gpsmon else False)
        wd_reset()
        # голосовые события звонка опрашиваются и в офлайн-фазах
        _poll_call_dispatch(voice)
        # офлайн: валидный фикс — в очередь на SD (спека 025, ФТ-1)
        if sdq and sdq.enabled and time.time() - last_fix >= cfg.SD_QUEUE_FIX_INTERVAL_S:
            last_fix = time.time()
            fix = read_fix()
            if fix:
                ts = get_utc_ts(gpsmon.active if gpsmon else False)
                if ts:
                    sdq.buffer(ts, fix[0], fix[1], read_speed_kph())
        now = time.time()
        if now - last_log >= 10:
            last_log = now
            try:
                sim = cellular.is_sim_present()
            except OSError:
                sim = None
            log("waiting network %ds sim=%s" % (now - t0, sim))
        time.sleep(0.2)
    return False


def gprs_activate(timeout_s=180, leds=None, connected=False, gpsmon=None, sdq=None, voice=None):
    """Активировать GPRS, перебирая APN и учётные данные. True — активен.

    Лестница восстановления (F-0028, цель владельца — связь после звонка
    за секунды-минуты, без ребута):
      круг 1 комбинаций не удался → принудительная деактивация PDP;
      круг 2 не удался → цикл flight mode ON/OFF (полный ре-аттач модема
      без перезагрузки — после голосового звонка PDP часто не поднимается
      иначе);
      круг 3+ — обычные попытки; окончательная эскалация (machine.reset)
      в run() по числу неудачных вызовов gprs_activate.
    """
    try:
        if cellular.gprs():
            log("gprs already active ip=%s" % socket.get_local_ip())
            return True
    except OSError:
        pass
    # F-0028: после голосового звонка PDP-контекст часто подвисает —
    # деактивировать его СРАЗУ (быстро, если контекст уже мёртв), чтобы не
    # тратить первый 2-минутный круг APN впустую.
    try:
        log("gprs: proactive context deactivation")
        wd_reset()
        cellular.gprs(False)
    except Exception as e:
        log("gprs: proactive deactivation failed: %s" % e)
    t0 = time.time()
    i = 0
    consec_fail = 0
    combos = [(apn, user, pwd) for apn in cfg.APNS for (user, pwd) in cfg.GPRS_CREDENTIALS]
    last_fix = 0.0
    while time.time() - t0 < timeout_s:
        apn, user, pwd = combos[i % len(combos)]
        try:
            log("gprs activate apn=%s user=%s" % (apn, user))
            wd_reset()  # cellular.gprs() блокирует в C до ~25 с (порт: 10+15)
            if cellular.gprs(apn, user, pwd):
                log("gprs active ip=%s" % socket.get_local_ip())
                return True
        except OSError as e:
            log("gprs activate failed apn=%s err=%s" % (apn, e))
            consec_fail += 1
            if "already on" in str(e):
                log("gprs active ip=%s" % socket.get_local_ip())
                return True
        i += 1
        # Лестница восстановления (F-0028/F-0030): после голосового звонка
        # PDP не поднимается активацией — нужен полный ре-аттач модема.
        # Ждать полного круга APN (~100 с) бессмысленно: flight-цикл запускаем
        # уже после 2 неудачных попыток подряд (первые комбинации — APN
        # владельца; если не поднялись, это точно «после-звонковое» состояние).
        if consec_fail >= 2:
            consec_fail = 0
            try:
                log("gprs: 2 attempts failed, flight mode cycle (re-attach)")
                wd_reset()
                cellular.flight_mode(True)
                time.sleep(3)
                wd_reset()
                cellular.flight_mode(False)
                # ждём ре-регистрацию в сети (коротко, не блокируя надолго)
                for _ in range(30):
                    wd_reset()
                    try:
                        if cellular.is_network_registered():
                            break
                    except OSError:
                        pass
                    time.sleep(1)
                t0 += 90  # ре-аттач — самый перспективный шаг, дать бюджет
            except Exception as e:
                log("gprs: flight mode cycle failed: %s" % e)
        t_apn = time.time()
        while time.time() - t_apn < 5:
            if leds:
                leds.tick(connected, gpsmon.poll() if gpsmon else False)
            wd_reset()
            _poll_call_dispatch(voice)
            if sdq and sdq.enabled and time.time() - last_fix >= cfg.SD_QUEUE_FIX_INTERVAL_S:
                last_fix = time.time()
                fix = read_fix()
                if fix:
                    ts = get_utc_ts(gpsmon.active if gpsmon else False)
                    if ts:
                        sdq.buffer(ts, fix[0], fix[1], read_speed_kph())
            time.sleep(0.2)
    return False


def connect_targets(ip_hint=None):
    """Цели TCP-подключения по приоритету (F-0017): известный IP (после
    допуска), резервный IP из конфига, имя хоста — последним.

    Порядок важен: s.settimeout() НЕ ограничивает DNS-резолв (блокировка
    в C-слое платформы) — наблюдаемые зависания wdt на этапе
    переподключения происходили в DNS внутри connect() по имени. Коннект
    по IP ограничен таймаутом честно. Если IP сервера изменился — первая
    попытка упадёт по таймауту/ошибке и сработает путь по имени.
    """
    out = []
    for target in (ip_hint, cfg.SERVER_IP_FALLBACK, cfg.SERVER_HOST):
        if target and target not in out:
            out.append(target)
    return out


def connect_tcp(targets, timeout_s):
    """TCP-соединение: перебор целей, между попытками кормим watchdog
    (попытка по имени может блокироваться дольше таймаута сокета).

    Перед каждой попыткой — метка фазы в EventLog (Этап 0 диагностики
    wdt-сбросов): если плата перезагрузилась по watchdog, последняя строка
    `phase` укажет блокирующую операцию (например, DNS по имени)."""
    last_err = None
    for target in targets:
        wd_reset()
        phase_mark("tcp target=%s port=%d" % (target, cfg.SERVER_PORT), force=True)
        s = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(timeout_s)
            s.connect((target, cfg.SERVER_PORT))
            return s, target
        except OSError as e:
            last_err = e
            if s is not None:
                try:
                    s.close()
                except Exception:
                    pass
            log("connect %s:%d failed: %s" % (target, cfg.SERVER_PORT, e))
    if last_err is None:  # список целей пуст (конфиг сломан) — не маскировать
        last_err = OSError("connect: no targets configured")
    raise last_err


def auth_body(gps_active=False):
    """Тело POST /api/v1/devices/auth (спеки 027/031): (body, mode).

    ident-режим: кадр {"app_id", "self_number", "ident"(, "date")} —
    номер из USSD-пробы (SELF_NUMBER_NUMBER, спека 029), ident =
    HMAC-SHA256 по self_number (спека 031: IMSI из допуска исключён);
    date — только при валидном UTC. Без номера допуск невозможен:
    поднять ошибку (переподключение повторит цикл с новой пробой при
    следующей загрузке).
    """
    number = SELF_NUMBER_NUMBER
    if not number:
        # Лог на каждой попытке допуска: цикл переподключения идёт с backoff
        # 1…60 с, повторная USSD-проба — при следующей загрузке (НФТ-4).
        log("auth: self_number unavailable (USSD probe failed)")
        raise OSError("auth: self_number unavailable (USSD probe failed)")
    ts = get_utc_ts(gps_active)
    frame = {"app_id": cfg.APP_ID, "self_number": number,
             "ident": identcalc.ident_for(number, ts)}
    if ts:
        frame["date"] = identcalc.canon_date(ts)
    # Собственный GPRS-адрес устройства (спека 031, замечание владельца): за NAT
    # оператора сервер видит только адрес шлюза — номер сообщаем сами. На хосте
    # (selftest) порт-функции нет — поле просто не добавляется.
    get_local_ip = getattr(socket, "get_local_ip", None)
    if get_local_ip is not None:
        try:
            local_ip = get_local_ip()
            if local_ip:
                frame["ip"] = local_ip
        except OSError as e:
            log("auth: local ip unavailable: %s" % e)
    return json.dumps(frame), "ident"


# Кэш последнего известного IP сервера (внутренняя flash-FS): допуск и WS
# подключаются по нему без DNS (Этап 2 диагностики F-0021 — остаточный риск
# F-0017: DNS в C-слое не ограничен settimeout и может висеть дольше watchdog).
AUTH_IP_CACHE_PATH = "/auth_ip.txt"


def load_cached_ip():
    """Последний известный IP сервера (строка из кэша) или None."""
    try:
        with open(AUTH_IP_CACHE_PATH) as f:
            ip = f.read().strip()
        return ip or None
    except Exception:
        return None


def save_cached_ip(ip):
    """Запомнить IP сервера, использованный в успешном допуске."""
    if not ip:
        return
    try:
        with open(AUTH_IP_CACHE_PATH, "w") as f:
            f.write(ip)
        log("auth ip cached %s" % ip)
    except Exception as e:
        log("auth ip cache write failed: %s" % e)


def http_auth(gps_active=False, leds=None, gpsmon=None, ip_hint=None):
    """Допуск устройства: POST /api/v1/devices/auth → (token, ws_path, ip).

    Вычисление ident — разовое HMAC-SHA256 при допуске (не в горячем
    цикле, НФТ-4). ip_hint — кэшированный IP прошлых допусков: коннект
    по нему не требует DNS (Этап 2, остаточный риск F-0017/F-0021).
    """
    body, mode = auth_body(gps_active)
    log("auth: mode=%s" % mode)
    phase_mark("auth send", force=True)
    s, target = connect_tcp(connect_targets(ip_hint), cfg.AUTH_TIMEOUT_S)
    resolved_ip = None
    try:
        try:  # IP, который реально использовали (DNS уже отработал) — для WS
            peer = s.getpeername()
            if peer and peer[0]:
                resolved_ip = peer[0]
        except Exception:
            pass  # порт может не поддерживать getpeername — не критично
        req = (
            "POST %s HTTP/1.1\r\nHost: %s:%d\r\n"
            "Content-Type: application/json\r\nAccept: application/json\r\n"
            "Content-Length: %d\r\nConnection: close\r\n\r\n%s"
            % (cfg.AUTH_PATH, cfg.SERVER_HOST, cfg.SERVER_PORT, len(body), body)
        )
        s.send(req)
        data = b""
        t0 = time.time()
        while len(data) < 4096:
            if time.time() - t0 > cfg.AUTH_TIMEOUT_S * 2:  # дедлайн против «капельного» ответа
                raise OSError("auth: response deadline")
            try:
                chunk = s.recv(1024)
            except OSError:
                break
            if not chunk:
                break
            data += chunk
    finally:
        s.close()

    head, _, payload = bytes(data).partition(b"\r\n\r\n")
    lines = head.decode("utf-8", "replace").split("\r\n")
    if not lines or not lines[0].startswith("HTTP/"):
        raise OSError("auth: bad response")
    status = int(lines[0].split()[1])
    log("auth: HTTP %d from %s" % (status, target))
    if status != 200:
        raise OSError("auth: HTTP %d" % status)

    try:
        resp = json.loads(payload.decode("utf-8", "replace"))
        token = resp["token"]
        ws_path = resp.get("ws_path", cfg.WS_PATH)
        # запомнить IP: при переподключении/перезагрузке допуск пойдёт по нему
        # без DNS (если getpeername не поддержан, а коннект был по IP — берём его)
        ip_to_cache = resolved_ip
        if not ip_to_cache and target and ":" not in target \
                and target.replace(".", "").isdigit():
            ip_to_cache = target
        save_cached_ip(ip_to_cache)
        return token, ws_path, resolved_ip
    except Exception as e:
        raise OSError("auth: bad body (%s)" % e)


# ----------------------------- WebSocket -----------------------------

def ws_handshake(token, ws_path, ip_hint=None):
    """Открыть WS-канал: TCP + рукопожатие, проверка Sec-WebSocket-Accept.

    ip_hint — IP, полученный при http_auth (F-0017): коннект по нему не
    требует DNS (который не ограничен settimeout и был причиной wdt-зависаний
    на переподключении). Кормим watchdog перед блокирующей фазой.
    """
    wd_reset()
    key = ubinascii.b2a_base64(bytes([urandom.getrandbits(8) for _ in range(16)]))
    key = key.decode("ascii").strip()  # padding "==" обязателен: сервер декодирует ключ
    s, target = connect_tcp(connect_targets(ip_hint), cfg.WS_TIMEOUT_S)
    phase_mark("ws send", force=True)
    req = (
        "GET %s HTTP/1.1\r\nHost: %s:%d\r\n"
        "Upgrade: websocket\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n"
        "Authorization: Bearer %s\r\n\r\n"
        % (ws_path, cfg.SERVER_HOST, cfg.SERVER_PORT, key, token)
    )
    s.send(req)

    resp = b""
    t0 = time.time()
    try:
        while b"\r\n\r\n" not in resp:
            # дедлайн на весь handshake: recv ограничен WS_TIMEOUT_S на попытку,
            # но капельная отдача байтов растянула бы цикл бесконечно (F-0017)
            if time.time() - t0 > cfg.WS_TIMEOUT_S * 2:
                raise OSError("ws: handshake deadline")
            chunk = s.recv(256)
            if not chunk:
                raise OSError("ws: connection closed during handshake")
            resp += chunk
    except OSError:
        try:  # ревью M-серии: не терять сокет при ошибке приёма
            s.close()
        except Exception:
            pass
        raise
    head, _, rest = bytes(resp).partition(b"\r\n\r\n")
    lines = head.decode("utf-8", "replace").split("\r\n")

    if not lines[0].split()[1] == "101":
        log("ws: handshake failed: %s" % lines[0])
        s.close()
        raise OSError("ws: handshake failed")

    accept = None
    for ln in lines[1:]:
        if ln.lower().startswith("sec-websocket-accept:"):
            accept = ln.split(":", 1)[1].strip()
    expected = ubinascii.b2a_base64(
        hashlib.sha1((key + WS_GUID).encode("ascii")).digest()
    ).decode("ascii").strip()
    if accept != expected:
        log("ws: bad accept")
        s.close()
        raise OSError("ws: bad Sec-WebSocket-Accept")

    log("ws: handshake ok (via %s)" % target)
    ws = WebSocket(s)
    ws.feed(rest)
    # короткий таймаут чтения: иначе recv блокирует до AUTH_TIMEOUT_S и тики
    # светодиодов/цикла редки (наблюдалось: синий LED «горит 5 с, не горит 35 с»)
    try:
        s.settimeout(0.1)
    except Exception:
        pass
    return ws


class WebSocket(object):
    """Минимальный WS-клиент поверх usocket: текстовые кадры, ping/pong, close."""

    def __init__(self, sock):
        self.sock = sock
        self.buf = b""
        self.closed = False
        self.last_rx = time.ticks_ms()  # время последнего кадра от сервера

    def feed(self, data):
        self.buf += data

    def send_text(self, payload):
        """Клиентский текстовый кадр: FIN=1, маска (RFC 6455)."""
        b = payload.encode("utf-8") if isinstance(payload, str) else payload
        mask = bytes(urandom.getrandbits(8) for _ in range(4))
        header = bytearray(b"\x81")
        n = len(b)
        if n < 126:
            header.append(0x80 | n)
        elif n < 65536:
            header.append(0x80 | 126)
            header += n.to_bytes(2, "big")
        else:
            header.append(0x80 | 127)
            header += n.to_bytes(8, "big")
        header += mask
        self.sock.write(bytes(header) + bytes(c ^ mask[i & 3] for i, c in enumerate(b)))

    def send_pong(self, payload=b""):
        mask = bytes(urandom.getrandbits(8) for _ in range(4))
        header = bytearray(b"\x8a")
        header.append(0x80 | len(payload))
        header += mask
        self.sock.write(bytes(header) + bytes(c ^ mask[i & 3] for i, c in enumerate(payload)))

    def _read_exact(self, n, timeout_s):
        """Прочитать n байт с суммарным таймаутом; None при обрыве."""
        t0 = time.time()
        while len(self.buf) < n:
            if time.time() - t0 > timeout_s:
                return False
            try:
                chunk = self.sock.recv(512)
            except OSError:
                return False
            if not chunk:
                self.closed = True
                return False
            self.buf += chunk
        return True

    def read_message(self, timeout_s):
        """Вернуть (opcode, payload_str) или None (нет сообщения/таймаут).

        Бросает OSError при обрыве соединения или протокольной ошибке.
        Фрагментация текстовых кадров собирается.
        """
        if not self._read_exact(2, timeout_s):
            return None
        b0, b1 = self.buf[0], self.buf[1]
        self.buf = self.buf[2:]
        self.last_rx = time.ticks_ms()  # любой входящий кадр — признак живого канала
        opcode = b0 & 0x0F
        masked = bool(b1 & 0x80)
        ln = b1 & 0x7F
        if ln == 126:
            if not self._read_exact(2, timeout_s):
                return None
            ln = int.from_bytes(self.buf[:2], "big")
            self.buf = self.buf[2:]
        elif ln == 127:
            if not self._read_exact(8, timeout_s):
                return None
            ln = int.from_bytes(self.buf[:8], "big")
            self.buf = self.buf[8:]
        if masked:
            if not self._read_exact(4, timeout_s):
                return None
            mask = self.buf[:4]
            self.buf = self.buf[4:]
        if not self._read_exact(ln, timeout_s):
            return None
        payload = self.buf[:ln]
        self.buf = self.buf[ln:]
        if masked:
            payload = bytes(c ^ mask[i & 3] for i, c in enumerate(payload))

        if opcode == 0x9:  # ping → pong
            self.send_pong(payload)
            return None
        if opcode == 0xA:  # pong — игнорируем
            return None
        if opcode == 0x8:  # close
            self.closed = True
            raise OSError("ws: server closed")
        if opcode == 0x1 or opcode == 0x2:
            return payload.decode("utf-8", "replace")
        # 0 — продолжение фрагмента: обрабатываются ниже (см. collect)
        raise OSError("ws: unexpected opcode %d" % opcode)

    def close(self):
        try:
            mask = bytes(urandom.getrandbits(8) for _ in range(4))
            header = bytearray(b"\x88\x80")
            self.sock.write(bytes(header) + mask)
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass


# ----------------------------- GPS и позиция -----------------------------

_last_raw_logged = False


def read_fix():
    """Свежая точка (lat, lon) в градусах или None.

    Эмпирика на плате: gps.get_location() возвращает (lat, lon) в градусах
    (README порта ошибочно говорит «градусы ×100»); масштаб определяется
    автоматически: если значение не может быть градусом — делим на 100.
    """
    global _last_raw_logged
    try:
        loc = gps.get_location()
    except Exception:
        return None
    if not loc or loc[0] is None or loc[1] is None:
        return None
    a, b = float(loc[0]), float(loc[1])
    if a == 0.0 and b == 0.0:
        return None
    if a == 90.0 and b == 0.0:
        # Сентинель отсутствия фикса модуля (наблюдение 2026-12-24): GPS без
        # фикса отдаёт ровно (90, 0) — «Северный полюс» в реальную треку не нужен.
        return None
    if not _last_raw_logged:
        _last_raw_logged = True
        log("gps raw location=%s" % (loc,))

    def plausible(lat, lon):
        return -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0

    # масштаб: значения вне диапазона градусов считаем градусами ×100
    if abs(a) > 90.0 or abs(b) > 180.0:
        a, b = a / 100.0, b / 100.0
        if not (plausible(a, b) or plausible(b, a)):
            return None

    if cfg.GPS_ORDER == "lonlat":
        lat, lon = b, a
    elif cfg.GPS_ORDER == "latlon":
        lat, lon = a, b
    else:  # auto
        if plausible(a, b) and not plausible(b, a):
            lat, lon = a, b      # первый — широта
        elif plausible(b, a) and not plausible(a, b):
            lat, lon = b, a      # первый — долгота
        else:
            lat, lon = a, b      # неоднозначно: эмпирика порта (lat, lon)
    if not plausible(lat, lon):
        return None
    return lat, lon


def read_speed_kph():
    """Скорость по VTG, км/ч (или 0.0)."""
    try:
        vtg = gps.nmea_data()[6]
        if vtg and vtg[3] is not None:
            spd = float(vtg[3])
            return spd if spd >= 0.0 else 0.0
    except Exception:
        pass
    return 0.0


def load_position():
    """Последняя валидная точка из /gps_tracker.pos или None."""
    try:
        with open(cfg.POSITION_FILE) as f:
            line = f.readline().strip()
        parts = line.split()
        if len(parts) != 3 or parts[0] != "v1":
            log("saved position is invalid")
            return None
        lat, lon = float(parts[1]), float(parts[2])
        if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
            log("saved position loaded lat=%.6f lon=%.6f" % (lat, lon))
            return lat, lon
        log("saved position is invalid")
    except Exception:
        log("no saved position")
    return None


class PositionStore(object):
    """Хранение последней валидной точки: RAM + файл (не чаще SAVE_INTERVAL)."""

    def __init__(self):
        self.last = load_position()
        self.dirty = False
        self.saved_once = False
        self.last_save = 0.0

    def update(self, lat, lon):
        self.last = (lat, lon)
        self.dirty = True
        now = time.time()
        if not self.saved_once or now - self.last_save >= cfg.POSITION_SAVE_INTERVAL_SEC:
            self.save(now)

    def save(self, now=None):
        if self.last is None:
            return
        now = time.time() if now is None else now
        try:
            with open(cfg.POSITION_FILE, "w") as f:
                f.write("v1 %.6f %.6f\n" % self.last)
            self.dirty = False
            self.saved_once = True
            self.last_save = now
            log("position saved lat=%.6f lon=%.6f" % self.last)
        except Exception as e:
            log("position save failed: %s" % e)


def read_accuracy():
    """Оценка точности фикса по GPS: acc ≈ HDOP × 4 м (эмпирика для
    модуля A9G), округление до 0.1 м; None — данных нет.

    Протокол допускает необязательное поле `acc` (спека 005) — сервер
    сохраняет его в locations.accuracy_m и отдаёт в API/SPA.
    """
    try:
        gga = gps.nmea_data()[2]
        if gga and gga[5] is not None:
            acc = float(gga[5]) * 4.0
            if 0 <= acc <= 10000:
                return float("%.1f" % acc)
    except Exception:
        pass
    return None


def read_gsm_signal():
    """Уровень GSM-сигнала в dBm (спека 042): конверсия CSQ
    (cellular.get_signal_quality() -> (rssi 0-31, rxqual)) —
    dBm = -113 + 2*rssi, диапазон -113…-51; None — данных нет
    (rssi None/99/вне диапазона, любая ошибка чтения).

    Сервер сохраняет значение в locations.gsm_rssi_dbm и отдаёт
    в API/SPA (тултип карты).
    """
    try:
        rssi, _ = cellular.get_signal_quality()
        if rssi is not None and 0 <= int(rssi) <= 31:
            return -113 + 2 * int(rssi)
    except Exception:
        pass
    return None


def read_telemetry():
    """Телеметрия для кадра location (спеки 039/042): dict с полями
    sat_tracked/sat_visible (спутники в фиксе/в обзоре), fix (качество
    фикса GGA), alt (высота GGA, м), hdg (курс VTG, градусы),
    gsig (уровень GSM-сигнала, dBm) — только те, что читаются;
    None — нет ни одного. Все вызовы защищены: телеметрия не может
    помешать отправке точки.

    Сервер сохраняет поля в locations.{sat_tracked,sat_visible,fix_quality,
    altitude_m,heading_deg,gsm_rssi_dbm} и отдаёт в API/SPA (тултип карты).
    """
    tele = {}
    try:
        nmea = gps.nmea_data()
    except Exception:
        nmea = None
    # спутники: get_satellites() = (tracked из GGA, visible из GSV)
    try:
        tracked, visible = gps.get_satellites()
        if tracked is not None and 0 <= int(tracked) <= 255:
            tele["sat_tracked"] = int(tracked)
        if visible is not None and 0 <= int(visible) <= 255:
            tele["sat_visible"] = int(visible)
    except Exception:
        pass
    if nmea:
        try:
            gga = nmea[2]
            if gga and gga[3] is not None and 0 <= int(gga[3]) <= 255:
                tele["fix"] = int(gga[3])
        except Exception:
            pass
        try:
            gga = nmea[2]
            if gga and gga[6] is not None:
                alt = float(gga[6])
                if -10000.0 <= alt <= 10000.0:
                    tele["alt"] = float("%.1f" % alt)
        except Exception:
            pass
        try:
            vtg = nmea[6]
            if vtg and vtg[0] is not None:
                hdg = float(vtg[0])
                if 0.0 <= hdg <= 360.0:
                    tele["hdg"] = float("%.1f" % hdg)
        except Exception:
            pass
    try:
        gsig = read_gsm_signal()
        if gsig is not None:
            tele["gsig"] = gsig
    except Exception:
        pass
    return tele or None


def _tele_log(tele):
    """Суффикс строки лога с телеметрией (спеки 039/042): '' или
    ' sat=T/V fix=N alt=M hdg=D gsig=-67' — только присутствующие поля."""
    if not tele:
        return ""
    out = ""
    if "sat_tracked" in tele or "sat_visible" in tele:
        out += " sat=%s/%s" % (tele.get("sat_tracked", -1), tele.get("sat_visible", -1))
    if "fix" in tele:
        out += " fix=%d" % tele["fix"]
    if "alt" in tele:
        out += " alt=%.1f" % tele["alt"]
    if "hdg" in tele:
        out += " hdg=%.1f" % tele["hdg"]
    if "gsig" in tele:
        out += " gsig=%d" % tele["gsig"]
    return out


def fmt_location(lat, lon, spd, stale, acc=None, tele=None):
    """Кадр location; acc — оценка точности (м, спека 005); tele — телеметрия
    GPS/GSM (спеки 039/042, read_telemetry): необязательные поля протокола,
    сервер сохраняет их в locations и отдаёт в API/SPA."""
    frame = {
        "type": "location",
        "lat": float("%.6f" % lat),
        "lon": float("%.6f" % lon),
        "spd": float("%.1f" % (spd if spd >= 0 else 0.0)),
    }
    if acc is not None:
        frame["acc"] = float("%.1f" % acc)
    if tele:
        for key in ("sat_tracked", "sat_visible", "fix"):
            v = tele.get(key)
            if v is not None and 0 <= int(v) <= 255:
                frame[key] = int(v)
        v = tele.get("alt")
        if v is not None and -10000.0 <= float(v) <= 10000.0:
            frame["alt"] = float("%.1f" % v)
        v = tele.get("hdg")
        if v is not None and 0.0 <= float(v) <= 360.0:
            frame["hdg"] = float("%.1f" % v)
        v = tele.get("gsig")
        if v is not None and -113 <= int(v) <= -51:
            frame["gsig"] = int(v)
    if stale:
        frame["stale"] = True
    return json.dumps(frame)


# ----------------------------- офлайн-буфер SD (спека 025) -----------------------------

class SdQueue(object):
    """Очередь координат на SD-карте: JSONL-файлы в /t/gps_track, ротация
    по размеру/количеству (FIFO), курсор досылки в sent.txt. Без карты
    функция отключается сама (ФТ-5); ошибки FS не фатальны.

    Строка очереди: {"ts":<unix>,"lat":…,"lon":…,"spd":…} — ts берётся
    в момент фиксации (GPS при фиксе, иначе RTC; валидация диапазона в
    get_utc_ts). Точки, отправленные напрямую по живому каналу, в очередь
    не пишутся (ФТ-4).
    """

    def __init__(self):
        self.enabled = False
        self.pending = 0
        self.cur_size = 0     # размер текущего файла записи (в RAM; новый файл — при старте, ФТ-3)
        self.cur_name = None
        self.unavail_last = 0.0
        try:
            self._ensure_dir()
            self._probe_write()
            self.enabled = True
            self.pending = self._count_all()
            log("sd queue ok: %s, pending=%d" % (cfg.SD_QUEUE_DIR, self.pending))
        except Exception as e:
            self._log_unavailable(e)
            log("sd queue disabled: write probe failed (no card?)")
            self._diag_dump(e)  # F-0033: временно, до решения вопроса TF

    def _diag_dump(self, e):
        """Разовая диагностика при старте без карты (F-0033): содержимое
        корня ФС, точные ошибки mkdir/open по /t. Убрать после решения."""
        try:
            log("sd diag: root=%r" % (os.listdir("/"),))
        except Exception as e2:
            log("sd diag: listdir(/) failed: %r" % e2)
        for p in ("/t", cfg.SD_QUEUE_DIR):
            try:
                os.mkdir(p)
                log("sd diag: mkdir %s ok" % p)
            except Exception as e2:
                log("sd diag: mkdir %s -> %r" % (p, e2))
        try:
            f = open("/t/diag.txt", "w")
            f.write("d")
            f.close()
            log("sd diag: write /t/diag.txt ok")
        except Exception as e2:
            log("sd diag: write /t/diag.txt -> %r" % e2)

    def _probe_write(self):
        """Пробная запись при старте (F-0016): mkdir может удаться и без
        карты (каталог живёт в flash-FS), а первая запись упадёт —
        отсутствие карты детектируем сразу, а не при первой точке
        (иначе журнал обманывал: «sd queue ok» без карты)."""
        path = cfg.SD_QUEUE_DIR + "/.probe"
        with open(path, "w") as f:
            f.write("p")
        with open(path) as f:  # закрыть ДО remove: открытый файл на FAT не удалить
            if f.read() != "p":
                raise OSError("probe readback mismatch")
        os.remove(path)

    def _ensure_dir(self):
        try:
            os.listdir(cfg.SD_QUEUE_DIR)
        except Exception:
            try:
                os.mkdir(cfg.SD_QUEUE_DIR)
            except Exception:
                # /t может не существовать без карты — это штатная деградация
                os.mkdir("/t")
                os.mkdir(cfg.SD_QUEUE_DIR)

    def _log_unavailable(self, e):
        now = time.time()
        if now - self.unavail_last >= 60:  # не чаще раза в 60 с (спека ФТ-5)
            self.unavail_last = now
            log("sd queue unavailable: %s" % e)

    def _files(self):
        """Список (номер, имя) файлов очереди по возрастанию номера."""
        try:
            names = os.listdir(cfg.SD_QUEUE_DIR)
        except Exception as e:
            self._log_unavailable(e)
            return []
        out = []
        for n in names:
            # qXXXX.jsonl
            if len(n) == 11 and n[0] == "q" and n[5:] == ".jsonl":
                try:
                    out.append((int(n[1:5], 16), n))
                except ValueError:
                    continue
        out.sort()
        return out

    def _next_file(self):
        """Имя нового файла очереди; при переполнении слотов — FIFO-удаление
        старых (наименьшие номера; текущий — самый новый — не трогаем),
        чтобы после создания нового файла их было не более лимита.
        Возвращает (имя, число_строк_в_удалённых_файлах) — удалённые строки
        вычитаются из pending (F-0025): иначе счётчик навсегда завышен."""
        files = self._files()
        max_num = -1
        for num, name in files:
            if num > max_num:
                max_num = num
        deleted_lines = 0
        if len(files) >= cfg.SD_QUEUE_MAX_FILES:
            excess = len(files) - cfg.SD_QUEUE_MAX_FILES + 1
            deleted = 0
            for num, name in files:
                if deleted >= excess:
                    break
                if num == max_num:
                    continue  # текущий файл не удаляем
                try:
                    deleted_lines += self._count_file(name)
                    os.remove(cfg.SD_QUEUE_DIR + "/" + name)
                    deleted += 1
                except Exception:
                    pass
        # после wraparound 0xFFFF имя может совпасть с существующим файлом
        # (m1, F-0025): новые точки дописались бы в старый файл вперемешку —
        # берём первый свободный номер.
        names = set(name for num, name in files)
        num = (max_num + 1) % 0x10000
        while "q%04x.jsonl" % num in names:
            num = (num + 1) % 0x10000
        return "q%04x.jsonl" % num, deleted_lines

    def _count_file(self, name):
        """Число строк в одном файле очереди (для коррекции pending)."""
        n = 0
        with open(cfg.SD_QUEUE_DIR + "/" + name) as f:
            while f.readline():
                n += 1
        return n

    def buffer(self, ts, lat, lon, spd, tele=None):
        """Записать точку в очередь. False — не удалось (точка теряется,
        как и без функции; спека ФТ-6). При первой ошибке записи очередь
        отключается до следующей перезагрузки (ФТ-5): наблюдение
        2026-12-22 — дефектная карта исчезает из системы при записи
        (`ENOENT`), повторные попытки усугубляют нестабильность.
        tele — телеметрия GPS (спека 039), те же необязательные поля."""
        if not self.enabled:
            return False
        try:
            if not self.cur_name or self.cur_size >= cfg.SD_QUEUE_FILE_MAX_BYTES:
                self.cur_name, deleted_lines = self._next_file()
                self.cur_size = 0
                if deleted_lines:
                    # FIFO удалил непрочитанные точки — pending корректируем
                    # (F-0025), иначе счётчик врёт до перезагрузки.
                    self.pending = max(0, self.pending - deleted_lines)
            path = cfg.SD_QUEUE_DIR + "/" + self.cur_name
            row = {
                "ts": int(ts),
                "lat": float("%.6f" % lat),
                "lon": float("%.6f" % lon),
                "spd": float("%.1f" % (spd if spd >= 0 else 0.0)),
            }
            if tele:
                for key in ("sat_tracked", "sat_visible", "fix"):
                    v = tele.get(key)
                    if v is not None and 0 <= int(v) <= 255:
                        row[key] = int(v)
                v = tele.get("alt")
                if v is not None and -10000.0 <= float(v) <= 10000.0:
                    row["alt"] = float("%.1f" % v)
                v = tele.get("hdg")
                if v is not None and 0.0 <= float(v) <= 360.0:
                    row["hdg"] = float("%.1f" % v)
                v = tele.get("gsig")
                if v is not None and -113 <= int(v) <= -51:
                    row["gsig"] = int(v)
            line = json.dumps(row) + "\n"
            with open(path, "a") as f:
                f.write(line)
            self.cur_size += len(line)
            self.pending += 1
            log("buffered ts=%d lat=%.6f lon=%.6f (pending=%d)" % (ts, lat, lon, self.pending))
            return True
        except Exception as e:
            self.enabled = False  # ФТ-5: отключение при первой ошибке записи
            self._log_unavailable(e)
            log("sd queue disabled until reboot (write failed)")
            return False

    def _count_all(self):
        """Число строк во всех файлах очереди (для pending после старта)."""
        n = 0
        for num, name in self._files():
            try:
                with open(cfg.SD_QUEUE_DIR + "/" + name) as f:
                    while f.readline():
                        n += 1
            except Exception:
                continue
        return n

    def _cursor(self):
        """(имя файла, номер строки) последней отправленной точки; None —
        курсора нет/битый: досылка с самого старого файла (ФТ-6)."""
        try:
            with open(cfg.SD_QUEUE_DIR + "/sent.txt") as f:
                line = f.readline().strip()
            name, num = line.split()
            return name, int(num)
        except Exception:
            return None, 0

    def _save_cursor(self, name, num):
        """Атомарная запись курсора (F-0025): sent.tmp + rename вместо
        open("w") — сбой питания между усечением и записью оставлял пустой
        sent.txt и досылку всего бэклога с нуля (дубли)."""
        try:
            with open(cfg.SD_QUEUE_DIR + "/sent.tmp", "w") as f:
                f.write("%s %d\n" % (name, num))
            os.rename(cfg.SD_QUEUE_DIR + "/sent.tmp", cfg.SD_QUEUE_DIR + "/sent.txt")
        except Exception as e:
            self.enabled = False  # карта пропала — отключаем до перезагрузки
            self._log_unavailable(e)

    def upload(self, ws, leds):
        """Дослать очередь старыми вперёд (ФТ-4): кадры location с ts,
        без stale, темп ≤ SD_QUEUE_SEND_RATE кадров/с. Курсор двигается
        после каждой отправленной строки; ошибка канала прерывает досылку
        (продолжится после переподключения с курсора); битые строки/файлы
        пропускаются. Возвращает число отправленных точек."""
        sent = 0
        files = self._files()
        if not files:
            return 0
        cname, cnum = self._cursor()
        start_idx = 0
        if cname is not None:
            for i, (num, name) in enumerate(files):
                if name == cname:
                    start_idx = i
                    break
            else:
                cname, cnum = None, 0  # файла курсора нет — с самого старого
        delay = 1.0 / max(1, cfg.SD_QUEUE_SEND_RATE)
        for idx in range(start_idx, len(files)):
            fname = files[idx][1]
            path = cfg.SD_QUEUE_DIR + "/" + fname
            try:
                f = open(path)
            except Exception as e:
                log("sd queue skip file %s: %s" % (fname, e))
                continue
            lineno = 0
            try:
                while True:
                    line = f.readline()
                    if not line:
                        break
                    lineno += 1
                    if cname == fname and lineno <= cnum:
                        continue  # уже отправлено ранее
                    line = line.strip()
                    if not line:
                        continue  # пустая строка — мусор (ФТ-6)
                    try:
                        pt = json.loads(line)
                        frame_d = {
                            "type": "location",
                            "lat": float("%.6f" % pt["lat"]),
                            "lon": float("%.6f" % pt["lon"]),
                            "spd": float("%.1f" % pt["spd"]),
                            "ts": int(pt["ts"]),
                        }
                        # телеметрия GPS (спека 039): строки старой прошивки без полей
                        for key in ("sat_tracked", "sat_visible", "fix"):
                            v = pt.get(key)
                            if isinstance(v, int) and 0 <= v <= 255:
                                frame_d[key] = v
                        v = pt.get("alt")
                        if isinstance(v, float) and -10000.0 <= v <= 10000.0:
                            frame_d["alt"] = float("%.1f" % v)
                        v = pt.get("hdg")
                        if isinstance(v, float) and 0.0 <= v <= 360.0:
                            frame_d["hdg"] = float("%.1f" % v)
                        v = pt.get("gsig")
                        if isinstance(v, int) and -113 <= v <= -51:
                            frame_d["gsig"] = v
                        frame = json.dumps(frame_d)
                    except Exception as e:
                        log("sd queue skip line %s:%d (%s)" % (fname, lineno, e))
                        self._save_cursor(fname, lineno)
                        continue
                    send_frame(ws, frame, leds)
                    sent += 1
                    self._save_cursor(fname, lineno)
                    # pending уменьшаем только после успешного сохранения
                    # курсора: иначе при сбое FS точка отправлена, но после
                    # перезагрузки уйдёт повторно, а счётчик уже обнулён.
                    self.pending = max(0, self.pending - 1)
                    wd_reset()
                    time.sleep(delay)
            except OSError as e:
                log("sd queue upload interrupted: %s" % e)
                return sent
            finally:
                # F-0025: закрываем fd при любом исходе, включая не-OSError
                # (например MemoryError на слабой RAM) — иначе дескриптор
                # утекает до перезагрузки.
                try:
                    f.close()
                except Exception:
                    pass
        log("sd queue drained, sent=%d, pending=%d" % (sent, self.pending))
        return sent


def send_frame(ws, payload, leds):
    """Отправить кадр с индикацией передачи (вспышка зелёного светодиода)."""
    if leds:
        leds.flash_tx()
    ws.send_text(payload)


# ----------------------------- журнал перезагрузок -----------------------------

EVENT_LOG_MAX_ENTRIES = 1000  # не более 1000 последних строк в кадре log
EVENT_PENDING_FLUSH_S = 10.0  # период дозаписи pending-строк в рабочем цикле

_EPOCH_2000 = 946684800  # unix-время 2000-01-01 (эпоха gps.time() в порту)


# Допустимый диапазон unix UTC для записи в журнал: 2024-01-01 … 2035-01-01.
# Всё вне — мусор источника (наблюдалось: GPS время «+20 лет», 2026-12-22) —
# такую метку не пишем, запись остаётся pending до появления честного времени.
_TS_MIN = 1_704_067_200
_TS_MAX = 2_051_222_400


def _ts_from_raw(raw):
    """Число секунд → unix UTC; None, если значение непохоже ни на что.

    gps.time() даёт секунды с эпохи 2000 (~0.7e9…1.5e9) — добавляем смещение;
    RTC (time.time()) обычно уже unix (>1.5e9); меньше 0.7e9 — «секунды с
    включения» или мусор → None. Результат дополнительно проверяется
    диапазоном 2024…2035 (защита от испорченных источников времени).
    """
    try:
        ts = int(raw)
    except Exception:
        return None
    if 700_000_000 <= ts <= 1_500_000_000:  # секунды с 2000 года
        ts += _EPOCH_2000
    if _TS_MIN <= ts <= _TS_MAX:
        return ts
    return None


# Причины перезагрузки — битовая маска machine.power_on_cause()
# (api_inc_pm.h): EXCEPTION=зависание/watchdog, KEY=кнопка питания,
# CHARGE=подача питания, ALARM=будильник, RESET=программный сброс,
# UNKNOWN. Запрос владельца 2026-12-23: понимать причину перезагрузки.
REBOOT_CAUSE_BITS = (
    (0x01, "key"),
    (0x02, "charge"),
    (0x04, "alarm"),
    (0x08, "wdt"),
    (0x10, "reset"),
    (0x80, "unknown"),
)


def reboot_cause_token():
    """Токен причины перезагрузки ("wdt"/"key"/…) или "" — не определена."""
    try:
        cause = machine.power_on_cause()
    except Exception:
        return ""
    tokens = [tok for bit, tok in REBOOT_CAUSE_BITS if cause & bit]
    return "+".join(tokens)


def get_utc_ts(gps_active=False):
    """Unix UTC секунды (int) или None, если времени ещё нет.

    «GPS или GPRS — что быстрее»: RTC платформа обновляет с сети
    (TIME_SetIsAutoUpdateRtcTime), GPS даёт gps.time(). Приоритет — RTC:
    он синхронизирован сетью и переживёт сбой GPS-времени (наблюдалось
    значение «+20 лет»). Точность ±минуты допустима — это журнал
    перезагрузок.
    """
    try:
        ts = _ts_from_raw(time.time())
    except Exception:
        ts = None
    if ts:
        return ts
    if gps_active:
        try:
            ts = _ts_from_raw(gps.time())
        except Exception:
            ts = None
        if ts:
            return ts
    return None


class EventLog(object):
    """Журнал перезагрузок: /tracker_events.log + счётчик /reboot_count.txt.

    Ошибки файловой системы не фатальны (как в PositionStore): try/except + log.
    """

    def __init__(self):
        self.pending = 0  # строк 'reboot pending', ждущих метки времени
        self.pending_cause = None  # причина перезагрузки, когда определится

    # poll_cause: дозаполнить причину, когда событие API_EVENT_ID_POWER_ON
    # придёт (ранний record_boot её ещё не видит). Вызывать периодически.
    def poll_cause(self):
        if self.pending_cause is not None:
            return
        tok = reboot_cause_token()
        if tok:
            self.pending_cause = tok

    # --- счётчик перезагрузок ---
    def count(self):
        try:
            with open(cfg.EVENT_COUNT_PATH) as f:
                return max(0, int(f.read().strip() or 0))
        except Exception:
            return 0

    def _write_count(self, n):
        try:
            with open(cfg.EVENT_COUNT_PATH, "w") as f:
                f.write(str(n))
        except Exception as e:
            log("reboot count write failed: %s" % e)

    def bump_count(self):
        """Инкрементировать счётчик перезагрузок, вернуть новое значение."""
        n = self.count() + 1
        self._write_count(n)
        return n

    def reset_count(self):
        """Сбросить счётчик (кадр reset_count от сервера)."""
        self._write_count(0)
        log("reboot count reset")

    # --- журнал ---
    def read(self):
        """Строки журнала (без переводов строки); [] при отсутствии/ошибке."""
        try:
            with open(cfg.EVENT_LOG_PATH) as f:
                return [ln.rstrip("\n") for ln in f if ln.strip()]
        except Exception:
            return []

    def _write_lines(self, lines):
        with open(cfg.EVENT_LOG_PATH, "w") as f:
            for ln in lines:
                f.write(ln if ln.endswith("\n") else ln + "\n")

    def append(self, line):
        try:
            with open(cfg.EVENT_LOG_PATH, "a") as f:
                f.write(line + "\n")
            self.trim()
        except Exception as e:
            log("event log append failed: %s" % e)

    def trim(self):
        """Обрезать СТАРЫЕ строки при превышении EVENT_LOG_MAX_BYTES.

        Читаем построчно (без os.stat и чтения файла целиком в RAM), при
        превышении лимита перезаписываем файл, отбросив начало.
        """
        try:
            total = 0
            with open(cfg.EVENT_LOG_PATH) as f:
                for ln in f:
                    total += len(ln)
            if total <= cfg.EVENT_LOG_MAX_BYTES:
                return
            # запас 25%, чтобы не перезаписывать файл на каждом событии
            target = cfg.EVENT_LOG_MAX_BYTES * 3 // 4
            drop = total - target
            skipped = 0
            kept = []
            with open(cfg.EVENT_LOG_PATH) as f:
                for ln in f:
                    if skipped < drop:
                        skipped += len(ln)
                        continue
                    kept.append(ln)
            self._write_lines(kept)
            log("event log trimmed %d -> %d bytes" % (total, sum(len(l) for l in kept)))
        except Exception as e:
            log("event log trim failed: %s" % e)

    def clear(self):
        """Усечь лог до пустого (после успешной отправки кадра log)."""
        try:
            with open(cfg.EVENT_LOG_PATH, "w") as f:
                f.write("")
        except Exception as e:
            log("event log clear failed: %s" % e)

    def entries(self):
        """Строки для кадра log: не более EVENT_LOG_MAX_ENTRIES последних
        (суммарный лимит 200 КБ уже обеспечен EVENT_LOG_MAX_BYTES)."""
        lines = self.read()
        if len(lines) > EVENT_LOG_MAX_ENTRIES:
            lines = lines[-EVENT_LOG_MAX_ENTRIES:]
        return lines, len(lines)

    # --- события загрузки ---
    def record_boot(self, gps_active=False):
        """Записать событие загрузки; вернуть новое значение счётчика.

        Формат: `reboot <ts> [причина]` — причина (запрос владельца
        2026-12-23): битовая маска machine.power_on_cause()
        (EXCEPTION=зависание/watchdog, KEY=кнопка, RESET=программный сброс,
        CHARGE=подача питания, ALARM=будильник). Если время ещё не валидно —
        `reboot pending [причина]`, позже перепишет flush_pending().
        Причина приходит событием API_EVENT_ID_POWER_ON — при раннем старте
        её может ещё не быть, тогда чистый `reboot pending`, а poll_cause()
        дозаполнит.
        """
        n = self.bump_count()
        ts = get_utc_ts(gps_active)
        cause = reboot_cause_token()
        if ts:
            line = "reboot %d" % ts if not cause else "reboot %d %s" % (ts, cause)
            self.append(line)
            log("reboot logged count=%d ts=%d%s" % (n, ts, (" cause=%s" % cause) if cause else ""))
        else:
            self.append("reboot pending" if not cause else "reboot pending %s" % cause)
            self.pending += 1
            log("reboot logged count=%d (pending ts)" % n)
        return n

    def log_call(self, number, duration, ts=None, gps_active=False):
        """Событие принятого звонка: `call <ts> <номер> <длительность>`.

        number — канонизированные цифры (7923…); duration — секунды;
        ts — время НАЧАЛА звонка (unix UTC), если недоступно — время
        записи. Без валидного времени — `call pending <номер>
        <длительность>`, позже перепишет flush_pending().
        """
        if not ts:
            ts = get_utc_ts(gps_active)
        if ts:
            self.append("call %d %s %d" % (ts, number, duration))
            log("call logged %s dur=%d" % ("…" + number[-4:], duration))
        else:
            self.append("call pending %s %d" % (number, duration))
            self.pending += 1
            log("call logged %s dur=%d (pending ts)" % ("…" + number[-4:], duration))

    def log_call_ignored(self, number, gps_active=False):
        """Событие звонка с недоверенного номера: `call_ignored <ts> <номер>`."""
        ts = get_utc_ts(gps_active)
        if ts:
            self.append("call_ignored %d %s" % (ts, number))
            log("call_ignored logged %s" % ("…" + number[-4:]))
        else:
            self.append("call_ignored pending %s" % number)
            self.pending += 1
            log("call_ignored logged %s (pending ts)" % ("…" + number[-4:]))

    def flush_pending(self, gps_active=False):
        """Переписать pending-строки после появления времени/причины:
        `reboot`/`call`/`call_ignored` получают последний валидный ts
        (+ причина перезагрузки, если она определилась).

        Файл перезаписывается целиком; один раз — флаг pending сбрасывается.
        """
        if not self.pending:
            return
        ts = get_utc_ts(gps_active)
        if not ts:
            return
        cause = self.pending_cause
        try:
            out = []
            for ln in self.read():
                if ln == "reboot pending":
                    out.append("reboot %d" % ts if not cause else "reboot %d %s" % (ts, cause))
                elif ln.startswith("reboot pending "):
                    # причина уже была в pending (record_boot поймал раньше)
                    out.append("reboot %d %s" % (ts, ln[len("reboot pending "):]))
                elif ln.startswith("call pending "):
                    out.append("call %d %s" % (ts, ln[len("call pending "):]))
                elif ln.startswith("call_ignored pending "):
                    out.append("call_ignored %d %s" % (ts, ln[len("call_ignored pending "):]))
                else:
                    out.append(ln)
            self._write_lines(out)
            self.pending = 0
            log("pending reboot entries stamped ts=%d" % ts)
        except Exception as e:
            log("event log flush failed: %s" % e)


def handle_log_request(ws, evlog):
    """Кадр log_request → кадр log с журналом перезагрузок.

    Отправка через ws.send_text напрямую (не send_frame): тройной миг LED —
    только для телеметрии. Лог чистится ТОЛЬКО после успешной отправки;
    при ошибке отправки лог остаётся (сервер запросит снова).

    Кадр канала ограничен 4096 байтами (MAX_MESSAGE_BYTES сервера): берём
    ПОСЛЕДНИЕ строки, влезающие в ~3.5 КБ (запас на JSON-обёртку); более
    старые записи при очистке отбрасываются (штатный лог — единицы строк,
    лимит 200 КБ существует только на случай аномалии).
    """
    entries, n = evlog.entries()
    count = evlog.count()
    while len(entries) > 1:
        frame = json.dumps(
            {"type": "log", "reboot_count": count, "entries": entries}
        )
        if len(frame) <= 3500:
            break
        entries.pop(0)
    frame = json.dumps({"type": "log", "reboot_count": count, "entries": entries})
    try:
        ws.send_text(frame)
    except Exception as e:
        log("log send failed, log kept: %s" % e)
        return
    evlog.clear()
    dropped = n - len(entries)
    if dropped > 0:
        log("log sent %d entries (%d old dropped, frame cap), cleared" % (len(entries), dropped))
    else:
        log("log sent %d entries, cleared" % n)


def handle_reset_count(ws, evlog):
    """Кадр reset_count → счётчик в 0, журнал очищен (история уже на сервере),
    ответ count_ack (тоже без вспышки LED). Очистка журнала исключает
    повторную выгрузку старых строк-дублей после сброса."""
    evlog.reset_count()
    evlog.clear()
    try:
        ws.send_text(json.dumps({"type": "count_ack", "reboot_count": 0}))
    except Exception as e:
        log("count_ack send failed: %s" % e)


# ----------------------------- голосовой канал (спека 026) -----------------------------

def normalize_number(value):
    """Нормализация номера: оставить только цифры (для сравнения по суффиксу)."""
    if value is None:
        return ""
    return "".join(c for c in str(value) if c.isdigit())


def canonical_russian(digits):
    """Канонизация российского номера: 8923…/923…/+7923…/7923… → 7923….

    Вход — только цифры. 11 цифр с ведущей 8 → ведущая 8 заменяется на 7;
    10 цифр (без префикса) → добавляется 7; остальное — как есть.
    """
    if len(digits) == 11 and digits[0] == "8":
        return "7" + digits[1:]
    if len(digits) == 10:
        return "7" + digits
    return digits


class VoiceCall(object):
    """Голосовой канал: входящий звонок с доверенного номера → автоответ и
    прослушка (микрофон + динамик). Настройки — опциональные поля кадра
    settings: voice_call_enabled (bool), trusted_number (строка или null);
    старые серверы их не присылают — тогда настройки не меняются, ack тот же.

    Колбэк cellular.on_call приходит двух видов: строка номера (входящий
    звонок) или bool (hangup, см. modcellular_notify_call_hangup).
    """

    def __init__(self, evlog=None):
        self.evlog = evlog  # журнал событий (EventLog); None — без журнала
        self.enabled = bool(cfg.VOICE_CALL_ENABLED_DEFAULT) and bool(cfg.VOICE_TRUSTED_NUMBER_DEFAULT)
        self.trusted = canonical_russian(normalize_number(cfg.VOICE_TRUSTED_NUMBER_DEFAULT))
        self.active = False  # звонок сейчас идёт (GPRS приостановлен)
        self.started_at = 0.0
        self.started_ts = None  # unix UTC начала звонка
        self.caller = ""  # канонизированный номер активного звонка

    def load_persisted(self):
        """Применить сохранённые настройки голосового канала (переживают
        перезагрузку): до подключения к серверу работает последняя
        конфигурация (замечание владельца 2026-12-23)."""
        enabled, trusted = None, None
        try:
            with open(cfg.VOICE_SETTINGS_PATH) as f:
                parts = f.readline().strip().split()
            if len(parts) >= 2 and parts[0] == "v1":
                enabled = bool(int(parts[1]))
                trusted = parts[2] if len(parts) > 2 else ""
        except Exception:
            return  # файла нет — остаются дефолты
        if enabled is None:
            return
        self.enabled = enabled and bool(trusted)
        if trusted:
            self.trusted = trusted
        tail = ("…" + self.trusted[-4:]) if self.trusted else "—"
        log("voice: restored from device, enabled=%s trusted=%s" % (self.enabled, tail))

    def save_persisted(self):
        """Сохранить настройки голосового канала (формат v1 <0|1> <номер>)."""
        try:
            with open(cfg.VOICE_SETTINGS_PATH, "w") as f:
                f.write("v1 %d %s\n" % (1 if self.enabled else 0, self.trusted))
        except Exception as e:
            log("voice: settings save failed: %s" % e)

    def apply_settings(self, data):
        """Применить опциональные поля кадра settings.

        Поле отсутствует → значение не меняется (старый сервер присылает
        кадр без них); поле = null → явная установка («выключено»/«номер
        нет»), поэтому различаем отсутствие и null.
        """
        if "voice_call_enabled" in data:
            self.enabled = bool(data.get("voice_call_enabled"))
        if "trusted_number" in data:
            # канонизация: +7…/8…/923… → 7923… (все форматы эквивалентны)
            self.trusted = canonical_russian(normalize_number(data.get("trusted_number")))
        # пустой доверенный номер выключает функцию, даже если enabled=True
        if not self.trusted:
            self.enabled = False
        self.save_persisted()  # настройки переживают перезагрузку
        tail = ("…" + self.trusted[-4:]) if self.trusted else "—"
        log("voice: enabled=%s trusted=%s" % (self.enabled, tail))

    def match(self, number):
        """Совпадение входящего номера с доверенным: оба канонизируются
        (8…/без префикса/+7… → 7…), затем сравнение по суффиксу 9–10 цифр
        (короткий доверенный номер — целиком)."""
        if not self.enabled or not self.trusted:
            return False
        digits = canonical_russian(normalize_number(number))
        if not digits:
            return False
        log("voice: incoming from …%s" % digits[-4:])
        if digits == self.trusted:
            return True
        if len(self.trusted) < 9:
            return digits.endswith(self.trusted)
        for n in (10, 9):
            if len(digits) >= n and digits[-n:] == self.trusted[-n:]:
                return True
        return False

    def on_call_event(self, arg):
        """Единая точка входа колбэка cellular.on_call: строка — входящий
        звонок, bool — завершение звонка (hangup). Всё тело в try/except:
        необработанное исключение в scheduled-callback может уронить задачу
        (наблюдение 2026-12-22: зависание платы при звонке)."""
        log("voice: call event (%s)" % type(arg).__name__)
        try:
            if isinstance(arg, bool):
                self.on_hangup()
            else:
                self.on_incoming(arg)
        except Exception as e:
            log("voice: call event error: %s" % e)
            try:
                self.close()
            except Exception:
                pass

    def on_incoming(self, number):
        """Входящий звонок: ответить и открыть аудио, только если номер
        совпал с доверенным; иначе пропустить (не отвечать).
        Все звонки (принятые и проигнорированные) — в журнал устройства."""
        if self.active:
            log("voice: already active, ignoring incoming")
            return
        digits = canonical_russian(normalize_number(number))
        if not self.match(number):
            log("voice: call ignored")
            if self.evlog:
                self.evlog.log_call_ignored(digits)
            return
        try:
            # пауза перед ответом — как в demo_call.c (OS_Sleep(5000)):
            # слишком ранний CALL_Answer может не сработать
            time.sleep(2)
            log("voice: answering…")
            if not cellular.answer():
                raise OSError("answer() returned False")
            log("voice: answer ok, opening audio")
            # аудио инициализируется при КАЖДОМ звонке и НЕ закрывается на
            # hangup (как в demo_call.c): повторное открытие после закрытия
            # оставляло кодек без звука (наблюдение 2026-12-22: звонок 1 —
            # звук есть, звонки 2-6 — без звука)
            audio.mic_open()
            audio.speaker_open()
            audio.speaker_set_volume(10)
            audio.mic_set_mute(False)
            self.active = True
            self.started_at = time.time()
            self.started_ts = get_utc_ts(True)
            self.caller = digits
            log("voice: answered call")
        except Exception as e:
            log("voice: answer failed: %s" % e)

    def on_hangup(self):
        """Завершение звонка (удалённая сторона или наш лимит). Аудио НЕ
        закрываем — кодек остаётся готов к следующему звонку (см.
        on_incoming; закрытие ломало звук последующих звонков). В журнал
        устройства — событие с номером и длительностью."""
        if not self.active:
            return
        duration = int(time.time() - self.started_at) if self.started_at else 0
        self.active = False
        self.started_at = 0.0
        if self.evlog:
            self.evlog.log_call(self.caller or "unknown", duration, ts=self.started_ts)
        log("voice: call ended, dur=%ds" % duration)

    def close(self):
        """Аварийное закрытие аудио (только при ошибке ответа)."""
        try:
            audio.mic_close()
            audio.mic_set_mute(True)
            audio.speaker_close()
        except Exception as e:
            log("voice: audio close failed: %s" % e)
        self.active = False
        self.started_at = 0.0

    def tick_limit(self, now):
        """Лимит длительности: при превышении VOICE_CALL_MAX_SEC — hangup.
        Вызывать в рабочем цикле (не блокирует)."""
        if self.active and now - self.started_at > cfg.VOICE_CALL_MAX_SEC:
            log("voice: max duration %ds, hanging up" % cfg.VOICE_CALL_MAX_SEC)
            try:
                cellular.dial(False)  # hangup
            except Exception as e:
                log("voice: hangup failed: %s" % e)
            self.close()

    def close(self):
        """Закрыть аудио (безопасно вызывать в любом состоянии)."""
        self.active = False
        self.started_at = 0.0
        try:
            audio.mic_close()
            audio.mic_set_mute(True)
            audio.speaker_close()
        except Exception as e:
            log("voice: audio close failed: %s" % e)


# ----------------------------- служебная информация (кадр service) -----------------------------

# Идентификаторы SIM, считанные при загрузке; заполняет read_sim_info().
# До чтения — None: кадр service корректен и без них (проверка на сервере допускает null).
SIM_INFO = {"imsi": None, "iccid": None}


def read_sim_info():
    """Считать идентификаторы SIM в модульный кэш SIM_INFO (запрос владельца
    2026-12-23: они уходят серверу кадром service). Вызывается один раз при
    загрузке — modem-запросы блокирующие, в горячий цикл их не ставить.

    ICCID может быть None: модем этой SIM его не отдаёт (подтверждено железом).
    """
    global SIM_INFO
    try:
        iccid = cellular.get_iccid()
    except Exception as e:
        iccid = None
        log("sim: iccid unavailable (%s)" % e)
    try:
        imsi = cellular.get_imsi()
    except Exception as e:
        imsi = None
        log("sim: imsi unavailable (%s)" % e)
    if iccid is not None or imsi is not None:
        log("sim: iccid=%s imsi=%s" % (iccid or "-", imsi or "-"))
    SIM_INFO = {"imsi": imsi, "iccid": iccid}


def service_frame():
    """Кадр service со служебной информацией устройства (запрос владельца
    2026-12-23): IMSI/ICCID из кэша при загрузке, версия прошивки из конфига.
    Отправляется один раз за подключение, сразу после первого heartbeat."""
    return json.dumps({
        "type": "service",
        "imsi": SIM_INFO.get("imsi"),
        "iccid": SIM_INFO.get("iccid"),
        "fw": cfg.FW_VERSION,
    })


# ----------------------------- основной цикл -----------------------------

# ----------------------------- собственный номер SIM (спека 029) -----------------------------

# Статусы попытки USSD (ФТ-3).
SELF_NUMBER_STATUS_OK = "ok"
SELF_NUMBER_STATUS_NO_NUMBER = "no_number"
SELF_NUMBER_STATUS_ERROR = "error"
SELF_NUMBER_STATUS_TIMEOUT = "timeout"

SELF_NUMBER_TEXT_MAX = 160
SELF_NUMBER_HEX_MAX = 400

# GSM 03.38 default alphabet (7-bit): базовые символы и расширение ESC.
_GSM7_BASIC = (
    "@£$¥èéùìòÇ\nØø\rÅåΔ_ΦΓΛΩΠΨΣΘΞ\x1bÆæßÉ"
    " !\"#¤%&'()*+,-./0123456789:;<=>?"
    "¡ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÑÜ§"
    "¿abcdefghijklmnopqrstuvwxyzäöñüà"
)
_GSM7_EXT = {
    0x0A: "\f", 0x14: "^", 0x28: "{", 0x29: "}", 0x2F: "\\",
    0x3C: "[", 0x3D: "~", 0x3E: "]", 0x40: "|", 0x65: "€",
}


def _decode_gsm7(raw):
    """Распаковать GSM 7-bit (little-endian по битам) в строку."""
    septets = []
    acc = 0
    bits = 0
    for b in raw:
        acc |= ((b & 0xFF) << bits)
        bits += 8
        while bits >= 7:
            septets.append(acc & 0x7F)
            acc >>= 7
            bits -= 7
    out = []
    i = 0
    while i < len(septets):
        c = septets[i]
        if c == 0x1B and i + 1 < len(septets):
            i += 1
            out.append(_GSM7_EXT.get(septets[i], " "))
        elif c < 128:
            out.append(_GSM7_BASIC[c])
        else:
            out.append(" ")
        i += 1
    return "".join(out)


def _decode_ucs2(raw):
    """Декодировать UCS-2 big-endian (UTF-16 c суррогатными парами)."""
    out = []
    i = 0
    n = len(raw) - (len(raw) % 2)
    while i + 1 < n:
        cp = (raw[i] << 8) | raw[i + 1]
        i += 2
        if 0xD800 <= cp <= 0xDBFF and i + 1 < n:
            lo = (raw[i] << 8) | raw[i + 1]
            if 0xDC00 <= lo <= 0xDFFF:
                cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00)
                i += 2
        if cp == 0:
            out.append(" ")
        else:
            try:
                out.append(chr(cp))
            except Exception:
                out.append(" ")
    return "".join(out)


def _decode_8bit(raw):
    """8-bit данные: печатный ASCII как есть, остальное — пробел."""
    out = []
    for b in raw:
        if 0x20 <= b <= 0x7E:
            out.append(chr(b))
        elif b in (0x0A, 0x0D):
            out.append(" ")
    return "".join(out)


def _looks_like_ucs2(raw):
    """Эвристика UCS-2BE: пары кодовых единиц — печатный ASCII/кириллица.

    Нужна, когда сеть присылает UCS-2, но в DCS указывает 0x00/0x0F (так
    МегаФон отвечает на *205#: байты 041c 043e... при DCS GSM 7-bit).
    Упакованный GSM 7-bit в пары даёт случайные CJK/управляющие коды и
    проверку не проходит.
    """
    if len(raw) < 4 or len(raw) % 2:
        return False
    units = 0
    plausible = 0
    for i in range(0, len(raw), 2):
        cp = (raw[i] << 8) | raw[i + 1]
        units += 1
        if cp in (0x09, 0x0A, 0x0D):
            plausible += 1
        elif 0x20 <= cp <= 0x7E:
            plausible += 1
        elif 0x00A0 <= cp <= 0x04FF:  # Latin ext, греческий, кириллица
            plausible += 1
        elif 0x2000 <= cp <= 0x27BF:  # типографика/символы
            plausible += 1
    return units >= 2 and plausible * 4 >= units * 3


def decode_ussd(raw, dcs):
    """Декодировать сырой ответ сети по DCS (ФТ-3): UCS-2, GSM 7-bit, 8-bit."""
    if raw is None:
        return ""
    if not isinstance(raw, (bytes, bytearray)):
        try:
            raw = bytes(raw)
        except Exception:
            return ""
    if len(raw) == 0:
        return ""
    d = int(dcs) if dcs is not None else 0
    if d in (0x08, 0x09, 0x0A, 0x0B):
        text = _decode_ucs2(raw)
    elif d in (0x00, 0x01, 0x02, 0x03, 0x0F):
        # Сеть может заявить GSM 7-bit, а прислать UCS-2 (проверено на
        # МегаФоне, *205#): смотрим на байты, а не только на DCS.
        if _looks_like_ucs2(raw):
            text = _decode_ucs2(raw)
        else:
            text = _decode_gsm7(raw)
    elif d in (0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E):
        text = _decode_8bit(raw)
    elif _looks_like_ucs2(raw):
        text = _decode_ucs2(raw)
    else:
        text = _decode_8bit(raw)
    # Отбросить хвостовые NUL/паддинг/переводы строк
    text = text.replace("\x00", "").strip()
    if text.endswith("@") and not text.endswith(" @") and len(text) > 1:
        # паддинг последнего неполного 7-bit септета
        text = text[:-1].rstrip()
    return text


def _valid_number_digits(digits):
    """Проверить цифры кандидата и вернуть нормализованный MSISDN или None.

    Российский номер: 11 цифр 7XXXXXXXXXX/8XXXXXXXXXX либо 10-значный
    местный мобильный 9XXXXXXXXX (так МегаФон отдаёт свой номер в *205#:
    «Мой основной номер: 9234115265»).
    """
    if len(digits) == 11 and digits[0] in ("7", "8"):
        return "+7" + digits[1:]
    if len(digits) == 10 and digits[0] == "9":
        return "+7" + digits
    return None


def extract_msisdn(text):
    """Извлечь правдоподобный MSISDN из текста USSD-ответа (ФТ-3).

    Допускаются разделители (пробелы, дефис, скобки) и ведущий '+'.
    15-значный IMEI и прочие длинные числа номером не считаются.
    """
    if not text:
        return None
    n = len(text)
    i = 0
    while i < n:
        c = text[i]
        if c == "+" or ("0" <= c <= "9"):
            has_plus = (c == "+")
            start = i + 1 if has_plus else i
            j = start
            groups = []
            digits = []
            while j < n:
                ch = text[j]
                if "0" <= ch <= "9":
                    digits.append(ch)
                    j += 1
                elif ch in (" ", "-", "(", ")"):
                    # разделитель внутри телефонной записи, если дальше цифра
                    k = j
                    while k < n and text[k] in (" ", "-", "(", ")"):
                        k += 1
                    if k < n and "0" <= text[k] <= "9":
                        groups.append("".join(digits))
                        digits = []
                        j = k
                    else:
                        break
                else:
                    break
            groups.append("".join(digits))
            combined = "".join(groups)
            # Сначала пробуем всю запись целиком
            cand = combined if len(combined) > 0 else ""
            if has_plus:
                if len(cand) == 11 and cand[0] in ("7", "8"):
                    return "+7" + cand[1:]
                if 7 <= len(cand) <= 15:
                    return "+" + cand
            else:
                res = _valid_number_digits(cand)
                if res:
                    return res
                if cand.startswith("00") and 9 <= len(cand) <= 17:
                    return "+" + cand[2:]
            # Запись не подошла (например, склеились два числа) — проверяем
            # отдельные цифровые группы
            for g in groups:
                if len(g) == 0:
                    continue
                if has_plus and len(groups) == 1 and len(g) == 11 and g[0] in ("7", "8"):
                    return "+7" + g[1:]
                if has_plus and len(groups) == 1 and 7 <= len(g) <= 15:
                    return "+" + g
                res = _valid_number_digits(g)
                if res:
                    return res
            i = max(j, i + 1)
        else:
            i += 1
    return None


def _trim(text, limit):
    if text is None:
        return None
    if len(text) > limit:
        return text[:limit]
    return text


def _hexdump(raw, limit=SELF_NUMBER_HEX_MAX):
    if raw is None:
        return None
    try:
        hx = ubinascii.hexlify(raw)
        if isinstance(hx, bytes):
            hx = hx.decode("ascii")
        return hx[:limit]
    except Exception:
        return None


def ussd_attempt(code, timeout_s):
    """Одна USSD-попытка (ФТ-2/ФТ-3): отправить код, ждать ответ до дедлайна.

    В цикле ожидания — wd_reset() и короткий sleep; ошибка/таймаут не бросают
    исключение наружу. Возвращает dict {status, number, text, hex}.
    """
    res = {"status": SELF_NUMBER_STATUS_ERROR, "number": None, "text": None, "hex": None}
    try:
        ok = cellular.ussd_send(code)
    except Exception as e:
        log("ussd %s: send error %s" % (code, e))
        return res
    if not ok:
        log("ussd %s: send rejected" % code)
        return res
    log("ussd %s: sent, waiting up to %s s" % (code, timeout_s))
    t0 = time.time()
    state = 0
    while time.time() - t0 < timeout_s:
        wd_reset()
        try:
            state = int(cellular.ussd_state())
        except Exception as e:
            log("ussd %s: state error %s" % (code, e))
            return res
        if state == 1 or state == 2:
            break
        time.sleep(0.1)
    if state == 0:
        log("ussd %s: timeout %.1fs" % (code, timeout_s))
        res["status"] = SELF_NUMBER_STATUS_TIMEOUT
        return res
    if state == 2:
        try:
            err = cellular.ussd_last_error()
        except Exception:
            err = None
        log("ussd %s: network error code=%s" % (code, err))
        res["status"] = SELF_NUMBER_STATUS_ERROR
        return res
    try:
        raw = cellular.ussd_last_raw()
        dcs = cellular.ussd_last_dcs()
    except Exception as e:
        log("ussd %s: raw read error %s" % (code, e))
        return res
    text = decode_ussd(raw, dcs)
    num = extract_msisdn(text)
    res["text"] = _trim(text, SELF_NUMBER_TEXT_MAX) if text else ""
    res["hex"] = _hexdump(raw)
    if num:
        res["status"] = SELF_NUMBER_STATUS_OK
        res["number"] = num
    else:
        res["status"] = SELF_NUMBER_STATUS_NO_NUMBER
    log("ussd %s: dcs=0x%02x raw_len=%d status=%s number=%s text=%s hex=%s"
        % (code, int(dcs) if dcs is not None else 0, len(raw) if raw else 0,
           res["status"], res["number"] or "-", res["text"] or "-", res["hex"] or "-"))
    return res


# Результат разовой пробы за загрузку (спека 030): заполняет self_number_probe().
_SELF_NUMBER_DONE = False
_SELF_NUMBER_REPORTED = False
SELF_NUMBER_OPERATOR = None
SELF_NUMBER_NUMBER = None
SELF_NUMBER_USSD = None


def _self_number_operators():
    table = getattr(cfg, "SELF_NUMBER_OPERATORS", None)
    if not table:
        return {}
    return table


def self_number_enabled():
    """Включён ли опрос собственного номера (непустая таблица операторов)."""
    return len(_self_number_operators()) > 0


def operator_from_imsi(imsi):
    """Вернуть (оператор, USSD-код) по первым 5 цифрам IMSI или (None, None) (ФТ-2)."""
    if imsi is None:
        return None, None
    if isinstance(imsi, bytes):
        try:
            imsi = imsi.decode()
        except Exception:
            return None, None
    if not isinstance(imsi, str):
        return None, None
    imsi = imsi.strip()
    if len(imsi) < 5:
        return None, None
    for ch in imsi:
        if ch < "0" or ch > "9":
            return None, None
    entry = _self_number_operators().get(imsi[:5])
    if not entry:
        return None, None
    try:
        return entry[0], entry[1]
    except Exception:
        return None, None


def self_number_probe():
    """Разово за загрузку получить свой номер кодом оператора из IMSI (ФТ-2/ФТ-3).

    Вызывается после регистрации в сети и ДО активации GPRS. Известный оператор —
    ровно один USSD-запрос с дедлайном; неизвестный/отсутствующий IMSI — USSD не
    отправляется. Никогда не бросает исключение наружу.
    """
    global _SELF_NUMBER_DONE, SELF_NUMBER_OPERATOR, SELF_NUMBER_NUMBER, SELF_NUMBER_USSD
    if _SELF_NUMBER_DONE:
        return
    _SELF_NUMBER_DONE = True
    SELF_NUMBER_OPERATOR = None
    SELF_NUMBER_NUMBER = None
    SELF_NUMBER_USSD = None
    if not self_number_enabled():
        return
    imsi = SIM_INFO.get("imsi")
    operator, code = operator_from_imsi(imsi)
    if operator is None:
        log("self_number: operator unknown imsi=%s" % (imsi or "-"))
        return
    SELF_NUMBER_OPERATOR = operator
    timeout_s = getattr(cfg, "USSD_SELF_NUMBER_TIMEOUT_S", 10)
    try:
        res = ussd_attempt(code, timeout_s)
    except Exception as e:
        log("ussd %s: unexpected error %s" % (code, e))
        res = {"status": SELF_NUMBER_STATUS_ERROR, "number": None,
               "text": None, "hex": None}
    status = res.get("status", SELF_NUMBER_STATUS_ERROR)
    number = res.get("number")
    if status != SELF_NUMBER_STATUS_OK:
        number = None
    elif not number:
        # Нормализация защитного случая: ответ есть, номера нет — это no_number.
        status = SELF_NUMBER_STATUS_NO_NUMBER
        number = None
    ussd = {
        "code": code,
        "status": status,
        "number": number,
        "text": _trim(res.get("text"), SELF_NUMBER_TEXT_MAX),
        "hex": _trim(res.get("hex"), SELF_NUMBER_HEX_MAX),
    }
    SELF_NUMBER_USSD = ussd
    SELF_NUMBER_NUMBER = number
    log("self_number probe done: operator=%s code=%s number=%s status=%s"
        % (operator, code, number or "none", status))


def self_number_frame():
    """Кадр self_number (ФТ-4): оператор, номер и результат одной USSD-пробы."""
    return json.dumps({
        "type": "self_number",
        "operator": SELF_NUMBER_OPERATOR,
        "number": SELF_NUMBER_NUMBER,
        "ussd": SELF_NUMBER_USSD,
    })


def send_self_number_once(ws, leds=None):
    """Отправить кадр self_number один раз за загрузку (ФТ-4).

    Флаг «отправлено» ставится только после успешной записи в сокет: при
    исключении кадр уйдёт при следующем подключении; после успеха — нет.
    Возвращает True, если кадр отправлен (сейчас или ранее).
    """
    global _SELF_NUMBER_REPORTED
    if not self_number_enabled():
        return True
    if _SELF_NUMBER_REPORTED:
        return True
    try:
        send_frame(ws, self_number_frame(), leds)
    except Exception as e:
        log("self_number send failed (will retry): %s" % e)
        return False
    _SELF_NUMBER_REPORTED = True
    log("self_number frame sent (operator=%s number=%s status=%s)"
        % (SELF_NUMBER_OPERATOR or "none", SELF_NUMBER_NUMBER or "none",
           SELF_NUMBER_USSD.get("status") if SELF_NUMBER_USSD else "none"))
    return True


def run():
    log("firmware started (micropython)")
    read_sim_info()  # идентификаторы SIM в кэш — уйдут кадром service при подключении

    leds = Leds(cfg.LED_STATUS_PIN, cfg.LED_GPS_PIN, cfg)
    gpsmon = GpsMonitor()
    sdq = SdQueue()

    try:
        machine.watchdog_on(cfg.WATCHDOG_TIMEOUT_S)
        log("watchdog armed %ds" % cfg.WATCHDOG_TIMEOUT_S)
    except Exception as e:
        log("watchdog failed: %s" % e)
    wd_reset()

    store = None
    try:
        store = PositionStore()
        log("position store ready")
    except Exception as e:
        log("position store error: %s" % e)

    evlog = None
    try:
        evlog = EventLog()
        # до ожидания сети: RTC мог пережить мягкую перезагрузку — время уже есть;
        # иначе строка пишется как `reboot pending` и дозаписывается в цикле
        n = evlog.record_boot()
        log("event log ready, reboot count=%d" % n)
    except Exception as e:
        log("event log error: %s" % e)
    global _EVLOG
    _EVLOG = evlog  # метки фаз перед блокирующими операциями (диагностика wdt)
    # Что делала прошивка перед прошлым зависанием: файл пережил сброс.
    # Строка уйдёт на сервер кадром log — серийный захват не обязателен.
    try:
        with open(PHASE_FILE) as f:
            prev = f.read().strip()
        if prev:
            log("previous boot froze in: %s" % prev)
            ts = get_utc_ts(False)
            if evlog:
                evlog.append("phase %d froze %s" % (ts, prev) if ts
                             else "phase pending froze %s" % prev)
        with open(PHASE_FILE, "w") as f:
            f.write("")
    except Exception:
        pass

    voice = VoiceCall(evlog=evlog)
    voice.load_persisted()  # последняя конфигурация работает до обновления с сервера
    try:
        # голосовой канал: события звонка ОПРАШИВАЮТСЯ в рабочем цикле
        # (cellular.poll_call) — колбэк on_call не регистрируем: он создаёт
        # MP-объекты из главной задачи и повреждает кучу (F-0013, крах при
        # входящем звонке 2026-12-22)
        log("voice: polling mode, enabled=%s" % voice.enabled)
    except Exception as e:
        log("voice: on_call registration failed: %s" % e)

    try:
        log("gps turning on")
        # короткий таймаут: gps.on() ждёт ФИКС (в помещении его не будет и
        # блокирует до 5 с); нам нужно только включить чип, фикс читаем позже
        gps.on(2)
        log("gps on ok")
    except OSError:
        log("gps on: no fix yet (chip is on)")

    report_interval = cfg.REPORT_INTERVAL_SEC
    heartbeat_interval = cfg.HEARTBEAT_INTERVAL_SEC
    backoff = 1
    ws = None
    gprs_failures = 0

    while True:
        try:
            if not wait_network(leds=leds, connected=False, gpsmon=gpsmon, sdq=sdq, voice=voice):
                log("network not registered, retrying")
                t_wait = time.time()
                last_fix = 0.0
                while time.time() - t_wait < cfg.CONNECT_BACKOFF_MAX_S:
                    leds.tick(False, gpsmon.poll())
                    wd_reset()
                    try:
                        evt = cellular.poll_call()
                        if evt is not None:
                            voice.on_call_event(evt)
                    except Exception as e:
                        log("voice: poll error: %s" % e)
                    if sdq.enabled and time.time() - last_fix >= cfg.SD_QUEUE_FIX_INTERVAL_S:
                        last_fix = time.time()
                        fix = read_fix()
                        if fix:
                            ts = get_utc_ts(gpsmon.active)
                            if ts:
                                sdq.buffer(ts, fix[0], fix[1], read_speed_kph())
                    time.sleep(0.2)
                continue
            if not _SELF_NUMBER_DONE:
                self_number_probe()  # спека 029: разово за загрузку, ДО GPRS
            phase_mark("gprs activate", force=True)
            if not gprs_activate(leds=leds, connected=False, gpsmon=gpsmon, sdq=sdq, voice=voice):
                log("gprs not activated, retrying")
                # Эскалация (F-0028): если GPRS не поднимается несколько
                # циклов подряд (после голосового звонка контекст может
                # не подниматься вообще) — контролируемая перезагрузка,
                # иначе устройство теряет связь навсегда.
                gprs_failures += 1
                if gprs_failures >= 2:
                    try:
                        log("gprs dead after %d cycles, controlled reboot" % gprs_failures)
                        if evlog:
                            evlog.append("gprs_dead %d cycles, reboot" % gprs_failures)
                    except Exception:
                        pass
                    machine.reset()
                t_wait = time.time()
                last_fix = 0.0
                while time.time() - t_wait < cfg.CONNECT_BACKOFF_MAX_S:
                    leds.tick(False, gpsmon.poll())
                    wd_reset()
                    try:
                        evt = cellular.poll_call()
                        if evt is not None:
                            voice.on_call_event(evt)
                    except Exception as e:
                        log("voice: poll error: %s" % e)
                    if sdq.enabled and time.time() - last_fix >= cfg.SD_QUEUE_FIX_INTERVAL_S:
                        last_fix = time.time()
                        fix = read_fix()
                        if fix:
                            ts = get_utc_ts(gpsmon.active)
                            if ts:
                                sdq.buffer(ts, fix[0], fix[1], read_speed_kph())
                    time.sleep(0.2)
                continue

            wd_reset()  # далее блокирующие допуски — худший путь ~75 с (НФТ-8)
            # Кэшированный IP прошлых допусков: коннект без DNS (Этап 2,
            # остаточный риск F-0017 — DNS в C-слое не ограничен settimeout)
            token, ws_path, ip_hint = http_auth(gps_active=gpsmon.active, leds=leds,
                                                gpsmon=gpsmon, ip_hint=load_cached_ip())
            ws = ws_handshake(token, ws_path, ip_hint)
            wd_reset()
            backoff = 1
            gprs_failures = 0
            log("channel established")

            # сразу после подключения: heartbeat, затем точка (свежая или stale)
            send_frame(ws, json.dumps({"type": "heartbeat", "power_mode": cfg.POWER_MODE}), leds)
            log("heartbeat sent")
            # служебная информация: один раз за подключение (НФТ-8, не в горячем
            # цикле); ошибка отправки не фатальна — её переживает переподключение
            try:
                send_frame(ws, service_frame(), leds)
                log("service frame sent (imsi=%s iccid=%s fw=%s)"
                    % (SIM_INFO.get("imsi") or "-", SIM_INFO.get("iccid") or "-", cfg.FW_VERSION))
            except Exception as e:
                log("service send failed (non-fatal): %s" % e)
            # собственный номер SIM: один раз за загрузку после первого
            # успешного подключения (спека 029, ФТ-5); при ошибке записи
            # повторится на следующем подключении
            send_self_number_once(ws, leds)
            fix = read_fix()
            if fix:
                tele = read_telemetry()
                if store:
                    store.update(*fix)
                send_frame(ws, fmt_location(fix[0], fix[1], read_speed_kph(), False, acc=read_accuracy(), tele=tele), leds)
                log("location sent lat=%.6f lon=%.6f%s" % (fix[0], fix[1], _tele_log(tele)))
            else:
                if store and store.last:
                    stale = store.last
                    source = "last"
                else:
                    stale = (cfg.FALLBACK_LAT, cfg.FALLBACK_LON)
                    source = "fallback"
                send_frame(ws, fmt_location(stale[0], stale[1], 0.0, True), leds)
                log("stale location sent source=%s lat=%.6f lon=%.6f" % (source, stale[0], stale[1]))

            # досылка офлайн-очереди (спека 025, ФТ-4): после heartbeat/настроек/
            # точки ФТ-9, старыми вперёд, с ограниченным темпом
            if sdq.enabled and sdq.pending > 0:
                log("sd queue catch-up start (pending=%d)" % sdq.pending)
                n_up = sdq.upload(ws, leds)
                log("sd queue catch-up done, sent=%d" % n_up)

            next_report = time.time() + report_interval
            next_heartbeat = time.time() + heartbeat_interval
            next_gps_log = 0.0
            next_pending = 0.0

            while not ws.closed:
                leds.tick(True, gpsmon.active)
                wd_reset()
                now = time.time()
                # голосовые события: опрос (безопасный, без выделения памяти
                # в главной задачи платформы)
                phase_mark("poll_call")
                _m = uart_mark("c")
                evt = cellular.poll_call()
                if _m:
                    uart_raw("C")
                if evt is not None:
                    voice.on_call_event(evt)
                # Во время активного звонка GPRS приостановлен (2G class B):
                # чтение сокета даст ошибки/обрыв — не читаем и не рвём канал
                # (кадры сервера потеряются, переподключимся после звонка).
                # Держим звонок: sleep(1) + тики + сброс watchdog; лимит
                # длительности проверяем здесь же.
                if voice.active:
                    voice.tick_limit(now)
                    if voice.active:
                        evt = cellular.poll_call()
                        if evt is not None:
                            voice.on_call_event(evt)
                        leds.tick(True, gpsmon.active)
                        wd_reset()
                        time.sleep(1)
                    continue
                # входящие кадры сервера
                phase_mark("ws recv")
                _m = uart_mark("r")
                try:
                    msg = ws.read_message(cfg.RECV_TIMEOUT_S)
                    if _m:
                        uart_raw("R")
                except OSError as e:
                    log("channel error: %s" % e)
                    break
                if msg is not None:
                    try:
                        data = json.loads(msg)
                    except Exception:
                        log("bad json from server")
                        data = None
                    if data:
                        t = data.get("type")
                        if t == "settings":
                            rev = data.get("revision")
                            report_interval = max(1, min(86400, int(data.get("report_interval_sec", report_interval))))
                            heartbeat_interval = max(1, min(86400, int(data.get("heartbeat_interval_sec", heartbeat_interval))))
                            voice.apply_settings(data)
                            # отладочная трассировка (чекбокс «Диагностика» в SPA):
                            # включённая пишет UART-пары вызовов и фазовые метки
                            dbg = data.get("debug_trace")
                            if dbg is not None:
                                set_debug_trace(dbg)
                                log("debug trace %s" % ("on" if dbg else "off"))
                            send_frame(ws, json.dumps({"type": "ack", "revision": rev}), leds)
                            log("settings revision=%s report=%d heartbeat=%d (ack sent)"
                                % (rev, report_interval, heartbeat_interval))
                        elif t == "error":
                            log("server error: %s" % msg)
                        elif t == "log_request":
                            if evlog:
                                handle_log_request(ws, evlog)
                        elif t == "reset_count":
                            if evlog:
                                handle_reset_count(ws, evlog)
                        else:
                            log("server frame: %s" % msg)

                phase_mark("gps poll")
                _m = uart_mark("g")
                leds.tick(True, gpsmon.poll())
                if _m:
                    uart_raw("G")
                wd_reset()
                # детектор мёртвого канала: сервер пингует каждые ~20 с,
                # тишина >90 с означает, что сессия умерла, а TCP остался
                # полузакрытым (наблюдение 2026-12-22: «слепой» час отправки
                # в никуда). Форсируем переподключение.
                if time.ticks_diff(time.ticks_ms(), ws.last_rx) > 90_000:
                    log("channel silent >90 s, reconnecting")
                    break
                now = time.time()
                # дозапись pending-строк журнала, когда время уже валидно
                # (GPS или GPRS — что быстрее), раз в ~10 с
                if evlog:
                    evlog.poll_cause()  # причина перезагрузки приходит событием позже
                    if evlog.pending and now >= next_pending:
                        next_pending = now + EVENT_PENDING_FLUSH_S
                        evlog.flush_pending(gpsmon.active)
                phase_mark("read_fix")
                _m = uart_mark("f")
                fix = read_fix()
                if _m:
                    uart_raw("F")
                if fix and store:
                    phase_mark("pos save")
                    _m = uart_mark("p")
                    store.update(*fix)
                    if _m:
                        uart_raw("P")
                elif now >= next_gps_log:
                    next_gps_log = now + 60
                    try:
                        tracked, visible = gps.get_satellites()
                    except Exception:
                        tracked, visible = -1, -1
                    log("no gps fix sats tracked=%d visible=%d" % (tracked, visible))

                if now >= next_report and fix:
                    phase_mark("send location")
                    _m = uart_mark("s")
                    tele = read_telemetry()
                    send_frame(ws, fmt_location(fix[0], fix[1], read_speed_kph(), False, acc=read_accuracy(), tele=tele), leds)
                    if _m:
                        uart_raw("S")
                    log("location sent lat=%.6f lon=%.6f%s" % (fix[0], fix[1], _tele_log(tele)))
                    next_report = now + report_interval
                if now >= next_heartbeat:
                    phase_mark("send heartbeat")
                    _m = uart_mark("s")
                    send_frame(ws, json.dumps({"type": "heartbeat", "power_mode": cfg.POWER_MODE}), leds)
                    if _m:
                        uart_raw("S")
                    log("heartbeat sent")
                    next_heartbeat = now + heartbeat_interval
        except OSError as e:
            log("connection cycle error: %s" % e)
        except KeyboardInterrupt as e:
            # Мусорный байт 0x03 на HST-UART (помехи на линии при
            # краш-перезагрузках модема/платы) планирует KeyboardInterrupt;
            # он наследует BaseException и раньше УБИВАЛ трекер целиком
            # (перезапуск через 5 с, шторм после серии крашей, F-0028).
            # Переживаем: логируем и продолжаем цикл.
            log("interrupted (uart noise?), resuming")
            try:
                if ws:
                    ws.close()
            except Exception:
                pass
            time.sleep(1)
            continue
        except Exception as e:
            log("unexpected error: %s" % e)

        try:
            if ws:
                ws.close()
        except Exception:
            pass
        log("reconnect in %d s" % backoff)
        t_wait = time.time()
        last_fix = 0.0
        while time.time() - t_wait < backoff:
            leds.tick(False, gpsmon.poll())
            wd_reset()
            try:
                evt = cellular.poll_call()
                if evt is not None:
                    voice.on_call_event(evt)
            except Exception as e:
                log("voice: poll error: %s" % e)
            if sdq.enabled and time.time() - last_fix >= cfg.SD_QUEUE_FIX_INTERVAL_S:
                last_fix = time.time()
                fix = read_fix()
                if fix:
                    ts = get_utc_ts(gpsmon.active)
                    if ts:
                        sdq.buffer(ts, fix[0], fix[1], read_speed_kph(), tele=read_telemetry())
            time.sleep(0.2)
        backoff = min(cfg.CONNECT_BACKOFF_MAX_S, backoff * 2)


# Точка входа: frozen-модуль исполняется платформой автоматически
# (pyexec_frozen_module в main.c порта); `import tracker` в REPL тоже запускает.
# KeyboardInterrupt здесь не должен убивать сценарий (мусор 0x03 на UART,
# F-0029/F-0030; в порту реакция на Ctrl-C отключена — это вторая линия
# обороны): переживаем, причём сам обработчик тоже защищён.
while True:
    try:
        run()
    except KeyboardInterrupt:
        try:
            log("interrupted at entry, resuming")
            time.sleep(1)
        except KeyboardInterrupt:
            pass
        continue
    break  # run() вернул управление — штатный выход
