# Конфигурация трекера (MicroPython, A9G).
# Рабочая копия с секретом — micropython/config_local.py (в git не попадает);
# образец — config.example.py. Формат повторяет project/gps_tracker/src/config.h.
# См. docs/protocol.md и gps-tracker/docs/api/device-server.md.

# Версия прошивки: уходит серверу в кадре service (запрос владельца 2026-12-23)
FW_VERSION = "0.9.0-mp"

SERVER_HOST = "kalipso.netcraze.pro"
SERVER_PORT = 8000
# Резервный адрес: если DNS на GPRS не отработает, пробуем IP напрямую
# (значение подтвердил владелец 2026-12-21)
SERVER_IP_FALLBACK = "46.50.133.178"
AUTH_PATH = "/api/v1/devices/auth"
WS_PATH = "/api/v1/devices/ws"

# Спеки 027/031 (ident-допуск): открытый идентификатор типа/версии прошивки.
# Версионирование схемы допуска: смена алгоритма вывода ident = новый APP_ID
# (сервер в переходном окне принимает оба). Сам MASTER_KEY — секрет, живёт
# только в config_local.py (в git не попадает).
APP_ID = "a9g-mp-1"

# Спека 030: собственный номер SIM через USSD своего оператора.
# Таблица «префикс IMSI (MCC+MNC) → (оператор, USSD-код)»; первые 5 цифр IMSI
# (Россия, MCC 250) выбирают ровно один код. Пустая таблица/None — выключить.
SELF_NUMBER_OPERATORS = {
    "25001": ("mts", "*111*0887#"),
    "25002": ("megafon", "*205#"),
    "25014": ("megafon", "*205#"),
    "25099": ("beeline", "*110*10#"),
    "25020": ("tele2", "*201#"),
    "25011": ("yota", "*103#"),
}
USSD_SELF_NUMBER_TIMEOUT_S = 10

# APN перебираются по кругу, пока GPRS не активируется.
# SIM владельца — МегаФон (APN internet; логин/пароль gdata либо пустые).
APNS = [
    "internet",
    "internet.mts.ru",
    "internet.beeline.ru",
    "internet.tele2.ru",
    "internet.megafon.ru",
]
# Варианты учётных данных для активации PDP (перебираются вместе с APN)
GPRS_CREDENTIALS = [
    ("", ""),
    ("gdata", "gdata"),
]

# Режим питания в heartbeat (датчик батареи не подключён)
POWER_MODE = "external"

# Центр Томска — точка fallback при подключении без фикса
FALLBACK_LAT = 56.4886
FALLBACK_LON = 84.9522

# Интервалы по умолчанию (сервер переопределяет кадром settings); 1…86400 с
REPORT_INTERVAL_SEC = 30
HEARTBEAT_INTERVAL_SEC = 30

# Период сохранения последней валидной точки (первая запись — сразу)
POSITION_SAVE_INTERVAL_SEC = 900

# Файл последней точки во внутренней flash-FS (совместим с C-прошивкой)
POSITION_FILE = "/gps_tracker.pos"

# Журнал перезагрузок во внутренней flash-FS: по строке `reboot <unix_utc>`
# (или `reboot pending`, если времени ещё нет); счётчик перезагрузок
# инкрементируется при каждой загрузке и сбрасывается кадром reset_count.
EVENT_LOG_PATH = "/tracker_events.log"
EVENT_COUNT_PATH = "/reboot_count.txt"
EVENT_LOG_MAX_BYTES = 200 * 1024  # при превышении обрезаются СТАРЫЕ строки

# GPS: gps.get_location() по эмпирике на плате возвращает (lat, lon) в градусах
# (README порта ошибочно говорит «lon, lat ×100»; масштаб и порядок определяются
# автоматически, если GPS_ORDER="auto").
GPS_ORDER = "auto"

# Задержки и таймауты
AUTH_TIMEOUT_S = 15
WS_TIMEOUT_S = 15
RECV_TIMEOUT_S = 0.1
CONNECT_BACKOFF_MAX_S = 60
GPS_CHECK_INTERVAL_S = 5

# Светодиоды pudding board:
# GPIO27 (синий) — статус подключения + тройной миг при отправке кадра,
# GPIO28 (зелёный) — статус GPS (нет данных — 300/300, данные есть — горит).
LED_STATUS_PIN = 27
LED_GPS_PIN = 28
LED_ON_DISCONNECTED_MS = 500   # «горит» без подключения (по требованию владельца)
LED_OFF_DISCONNECTED_MS = 500  # «не горит» без подключения
LED_ON_CONNECTED_MS = 300      # «горит» при подключении
LED_OFF_CONNECTED_MS = 2000    # «не горит» при подключении
LED_TX_BLINKS = 3              # тройной миг при отправке кадра (по требованию владельца)
LED_TX_ON_MS = 100             # длительность «горит» в миге передачи
LED_TX_OFF_MS = 80             # пауза между мигами передачи
LED_GPS_NO_DATA_MS = 300       # зелёный 300/300, если GPS не получает данные

# Аппаратный watchdog: при зависании задачи плата сама перезагрузится и
# переподключится. Сброс делается во всех циклах (0,2–0,5 с) и перед допусками
# (http_auth/ws_handshake без сброса до ~45 с — уложиться в таймаут).
WATCHDOG_TIMEOUT_S = 120

# Офлайн-буфер координат на SD-карте (спека 025): точки, полученные без канала,
# пишутся в JSONL-очередь на TF-карте (/t — корень SD) и доотправляются при
# появлении связи кадрами location с полем ts (старыми вперёд). Без карты
# функция отключается сама (спека ФТ-5).
SD_QUEUE_DIR = "/t/gps_track"
SD_QUEUE_FILE_MAX_BYTES = 128 * 1024   # ротация файла (≈1800 точек)
SD_QUEUE_MAX_FILES = 16                # суммарно ≈28800 точек, далее FIFO
SD_QUEUE_SEND_RATE = 5                 # кадров/с при досылке
SD_QUEUE_FIX_INTERVAL_S = 5            # как часто читать GPS в офлайн-фазах

# Голосовой канал: сохранённые настройки (включённость + доверенный номер)
# переживают перезагрузку — применяются при старте до прихода кадра settings.
VOICE_SETTINGS_PATH = "/voice_settings.txt"

# Голосовой канал (спека 026): входящий звонок с доверенного номера →
# автоответ + прослушка (микрофон/динамик). Поля приходят опционально
# в кадре settings (voice_call_enabled, trusted_number); по умолчанию
# функция выключена, пустой доверенный номер тоже выключает её.
VOICE_CALL_ENABLED_DEFAULT = False
VOICE_TRUSTED_NUMBER_DEFAULT = ""      # пусто = выключено
VOICE_CALL_MAX_SEC = 600               # лимит длительности звонка (10 мин)
