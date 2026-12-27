# identcalc.py — вычисление ident допуска устройства (спека 027, шаг C).
#
# ident = HMAC-SHA256(MASTER_KEY, APP_ID + ":" + SELF_NUMBER + ":" + date)[0:32 hex],
# date = "ГГГГММДД" UTC устройства; если UTC ещё нет (нет фикса при первом
# старте) — date опускается, сообщение без двоеточия и даты.
#
# SHA-256: в рантайме пробуем uhashlib.sha256 (в этой сборке порта
# MICROPY_PY_USSL закомментирован — модуля может не быть); fallback —
# чисто-питоновская реализация SHA-256 + HMAC (~120 строк). Вычисление
# разовое при допуске (http_auth), в горячем цикле не используется —
# скорость не критична, heap-пик однократный (НФТ-4/НФТ-8 устава).
#
# Чистые функции без побочных эффектов; секрет (MASTER_KEY) сюда попадает
# из config_local.py и не логируется (НФТ-1).
#
# Проверка на хосте: python3 selftest_ident.py (эталонные векторы SHA-256,
# HMAC RFC 4231, детерминированность, канонизация даты, формат кадра).

try:
    import ubinascii as _binascii
except ImportError:  # host (CPython)
    import binascii as _binascii

try:
    import uhashlib as _hashlib
    _hashlib.sha256  # probe: модуль может быть без sha256 (без USEL нет и хэшей)
    _HAVE_UHASHLIB = True
except Exception:
    _HAVE_UHASHLIB = False

# Ключ/APP_ID: конфиг устройства (config_local наследует config через
# `from config import *`). MASTER_KEY — hex-строка 32 байт, живёт только в
# config_local.py (в git не попадает).
try:
    import config_local as _cfg
except ImportError:
    import config as _cfg

APP_ID = getattr(_cfg, "APP_ID", "a9g-mp-1")
KEY_HEX = getattr(_cfg, "MASTER_KEY", "") or ""

# ----------------------------- SHA-256 (fallback) -----------------------------

_K256 = (
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5,
    0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
    0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
    0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
    0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5,
    0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
)


def _sha256_bytes(data):
    """SHA-256 (fallback, чистый Python): вход bytes, выход bytes (32)."""
    h0 = 0x6a09e667
    h1 = 0xbb67ae85
    h2 = 0x3c6ef372
    h3 = 0xa54ff53a
    h4 = 0x510e527f
    h5 = 0x9b05688c
    h6 = 0x1f83d9ab
    h7 = 0x5be0cd19
    ml = len(data) * 8
    data = bytes(data) + b"\x80"
    data += b"\x00" * ((56 - len(data) % 64) % 64)
    data += ml.to_bytes(8, "big")

    for off in range(0, len(data), 64):
        w = [int.from_bytes(data[off + 4 * i:off + 4 * i + 4], "big") for i in range(16)]
        for i in range(16, 64):
            s0 = ((w[i - 15] >> 7) | (w[i - 15] << 25)) \
                ^ ((w[i - 15] >> 18) | (w[i - 15] << 14)) ^ (w[i - 15] >> 3)
            s1 = ((w[i - 2] >> 17) | (w[i - 2] << 15)) \
                ^ ((w[i - 2] >> 19) | (w[i - 2] << 13)) ^ (w[i - 2] >> 10)
            w.append((w[i - 16] + s0 + w[i - 7] + s1) & 0xFFFFFFFF)

        a, b, c, d, e, f, g, hh = h0, h1, h2, h3, h4, h5, h6, h7
        for i in range(64):
            S1 = ((e >> 6) | (e << 26)) ^ ((e >> 11) | (e << 21)) ^ ((e >> 25) | (e << 7))
            ch = (e & f) ^ ((~e & 0xFFFFFFFF) & g)
            t1 = (hh + S1 + ch + _K256[i] + w[i]) & 0xFFFFFFFF
            S0 = ((a >> 2) | (a << 30)) ^ ((a >> 13) | (a << 19)) ^ ((a >> 22) | (a << 10))
            maj = (a & b) ^ (a & c) ^ (b & c)
            t2 = (S0 + maj) & 0xFFFFFFFF
            hh, g, f, e, d, c, b, a = g, f, e, (d + t1) & 0xFFFFFFFF, c, b, a, (t1 + t2) & 0xFFFFFFFF

        h0 = (h0 + a) & 0xFFFFFFFF
        h1 = (h1 + b) & 0xFFFFFFFF
        h2 = (h2 + c) & 0xFFFFFFFF
        h3 = (h3 + d) & 0xFFFFFFFF
        h4 = (h4 + e) & 0xFFFFFFFF
        h5 = (h5 + f) & 0xFFFFFFFF
        h6 = (h6 + g) & 0xFFFFFFFF
        h7 = (h7 + hh) & 0xFFFFFFFF

    out = b""
    for v in (h0, h1, h2, h3, h4, h5, h6, h7):
        out += v.to_bytes(4, "big")
    return out


def _uhashlib_sha256(data):
    h = _hashlib.sha256(bytes(data))
    return h.digest()


def sha256_hex(data):
    """SHA-256 → 64 hex. uhashlib в рантайме, fallback — чистый Python
    (результат идентичен, покрыто эталонными векторами selftest_ident)."""
    if _HAVE_UHASHLIB:
        return _binascii.hexlify(_uhashlib_sha256(data)).decode("ascii")
    return _binascii.hexlify(_sha256_bytes(data)).decode("ascii")


# ----------------------------- HMAC-SHA256 -----------------------------

_BLOCK = 64  # размер блока SHA-256


def hmac_sha256(key, msg):
    """HMAC-SHA256 (RFC 2104): key/msg — bytes, выход bytes (32)."""
    if not _HAVE_UHASHLIB:
        return _hmac_sha256_py(key, msg)
    # uhashlib поддерживает только digest целиком — HMAC собираем через
    # два вызова sha256 (внутреннее состояние не переиспользуем)
    return _hmac_sha256_py(key, msg, _uhashlib_sha256)


def _hmac_sha256_py(key, msg, sha=None):
    sha = sha or _sha256_bytes
    key = bytes(key)
    if len(key) > _BLOCK:
        key = sha(key)
    key = key + b"\x00" * (_BLOCK - len(key))
    inner = sha(bytes(k ^ 0x36 for k in key) + bytes(msg))
    return sha(bytes(k ^ 0x5C for k in key) + inner)


def hmac_sha256_hex(key, msg):
    """HMAC-SHA256 → 64 hex (key/msg — bytes или str)."""
    if isinstance(key, str):
        key = key.encode("utf-8")
    if isinstance(msg, str):
        msg = msg.encode("utf-8")
    return _binascii.hexlify(hmac_sha256(key, msg)).decode("ascii")


# ----------------------------- ident -----------------------------

def canon_date(ts):
    """Unix UTC секунды → 'ГГГГММДД' (UTC).

    Без time.gmtime/datetime: не на всех сборках порта есть полноценный
    gmtime, а детерминированность важна (совпадение с сервером). Алгоритм
    civil_from_days (H. Hinnant) — валиден для всего диапазона журнала
    (2024…2035, см. tracker.get_utc_ts).
    """
    z = int(ts) // 86400 + 719468
    era = (z if z >= 0 else z - 146096) // 146097
    doe = z - era * 146097
    yoe = (doe - doe // 1460 + doe // 36524 - doe // 146096) // 365
    y = yoe + era * 400
    doy = doe - (365 * yoe + yoe // 4 - yoe // 100)
    mp = (5 * doy + 2) // 153
    d = doy - (153 * mp + 2) // 5 + 1
    m = mp + 3 if mp < 10 else mp - 9
    if m <= 2:
        y += 1
    return "%04d%02d%02d" % (y, m, d)


def ident_for(self_number, date=None):
    """ident допуска (32 hex) для self_number.

    date — unix UTC (int) или канонический 'ГГГГММДД' (str); None — без
    даты (нет UTC при первом старте; сервер принимает оба варианта).
    Сообщение: APP_ID + ":" + self_number + (":" + date), ключ — MASTER_KEY
    (спека 031: идентификатор допуска — номер SIM, не IMSI).
    Чистая функция: те же входы → тот же ident (детерминированность
    проверяется selftest_ident).
    """
    if self_number is None or str(self_number) == "":
        raise ValueError("ident_for: self_number required")
    if date is None:
        d = None
    elif isinstance(date, str):
        d = "".join(c for c in date if c.isdigit())
        if len(d) != 8:
            raise ValueError("ident_for: date must be ГГГГММДД")
    else:
        d = canon_date(date)
    msg = APP_ID + ":" + str(self_number) + ((":" + d) if d else "")
    return hmac_sha256_hex(_key_bytes(), msg)[:32]  # [0:32 hex] — спека 027


_KEY_CACHE = None  # расшифрованный MASTER_KEY (bytes), кэш после первого вызова


def _key_bytes():
    """MASTER_KEY hex-строка → bytes (кэш; пустой ключ — ошибка допуска)."""
    global _KEY_CACHE
    if _KEY_CACHE is None:
        if not KEY_HEX:
            raise ValueError("identcalc: MASTER_KEY not configured")
        try:
            _KEY_CACHE = _binascii.unhexlify(KEY_HEX)
        except Exception as e:
            raise ValueError("identcalc: bad MASTER_KEY hex (%s)" % e)
    return _KEY_CACHE
