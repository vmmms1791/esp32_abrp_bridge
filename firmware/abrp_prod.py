"""
VW ID.7 Bridge - БОЕВАЯ сборка (abrp_prod.py): без логов, без веб-сервера, без статистики.
ESP32-C3 SuperMini, MicroPython. BLE ELM327 (ABRP) <-> DoIP через VNCI 6154A.
"""

# ============================================================
# Constants (use const for compile-time substitution)
# ============================================================
try:
    from micropython import const
except ImportError:
    def const(x): return x

AP_SSID = "dlink_id"          # запасной вариант, если main.py не поднял AP
AP_PASS = "36700013932013"
AP_CHANNEL = const(6)
AP_MAX_CLIENTS = const(4)
VNCI_IP = ""                  # "" = искать автоматически в сети AP
SLEEP_ENABLED = True
SLEEP_MS = 45000
WAKE_WINDOW_MS = 20000
IDLE_SLEEP_AFTER_MS = 300000
AUTO_READ_VIN = True
LEARN = True
VIN_FILE = "vin.txt"
ELM_VERSION = "ELM327 v1.5"

TESTER = const(0x0E80)
DOIP_PORT = const(13400)
ROUTE_ACT_TYPE = const(0x00)

# Cache TTL per target (seconds)
CACHE_TTL_BECM = const(2)
CACHE_TTL_ECM1 = const(5)
CACHE_TTL_GW = const(5)
CACHE_TTL_AC = const(10)
CACHE_TTL_CHG = const(10)
CACHE_TTL_TCU = const(30)
CACHE_STALE_MAX = const(90)

POLL_STAGGER_MS = const(200)
POLL_IDLE_MS = const(5000)
NO_REPLY_SLOW_MS = const(60000)
ALWAYS_ACTIVE = False
IDLE_GRACE_MS = const(30000)
UPTIME_RESET_MS = const(86400000)
LOW_MEM_BYTES = const(15000)
POLL_IO_TIMEOUT = 0.25
CONNECT_TIMEOUT = 1.0
ACK_WAIT_MS = 1000
PENDING_WAIT_MS = 2000
VNCI_MAX_FAILURES = 5
WDT_TIMEOUT_MS = 20000

# Pre-compiled struct formats
_PACK_HH = ">HH"
_PACK_HB4S = ">HB4s"
_PACK_BBHI = ">BBHI"
_UNPACK_H = ">H"
_UNPACK_BBHI = ">BBHI"

# BLE UUIDs
_SVC_UUID = const(0xFFF0)
_NOTIFY_UUID = const(0xFFF1)
_WRITE_UUID = const(0xFFF2)

# IRQ constants
_IRQ_CONNECT = const(1)
_IRQ_DISCONNECT = const(2)
_IRQ_GATTS_WRITE = const(3)
_IRQ_MTU = const(21)

# ============================================================
# Imports
# ============================================================
import gc
import time
import struct
import socket
import network
import bluetooth
from machine import Pin

_wdt = None

def feed():
    if _wdt is not None:
        try: _wdt.feed()
        except Exception: pass

def _woke_from_deepsleep():
    try:
        import machine
        return machine.reset_cause() == getattr(machine, "DEEPSLEEP_RESET", 4)
    except Exception:
        return False

# ============================================================
# BLE ELM327 FFF0/FFF1/FFF2
# ============================================================
_name = b"OBDII"
_adv = b"\x02\x01\x06" + bytes((len(_name) + 1, 0x09)) + _name
_resp = b"\x03\x03\xF0\xFF"

ble = None
ble_ok = False
tx_h = rx_h = None
conn_h = None
mtu = 23

def ble_up():
    global ble, ble_ok, tx_h, rx_h
    try:
        gc.collect()
        if ble is None:
            ble = bluetooth.BLE()
        ble.active(True)
        ble.config(gap_name="OBDII")
        svc = (bluetooth.UUID(_SVC_UUID), (
            (bluetooth.UUID(_NOTIFY_UUID), bluetooth.FLAG_READ | bluetooth.FLAG_NOTIFY),
            (bluetooth.UUID(_WRITE_UUID), bluetooth.FLAG_WRITE | bluetooth.FLAG_WRITE_NO_RESPONSE),
        ))
        ((tx_h, rx_h),) = ble.gatts_register_services((svc,))
        try:
            ble.gatts_set_buffer(rx_h, 256, True)
        except Exception:
            pass
        ble_ok = True
    except OSError:
        ble_ok = False
        try: ble.active(False)
        except Exception: pass
        gc.collect()
    return ble_ok

def adv():
    if ble_ok:
        ble.gap_advertise(100000, adv_data=_adv, resp_data=_resp)

def send_elm(text):
    if not ble_ok or conn_h is None:
        return
    data = text.encode()
    sz = mtu - 3
    try:
        if len(data) <= sz:
            ble.gatts_notify(conn_h, tx_h, data)
        else:
            for i in range(0, len(data), sz):
                ble.gatts_notify(conn_h, tx_h, data[i:i+sz])
                time.sleep_ms(10)
    except OSError:
        pass

# ============================================================
# ELM327 State
# ============================================================
echo = False
hdr_on = False
spc = True
sh = "7DF"
cra = None

def rst_state():
    global echo, hdr_on, spc, sh, cra
    echo = hdr_on = False
    spc = True
    sh = "7DF"
    cra = None

def get_rid():
    if cra:
        return cra
    if sh == "710":
        return "77A"
    if sh == "746":
        return "7B0"
    if sh == "17FC007B":
        return "17FE007B"
    if sh == "17FC0076":
        return "17FE0076"
    if len(sh) == 8:
        return sh
    if len(sh) == 3 and sh.startswith("7E"):
        try:
            return "7E%X" % ((int(sh[2], 16) + 8) & 0xF)
        except ValueError:
            pass
    return "7E8"

def _hdr(r):
    return r[0:2] + " " + r[2:4] + " " + r[4:6] + " " + r[6:8] if spc and len(r) == 8 else r

def _hexs(b):
    return (" " if spc else "").join("%02X" % x for x in b)

def _fmt_lines(rid_str, data, hdr_flag, spc_flag):
    sep = " " if spc_flag else ""
    n = len(data)
    if n <= 7:
        if hdr_flag:
            return [_hdr(rid_str) + sep + "%02X" % n + sep + _hexs(data)]
        return [_hexs(data)]
    out = []
    if hdr_flag:
        out.append(_hdr(rid_str) + sep + "1%X" % (n >> 8) + sep + "%02X" % (n & 0xFF) + sep + _hexs(data[:6]))
    else:
        out.append("%03X" % n)
        out.append("0: " + _hexs(data[:6]))
    i, k = 6, 1
    while i < n:
        chunk = data[i:i+7]
        if hdr_flag:
            out.append(_hdr(rid_str) + sep + "%02X" % (0x20 + (k & 0xF)) + sep + _hexs(chunk))
        else:
            out.append("%X: " % (k & 0xF) + _hexs(chunk))
        i += 7
        k += 1
    return out

def _abrp_payload(did, data):
    lengths = {
        0x028C: 1, 0x1E3B: 2, 0x1E3D: 4, 0x7448: 1, 0x2A0B: 1,
        0xF40D: 1, 0x1E32: 16, 0x210E: 2, 0x295A: 3, 0x0364: 2,
        0x2AB2: 4, 0x2AB8: 8, 0x2609: 1, 0x2613: 2,
    }
    size = lengths.get(did)
    return data[:size] if size is not None else data

def enc_uds(did, data, tgt, transform=True):
    rid_s = get_rid()
    data = _abrp_payload(did, data)
    if transform and did == 0x028C:
        abrp_byte = dec_028C_abrp(data)
        if abrp_byte is not None:
            data = bytes([abrp_byte])
    return _fmt_lines(rid_s, b"\x62" + bytes([did >> 8, did & 0xFF]) + data, hdr_on, spc)

def enc_vin(vin):
    rid_s = "7E8"
    v = vin.encode()
    d1 = b"\x49\x02\x01" + v
    d2 = b"\x62\xF1\x90" + v
    return {"0902": _fmt_lines(rid_s, d1, hdr_on, spc), "22F190": _fmt_lines(rid_s, d2, hdr_on, spc)}

# ============================================================
# SOC: ODX-сырьё -> формат ABRP
# ============================================================
def dec_028C_abrp(d):
    if len(d) >= 1:
        phys = d[0] * 0.4
        abrp_raw = int((phys + 7.16) * 2.5 / 1.12)
        return abrp_raw & 0xFF
    return None

# ============================================================
# DID Cache (fixed-size arrays, no dict overhead)
# ============================================================
class DIDCache:
    __slots__ = ("keys", "data", "ts", "valid", "size")
    def __init__(self, cap=32):
        self.keys = [(0, 0)] * cap
        self.data = [b""] * cap
        self.ts = [0] * cap
        self.valid = [False] * cap
        self.size = 0

    def _find(self, target, did):
        for i in range(self.size):
            if self.keys[i][0] == target and self.keys[i][1] == did:
                return i
        return -1

    def get(self, target, did, max_age):
        idx = self._find(target, did)
        if idx < 0 or not self.valid[idx]:
            return None
        age = time.ticks_diff(time.ticks_ms(), self.ts[idx]) // 1000
        if age > max_age:
            return None
        return self.data[idx]

    def set(self, target, did, val):
        idx = self._find(target, did)
        if idx < 0:
            if self.size < len(self.keys):
                idx = self.size
                self.size += 1
            else:
                idx = 0
        self.keys[idx] = (target, did)
        self.data[idx] = val
        self.ts[idx] = time.ticks_ms()
        self.valid[idx] = True

    def invalidate(self, target, did):
        idx = self._find(target, did)
        if idx >= 0:
            self.valid[idx] = False

did_cache = DIDCache(16)

# ============================================================
# DoIP Client (non-blocking, single socket, reconnect)
# ============================================================
def _is_timeout(e):
    try:
        return e.args[0] in (116, 110, 11)
    except Exception:
        return False

class DoIPClient:
    __slots__ = ("ip", "sock", "buf", "connected", "route_ok", "last_try", "desync", "fails", "attempted", "tcp_up")
    def __init__(self, ip):
        self.ip = ip
        self.sock = None
        self.buf = bytearray(512)
        self.connected = False
        self.route_ok = False
        self.last_try = 0
        self.desync = False
        self.fails = 0
        self.attempted = False
        self.tcp_up = False

    def _close(self):
        if self.sock:
            try: self.sock.close()
            except Exception: pass
            self.sock = None
        self.connected = False
        self.route_ok = False
        self.desync = False

    def ensure(self, timeout=CONNECT_TIMEOUT):
        self.attempted = False
        if self.connected and self.route_ok:
            return True
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_try) < 5000:
            return False
        self.last_try = now
        self.attempted = True
        self.tcp_up = False
        self._close()
        s = None
        try:
            s = socket.socket()
            s.settimeout(timeout)
            s.connect((self.ip, DOIP_PORT))
            self.tcp_up = True
            s.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x0005, 7) +
                   struct.pack(_PACK_HB4S, TESTER, ROUTE_ACT_TYPE, b"\0\0\0\0"))
            t, p = self._rx(s, timeout)
            if t == 0x0006 and len(p) >= 5 and p[4] in (0x10, 0x11):
                self.sock = s
                self.connected = True
                self.route_ok = True
                self.fails = 0
                return True
        except Exception:
            pass
        if s is not None:
            try: s.close()
            except Exception: pass
        self._close()
        self.fails += 1
        return False

    def _rx_exact(self, s, n, to, started=False):
        s.settimeout(to)
        mv = memoryview(self.buf)
        pos = 0
        while pos < n:
            try:
                c = s.readinto(mv[pos:n], n - pos) if hasattr(s, "readinto") else s.recv_into(mv[pos:n], n - pos)
            except OSError:
                if pos or started:
                    self.desync = True
                raise
            if not c:
                raise OSError("closed")
            pos += c
        return self.buf[:n]

    def _rx(self, s, to):
        h = self._rx_exact(s, 8, to)
        _, _, ptype, ln = struct.unpack(_UNPACK_BBHI, h)
        if ln > len(self.buf):
            self.desync = True
            raise OSError("frame too big")
        if ln:
            p = self._rx_exact(s, ln, max(to, 0.5), True)
        else:
            p = b""
        return ptype, p

    def read_did(self, target, did, timeout=2.0):
        if not self.ensure(timeout):
            return ("disc", None)
        uds = bytes([0x22, did >> 8, did & 0xFF])
        try:
            self.sock.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x8001, 4 + len(uds)) +
                           struct.pack(_PACK_HH, TESTER, target) + uds)
        except Exception as e:
            if _is_timeout(e):
                return ("to", None)
            self._close()
            return ("disc", None)

        self.desync = False
        pend = False
        end = time.ticks_add(time.ticks_ms(), int(timeout * 1000))
        while time.ticks_diff(end, time.ticks_ms()) > 0:
            left = time.ticks_diff(end, time.ticks_ms()) / 1000.0
            try:
                t, p = self._rx(self.sock, left)
            except Exception as e:
                if _is_timeout(e) and not self.desync:
                    return ("pending" if pend else "to", None)
                self._close()
                return ("to", None)
            if t == 0x0007:
                try:
                    self.sock.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x0008, 2) + struct.pack(_UNPACK_H, TESTER))
                except Exception:
                    self._close()
                    return ("disc", None)
                continue
            if t == 0x8003:
                return ("nack", p[4] if len(p) >= 5 else -1)
            if t == 0x8002:
                end = time.ticks_add(time.ticks_ms(), ACK_WAIT_MS)
                continue
            if t == 0x8001 and len(p) >= 4:
                sa = struct.unpack(_UNPACK_H, p[:2])[0]
                d = p[4:]
                if sa != target:
                    continue
                if d[:1] == b"\x7f" and len(d) >= 3 and d[2] == 0x78:
                    pend = True
                    end = time.ticks_add(time.ticks_ms(), PENDING_WAIT_MS)
                    continue
                if d[:3] == b"\x62" + uds[1:3]:
                    return ("ok", d[3:])
                if d[:2] == b"\x7f\x22":
                    return ("nrc", d[2] if len(d) > 2 else -1)
        return ("pending" if pend else "to", None)

    def close(self):
        self._close()

doip = None
vnci_ip = None

# ============================================================
# VIN Handling
# ============================================================
VIN = None

def _vin_ok(v):
    return len(v) == 17 and all(c in "ABCDEFGHJKLMNPRSTUVWXYZ0123456789" for c in v)

def set_vin(v):
    global VIN
    VIN = v
    try:
        with open(VIN_FILE, "w") as f:
            f.write(v)
    except OSError:
        pass

def load_vin():
    global VIN
    try:
        with open(VIN_FILE) as f:
            v = f.read().strip().upper()
        if _vin_ok(v):
            VIN = v
    except OSError:
        pass

def read_vin_vnci():
    global doip
    ip = vnci_ip or find_vnci()
    if not ip:
        return None
    if doip is None or doip.ip != ip:
        doip = DoIPClient(ip)
    handle_queued(); feed()
    st, d = doip.read_did(0x1010, 0xF190, 3.0)
    handle_queued(); feed()
    if st == "ok" and len(d) >= 17:
        v = bytes(d[:17]).decode("ascii", "ignore").strip().upper()
        if _vin_ok(v):
            return v
    return None

def do_read():
    handle_queued()
    v = read_vin_vnci()
    handle_queued()
    if v:
        set_vin(v)

def _probe(ip, port, to=0.4):
    s = socket.socket()
    try:
        s.settimeout(to)
        s.connect((ip, port))
        return 0
    except OSError as e:
        return e.args[0] if e.args else -1
    finally:
        try: s.close()
        except Exception: pass

def find_vnci():
    global vnci_ip
    if VNCI_IP:
        vnci_ip = VNCI_IP
        return vnci_ip
    try:
        ap = network.WLAN(network.AP_IF)
        if not ap.status("stations"):
            return None
        me = ap.ifconfig()[0]
        base = me.rsplit(".", 1)[0]
        for i in range(2, 12):
            ip = base + "." + str(i)
            if ip != me:
                if _probe(ip, 80, 0.6) == 0 or _probe(ip, DOIP_PORT, 0.6) == 0:
                    vnci_ip = ip
                    return ip
            handle_queued()
            feed()
    except Exception:
        pass
    return None

# ============================================================
# Command Processing (BLE IRQ queues, main loop processes)
# ============================================================
_RX_QUEUE = [None] * 32
_RX_Q_CAP = 32
_RX_Q_HEAD = 0
_RX_Q_TAIL = 0
_RX_Q_SIZE = 0

def _did_target(did):
    if did in (0x028C, 0x1E3B, 0x1E3D, 0x7448, 0x2A0B, 0xF40D, 0x1E32): return 0x307B
    if did in (0x0364, 0x210E, 0x295A): return 0x3076
    if did in (0x2AB2, 0x2AB8): return 0x1010
    if did in (0x2609, 0x2613): return 0x1046
    return None

def _cache_ttl(tgt):
    if tgt == 0x307B: return CACHE_TTL_BECM
    if tgt == 0x3076: return CACHE_TTL_ECM1
    if tgt == 0x1010: return CACHE_TTL_GW
    if tgt == 0x1046: return CACHE_TTL_AC
    if tgt == 0x1044: return CACHE_TTL_CHG
    if tgt == 0x1067: return CACHE_TTL_TCU
    return 10

def process_cmd(cmd):
    global echo, hdr_on, spc, sh, cra
    c = cmd.replace(" ", "").upper()
    if c == "STI": return ["STN1170 v3.2.0"]
    if c == "VTI": return ["12.4V"]
    if c.startswith("AT"):
        a = c[2:]
        if a == "Z": rst_state(); return [ELM_VERSION]
        if a == "I": return [ELM_VERSION]
        if a == "@1": return ["OBDII to RS232 Interpreter"]
        if a == "RV": return ["12.4V"]
        if a == "DPN": return ["A6"]
        if a == "DP": return ["AUTO, ISO 15765-4 (CAN 11/500)"]
        if a in ("E0", "E1"): echo = a == "E1"
        elif a in ("H0", "H1"): hdr_on = a == "H1"
        elif a in ("S0", "S1"): spc = a == "S1"
        elif a.startswith("SH"): sh = a[2:]
        elif a.startswith("CRA"): cra = a[3:]
        elif a == "AR": cra = None
        return ["OK"]
    try: mode = int(c[0:2], 16)
    except ValueError: return ["?"]
    if mode == 0x01: return ["NO DATA"]
    if mode == 0x03: return _fmt_lines(get_rid(), b"\x43\x00", hdr_on, spc)
    if mode == 0x04: return _fmt_lines(get_rid(), b"\x44", hdr_on, spc)
    if mode == 0x07: return _fmt_lines(get_rid(), b"\x47\x00", hdr_on, spc)
    if mode == 0x09 and len(c) >= 4:
        if c[2:4] == "00": return _fmt_lines(get_rid(), b"\x49\x00\x40\x00\x00\x00", hdr_on, spc)
        if c[2:4] == "02" and VIN: return enc_vin(VIN)["0902"]
        return ["NO DATA"]
    if mode == 0x10 and len(c) >= 4:
        try:
            sub = int(c[2:4], 16)
        except ValueError:
            return ["?"]
        return _fmt_lines(get_rid(), bytes([0x50, sub, 0x00, 0x32, 0x01, 0xF4]), hdr_on, spc)
    if mode == 0x3E: return _fmt_lines(get_rid(), b"\x7E\x00", hdr_on, spc)
    if c.startswith("22F190") and VIN: return enc_vin(VIN)["22F190"]
    if mode == 0x22 and len(c) >= 6:
        try: did = int(c[2:6], 16)
        except Exception: return ["?"]
        tgt = _did_target(did)
        if tgt is None:
            if LEARN and did != 0xF190:
                return enc_uds(did, b"\x00\x00\x00\x00", 0, transform=False)
            return ["NO DATA"]
        max_age = _cache_ttl(tgt)
        data = did_cache.get(tgt, did, max_age)
        if data is None:
            data = did_cache.get(tgt, did, CACHE_STALE_MAX)
        if data is not None:
            return enc_uds(did, data, tgt)
        return ["NO DATA"]
    return ["NO DATA"]

def enqueue_cmd(command):
    global _RX_Q_HEAD, _RX_Q_TAIL, _RX_Q_SIZE
    _RX_QUEUE[_RX_Q_TAIL] = command
    _RX_Q_TAIL = (_RX_Q_TAIL + 1) % _RX_Q_CAP
    if _RX_Q_SIZE < _RX_Q_CAP:
        _RX_Q_SIZE += 1
    else:
        _RX_Q_HEAD = (_RX_Q_HEAD + 1) % _RX_Q_CAP

def handle_queued():
    global _RX_Q_HEAD, _RX_Q_SIZE
    while _RX_Q_SIZE > 0:
        cmd = _RX_QUEUE[_RX_Q_HEAD]
        _RX_Q_HEAD = (_RX_Q_HEAD + 1) % _RX_Q_CAP
        _RX_Q_SIZE -= 1
        c = cmd.replace(" ", "").upper()
        pre = "\r\r" if c == "ATZ" else ((cmd + "\r") if echo else "")
        send_elm(pre + "\r".join(process_cmd(cmd)) + "\r\r>")

def ble_irq(evt, data):
    global conn_h, mtu
    if evt == _IRQ_CONNECT:
        conn_h, _, _ = data
        mtu = 23
    elif evt == _IRQ_DISCONNECT:
        conn_h = None
        adv()
    elif evt == _IRQ_MTU:
        mtu = data[1]
    elif evt == _IRQ_GATTS_WRITE:
        _, vh = data
        if vh == rx_h:
            raw = ble.gatts_read(rx_h).decode("utf-8", "ignore")
            for p in raw.replace("\n", "\r").split("\r"):
                p = p.strip()
                if p:
                    enqueue_cmd(p)

# ============================================================
# Background Poller (staggered, non-blocking)
# ============================================================
_POLL_LIST = (
    (0x307B, 0x028C, 1000), (0x307B, 0x1E3B, 1000),
    (0x307B, 0x1E3D, 1000), (0x307B, 0x7448, 2000),
    (0x307B, 0xF40D, 2000), (0x307B, 0x2A0B, 5000),
    (0x307B, 0x1E32, 30000),
    (0x3076, 0x0364, 2000), (0x3076, 0x210E, 2000),
    (0x3076, 0x295A, 30000),
    (0x1010, 0x2AB2, 10000), (0x1010, 0x2AB8, 2000),
    (0x1046, 0x2609, 10000), (0x1046, 0x2613, 10000),
)

_POLL_BACKOFF = {}
_POLL_MAX_BACKOFF = 60000
_UNVERIFIED_DIDS = {0xF40D, 0x2A0B, 0x0364, 0x295A, 0x210E, 0x1E32, 0x2613}

_poll_idx = 0
_last_poll = 0
_last_vnci = 0
_last_auto = 0
_last_gc = 0
_last_ok = 0
_last_ble_seen = 0
_POLL_LAST = {}

_DOIP_ENABLE_PATH = "/cgi-bin/formular.fcgi?FORM_ID=AVMOD&REQ_TYPE=N&FORM_TRIGGER=submit&DOIPset=1"
_en_st = 0
_en_t = 0
_en_tries = 0
_en_sock = None

def _en_close():
    global _en_sock
    if _en_sock is not None:
        try: _en_sock.close()
        except Exception: pass
        _en_sock = None

def vnci_doip_step():
    global _en_st, _en_t, _en_tries, _en_sock, doip, vnci_ip
    now = time.ticks_ms()
    if doip.ensure():
        _en_close(); _en_st = 0; _en_tries = 0
        return False
    if not doip.attempted:
        return True
    if doip.fails >= 3 * VNCI_MAX_FAILURES:
        _en_close(); _en_st = 0; _en_tries = 0
        doip.close(); doip = None; vnci_ip = None
        return True
    if doip.tcp_up:
        return True
    if _en_st == 0:
        if _en_tries >= 3:
            if time.ticks_diff(now, _en_t) < 60000:
                return True
            _en_tries = 0
        _en_tries += 1
        _en_t = now
        _en_close()
        s = None
        try:
            s = socket.socket()
            s.settimeout(0.6)
            s.connect((doip.ip, 80))
            s.send(("GET %s HTTP/1.0\r\nHost: %s\r\nConnection: close\r\n\r\n" % (_DOIP_ENABLE_PATH, doip.ip)).encode())
            s.setblocking(False)
            _en_sock = s
            _en_st = 1
        except Exception:
            if s is not None:
                try: s.close()
                except Exception: pass
        return True
    if _en_sock is not None:
        try:
            _en_sock.recv(32)
            _en_close()
        except OSError:
            pass
    if time.ticks_diff(now, _en_t) > 25000:
        _en_close(); _en_st = 0
    return True

def _active(now):
    global _last_ble_seen
    if ALWAYS_ACTIVE:
        return True
    if conn_h is not None:
        _last_ble_seen = now
        return True
    return time.ticks_diff(now, _last_ble_seen) < IDLE_GRACE_MS

def poll_step():
    global _poll_idx, _last_poll, _last_vnci, doip, vnci_ip, _last_ok
    now = time.ticks_ms()
    gap = POLL_STAGGER_MS if time.ticks_diff(now, _last_ok) < NO_REPLY_SLOW_MS else POLL_IDLE_MS
    if time.ticks_diff(now, _last_poll) < gap:
        return
    _last_poll = now

    if not _active(now):
        if doip is not None and doip.connected:
            doip.close()
        return

    if vnci_ip is None and time.ticks_diff(now, _last_vnci) > 20000:
        _last_vnci = now
        find_vnci()
        if vnci_ip and (doip is None or doip.ip != vnci_ip):
            doip = DoIPClient(vnci_ip)

    if doip is None:
        return
    if not doip.connected and vnci_doip_step():
        return

    for _ in range(len(_POLL_LIST)):
        target, did, interval = _POLL_LIST[_poll_idx]
        _poll_idx = (_poll_idx + 1) % len(_POLL_LIST)

        backoff = _POLL_BACKOFF.get((target, did), 0)
        if backoff > 0:
            due = time.ticks_add(_POLL_LAST.get((target, did), 0), backoff)
            if time.ticks_diff(now, due) < 0:
                continue

        last_polled = _POLL_LAST.get((target, did), 0)
        if time.ticks_diff(now, last_polled) < interval:
            continue
        _POLL_LAST[(target, did)] = now

        if did_cache.get(target, did, _cache_ttl(target)) is not None:
            return

        st, data = doip.read_did(target, did, POLL_IO_TIMEOUT)
        if st == "ok":
            did_cache.set(target, did, data)
            _last_ok = now
            if (target, did) in _POLL_BACKOFF:
                del _POLL_BACKOFF[(target, did)]
        elif st != "disc" and did in _UNVERIFIED_DIDS:
            prev = _POLL_BACKOFF.get((target, did), 0) or interval
            _POLL_BACKOFF[(target, did)] = min(_POLL_MAX_BACKOFF, prev * 2)

        if doip.fails >= VNCI_MAX_FAILURES:
            doip.close()
            vnci_ip = None
            doip = None
        return

# ============================================================
# Main
# ============================================================
def _vnci_present():
    try:
        return len(network.WLAN(network.AP_IF).status("stations")) > 0
    except Exception:
        return True

# --- Защита от зависаний и петель перезагрузки (память RTC: переживает сон, не изнашивает флеш) ---
# Запись: [0xA5, подряд аварий, код последней, всего, флаг "ушли в сон по расписанию"]
# Коды: 1 ошибки цикла, 2 BLE, 3 память, 4 суточный перезапуск, 5 main.py, 6 защитный сон
def _rtc_get():
    try:
        import machine
        d = machine.RTC().memory()
        if len(d) >= 5 and d[0] == 0xA5:
            return d[1], d[2], d[3], d[4]
    except Exception:
        pass
    return 0, 0, 0, 0

def _rtc_set(crashes, last, total, slept):
    try:
        import machine
        machine.RTC().memory(bytes((0xA5, crashes & 255, last & 255, total & 255, slept & 255)))
    except Exception:
        pass

def _reset(code):
    """Перезапуск через короткий сон (RTC сохраняется). 5 аварий подряд: сон на 10 минут вместо петли."""
    crashes, last, total, slept = _rtc_get()
    crashes += 1
    total += 1
    import machine
    if crashes >= 5:
        _rtc_set(0, 6, total, 0)
        machine.deepsleep(600000)
    _rtc_set(crashes, code, total, 0)
    machine.deepsleep(100)

def diag():
    """Из REPL: import abrp_prod; abrp_prod.diag()"""
    c, l, t, s = _rtc_get()
    print("подряд аварий:", c, "| код последней:", l, "| всего перезапусков:", t,
          "| коды: 1 цикл, 2 BLE, 3 память, 4 24 ч, 5 main.py, 6 защитный сон")

_present_ts = 0
_idle_limit = 0
_sleep_chk = 0

def _sleep_check(now):
    global _present_ts, _idle_limit, _sleep_chk
    if not SLEEP_ENABLED or ALWAYS_ACTIVE:
        return
    if time.ticks_diff(now, _sleep_chk) < 1000:   # список клиентов Wi-Fi не чаще раза в секунду
        return
    _sleep_chk = now
    if _vnci_present():
        _present_ts = now
        _idle_limit = IDLE_SLEEP_AFTER_MS
        return
    if time.ticks_diff(now, _present_ts) > _idle_limit:
        feed()
        c, l, t, s = _rtc_get()
        _rtc_set(c, l, t, 1)           # пометка: это сон по расписанию, а не перезапуск после аварии
        import machine
        machine.deepsleep(SLEEP_MS)

def loop_once():
    handle_queued()
    poll_step()
    handle_queued()

def main():
    global _last_auto, _last_gc, _wdt, _last_ok, _last_ble_seen, _present_ts, _idle_limit
    led = Pin(8, Pin.OUT)
    load_vin()
    ble_up()
    if not ble_ok:
        _reset(2)
    ap = network.WLAN(network.AP_IF)
    if not ap.active():
        ap.active(True)
        ap.config(essid=AP_SSID, password=AP_PASS, authmode=network.AUTH_WPA2_PSK,
                  channel=AP_CHANNEL, max_clients=AP_MAX_CLIENTS)
    adv()
    now = time.ticks_ms()
    c0, l0, t0, s0 = _rtc_get()
    woke = _woke_from_deepsleep() and s0 == 1
    _rtc_set(c0, l0, t0, 0)
    _present_ts = now
    _idle_limit = WAKE_WINDOW_MS if woke else IDLE_SLEEP_AFTER_MS
    _last_ok = now
    _last_ble_seen = time.ticks_add(now, -(IDLE_GRACE_MS + 1000))

    try:
        from machine import WDT
        _wdt = WDT(timeout=WDT_TIMEOUT_MS)
    except Exception:
        _wdt = None

    if ble_ok:
        ble.irq(ble_irq)
    boot_ms = now
    last_blink = now
    err_n = 0                  # необработанные ошибки цикла в текущем окне 60 с
    err_t0 = 0
    healthy = False

    while True:
        try:
            loop_once()
        except (StopIteration, KeyboardInterrupt):
            raise
        except Exception:
            # Ошибка в poll_step() повторяется не на каждом проходе (пауза 0,2-5 с), поэтому считаем ошибки
            # в окне 60 с, а не подряд идущие проходы: 10 за минуту = перезапуск вместо молчаливого зависания.
            te = time.ticks_ms()
            if err_n == 0 or time.ticks_diff(te, err_t0) > 60000:
                err_n = 0
                err_t0 = te
            err_n += 1
            if err_n >= 10:
                _reset(1)
        feed()

        now = time.ticks_ms()
        if time.ticks_diff(now, last_blink) >= 1000:
            led.value(not led.value())
            last_blink = now
        _sleep_check(now)
        if AUTO_READ_VIN and VIN is None and doip is not None and doip.connected and time.ticks_diff(now, _last_auto) > 20000:
            _last_auto = now
            do_read()
        if time.ticks_diff(now, _last_gc) >= 5000:
            gc.collect()
            _last_gc = now
            if gc.mem_free() < LOW_MEM_BYTES:
                _reset(3)
            if conn_h is None and time.ticks_diff(now, boot_ms) > UPTIME_RESET_MS:
                _reset(4)
        if not healthy and time.ticks_diff(now, boot_ms) > 120000:
            healthy = True             # две минуты работы без аварий: счётчик подряд идущих аварий обнуляется
            c, l, t, s = _rtc_get()
            _rtc_set(0, l, t, s)
        time.sleep_ms(20)

if __name__ == "__main__":
    main()