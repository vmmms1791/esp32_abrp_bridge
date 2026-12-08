"""
main.py - запуск боевой прошивки без логов: радио первым, затем abrp_prod
"""
import gc
import time

# --- Сон: когда VNCI нет (машина выключена) ---------------------------------
SLEEP_ENABLED = True         # False = никогда не спать
SLEEP_MS = 45000             # длительность глубокого сна
WAKE_WINDOW_MS = 20000       # после пробуждения ждём VNCI это время, иначе снова спим
IDLE_SLEEP_AFTER_MS = 300000 # после включения или потери VNCI ждём 5 мин, потом спим

# --- Адрес VNCI: "" = искать автоматически в сети ESP32, иначе фиксированный ---
VNCI_IP = ""

# --- Сеть ESP32: ESP32 раздаёт Wi-Fi, VNCI подключается к ней ---
AP_SSID = "dlink_id"
AP_PASS = "36700013932013"
AP_CHANNEL = 6
AP_MAX_CLIENTS = 4
AP_TXPOWER = None            # если Wi-Fi нестабилен на SuperMini, попробуйте 8.5
AUTO_RESET = True            # при аварии перезагрузиться; на время отладки поставьте False

import bluetooth
import network

gc.collect()
try:
    ble = bluetooth.BLE()
    ble.active(True)
except OSError:
    pass

try:
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=AP_SSID, password=AP_PASS, authmode=network.AUTH_WPA2_PSK,
              channel=AP_CHANNEL, max_clients=AP_MAX_CLIENTS)
    if AP_TXPOWER is not None:
        try:
            ap.config(txpower=AP_TXPOWER)
        except Exception:
            pass
except OSError:
    pass

gc.collect()

try:
    import abrp_prod
    abrp_prod.VNCI_IP = VNCI_IP
    abrp_prod.SLEEP_ENABLED = SLEEP_ENABLED
    abrp_prod.SLEEP_MS = SLEEP_MS
    abrp_prod.WAKE_WINDOW_MS = WAKE_WINDOW_MS
    abrp_prod.IDLE_SLEEP_AFTER_MS = IDLE_SLEEP_AFTER_MS
    abrp_prod.main()
except KeyboardInterrupt:
    raise
except Exception as e:
    try:
        import sys
        with open("crash.txt", "w") as f:    # только при фатальной ошибке; читать по USB
            sys.print_exception(e, f)
    except Exception:
        pass
    if AUTO_RESET:
        import machine
        crashes, last, total, slept = 0, 0, 0, 0
        try:
            d = machine.RTC().memory()
            if len(d) >= 5 and d[0] == 0xA5:
                crashes, last, total, slept = d[1], d[2], d[3], d[4]
        except Exception:
            pass
        crashes += 1
        total += 1
        try:
            if crashes >= 5:               # 5 аварий подряд: сон на 10 минут вместо бесконечной петли
                machine.RTC().memory(bytes((0xA5, 0, 6, total & 255, 0)))
                machine.deepsleep(600000)
            machine.RTC().memory(bytes((0xA5, crashes & 255, 5, total & 255, 0)))
        except Exception:
            pass
        time.sleep(5)
        machine.deepsleep(100)             # перезапуск через сон: память RTC сохраняется