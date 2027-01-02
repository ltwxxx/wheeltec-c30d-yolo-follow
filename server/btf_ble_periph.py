#!/usr/bin/env python3
"""BTF BLE GATT peripheral for direct phone/PC control (test harness).

Runs on the car host (system python3: dbus + gi available) as root (BlueZ
D-Bus policy needs root to register GATT services).  It exposes:

  Service 0000ff00-0000-1000-8000-00805f9b34fb  "WHEELTEC-BT"
    0000ff01-...  Drive   write / write-without-response   8 bytes:
        b0  seq (u8, echoed in the state notification)
        b1  flags: bit0 drive, bit1 arm, bit2 stop, bit3 estop,
                   bit4 reset, bit5 unlimited on, bit6 unlimited off
        b2..b3  forward m/s * 10   (int16 LE, e.g. 10 = 1.0 m/s)
        b4..b5  turn rad/s * 10    (int16 LE, e.g. 20 = 2.0 rad/s)
        b6..b7  reserved (0)
    0000ff02-...  State   notify / read  6 bytes (notified @5 Hz + right
                  after each processed command):
        b0  last seq processed (echo)
        b1  mode: 0 idle, 1 armed lease, 2 armed direct, 3 armed direct
                  unlimited, 4 holding, 5 estop, 6 tracking
        b2  error: 0 ok, 1 last command rejected, 2 last arm failed
        b3  voltage deci-volts (e.g. 112 = 11.2 V)
        b4  front clearance cm (clamped 0..255)
        b5  flags: bit0 unlimited, bit1 direct, bit2 lease, bit3 last ok

Every command is forwarded to the hub's existing HTTP API (127.0.0.1:12345):
/api/direct/arm, /api/direct/manual, /api/direct/unlimited, /api/direct/stop,
/api/estop, /api/reset, /api/heartbeat.  So all safety gates, TTL, heartbeat
watchdog and the unlimited switch are the SAME code path as the web page.
The peripheral keeps the hub heartbeat alive while any BLE client is
connected and stops heartbeating on disconnect -> watchdog auto-holds.
"""
import json
import os
import struct
import sys
import threading
import time
from collections import deque
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

import dbus
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib

BLUEZ = "org.bluez"
APP_PATH = "/org/btf"
SERVICE_UUID = "0000ff00-0000-1000-8000-00805f9b34fb"
CHAR_DRIVE_UUID = "0000ff01-0000-1000-8000-00805f9b34fb"
CHAR_STATE_UUID = "0000ff02-0000-1000-8000-00805f9b34fb"
ADV_PATH = "/org/btf/advert"
HUB = "http://127.0.0.1:12345"
LOG = "/home/wheeltec/ros2_shared_dir/btf_observe/ble_periph.log"

_OPENER = build_opener(ProxyHandler({}))
_started = time.monotonic()


def log(msg):
    try:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(f"[{time.strftime('%H:%M:%S')}] {msg}\n")
    except Exception:
        pass


def hub_post(path, body=None, timeout=30.0):
    req = Request(HUB + path, data=json.dumps(body or {}).encode(),
                  headers={"Content-Type": "application/json"}, method="POST")
    try:
        with _OPENER.open(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8", "replace"))
    except HTTPError as exc:
        try:
            j = json.loads(exc.read().decode("utf-8", "replace"))
            if isinstance(j, dict):
                j.setdefault("ok", False)
                return j
        except Exception:
            pass
        return {"ok": False, "error": f"HTTP {exc.code}"}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}


def hub_get(path, timeout=2.0):
    try:
        with _OPENER.open(HUB + path, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8", "replace"))
    except Exception:
        return None


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class Bridge:
    """Latest-wins command queue + hub state poller."""

    def __init__(self):
        self.lock = threading.Lock()
        self.q = deque()
        self.cv = threading.Condition(self.lock)
        self.last_seq = 0
        self.err_code = 0
        self.last_ok = False
        self.mode_code = 0
        self.voltage_dv = 0
        self.front_cm = 255
        self.flags = 0
        self.connected = 0
        self.ever_wrote = False     # BLE client sent a command since it subscribed
        self.running = True
        self.notify_cb = None
        threading.Thread(target=self._worker, name="btf-ble-worker", daemon=True).start()
        threading.Thread(target=self._poller, name="btf-ble-poller", daemon=True).start()
        threading.Thread(target=self._hb, name="btf-ble-hb", daemon=True).start()

    # called from the D-Bus WriteValue (main loop thread) - returns at once
    def submit(self, seq, flags, fwd_raw, turn_raw):
        with self.cv:
            self.q.append((seq, int(flags), int(fwd_raw), int(turn_raw)))
            while len(self.q) > 4:
                # keep newest; drop the oldest queued item
                self.q.popleft()
            self.cv.notify()

    def _worker(self):
        while self.running:
            with self.cv:
                while not self.q and self.running:
                    self.cv.wait(0.5)
                if not self.running:
                    return
                item = self.q.popleft()
                # drop older queued drive-only items (latest wins for stick motion)
                while len(self.q) > 0 and not (int(self.q[0][1]) & ~0x01):
                    self.q.popleft()
            seq, flags, fwd_raw, turn_raw = item
            ok, err = self._exec(flags, fwd_raw, turn_raw)
            with self.lock:
                self.last_seq = seq & 0xFF
                self.err_code = 0 if ok else (2 if (flags & 0x02) else 1)
                self.last_ok = bool(ok)
            if not ok and err:
                log(f"seq={seq} flags={flags:#x} rejected: {str(err)[:120]}")
            self._kick_notify()
            # refresh mode shortly after an arm/stop/estop/reset/unlimited
            if flags & 0x7E:
                def _later():
                    time.sleep(0.15)
                    self._poll_once()
                    return False
                threading.Thread(target=_later, daemon=True).start()

    def _exec(self, flags, fwd_raw, turn_raw):
        """Run one command against the hub.  Returns (ok, error_text)."""
        try:
            if flags & 0x08:            # estop (latch, highest priority)
                r = hub_post("/api/estop", {}, 8)
                return bool(r.get("ok")), r.get("error")
            if flags & 0x04:            # stop + release
                r = hub_post("/api/direct/stop", {}, 8)
                return bool(r.get("ok")), r.get("error")
            if flags & 0x10:            # reset holding/estop
                r = hub_post("/api/reset", {}, 8)
                return bool(r.get("ok")), r.get("error")
            if flags & 0x02:            # arm direct
                r = hub_post("/api/direct/arm", {}, 35)
                if not r.get("ok"):
                    return False, r.get("error")
            if flags & 0x20:            # unlimited on
                r = hub_post("/api/direct/unlimited", {"on": True}, 6)
                if not r.get("ok"):
                    return False, r.get("error")
            if flags & 0x40:            # unlimited off
                r = hub_post("/api/direct/unlimited", {"on": False}, 6)
                if not r.get("ok"):
                    return False, r.get("error")
            if flags & 0x01:            # drive: always send, including zero
                f = round(fwd_raw / 10.0, 3)
                t = round(turn_raw / 10.0, 3)
                r = hub_post("/api/direct/manual", {"forward_mps": f, "turn_rad_s": t}, 3)
                return bool(r.get("ok")), r.get("error")
            return True, None
        except Exception as exc:  # noqa: BLE001
            return False, f"{type(exc).__name__}: {exc}"

    def _poll_once(self):
        st = hub_get("/api/state", 1.5)
        if not isinstance(st, dict):
            return
        m = st.get("motion") or {}
        s = m.get("safety") or {}
        mode = m.get("mode") or "idle"
        backend = m.get("backend") or "lease"
        unlimited = bool(m.get("unlimited"))
        if mode == "estop":
            code = 5
        elif mode == "holding":
            code = 4
        elif mode == "tracking":
            code = 6
        elif mode == "armed":
            code = 3 if (backend == "direct" and unlimited) else (2 if backend == "direct" else 1)
        else:
            code = 0
        vol = s.get("voltage")
        dv = int(round(float(vol) * 10)) if isinstance(vol, (int, float)) else 0
        fr = s.get("front_min_m")
        front_cm = int(_clamp(round(float(fr) * 100), 0, 255)) if isinstance(fr, (int, float)) else 255
        fl = (1 if unlimited else 0) | (2 if backend == "direct" else 0) | (4 if backend == "lease" else 0) | (8 if self.last_ok else 0)
        with self.lock:
            self.mode_code, self.voltage_dv, self.front_cm, self.flags = code, dv, front_cm, fl

    def _poller(self):
        while self.running:
            self._poll_once()
            time.sleep(0.25)

    def _hb(self):
        """Keep the hub heartbeat alive while a BLE client is connected."""
        while self.running:
            with self.lock:
                conn = self.connected
            if conn:
                hub_post("/api/heartbeat", {}, 2)
            time.sleep(1.0)

    def _kick_notify(self):
        cb = self.notify_cb
        if cb is not None:
            GLib.idle_add(cb)

    def state_bytes(self):
        with self.lock:
            return struct.pack("<BBBBBB", self.last_seq & 0xFF, self.mode_code & 0xFF,
                               self.err_code & 0xFF, self.voltage_dv & 0xFF,
                               self.front_cm & 0xFF, self.flags & 0xFF)


# --------------------------------------------------------------------------- D-Bus GATT
class Application(dbus.service.Object):
    def __init__(self, bus, service):
        self.path = APP_PATH
        self.service = service
        super().__init__(bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    @dbus.service.method("org.freedesktop.DBus.ObjectManager", out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        resp = {}
        self.service.add_service(resp)
        return resp


class Service(dbus.service.Object):
    def __init__(self, bus, path, uuid, primary=True):
        self.path = path
        self.uuid = uuid
        self.primary = primary
        self.chars = []
        super().__init__(bus, path)

    def add_char(self, ch):
        self.chars.append(ch)

    def add_service(self, resp):
        resp[dbus.ObjectPath(self.path)] = {
            "org.bluez.GattService1": {"UUID": dbus.String(self.uuid), "Primary": dbus.Boolean(self.primary)},
        }
        for ch in self.chars:
            ch.add_char(resp)

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="ss", out_signature="v")
    def Get(self, iface, prop):
        return self.GetAll(iface)[prop]

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="s", out_signature="a{sv}")
    def GetAll(self, iface):
        return {"UUID": dbus.String(self.uuid), "Primary": dbus.Boolean(self.primary),
                "Characteristics": dbus.Array([dbus.ObjectPath(c.path) for c in self.chars], signature="o")}


class Characteristic(dbus.service.Object):
    def __init__(self, bus, path, uuid, flags, bridge, kind):
        self.path = path
        self.uuid = uuid
        self.flags = flags
        self.bridge = bridge
        self.kind = kind          # "drive" | "state"
        self.notifying = False
        self.value = bytearray()
        super().__init__(bus, path)

    def add_char(self, resp):
        resp[dbus.ObjectPath(self.path)] = {
            "org.bluez.GattCharacteristic1": {
                "UUID": dbus.String(self.uuid),
                "Service": dbus.ObjectPath(self.path.rsplit("/", 1)[0]),
                "Flags": dbus.Array([dbus.String(f) for f in self.flags], signature="s"),
                "Value": dbus.Array([dbus.Byte(b) for b in self.value], signature="y"),
                "Notifying": dbus.Boolean(self.notifying),
            }
        }

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="ss", out_signature="v")
    def Get(self, iface, prop):
        if prop == "Value":
            if self.kind == "state":
                self.value = bytearray(self.bridge.state_bytes())
            return dbus.Array([dbus.Byte(b) for b in self.value], signature="y")
        if prop == "Notifying":
            return dbus.Boolean(self.notifying)
        return {"UUID": dbus.String(self.uuid), "Service": dbus.ObjectPath(self.path.rsplit("/", 1)[0]),
                "Flags": dbus.Array([dbus.String(f) for f in self.flags], signature="s")}[prop]

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="s", out_signature="a{sv}")
    def GetAll(self, iface):
        return {"UUID": dbus.String(self.uuid), "Service": dbus.ObjectPath(self.path.rsplit("/", 1)[0]),
                "Flags": dbus.Array([dbus.String(f) for f in self.flags], signature="s"),
                "Value": dbus.Array([dbus.Byte(b) for b in self.value], signature="y"),
                "Notifying": dbus.Boolean(self.notifying)}

    @dbus.service.method("org.bluez.GattCharacteristic1", in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, options):
        if self.kind == "state":
            return dbus.Array([dbus.Byte(b) for b in self.bridge.state_bytes()], signature="y")
        return dbus.Array([dbus.Byte(b) for b in self.value], signature="y")

    @dbus.service.method("org.bluez.GattCharacteristic1", in_signature="aya{sv}")
    def WriteValue(self, value, options):
        if self.kind != "drive":
            return
        raw = bytes(bytearray(value))
        if len(raw) < 6:
            return
        self.bridge.ever_wrote = True
        seq, flags, fwd_raw, turn_raw = struct.unpack("<BBhh", raw[:6])
        # bit6/bit7 reserved; note bit masks: 0x01 drive, 0x02 arm, 0x04 stop,
        # 0x08 estop, 0x10 reset, 0x20 unlimited on, 0x40 unlimited off
        self.bridge.submit(seq, flags, fwd_raw, turn_raw)

    @dbus.service.method("org.bluez.GattCharacteristic1")
    def StartNotify(self):
        if self.kind != "state" or self.notifying:
            return
        self.notifying = True
        with self.bridge.lock:
            self.bridge.connected += 1
            self.bridge.ever_wrote = False
        self.bridge.notify_cb = self._emit
        log("state notify started (client connected)")

    @dbus.service.method("org.bluez.GattCharacteristic1")
    def StopNotify(self):
        if self.kind != "state":
            return
        was = self.notifying
        self.notifying = False
        self.bridge.notify_cb = None
        if was:
            with self.bridge.lock:
                self.bridge.connected = max(0, self.bridge.connected - 1)
                wrote = self.bridge.ever_wrote
                self.bridge.ever_wrote = False
            if wrote:
                # client that actually drove went away: zero + release (safety)
                with self.bridge.lock:
                    self.bridge.q.clear()
                hub_post("/api/direct/stop", {}, 4)
                log("state notify stopped (client disconnected) -> stop requested")
            else:
                log("state notify stopped (client only read state, no stop sent)")

    def _emit(self):
        try:
            if self.notifying:
                self.value = bytearray(self.bridge.state_bytes())
                self.PropertiesChanged("org.bluez.GattCharacteristic1",
                                       {"Value": dbus.Array([dbus.Byte(b) for b in self.value], signature="y")},
                                       [])
        except Exception as exc:  # noqa: BLE001
            log(f"notify error: {exc}")
        return False  # run once


class Advertisement(dbus.service.Object):
    PATH_BASE = ADV_PATH

    def __init__(self, bus, name="WHEELTEC-BT"):
        self.path = self.PATH_BASE
        self.name = name
        super().__init__(bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="ss", out_signature="v")
    def Get(self, iface, prop):
        return self.GetAll(iface)[prop]

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="s", out_signature="a{sv}")
    def GetAll(self, iface):
        # BlueZ adds the local name itself when Includes contains local-name;
        # supplying both LocalName and Includes=local-name makes it reject the
        # advertisement ("Local name already included").  Send LocalName only.
        return {
            "Type": dbus.String("peripheral"),
            "ServiceUUIDs": dbus.Array([dbus.String(SERVICE_UUID)], signature="s"),
            "LocalName": dbus.String(self.name),
            # 0.625 ms units: 160 = 100 ms, 320 = 200 ms.  BlueZ's default
            # (1280 ms) is far too sparse to be discovered reliably.
            "MinInterval": dbus.UInt16(160),
            "MaxInterval": dbus.UInt16(320),
        }

    @dbus.service.method("org.bluez.LEAdvertisement1", in_signature="", out_signature="")
    def Release(self):
        log("advertisement released")


def main():
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    try:
        dbus.mainloop.glib.threads_init()
    except Exception:
        pass
    bus = dbus.SystemBus()
    adapter = bus.get_object(BLUEZ, "/org/bluez/hci0")
    adapter_props = dbus.Interface(adapter, "org.freedesktop.DBus.Properties")
    try:
        if not bool(adapter_props.Get("org.bluez.Adapter1", "Powered")):
            adapter_props.Set("org.bluez.Adapter1", "Powered", dbus.Boolean(True))
        # A BLE peripheral must be connectable: BlueZ only emits connectable
        # ADV_IND (and the scan response with LocalName) while the adapter is
        # in connectable mode, which "Discoverable" turns on for LE.
        adapter_props.Set("org.bluez.Adapter1", "DiscoverableTimeout", dbus.UInt32(0))
        adapter_props.Set("org.bluez.Adapter1", "Discoverable", dbus.Boolean(True))
    except Exception as exc:  # noqa: BLE001
        log(f"adapter config warning: {exc}")
    # make sure discovery/scanning is off, so the radio is free for our link
    try:
        bus.get_object(BLUEZ, "/org/bluez/hci0").SetDiscoveryFilter({"Transport": "le"})
    except Exception:
        pass
    try:
        if bool(adapter_props.Get("org.bluez.Adapter1", "Discovering")):
            adapter_props.Set("org.bluez.Adapter1", "Discovering", dbus.Boolean(False))
    except Exception:
        pass

    bridge = Bridge()
    service = Service(bus, APP_PATH + "/service0", SERVICE_UUID)
    drive_ch = Characteristic(bus, APP_PATH + "/service0/char0", CHAR_DRIVE_UUID,
                              ["write-without-response", "write"], bridge, "drive")
    state_ch = Characteristic(bus, APP_PATH + "/service0/char1", CHAR_STATE_UUID,
                              ["notify", "read"], bridge, "state")
    service.add_char(drive_ch)
    service.add_char(state_ch)
    app = Application(bus, service)
    adv = Advertisement(bus)

    gatt_mgr = dbus.Interface(bus.get_object(BLUEZ, "/org/bluez/hci0"), "org.bluez.GattManager1")
    adv_mgr = dbus.Interface(bus.get_object(BLUEZ, "/org/bluez/hci0"), "org.bluez.LEAdvertisingManager1")

    # IMPORTANT: register ASYNCHRONOUSLY on the GLib main loop thread.
    # RegisterAdvertisement / RegisterApplication make bluetoothd call BACK
    # into this process (GetManagedObjects, GetAll/Get on the advertisement)
    # *before* replying.  A synchronous (blocking) call - from any thread -
    # holds the dbus-python connection and the main loop can never answer
    # those callbacks -> NoReply timeout / AlreadyExists.  reply_handler +
    # error_handler keep the main loop pumping while the call is pending.
    st = {"adv": False, "gatt": False, "tries": 0, "ready": False}

    def _fail(what, exc):
        st["tries"] += 1
        msg = f"{what} register attempt {st['tries']} failed: {type(exc).__name__}: {exc}"
        log(msg); print("BTF_BLE_PERIPH_ERROR " + msg, flush=True)
        if st["tries"] <= 8:
            GLib.timeout_add(800, register_step)
        else:
            print("BTF_BLE_PERIPH_FAILED giving up", flush=True)

    def _adv_ok():
        st["adv"] = True
        log("advertisement registered")
        register_step()

    def _gatt_ok():
        st["gatt"] = True
        log("GATT application registered")
        if not st["ready"]:
            st["ready"] = True
            print("BTF_BLE_PERIPH_READY name=WHEELTEC-BT", flush=True)

    def register_step():
        try:
            if not st["adv"]:
                adv_mgr.RegisterAdvertisement(adv.get_path(), {},
                                              reply_handler=_adv_ok,
                                              error_handler=lambda e: _fail("adv", e))
                return False
            if not st["gatt"]:
                gatt_mgr.RegisterApplication(app.get_path(), {},
                                             reply_handler=_gatt_ok,
                                             error_handler=lambda e: _fail("gatt", e))
        except Exception as exc:  # noqa: BLE001
            _fail("sync", exc)
        return False

    GLib.timeout_add(300, register_step)

    # periodic state notifications (5 Hz) while subscribed
    def tick():
        if state_ch.notifying:
            state_ch._emit()
        return True

    GLib.timeout_add(200, tick)
    GLib.MainLoop().run()


if __name__ == "__main__":
    main()
