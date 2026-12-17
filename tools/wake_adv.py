"""Broadcast DJI's BLE "wake" advertisement for a sleeping camera.

Format from DJI's official Osmo-GPS-Controller-Demo (docs/protocol_data_segment.md, ble.c):
manufacturer-specific AD structure  0xFF  'W' 'K' 'P' <camera MAC, reversed byte order>,
advertised (ADV_IND) for ~2 s. DJI documents it for its officially supported cameras: the remote
must have connected recently and the camera must have slept < 30 min. Whether the Pocket 4P
honours it was tested with this script (see below).

Uses BlueZ LEAdvertisingManager1 over D-Bus (no root needed).
    python3 tools/wake_adv.py [seconds]
Result on the 4P (2026-11-20, camera asleep ~50 min): no effect. See notes/SLEEP-WAKE.md.
"""
import os
import sys

import dbus
import dbus.exceptions
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
from osmo_ble import resolve_addr  # noqa: E402

BUS = "org.bluez"
ADV_IFACE = "org.bluez.LEAdvertisement1"
ADV_PATH = "/org/frametap/wakeadv0"


def wake_payload(mac):
    """('W','K' as the 16-bit company id, then 'P' + reversed MAC) as BlueZ wants it."""
    mac_rev = bytes(reversed(bytes.fromhex(mac.replace(":", ""))))
    company = ord("W") | (ord("K") << 8)            # little-endian on air: 'W' 'K'
    return company, b"P" + mac_rev


class Advert(dbus.service.Object):
    def __init__(self, bus, company, data):
        self.company, self.data = company, data
        super().__init__(bus, ADV_PATH)

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="s", out_signature="a{sv}")
    def GetAll(self, iface):
        return {
            "Type": "peripheral",
            "ManufacturerData": dbus.Dictionary(
                {dbus.UInt16(self.company): dbus.Array(self.data, signature="y")}, signature="qv"),
            "Includes": dbus.Array([], signature="s"),
            "MinInterval": dbus.UInt32(20),      # ms; DJI demo uses 0x20-0x40 units (20-40 ms)
            "MaxInterval": dbus.UInt32(40),
        }

    @dbus.service.method(ADV_IFACE, in_signature="", out_signature="")
    def Release(self):
        pass


def broadcast(seconds=2.5, mac=None, log=print):
    mac = mac or resolve_addr(log)
    company, data = wake_payload(mac)
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    mgr = dbus.Interface(bus.get_object(BUS, "/org/bluez/hci0"), "org.bluez.LEAdvertisingManager1")
    adv = Advert(bus, company, data)
    loop = GLib.MainLoop()
    result = {"ok": False, "err": None}

    def ok():
        result["ok"] = True
        log("wake adv: broadcasting 'WKP'+%s for %.1fs" % (data[1:].hex(":"), seconds))
        GLib.timeout_add(int(seconds * 1000), loop.quit)

    def err(e):
        result["err"] = str(e)
        loop.quit()

    mgr.RegisterAdvertisement(ADV_PATH, {}, reply_handler=ok, error_handler=err)
    GLib.timeout_add(int(seconds * 1000) + 3000, loop.quit)   # safety
    loop.run()
    try:
        mgr.UnregisterAdvertisement(ADV_PATH)
    except dbus.exceptions.DBusException:
        pass
    adv.remove_from_connection()
    if result["err"]:
        log("wake adv failed:", result["err"])
    return result["ok"]


if __name__ == "__main__":
    print("ok" if broadcast(float(sys.argv[1]) if len(sys.argv) > 1 else 2.5) else "failed")
