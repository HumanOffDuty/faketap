"""BLE scan: list DJI devices (company 0x08AA) and the Osmo."""
import asyncio, sys, time
from bleak import BleakScanner

async def main(secs=8):
    seen = {}
    def cb(d, adv):
        m = adv.manufacturer_data
        if 0x08AA in m or (d.name or "").lower().startswith(("osmo", "dji")):
            k = d.address
            n = seen.get(k, (0,))[0] + 1
            seen[k] = (n, d.name, adv.rssi, {hex(c): v.hex() for c, v in m.items()},
                       adv.service_uuids, adv.tx_power, dict(d.details.get("props", {})) if isinstance(d.details, dict) else None)
    s = BleakScanner(cb)
    await s.start(); await asyncio.sleep(secs); await s.stop()
    for k, (n, name, rssi, m, uu, tx, props) in seen.items():
        print(k, name, "rssi", rssi, "advs", n, m, uu, "tx", tx)
        if props:
            for pk in ("AddressType", "Paired", "Bonded", "Trusted", "Connected", "ServicesResolved", "AdvertisingFlags", "Appearance"):
                if pk in props: print("   ", pk, "=", props[pk] if not isinstance(props[pk], (bytes, bytearray)) else bytes(props[pk]).hex())
    if not seen: print("no DJI device seen")
asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 8))
