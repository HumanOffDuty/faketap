"""Wi-Fi switching between the home AP and the Osmo SoftAP via nmcli.

Must run in the user-manager context (APPLaunch app, or `systemd-run --user`): there polkit
grants network-control without a password. A plain SSH shell gets "not authorized".
"""
import subprocess
import time

PROFILE = "frametap-osmo"
REVERT_UNIT = "frametap-wifi-revert"


def _run(args, timeout=60):
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout + p.stderr).strip()
    except subprocess.TimeoutExpired:
        return 124, "timeout"


def active_wifi(ifname="wlan0"):
    rc, out = _run(["nmcli", "-t", "-f", "NAME,DEVICE", "connection", "show", "--active"])
    for line in out.splitlines():
        name, _, dev = line.rpartition(":")
        if dev == ifname:
            return name
    return None


def ipv4(ifname="wlan0"):
    rc, out = _run(["ip", "-4", "-o", "addr", "show", ifname])
    for tok in out.split():
        if "/" in tok and tok[0].isdigit():
            return tok.split("/")[0]
    return None


def arm_revert(home, after_s=240):
    """Independent safety net: a transient systemd timer that rejoins `home` no matter what."""
    _run(["systemctl", "--user", "stop", REVERT_UNIT + ".timer", REVERT_UNIT + ".service"])
    _run(["systemctl", "--user", "reset-failed", REVERT_UNIT + ".service"])
    return _run(["systemd-run", "--user", "--unit", REVERT_UNIT, "--on-active=%d" % after_s,
                 "nmcli", "--wait", "45", "connection", "up", home])


def disarm_revert():
    return _run(["systemctl", "--user", "stop", REVERT_UNIT + ".timer"])


def ensure_profile(ssid, password, ifname="wlan0"):
    _run(["nmcli", "connection", "delete", PROFILE])
    return _run(["nmcli", "connection", "add", "type", "wifi", "con-name", PROFILE, "ifname", ifname,
                 "ssid", ssid, "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", password,
                 "connection.autoconnect", "no", "ipv6.method", "disabled"])


def join_osmo(ssid, password, log=lambda *a: None, ifname="wlan0", should_stop=lambda: False):
    rc, out = ensure_profile(ssid, password, ifname)
    log("wifi: profile", rc, out[-120:])
    if rc != 0:
        return False
    # The SoftAP only beacons after the BLE 53/10 wake: scan until NM has seen it.
    for _ in range(4):
        if should_stop():
            return False
        _run(["nmcli", "device", "wifi", "rescan", "ifname", ifname])
        time.sleep(2.0)
        rc, out = _run(["nmcli", "-t", "-f", "SSID", "device", "wifi", "list", "--rescan", "no"])
        if ssid in out.splitlines():
            break
    log("wifi: %s visible=%s" % (ssid, ssid in out.splitlines()))
    for attempt in range(3):
        if should_stop():
            return False
        rc, out = _run(["nmcli", "--wait", "40", "connection", "up", PROFILE], timeout=50)
        log("wifi: up %s attempt %d -> %d %s" % (PROFILE, attempt + 1, rc, out[-160:]))
        if rc == 0:
            for _ in range(20):
                ip = ipv4(ifname)
                if ip and ip.startswith("192.168.2."):
                    log("wifi: joined, ip", ip)
                    return True
                time.sleep(0.5)
        _run(["nmcli", "device", "wifi", "rescan", "ifname", ifname])
        time.sleep(3)
    return False


def join_home(home, log=lambda *a: None, ifname="wlan0"):
    for attempt in range(5):
        rc, out = _run(["nmcli", "--wait", "40", "connection", "up", home], timeout=50)
        log("wifi: up %s attempt %d -> %d %s" % (home, attempt + 1, rc, out[-160:]))
        if rc == 0:
            return True
        time.sleep(3)
    return False
