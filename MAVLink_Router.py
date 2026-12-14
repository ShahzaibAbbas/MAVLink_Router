import sys
import time
import threading
import queue
import socket
import hashlib
import os
import json
import math
import errno
import re
import ipaddress
import base64
import bisect
import html
import subprocess
from collections import Counter, OrderedDict, deque
from pathlib import Path
from dataclasses import dataclass, field
from typing import Dict, Tuple, Optional

try:
    from pymavlink import mavutil
    # Native network parsers do not use mavutil's auto-version switch.  The
    # default v1 dialect parses some MAVLink 2 IDs as UNKNOWN with SYSID 0,
    # silently removing them from a SYSID router.  The v2 "all" dialect accepts
    # both wire versions and includes ArduPilot and standard extension IDs.
    from pymavlink.dialects.v20 import all as mavlink_codec
except ImportError as e:
    print("Missing dependency:", e)
    print("Install pymavlink with: py -m pip install pymavlink")
    raise

try:
    from PySide6 import QtCore, QtGui, QtWidgets
    QT_AVAILABLE = True
except ImportError:
    # The command-line launcher imports ``Gateway`` from this module and does
    # not need Qt.  Keep that headless path usable when PySide6 is absent, but
    # retain the normal GUI failure message in ``main()`` below.
    QT_AVAILABLE = False

    class _FallbackSignal:
        def __init__(self, *args, **kwargs):
            self._slots = []
            self._name = None

        def __set_name__(self, owner, name):
            self._name = "_signal_" + name

        def __get__(self, instance, owner):
            if instance is None or self._name is None:
                return self
            signal = instance.__dict__.get(self._name)
            if signal is None:
                signal = _FallbackSignal()
                instance.__dict__[self._name] = signal
            return signal

        def connect(self, slot):
            self._slots.append(slot)

        def emit(self, *args, **kwargs):
            for slot in list(self._slots):
                slot(*args, **kwargs)

    class _FallbackQObject:
        def __init__(self, *args, **kwargs):
            super().__init__()

    class _FallbackQtCore:
        QObject = _FallbackQObject
        Signal = _FallbackSignal
        Qt = type("Qt", (), {})

        @staticmethod
        def Slot(*args, **kwargs):
            return lambda function: function

    class _FallbackWidget:
        def __init__(self, *args, **kwargs):
            pass

    class _FallbackNamespace:
        def __getattr__(self, name):
            value = type(name, (_FallbackWidget,), {})
            setattr(self, name, value)
            return value

    class _FallbackQtWidgets(_FallbackNamespace):
        QGraphicsView = _FallbackWidget
        QMainWindow = _FallbackWidget
        QWidget = _FallbackWidget

    QtCore = _FallbackQtCore
    QtGui = _FallbackNamespace()
    QtWidgets = _FallbackQtWidgets()

GCS_SYSID = 250
# v1.6 (review): Mission Planner .waypoints columns parsed correctly and
# non-location items (camera triggers, speed changes) no longer scaled by 1e7;
# EXTENDED_SYS_STATE IN_AIR no longer read as "on the ground" (AUTO LAND ALL);
# gimbal/camera/companion heartbeats no longer overwrite mode/armed; fence
# MISSION_COUNT and other-GCS mission traffic ignored; NO-MISSION followers
# finish their takeoff climb before FOLLOW; missing telemetry streams and a
# 10 Hz leader position feed are requested; swarm plans start after the HOME
# slot; AUTO refusal no longer cycles the motors; monotonic role timers;
# leader-feed health in the GUI; sidebar/map layout fixes.
# v1.7 (UI/UX redesign, Google Stitch concept): operator console with a
# dark / light theme toggle, live UAV cards (altitude, GPS/HDOP, speed,
# heading, battery, link, mission, EKF, leader feed), Mission Planner route
# table with client status and on/off switches, formation plot centred on the
# leader, filterable routing console, collapsible Testing & Experiment panel.
# NO-MISSION UAVs follow an AUTO-picked leader (leader role / flying mission)
# instead of whichever UAV was detected first.  Duplicate buttons and unused
# helpers removed (arm_leader, arm_followers, diagnose_all_uavs, land,
# request_message); UI refreshes in place, the event log keeps one open file.
# v1.8 (Starlink / multi-GCS networking review): several Mission Planners can
# share one route port at the same time (this PC + other laptops, up to
# MAVLINK_GCS_MAX_CLIENTS each) instead of one active client per route; an
# ALL-UAVs route on 14549 (= 14549 + SYSID 0) carries every vehicle on one
# UDPCl link and sends GCS commands by target_system; a route host may list
# several addresses ("127.0.0.1, 192.168.1.50"); UDPPCI logs Starlink link
# LOST / RESTORED with the outage time, re-resolves a hostname peer while the
# link is down and reports datagrams from an unexpected address instead of
# dropping them silently; one unreachable laptop no longer pauses telemetry to
# the other clients of its route; the GCS -> vehicle backlog is bounded;
# protocol frames (HEARTBEAT, ACKs, PARAM / MISSION / FTP / logs) bypass the
# optional per-route rate limit; ingress failover (Starlink <-> RFD900) waits
# MAVLINK_SOURCE_HOLD_S (default 5 s, was a fixed 15 s).
# v1.8.1: safer route edits, bounded session cleanup and lighter telemetry/UI updates.
# v1.8.2: support the Mission Planner UDPCl startup probe on loopback.
BUILD_VERSION = "v1.8.2"
APP_NAME = "Shift Geo Physics - MAVLink Gateway"
APP_ORGANIZATION = "Shift Geo Physics"
# UDP telemetry is bursty (especially when two SITL vehicles start at the
# same time).  The default Winsock receive buffer is often only 64 KiB and can
# overflow before the worker gets scheduled, which looks like random MAVLink
# packet loss.  Give each ingress/egress socket a generously sized buffer;
# Winsock may clamp this to its configured maximum, so callers should still
# treat the counters below as observations rather than delivery guarantees.
try:
    SOCKET_BUFFER_BYTES = int(os.environ.get("MAVLINK_SOCKET_BUFFER_BYTES", str(4 * 1024 * 1024)))
    if SOCKET_BUFFER_BYTES > 0x7FFFFFFF:  # setsockopt expects a signed C int.
        raise ValueError("socket buffer out of range")
    SOCKET_BUFFER_BYTES = max(64 * 1024, SOCKET_BUFFER_BYTES)
except (TypeError, ValueError):
    SOCKET_BUFFER_BYTES = 4 * 1024 * 1024


def _env_float(name, default, minimum=None):
    """Read a finite numeric setting, keeping the documented default on bad input."""
    try:
        value = float(os.environ.get(name, default))
    except (TypeError, ValueError, OverflowError):
        value = default
    if not math.isfinite(value):
        value = default
    return value if minimum is None else max(minimum, value)


def _is_decoded_frame(msg):
    # pymavlink can return a placeholder without decoded source/target
    # fields for unknown dialect IDs. It is not evidence of a valid peer.
    kind = msg.get_type()
    return kind != "BAD_DATA" and not kind.startswith("UNKNOWN")


def _prepare_udp_socket(sock: socket.socket):
    """Tune a UDP socket for bursty MAVLink traffic.

    ``getsockopt`` is intentionally not used here: Windows can report a value
    different from the requested one after clamping and that value is not
    useful to the router.  Failure to tune a buffer must never prevent a
    listener from starting on a platform with restricted socket options.
    """

    for option in (socket.SO_RCVBUF, socket.SO_SNDBUF):
        try:
            sock.setsockopt(socket.SOL_SOCKET, option, SOCKET_BUFFER_BYTES)
        except OSError:
            pass

    if os.name == "nt":
        # A disconnected UDPCl client closes its ephemeral port. Winsock can
        # turn the resulting ICMP PORT_UNREACHABLE replies into recvfrom()
        # errors, starving new clients while telemetry continues to arrive.
        # CPython's socket.ioctl() does not support SIO_UDP_CONNRESET; call
        # WSAIoctl directly with a pointer-sized SOCKET on 32/64-bit Windows.
        try:
            import ctypes
            from ctypes import wintypes

            ioctl = ctypes.WinDLL("Ws2_32.dll").WSAIoctl
            ioctl.argtypes = (
                ctypes.c_size_t, wintypes.DWORD, wintypes.LPVOID,
                wintypes.DWORD, wintypes.LPVOID, wintypes.DWORD,
                ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID, wintypes.LPVOID,
            )
            ioctl.restype = ctypes.c_int
            enabled = wintypes.BOOL(False)
            returned = wintypes.DWORD()
            ioctl(
                sock.fileno(), 0x9800000C, ctypes.byref(enabled),
                ctypes.sizeof(enabled), None, 0, ctypes.byref(returned), None, None,
            )
        except (AttributeError, OSError, TypeError, ValueError):
            # Optional tuning must never prevent a listener from opening.
            pass


# ---------------------------------------------------------------------------
# GCS-side access control (added in review)
# ---------------------------------------------------------------------------
# Mission Planner routes that listen on 0.0.0.0 used to accept packets from any
# source address, and forwarded every GCS message to the aircraft.  Two guards:
#
# 1. Source-network allow-list.  Default: loopback, RFC1918 LANs, Tailscale
#    CGNAT (100.64.0.0/10) and link-local.  Override with
#    MAVLINK_GCS_ALLOWED_NETS="10.0.0.0/8,100.64.0.0/10" or "any" to disable.
# 2. Command policy.  Dangerous commands arriving from a GCS peer are dropped
#    unless MAVLINK_GCS_ALLOW_DANGEROUS=1.  Internal automation (auto-arm,
#    takeoff, follow) does not pass through this filter.
_DEFAULT_GCS_NETWORKS = (
    "127.0.0.0/8,10.0.0.0/8,172.16.0.0/12,192.168.0.0/16,"
    "100.64.0.0/10,169.254.0.0/16"
)


def _load_gcs_networks():
    raw = os.environ.get("MAVLINK_GCS_ALLOWED_NETS", _DEFAULT_GCS_NETWORKS).strip()
    if raw.lower() in {"any", "*", "all"}:
        return None
    networks = []
    for item in raw.split(","):
        item = item.strip()
        if not item:
            continue
        try:
            networks.append(ipaddress.ip_network(item, strict=False))
        except ValueError:
            pass
    return networks


GCS_ALLOWED_NETWORKS = _load_gcs_networks()
GCS_ALLOW_DANGEROUS = os.environ.get(
    "MAVLINK_GCS_ALLOW_DANGEROUS", ""
).strip().lower() in {"1", "true", "yes"}

# MAV_CMD ids that a GCS peer may not send through the router by default.
_GCS_BLOCKED_COMMANDS = {
    185: "flight termination",
    246: "reboot/shutdown",
    42650: "flash bootloader",
}
_FORCE_ARM_DISARM_MAGIC = 21196


def _gcs_source_permitted(host):
    """True when ``host`` is inside the configured GCS source networks."""
    if GCS_ALLOWED_NETWORKS is None:
        return True
    try:
        address = ipaddress.ip_address(str(host))
    except ValueError:
        return False
    return any(address in net for net in GCS_ALLOWED_NETWORKS)


def _gcs_policy_violation(msg):
    """Return a reason string if a GCS-originated message must be dropped."""
    if GCS_ALLOW_DANGEROUS:
        return None
    typ = msg.get_type()
    if typ == "SERIAL_CONTROL":
        return "SERIAL_CONTROL (remote serial/shell access)"
    if typ in {"COMMAND_LONG", "COMMAND_INT"}:
        try:
            command = int(msg.command)
        except (AttributeError, TypeError, ValueError):
            return None
        if command in _GCS_BLOCKED_COMMANDS:
            return f"{_GCS_BLOCKED_COMMANDS[command]} (MAV_CMD {command})"
        if command == MAV_CMD_COMPONENT_ARM_DISARM:
            try:
                if int(float(msg.param2)) == _FORCE_ARM_DISARM_MAGIC:
                    return "force arm/disarm (param2=21196)"
            except (AttributeError, TypeError, ValueError, OverflowError):
                pass
    return None


def _prepare_listener_socket(sock: socket.socket):
    """Prevent duplicate listeners from splitting a MAVLink stream.

    Windows treats ``SO_REUSEADDR`` differently from POSIX and allows another
    process to bind the same UDP/TCP endpoint.  Prefer its exclusive bind
    option when available; otherwise use the portable reuse setting.
    """

    exclusive = getattr(socket, "SO_EXCLUSIVEADDRUSE", None)
    if exclusive is not None:
        try:
            sock.setsockopt(socket.SOL_SOCKET, exclusive, 1)
            return
        except OSError:
            pass
    try:
        # Default/exclusive semantics are safer for MAVLink listeners. Enabling
        # SO_REUSEADDR on POSIX can allow two UDP routers to bind the same port
        # and split an incoming stream unpredictably.
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
    except OSError:
        pass


def _udp_error_is_recoverable(exc):
    """A network interruption must not permanently stop a bound UDP listener."""
    codes = {getattr(exc, "errno", None), getattr(exc, "winerror", None)}
    # Python can expose a Winsock code in either errno or winerror. Closed
    # sockets and permission errors deliberately remain fatal.
    windows_codes = {10050, 10051, 10052, 10054, 10055, 10060, 10061, 10064, 10065}
    posix_codes = {
        getattr(errno, name, None) for name in (
            "EINTR", "EAGAIN", "EWOULDBLOCK", "ENETDOWN", "ENETUNREACH",
            "ENETRESET", "ECONNRESET", "ENOBUFS", "ETIMEDOUT", "ECONNREFUSED",
            "EHOSTDOWN", "EHOSTUNREACH",
        )
    }
    posix_codes.discard(None)
    return bool(codes & (windows_codes | posix_codes))



def _run_system_command(args, timeout=5.0):
    """Run a short diagnostics command without flashing a console window."""
    kwargs = {
        "capture_output": True,
        "text": True,
        "timeout": float(timeout),
        "check": False,
    }
    if os.name == "nt":
        kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        return subprocess.run(args, **kwargs)
    except (OSError, subprocess.SubprocessError):
        return None


def _windows_port_owners(port, host=None):
    """Return processes holding a local UDP port, optionally limited to overlapping IPs."""
    if os.name != "nt":
        return []
    port = int(port)
    ps = (
        "$rows = @(); "
        f"$items = @(Get-NetUDPEndpoint -LocalPort {port} -ErrorAction SilentlyContinue); "
        "foreach ($item in $items) { "
        "$ownerPid = [int]$item.OwningProcess; "
        "$proc = Get-Process -Id $ownerPid -ErrorAction SilentlyContinue; "
        "$name = if ($proc) { [string]$proc.ProcessName } else { 'Unknown' }; "
        "$path = ''; if ($proc) { try { $path = [string]$proc.Path } catch {} }; "
        "$rows += [pscustomobject]@{pid=$ownerPid;name=$name;path=$path;"
        "address=[string]$item.LocalAddress;port=[int]$item.LocalPort}; "
        "}; if ($rows.Count -eq 0) { '[]' } else { $rows | ConvertTo-Json -Compress }"
    )
    result = _run_system_command(
        ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
        timeout=6.0,
    )
    if result is None or result.returncode != 0 or not result.stdout.strip():
        return []
    try:
        data = json.loads(result.stdout.strip())
    except (TypeError, ValueError):
        return []
    if isinstance(data, dict):
        data = [data]
    wanted_addresses = None
    if host and str(host) not in {"0.0.0.0", "::", ""}:
        try:
            wanted_addresses = {
                row[4][0] for row in socket.getaddrinfo(
                    str(host), port, socket.AF_INET, socket.SOCK_DGRAM,
                )
            }
        except OSError:
            wanted_addresses = {str(host)}
    owners = []
    for item in data if isinstance(data, list) else []:
        if not isinstance(item, dict):
            continue
        address = str(item.get("address", ""))
        if wanted_addresses is not None and address not in wanted_addresses | {"0.0.0.0", "::"}:
            continue
        try:
            item["pid"] = int(item.get("pid", 0) or 0)
        except (TypeError, ValueError):
            item["pid"] = 0
        owners.append(item)
    return owners


def _windows_port_is_excluded(port):
    """Check Windows' excluded/reserved IPv4 UDP port ranges."""
    if os.name != "nt":
        return False, None
    result = _run_system_command(
        ["netsh", "interface", "ipv4", "show", "excludedportrange", "protocol=udp"],
        timeout=5.0,
    )
    if result is None or result.returncode != 0:
        return False, None
    target = int(port)
    for line in result.stdout.splitlines():
        bits = line.strip().replace("*", "").split()
        if len(bits) < 2:
            continue
        try:
            start, end = int(bits[0]), int(bits[1])
        except ValueError:
            continue
        if start <= target <= end:
            return True, (start, end)
    return False, None


def _windows_security_products():
    """List registered Windows antivirus products; this does not assign blame."""
    if os.name != "nt":
        return []
    ps = (
        "$x = @(Get-CimInstance -Namespace root/SecurityCenter2 "
        "-ClassName AntiVirusProduct -ErrorAction SilentlyContinue | "
        "Select-Object -ExpandProperty displayName); "
        "if ($x.Count -eq 0) { '[]' } else { $x | ConvertTo-Json -Compress }"
    )
    result = _run_system_command(
        ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
        timeout=7.0,
    )
    if result is None or result.returncode != 0 or not result.stdout.strip():
        return []
    try:
        data = json.loads(result.stdout.strip())
    except (TypeError, ValueError):
        return []
    if isinstance(data, str):
        data = [data]
    return sorted({str(x).strip() for x in data if str(x).strip()}) if isinstance(data, list) else []


# Tailscale (and other CGNAT VPN) peers are addressed from 100.64.0.0/10 even
# when the local adapter reports a single /32 address.
_CGNAT_NETWORK = ipaddress.ip_network("100.64.0.0/10")


def _interface_network(ip, prefix=None):
    """CIDR of the IPv4 network reached through a local interface address.

    ``prefix`` is the prefix length the OS reports (``None`` = unknown, /24
    assumed).  A point-to-point VPN address (/31, /32: Tailscale on Windows)
    has no peers in its own subnet, so the CGNAT VPN range or a /24 is used.
    """
    try:
        prefix = int(prefix)
    except (TypeError, ValueError):
        prefix = 24
    if prefix >= 31:
        prefix = 10 if ipaddress.ip_address(ip) in _CGNAT_NETWORK else 24
    elif prefix < 8:
        prefix = 24
    return str(ipaddress.ip_network(f"{ip}/{prefix}", strict=False))


def _local_ipv4_addresses():
    """Return usable local IPv4 addresses for another GCS computer.

    The result is a list of ``(address, interface, preferred, network)``
    tuples; ``network`` is the interface's subnet (see ``_interface_network``),
    the only network 'Allow second laptop' opens to Mission Planner.  Physical
    Wi-Fi/Ethernet and Windows hotspot interfaces are preferred; VPN/VM/tunnel/
    loopback adapters remain visible as fallbacks.  Selecting one never changes
    the UDPPCI/Starlink inputs.
    """
    rows = []

    if os.name == "nt":
        ps = (
            "$rows = @(); "
            "$items = @(Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue | "
            "Where-Object { $_.AddressState -eq 'Preferred' -and "
            "$_.IPAddress -ne '127.0.0.1' -and $_.IPAddress -notlike '169.254.*' }); "
            "foreach ($item in $items) { "
            "$adapter = Get-NetAdapter -InterfaceIndex $item.InterfaceIndex -ErrorAction SilentlyContinue; "
            "$status = if ($adapter) { [string]$adapter.Status } else { '' }; "
            "$desc = if ($adapter) { [string]$adapter.InterfaceDescription } else { '' }; "
            "$rows += [pscustomobject]@{ip=[string]$item.IPAddress;"
            "alias=[string]$item.InterfaceAlias;prefix=[int]$item.PrefixLength;"
            "desc=$desc;status=$status}; "
            "}; if ($rows.Count -eq 0) { '[]' } else { $rows | ConvertTo-Json -Compress }"
        )
        result = _run_system_command(
            ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
            timeout=6.0,
        )
        if result is not None and result.returncode == 0 and result.stdout.strip():
            try:
                data = json.loads(result.stdout.strip())
                if isinstance(data, dict):
                    data = [data]
                for item in data if isinstance(data, list) else []:
                    if not isinstance(item, dict):
                        continue
                    ip = str(item.get("ip", "")).strip()
                    alias = str(item.get("alias", "")).strip() or "Network adapter"
                    status = str(item.get("status", "")).strip().lower()
                    if status and status != "up":
                        continue
                    if ip and not ip.startswith(("127.", "169.254.")):
                        rows.append((ip, alias, item.get("prefix"), str(item.get("desc", "") or "")))
            except (TypeError, ValueError):
                pass

    # Portable fallback (also fills gaps when PowerShell does not expose an
    # interface, for example on Linux or a restricted Windows installation).
    candidates = []
    try:
        candidates.extend(
            item[4][0] for item in socket.getaddrinfo(
                socket.gethostname(), None, socket.AF_INET, socket.SOCK_DGRAM
            )
        )
    except OSError:
        pass
    for probe in (("192.0.2.1", 9), ("10.255.255.255", 9), ("172.31.255.255", 9)):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.connect(probe)
            candidates.append(sock.getsockname()[0])
        except OSError:
            pass
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
    for ip in candidates:
        ip = str(ip).strip()
        if ip and not ip.startswith(("127.", "169.254.")):
            rows.append((ip, "Local network", None, ""))

    virtual_tokens = (
        "tailscale", "vethernet", "wsl", "hyper-v", "vmware", "virtualbox",
        "docker", "loopback", "vpn", "tunnel", "zerotier", "hamachi",
    )
    seen = set()
    normalised = []
    for ip, alias, prefix, desc in rows:
        if ip in seen:
            continue
        try:
            network = _interface_network(ip, prefix)
        except ValueError:
            continue
        seen.add(ip)
        # The description catches renamed virtual adapters, e.g. the KM-TEST
        # loopback adapter virtual_starlink_ip.ps1 names "VirtualStarlink".
        low = f"{alias} {desc}".lower()
        preferred = not any(token in low for token in virtual_tokens)
        normalised.append((ip, alias, preferred, network))

    # Put normal Wi-Fi/Ethernet/hotspot addresses first while retaining every
    # discovered IPv4 address as a selectable fallback.
    normalised.sort(key=lambda item: (not item[2], item[1].lower(), item[0]))
    return normalised


def _network_input_local_endpoint(inp):
    """Return ("udp", host, port) when an input owns a local UDP port.

    ``("udp", host, port)`` tuples are the router-side Mission Planner route
    probes; ``udp_pci`` inputs own a port only when a bind port is set.
    """
    kind = inp[0]
    if kind == "udp":
        host, port = Gateway._network_input_parts(inp)
        return "udp", host, int(port)
    if kind == "udp_pci":
        bind_port = int(inp[3]) if len(inp) >= 4 else 0
        if bind_port:
            return "udp", "0.0.0.0", bind_port
    return None


def _preflight_network_input(inp):
    """Check local binds and a UDPPCI heartbeat for immediate access errors."""
    kind = inp[0]
    report = {
        "ok": True,
        "kind": kind,
        "category": "ok",
        "message": "",
        "owners": [],
        "security_products": [],
    }

    peer = None
    if kind == "udp_pci":
        remote_host, remote_port = Gateway._network_input_parts(inp)
        try:
            info = socket.getaddrinfo(
                remote_host, int(remote_port), socket.AF_INET, socket.SOCK_DGRAM
            )
        except (OSError, ValueError, OverflowError) as exc:
            report.update(
                ok=False,
                category="resolve",
                message=f"Cannot resolve UDPPCI peer {remote_host}:{remote_port}: {exc}",
            )
            return report
        if not info:
            report.update(
                ok=False,
                category="resolve",
                message=f"Cannot resolve UDPPCI peer {remote_host}:{remote_port}.",
            )
            return report
        peer = info[0][4]

    local = _network_input_local_endpoint(inp)
    if kind == "udp_pci" and local is None:
        # Ephemeral UDPPCI inputs still need an actual socket/send check. DNS
        # resolution alone does not reveal outbound endpoint-security denial.
        local = ("udp", "0.0.0.0", 0)
    if local is None:
        return report
    socket_kind, host, port = local
    sock = None
    stage = "bind"
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if port:
            _prepare_listener_socket(sock)
        _prepare_udp_socket(sock)
        sock.bind((host, int(port)))
        if peer is not None:
            stage = "send"
            # Only a GCS heartbeat is sent; this is the same discovery packet
            # used by the real worker, never an arm or flight command.
            UdpPeerCommandMux(sock).heartbeat(peer)
        return report
    except OSError as exc:
        winerror = int(getattr(exc, "winerror", 0) or 0)
        err = int(getattr(exc, "errno", 0) or 0)
        owners = _windows_port_owners(port, host) if port and stage == "bind" else []
        excluded, excluded_range = (
            _windows_port_is_excluded(port) if port and stage == "bind" else (False, None)
        )
        if winerror == 10049 or err == errno.EADDRNOTAVAIL:
            category = "local_address"
            message = (
                f"Local IP {host} is not available on this computer. "
                "Use 0.0.0.0 to listen on all local interfaces, or select an IP assigned to this computer."
            )
        elif excluded:
            start, end = excluded_range
            category = "reserved"
            message = (
                f"{socket_kind.upper()} local port {port} is in a Windows excluded/reserved "
                f"range ({start}-{end}). Choose a different local port."
            )
        elif winerror == 10048 or err == errno.EADDRINUSE or owners:
            category = "busy"
            message = f"{socket_kind.upper()} local endpoint {host}:{port} is already in use."
        elif winerror == 10013 or err in {errno.EACCES, errno.EPERM}:
            category = "denied"
            endpoint = f"UDPPCI peer {peer[0]}:{peer[1]}" if stage == "send" else f"{socket_kind.upper()} {host}:{port}"
            message = (
                f"Windows denied access to {endpoint} "
                f"({exc}). Firewall, endpoint security, or local policy may be involved."
            )
        else:
            category = "socket_error"
            message = f"Cannot open {socket_kind.upper()} {host}:{port}: {exc}"
        report.update(
            ok=False,
            category=category,
            message=message,
            owners=owners,
            error=str(exc),
            winerror=winerror,
            errno=err,
            local_protocol=socket_kind,
            local_host=host,
            local_port=int(port),
            operation=stage,
        )
        if category == "denied":
            report["security_products"] = _windows_security_products()
        return report
    finally:
        try:
            if sock is not None:
                sock.close()
        except OSError:
            pass


def _firewall_rule_specs(inp):
    """Return minimal Windows Defender Firewall allow rules for one input."""
    kind = inp[0]
    specs = []
    if kind == "udp":
        _host, port = Gateway._network_input_parts(inp)
        specs.append(("Inbound", "UDP", int(port), None))
    elif kind == "udp_pci":
        _host, remote_port = Gateway._network_input_parts(inp)
        bind_port = int(inp[3]) if len(inp) >= 4 else 0
        if bind_port:
            specs.append(("Inbound", "UDP", bind_port, None))
        specs.append(("Outbound", "UDP", None, int(remote_port)))
    return specs


def _ps_quote(value):
    return "'" + str(value).replace("'", "''") + "'"


def _add_windows_firewall_rules(inp):
    """Create port-scoped allow rules with UAC elevation after user approval."""
    if os.name != "nt":
        return False, "Automatic firewall rules are only supported on Windows."
    if inp[0] == "udp":
        # Route preflight uses the same scope as the LAN access panel.
        host, port = Gateway._network_input_parts(inp)
        if host == "127.0.0.1":
            return False, "A loopback-only route does not need a LAN firewall rule."
        return _add_windows_firewall_lan_gcs_rules([port])
    specs = _firewall_rule_specs(inp)
    if not specs:
        return False, "This input does not use an IP socket."
    return _add_windows_firewall_specs(specs)


def _add_windows_firewall_lan_gcs_rules(ports):
    """Allow inbound UDP on the Mission Planner route ports (one UAC prompt)."""
    if os.name != "nt":
        return False, "Automatic firewall rules are only supported on Windows."
    specs = [("Inbound", "UDP", int(p), None) for p in sorted({int(p) for p in ports if p})]
    if not specs:
        return False, "No Mission Planner route ports to allow."
    # Scope the rule to the same source networks the router accepts, so the
    # port is not reachable from the public internet even on a Public profile.
    remote = None
    if GCS_ALLOWED_NETWORKS is not None:
        remote = [str(n) for n in GCS_ALLOWED_NETWORKS if n.version == 4 and not n.is_loopback]
        if not remote:
            return False, "MAVLINK_GCS_ALLOWED_NETS permits no remote IPv4 networks."
    return _add_windows_firewall_specs(specs, remote_addresses=remote)


def _add_windows_firewall_specs(specs, remote_addresses=None):
    """Create port-scoped allow rules for ``specs`` with a single UAC prompt."""
    program = str(Path(sys.executable).resolve())
    commands = ["$ErrorActionPreference = 'Stop'"]
    for direction, protocol, local_port, remote_port in specs:
        port_text = local_port if local_port is not None else remote_port
        side = "Local" if local_port is not None else "Remote"
        name = f"MAVLink Router {direction} {protocol} {side}Port {port_text}"
        commands.append(
            f"Get-NetFirewallRule -DisplayName {_ps_quote(name)} -ErrorAction SilentlyContinue | "
            "Remove-NetFirewallRule -ErrorAction SilentlyContinue"
        )
        cmd = (
            f"New-NetFirewallRule -DisplayName {_ps_quote(name)} -Direction {direction} "
            f"-Action Allow -Enabled True -Profile Any -Program {_ps_quote(program)} "
            f"-Protocol {protocol}"
        )
        if local_port is not None:
            cmd += f" -LocalPort {int(local_port)}"
        if remote_addresses and direction == "Inbound":
            # Values come from ipaddress.ip_network(), never from free text.
            cmd += " -RemoteAddress " + ",".join(_ps_quote(a) for a in remote_addresses)
        if remote_port is not None:
            cmd += f" -RemotePort {int(remote_port)}"
        commands.append(cmd + " | Out-Null")
    payload = "; ".join(commands)
    encoded = base64.b64encode(payload.encode("utf-16le")).decode("ascii")
    launcher = (
        "$p = Start-Process -FilePath 'powershell.exe' -Verb RunAs -Wait -PassThru "
        f"-ArgumentList @('-NoProfile','-ExecutionPolicy','Bypass','-EncodedCommand','{encoded}'); "
        "exit $p.ExitCode"
    )
    result = _run_system_command(
        ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", launcher],
        timeout=120.0,
    )
    if result is None:
        return False, "Could not start the elevated Windows Firewall command."
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or "UAC was cancelled or the rule could not be created.").strip()
        return False, detail
    return True, "Windows Defender Firewall allow rule(s) were added."


# Mission Planner and other GCS applications normally use 255.  250 is the
# source system used by this gateway for parameter transactions.  Packets from
# either ID are control traffic, not vehicle telemetry, and must never become
# a learned vehicle peer or be forwarded to another GCS.
GCS_SOURCE_SYSIDS = frozenset((GCS_SYSID, 255))

# Route key of the ALL-UAVs Mission Planner route.  MAVLink broadcast SYSID 0
# never belongs to a vehicle, so it cannot collide with a per-UAV route.
ALL_UAVS_SYSID = 0
# The Mission Planner route port of SYSID n is 14549 + n (UAV 1 -> 14550,
# UAV 2 -> 14551); the ALL-UAVs route follows the same rule (14549).
MP_ROUTE_BASE_PORT = 14549

# Frames that carry protocol state.  The optional per-route downstream rate
# limit never drops these: losing one stalls a parameter, mission, FTP or log
# transfer, or makes Mission Planner report the link as lost.
RATE_LIMIT_EXEMPT_TYPES = frozenset((
    "HEARTBEAT", "COMMAND_ACK", "STATUSTEXT", "AUTOPILOT_VERSION",
    "PARAM_VALUE", "PARAM_EXT_VALUE", "PARAM_EXT_ACK",
    "MISSION_COUNT", "MISSION_ITEM", "MISSION_ITEM_INT", "MISSION_REQUEST",
    "MISSION_REQUEST_INT", "MISSION_ACK",
    "FILE_TRANSFER_PROTOCOL", "LOG_ENTRY", "LOG_DATA",
))


def _is_ip_literal(host):
    try:
        ipaddress.ip_address(str(host).strip())
        return True
    except ValueError:
        return False

# Commands exposed by the operator GUI and headless Gateway API.
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_MISSION_START = 300
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511

# MAVLink command/mission values are kept as integers so the headless
# Gateway remains usable with older pymavlink dialects too.
MAV_RESULT_NAMES = {
    0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED",
    3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED",
}
# MISSION_ACK.type uses MAV_MISSION_RESULT, not MAV_RESULT. Keep a distinct
# table so upload failures are reported accurately.
MAV_MISSION_RESULT_NAMES = {
    0: "ACCEPTED", 1: "ERROR", 2: "UNSUPPORTED_FRAME", 3: "UNSUPPORTED",
    4: "NO_SPACE", 5: "INVALID", 6: "INVALID_PARAM1", 7: "INVALID_PARAM2",
    8: "INVALID_PARAM3", 9: "INVALID_PARAM4", 10: "INVALID_PARAM5_X",
    11: "INVALID_PARAM6_Y", 12: "INVALID_PARAM7", 13: "INVALID_SEQUENCE",
    14: "DENIED", 15: "OPERATION_CANCELLED",
}
MAV_MISSION_ACCEPTED = 0
MAV_MISSION_TYPE_MISSION = 0

# ArduCopter custom mode labels. Unknown values continue to be shown as
# ``MODE n`` so newer firmware remains visible.
COPTER_MODE_NAMES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO",
    4: "GUIDED", 5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND",
    11: "DRIFT", 13: "SPORT", 14: "FLIP", 15: "AUTOTUNE",
    16: "POSHOLD", 17: "BRAKE", 18: "THROW", 19: "AVOID_ADSB",
    20: "GUIDED_NOGPS", 21: "SMART_RTL", 22: "FLOWHOLD",
    23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID", 26: "AUTOROTATE",
    27: "AUTO_RTL",
}

# ArduPilot 4.7+ renamed the vehicle system-id parameter from the legacy
# SYSID_THISMAV name to MAV_SYSID. Prefer the current name, but keep a
# fallback so the gateway can still verify older firmware and the bundled
# fake-UAV simulator without changing transport/routing behavior.
IDENTITY_PARAM_PRIMARY = "MAV_SYSID"
IDENTITY_PARAM_LEGACY = "SYSID_THISMAV"
IDENTITY_PARAM_NAMES = frozenset((IDENTITY_PARAM_PRIMARY, IDENTITY_PARAM_LEGACY))

# v1.6: peripherals that share the aircraft's SYSID (gimbal, camera, companion
# computer, ADS-B receiver, OSD ...) send their own HEARTBEAT.  Those must not
# overwrite the autopilot's flight mode / armed state, otherwise a gimbal
# heartbeat (custom_mode 0, base_mode 0) makes an armed GUIDED aircraft look
# like a disarmed STABILIZE one and every automation loop misbehaves.  MAVLink
# marks such components with MAV_AUTOPILOT_INVALID and/or a non-vehicle type.
MAV_AUTOPILOT_INVALID = 8
NON_VEHICLE_MAV_TYPES = frozenset((
    5,   # ANTENNA_TRACKER
    6,   # GCS
    18,  # ONBOARD_CONTROLLER (companion computer)
    26,  # GIMBAL
    27,  # ADSB
    30,  # CAMERA
    31,  # CHARGING_STATION
    32,  # FLARM
    33,  # SERVO
    34,  # ODID (remote ID)
    36,  # BATTERY
    37,  # PARACHUTE
    38,  # LOG
    39,  # OSD
    40,  # IMU
    41,  # GPS
    42,  # WINCH
    44,  # ILLUMINATOR
    48,  # GRIPPER
))

# MAV_LANDED_STATE: 0 UNDEFINED, 1 ON_GROUND, 2 IN_AIR, 3 TAKEOFF, 4 LANDING.
# (Before v1.6, 2 = IN_AIR was mapped to "ground".)
MAV_LANDED_STATE_ON_GROUND = 1
MAV_LANDED_STATE_AIRBORNE = frozenset((2, 3, 4))

# Mission commands whose PARAM5/PARAM6 carry a latitude/longitude.  Only these
# are scaled to 1e7 degrees for MISSION_ITEM_INT; for every other command x/y
# are plain PARAM5/PARAM6 values (e.g. DO_DIGICAM_CONTROL param5 = 1 "shoot"),
# matching ArduPilot's own MISSION_ITEM -> MISSION_ITEM_INT conversion.
MISSION_LOCATION_COMMANDS = frozenset((
    16,    # NAV_WAYPOINT
    17,    # NAV_LOITER_UNLIM
    18,    # NAV_LOITER_TURNS
    19,    # NAV_LOITER_TIME
    21,    # NAV_LAND
    22,    # NAV_TAKEOFF
    30,    # NAV_CONTINUE_AND_CHANGE_ALT
    31,    # NAV_LOITER_TO_ALT
    82,    # NAV_SPLINE_WAYPOINT
    84,    # NAV_VTOL_TAKEOFF
    85,    # NAV_VTOL_LAND
    92,    # NAV_GUIDED_ENABLE
    94,    # NAV_PAYLOAD_PLACE
    179,   # DO_SET_HOME
    188,   # DO_RETURN_PATH_START
    189,   # DO_LAND_START
    191,   # DO_GO_AROUND
    195,   # DO_SET_ROI_LOCATION
    201,   # DO_SET_ROI
    5100,  # NAV_RALLY_POINT
))
MAVLINK_MSG_ID_GLOBAL_POSITION_INT = 33

# v1.6: telemetry the gateway itself depends on (automation altitude checks,
# arming diagnostics, the FOLLOW leader feed, health columns).  ArduCopter's
# stream rates default to 0 on every port until a GCS asks for them, so with
# no Mission Planner connected to a UAV the router only ever saw heartbeats.
# A missing stream is requested once (a few retries at most); a stream that is
# already arriving - at whatever rate Mission Planner chose - is never touched.
# (message name, message id, requested interval in microseconds)
GATEWAY_REQUIRED_STREAMS = (
    ("GLOBAL_POSITION_INT", 33, 250000),   # 4 Hz
    ("GPS_RAW_INT", 24, 1000000),
    ("SYS_STATUS", 1, 1000000),
    ("EKF_STATUS_REPORT", 193, 1000000),
    ("EXTENDED_SYS_STATE", 245, 1000000),
)
GATEWAY_REQUIRED_STREAM_NAMES = frozenset(item[0] for item in GATEWAY_REQUIRED_STREAMS)


@dataclass(frozen=True)
class FanoutRoute:
    """One downstream Mission Planner endpoint.

    ``rate_hz`` is an optional *downstream* packet budget.  It only controls
    copies sent to the endpoint; it never causes another request on the radio
    link.  A value of zero defers to the gateway default (unlimited unless
    ``MAVLINK_FANOUT_MAX_HZ`` is set).  Routes can still be supplied as
    ``(host, port, enabled)``.
    """

    host: str
    port: int
    enabled: bool = True
    rate_hz: float = 0.0


@dataclass
class _RateBucket:
    tokens: float
    last: float


def _route_is_single(value):
    """Return whether *value* looks like one legacy route tuple/dict."""

    if isinstance(value, FanoutRoute) or isinstance(value, dict):
        return True
    return (
        isinstance(value, (tuple, list))
        and len(value) >= 2
        and isinstance(value[0], str)
    )


def _route_enabled(value):
    if isinstance(value, str):
        token = value.strip().lower()
        if token in {"false", "off", "no", "0", ""}:
            return False
        if token in {"true", "on", "yes", "1"}:
            return True
    elif value is None or value in (0, 1):
        return bool(value)
    raise ValueError(f"invalid route enabled setting {value!r}")


def _normalise_route(value):
    """Validate tuple, mapping and FanoutRoute endpoints the same way."""
    if isinstance(value, FanoutRoute):
        route = value
    elif isinstance(value, dict):
        route = FanoutRoute(
            value.get("host"), value.get("port"), value.get("enabled", True),
            value.get("rate_hz", value.get("rate", 0.0)),
        )
    elif isinstance(value, (tuple, list)) and len(value) >= 2:
        route = FanoutRoute(*value[:4])
    else:
        raise ValueError(f"invalid route {value!r}")
    host = str(route.host or "").strip()
    port = int(route.port)
    if (not host or not 1 <= port <= 65535 or isinstance(route.port, bool)
            or (isinstance(route.port, float) and port != route.port)):
        raise ValueError(f"invalid route endpoint {route.host!r}:{route.port}")
    rate = float(route.rate_hz or 0.0)
    if not math.isfinite(rate) or rate < 0.0:
        raise ValueError("route rate_hz must be finite and >= 0")
    return FanoutRoute(host, port, _route_enabled(route.enabled), rate)


def _normalise_routes(routes):
    """Normalize ``SYSID -> route`` mappings to ``SYSID -> [FanoutRoute]``.

    A list of route tuples enables optional fanout to more than one laptop.  A
    single tuple remains a valid value. Reject a malformed edit as a whole
    so it cannot silently remove a working listener or its sibling routes.
    """

    result = {}
    for key, value in (routes or {}).items():
        try:
            sid = int(key)
            if (not 0 <= sid <= 255 or isinstance(key, bool)
                    or (isinstance(key, float) and sid != key)):
                raise ValueError("SYSID must be an integer from 0 to 255")
            if sid in result:
                raise ValueError("duplicate SYSID")
            candidates = [value] if _route_is_single(value) else list(value)
            parsed = [_normalise_route(item) for item in candidates]
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"invalid routes for SYSID {key!r}: {exc}") from exc
        if parsed:
            result[sid] = parsed
    return result


@dataclass
class Vehicle:
    sysid: int
    compid: int = 1
    source: str = ""
    vehicle_type: str = "Unknown"
    mode: str = ""
    last_seen: float = 0.0
    lat: Optional[float] = None
    lon: Optional[float] = None
    alt: Optional[float] = None
    heading: Optional[float] = None
    params: Dict[str, float] = field(default_factory=dict)
    # ArduPilot requires PARAM_SET.param_type to match the stored AP_Param
    # type.  Keep the type reported by PARAM_VALUE alongside each value so
    # role writes can use INT16 for FOLL_SYSID, INT8 for FOLL_ENABLE, etc.
    param_types: Dict[str, int] = field(default_factory=dict)
    # Counters below describe frames accepted by the gateway after source
    # selection and duplicate suppression.  ``sequence_lost`` is an estimate
    # from MAVLink sequence-number gaps on the selected ingress stream; it is
    # not a modem/radio delivery acknowledgement.
    received: int = 0
    sequence_lost: int = 0
    sequence_out_of_order: int = 0
    forwarded: int = 0
    # Derived AP_Follow role and actual network peer endpoint. These fields
    # are appended to preserve positional compatibility with older callers.
    role: str = "Unknown"
    leader_sysid: Optional[int] = None
    source_addr: Optional[Tuple[str, int]] = None
    # Flight/health state used by the automatic action and diagnostic APIs.
    armed: bool = False
    armable: Optional[bool] = None
    prearm_reason: str = ""
    last_statustext: str = ""
    command_ack: Optional[int] = None
    command_ack_result: str = ""
    gps_fix_type: Optional[int] = None
    satellites_visible: Optional[int] = None
    ekf_ok: Optional[bool] = None
    battery_remaining: Optional[int] = None
    mission_current: Optional[int] = None
    mission_count: Optional[int] = None
    landed_state: Optional[int] = None
    sensor_health: Optional[int] = None
    takeoff_state: str = "unknown"
    # Monotonic receive timestamp for failover/timeout decisions. ``last_seen``
    # remains wall-clock time for UI/display compatibility.
    last_seen_mono: float = 0.0
    # Monotonic time of the last EXTENDED_SYS_STATE that reported a definite
    # landed state (v1.6).
    landed_state_mono: float = 0.0
    # v1.7 operator-console readouts (None until the aircraft reports them).
    battery_voltage: Optional[float] = None   # V, SYS_STATUS.voltage_battery
    battery_current: Optional[float] = None   # A, SYS_STATUS.current_battery
    gps_hdop: Optional[float] = None          # GPS_RAW_INT.eph / 100
    groundspeed: Optional[float] = None       # m/s from GLOBAL_POSITION_INT vx/vy


def _vehicle_age_s(vehicle, now_wall=None):
    """Use elapsed time even if the PC clock changes during a session."""
    received = getattr(vehicle, "last_seen_mono", 0.0)
    if received:
        return max(0.0, time.monotonic() - received)
    # Older snapshots may only have a wall-clock timestamp.
    return max(0.0, (time.time() if now_wall is None else now_wall) - vehicle.last_seen)


@dataclass
class RoleVerification:
    sysid: int
    role: str
    leader_sysid: int
    source: str
    expected: Dict[str, float]
    confirmed: Dict[str, float] = field(default_factory=dict)
    identity_ok: bool = False
    identity_value: Optional[float] = None
    # v1.6: all verification timers use the monotonic clock.  A wall-clock
    # step (Windows time sync, manual clock change) previously could abort a
    # transaction instantly or stall its retries until the clock caught up.
    started: float = field(default_factory=time.monotonic)
    step_started: float = field(default_factory=time.monotonic)
    last_set: float = 0.0
    last_read: float = 0.0
    attempts: int = 0
    mismatch_value: Optional[float] = None
    # Prefer ArduPilot 4.7+ MAV_SYSID. If it produces no PARAM_VALUE after a
    # few probes, verification automatically retries using pre-4.7
    # SYSID_THISMAV.
    identity_name: str = IDENTITY_PARAM_PRIMARY
    # FIX v1.11: count transport-level TX failures (e.g. "no learned UDP peer
    # for SYSID n") separately from value mismatches so the failure reason can
    # tell a dead command path apart from a rejected/never-applied value.
    send_errors: int = 0

    def sequence(self):
        # Identity first. For followers FOLL_ENABLE is deliberately last so a
        # vehicle cannot enter Follow mode until leader + formation offsets have
        # each been confirmed by readback.
        names = list(self.expected.keys())
        if "FOLL_ENABLE" in names:
            names.remove("FOLL_ENABLE")
            names.append("FOLL_ENABLE")
        return [self.identity_name] + names

    def current_name(self):
        for name in self.sequence():
            if name in IDENTITY_PARAM_NAMES:
                if not self.identity_ok:
                    return name
            elif name not in self.confirmed:
                return name
        return None


@dataclass
class MissionUpload:
    """State for one MAVLink mission upload in progress."""

    sysid: int
    source: str
    items: list[dict]
    started: float = field(default_factory=time.time)
    started_mono: float = field(default_factory=time.monotonic)
    last_activity: float = field(default_factory=time.monotonic)
    requested: int = 0
    sent: int = 0
    count_retries: int = 0
    ack: Optional[int] = None
    error: str = ""
    # ``load_mission(start=True)`` defers MISSION_START until the vehicle has
    # acknowledged the upload.  Starting before that ACK races ArduPilot's
    # mission protocol on slower links.
    start_requested: bool = False

    @property
    def count(self):
        return len(self.items)


class UdpPeerWriter:
    """File-like MAVLink writer that sends to one learned UDP peer."""

    def __init__(self, sock: socket.socket, peer, lock: threading.RLock):
        self.sock = sock
        self.peer = peer
        self.lock = lock

    def write(self, data):
        with self.lock:
            return self.sock.sendto(bytes(data), self.peer)


class UdpPeerCommandMux:
    """Create one MAVLink encoder per UDP peer so replies go to the exact sender.

    This avoids relying on mavutil's udpin 'last_address' behavior for outbound
    commands on Windows. The listening socket is used for both RX and TX, so the
    fake UAV (and a real UDP peer) sees replies from the same gateway port.

    FIX v1.11: all frames are now sent through the standard pymavlink
    ``param_set_send`` / ``param_request_read_send`` encoder path (exactly what
    the serial worker already used) instead of hand-rolled ``pack()`` calls with
    manual sequence arithmetic.  Sequence handling therefore matches every
    other MAVLink sender.  The per-peer lock is an RLock because
    ``param_set_send()`` re-enters it through ``UdpPeerWriter.write()`` in the
    same thread; a plain Lock would deadlock.
    """

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self._encoders = {}

    def _get(self, peer):
        item = self._encoders.get(peer)
        if item is not None:
            return item
        lock = threading.RLock()
        writer = UdpPeerWriter(self.sock, peer, lock)
        mav = mavlink_codec.MAVLink(writer, srcSystem=GCS_SYSID, srcComponent=1)
        item = (mav, lock)
        self._encoders[peer] = item
        return item

    def param_set(self, peer, target_sysid: int, name: str, value: float,
                  param_type: int = None):
        mav, lock = self._get(peer)
        # Encoder sequence state is peer-specific; protect it as one transaction.
        with lock:
            mav.param_set_send(
                int(target_sysid), 1, name.encode('ascii')[:16], float(value),
                int(param_type) if param_type is not None
                else mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )

    def param_read(self, peer, target_sysid: int, name: str):
        mav, lock = self._get(peer)
        with lock:
            mav.param_request_read_send(
                int(target_sysid), 1, name.encode('ascii')[:16], -1,
            )

    def command_long(self, peer, target_sysid: int, command: int,
                     confirmation: int = 0, params=None):
        values = list(params or ())[:7]
        values.extend([0.0] * (7 - len(values)))
        mav, lock = self._get(peer)
        with lock:
            mav.command_long_send(
                int(target_sysid), 1, int(command), int(confirmation),
                *(float(value) for value in values),
            )

    def mission_count(self, peer, target_sysid: int, count: int):
        mav, lock = self._get(peer)
        with lock:
            mav.mission_count_send(
                int(target_sysid), 1, int(count),
                getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
            )

    def mission_request_list(self, peer, target_sysid: int):
        """Request only the mission inventory/count from one vehicle."""
        mav, lock = self._get(peer)
        with lock:
            mav.mission_request_list_send(
                int(target_sysid), 1,
                getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
            )

    def mission_item(self, peer, target_sysid: int, item: dict):
        mav, lock = self._get(peer)
        with lock:
            mav.mission_item_int_send(
                int(target_sysid), 1, int(item["seq"]), int(item["frame"]),
                int(item["command"]), int(item.get("current", 0)),
                int(item.get("autocontinue", 1)),
                float(item.get("param1", 0.0)), float(item.get("param2", 0.0)),
                float(item.get("param3", 0.0)), float(item.get("param4", 0.0)),
                int(item.get("x", 0)), int(item.get("y", 0)),
                float(item.get("z", 0.0)),
                getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
            )

    def heartbeat(self, peer):
        """Send a GCS heartbeat to a fixed UDP peer.

        UDP client style endpoints (Mission Planner calls this UDPCl) often
        learn the return address from the first datagram.  A valid heartbeat
        opens that path without injecting malformed probe bytes.
        """
        mav, lock = self._get(peer)
        with lock:
            mav.heartbeat_send(
                getattr(mavutil.mavlink, "MAV_TYPE_GCS", 6),
                getattr(mavutil.mavlink, "MAV_AUTOPILOT_INVALID", 8),
                0, 0,
                getattr(mavutil.mavlink, "MAV_STATE_ACTIVE", 4),
            )




class Gateway(QtCore.QObject):
    event = QtCore.Signal(dict)

    def __init__(self):
        super().__init__()
        # Lifecycle operations can be triggered by the GUI and by a headless
        # supervisor at the same time.  Keep startup/teardown serialized so a
        # failed bind cannot leave a half-started gateway behind.
        self._lifecycle_lock = threading.RLock()
        self._running = False
        self.stop_evt = threading.Event()
        self.threads = []
        self._stopping_gcs_threads = []
        # ``start()`` waits for each network worker to bind before returning.
        # Without this handshake a caller can send the first MAVLink frame in
        # the small window between thread creation and socket.bind(), which
        # makes startup look like a random packet loss.
        self._startup_events = {}
        self._startup_errors = {}
        self.vehicles: Dict[int, Vehicle] = {}
        # Routes are normalized to SYSID -> list[FanoutRoute].  The GUI still
        # supplies the original three-item tuple, while headless deployments
        # can provide multiple endpoints and/or a per-endpoint rate budget.
        self.routes: Dict[int, list[FanoutRoute]] = {}
        self._route_lock = threading.RLock()
        self.inputs = []
        # Router-owned bidirectional sockets used by Mission Planner UDPCl
        # routes. Each route binds one stable local port and learns the GCS's
        # ephemeral source port from an authenticated/expected peer address.
        self.output_socks = {}
        self._output_lock = threading.Lock()
        # Zero means unlimited downstream forwarding.  Set a positive value
        # (or use the MAVLINK_FANOUT_MAX_HZ environment variable) when a GCS
        # should receive a bounded packet stream.  This is deliberately a
        # downstream control: it never sends a second packet over the radio.
        self.default_fanout_rate_hz = _env_float("MAVLINK_FANOUT_MAX_HZ", 0.0, 0.0)
        self._rate_buckets: Dict[Tuple[int, str, int], _RateBucket] = {}
        self._frame_lock = threading.Lock()
        self._frame_cache = OrderedDict()
        self._frame_cache_limit = 65536  # Two fingerprints per frame at most.
        self.duplicate_window_s = 1.5
        # Keep the first live ingress for a vehicle stable.  A Cube can be
        # visible on both Starlink and RFD900; changing the command path on
        # every packet would make role writes follow whichever link happened
        # to arrive last.  Fail over only after the selected ingress is quiet.
        # v1.8: 5 s by default (was 15 s).  Starlink satellite handovers stay
        # well below it, while a real outage no longer hides a vehicle that
        # the backup radio is still delivering for 15 s.
        self.source_hold_s = _env_float("MAVLINK_SOURCE_HOLD_S", 5.0, 1.0)
        self.forward_stats = {
            "forwarded": 0,
            "follow_forwarded": 0,
            "follow_dropped": 0,
            "follow_coalesced": 0,
            "rate_limited": 0,
            "duplicate_dropped": 0,
            "source_dropped": 0,
            "loop_dropped": 0,
            "gcs_dropped": 0,
            "gcs_backlog_dropped": 0,
            "gcs_send_errors": 0,
        }
        # Frames sent per Mission Planner route key (one count per client).
        self.route_forwarded: Dict[Tuple[int, str, int], int] = {}
        event_hz = _env_float("MAVLINK_VEHICLE_EVENT_HZ", 5.0, 0.0)
        self.vehicle_event_interval_s = 0.0 if event_hz <= 0.0 else 1.0 / event_hz
        self._vehicle_event_last = {}
        # Headless integrations may react to {"kind": "vehicle"} events; the
        # GUI polls snapshots instead and switches them off (v1.7).
        self.emit_vehicle_events = True
        self.route_retry_s = _env_float("MAVLINK_ROUTE_RETRY_S", 2.0, 0.1)
        self.route_error_log_s = _env_float("MAVLINK_ROUTE_ERROR_LOG_S", 5.0, 0.5)
        self._route_retry_after = {}
        self._route_error_last_log = {}
        # MAVLink has no end-to-end delivery acknowledgement for telemetry.
        # These counters therefore report what this gateway received and what
        # sequence-number gaps it observed on each ingress stream.  They must
        # not be presented as a modem's true RF packet-loss measurement.
        self.receive_stats = {
            "received": 0,
            "sequence_lost": 0,
            "sequence_out_of_order": 0,
            "udp_receive_errors": 0,
        }
        # Sequence numbers are scoped to a source stream.  Keeping ingress in
        # the key is important when a vehicle is visible through both
        # Starlink/UDP and RFD900/serial: each MAVLink channel has its own
        # sequence counter and joining them would manufacture false gaps.
        self._sequence_state: Dict[Tuple[int, int, object], Dict[str, int]] = {}
        self._metrics_lock = threading.Lock()
        # A network input has one human-readable label (for example
        # ``UDP:0.0.0.0:14600``), but a UDP listener can receive datagrams
        # from several source endpoints.  Keep the endpoint that currently
        # owns each SYSID separately from ``Vehicle.source`` so two peers on
        # one listener cannot both be treated as the active ingress.
        self._source_identities = {}
        self.command_queues: Dict[str, queue.Queue] = {}
        self._gcs_enqueue_lock = threading.Lock()
        # One bidirectional UDP socket per (SYSID, Mission Planner UDPCl endpoint).
        # For UDPCl clients the router owns the configured port (14550, 14551, ...)
        # and learns Mission Planner's ephemeral source port from its first packet.
        # This avoids the invalid client-to-client topology where both sides send
        # toward 14550/14551 but neither side actually owns those ports.
        self._gcs_threads = {}
        # v1.8: route_key -> {(ip, port): last heard (monotonic)}.  Every
        # Mission Planner that registered on a route port receives its
        # telemetry, so this PC and another laptop can watch one UAV together.
        self._gcs_peers = {}
        self._gcs_probes = {}
        self._gcs_rejected_peers = set()
        self._gcs_rejected_targets = set()
        self._gcs_drop_last_log = {}
        try:
            self.gcs_max_clients = min(16, max(1, int(
                os.environ.get("MAVLINK_GCS_MAX_CLIENTS", "4")
            )))
        except ValueError:
            self.gcs_max_clients = 4
        # A dead or stalled input must not collect Mission Planner frames
        # without limit; beyond this backlog GCS frames are dropped (MP retries).
        try:
            self.gcs_backlog_limit = max(64, int(
                os.environ.get("MAVLINK_GCS_BACKLOG", "2048")
            ))
        except ValueError:
            self.gcs_backlog_limit = 2048
        # UDPPCI link supervision (Starlink): silence longer than this is
        # logged as LINK LOST, the next datagram as RESTORED with the outage
        # time.  A hostname peer is re-resolved while the link is down.
        self.link_timeout_s = _env_float("MAVLINK_LINK_TIMEOUT_S", 3.0, 1.0)
        self.udppci_resolve_s = _env_float("MAVLINK_UDPPCI_RESOLVE_S", 30.0, 5.0)
        self._link_status = {}  # input label -> dict (see link_status())
        self.gcs_peer_hold_s = _env_float("MAVLINK_GCS_PEER_HOLD_S", 3.0, 0.5)
        self.gcs_peer_timeout_s = _env_float("MAVLINK_GCS_PEER_TIMEOUT_S", 15.0, self.gcs_peer_hold_s)
        self._vehicle_lock = threading.Lock()
        self._role_lock = threading.Lock()
        self.role_checks: Dict[int, RoleVerification] = {}
        self._role_overrides: Dict[int, Tuple[str, int]] = {}
        self._role_probe_requested = set()
        # Roles supplied before discovery are applied as soon as a heartbeat
        # identifies the vehicle.  This makes role configuration a startup
        # setting instead of a race with telemetry arrival.
        self.startup_roles = {}
        self._startup_roles_applied = set()
        self._startup_roles_loaded = False
        # Mission transfer and automation state are deliberately kept in the
        # gateway, so UDPPCI/serial workers share the same public API.
        self._mission_lock = threading.RLock()
        self.mission_uploads: Dict[int, MissionUpload] = {}
        self.swarm_plan = None
        self._automation_lock = threading.RLock()
        self._automation_threads = []
        self._automation_stop = threading.Event()
        self._automation_context = threading.local()
        self._session_generation = 0
        self.mission_upload_retry_s = _env_float("MAVLINK_MISSION_RETRY_S", 2.0, 0.5)
        self.mission_upload_timeout_s = _env_float("MAVLINK_MISSION_TIMEOUT_S", 30.0, 5.0)
        try:
            self.mission_upload_max_retries = max(1, int(
                os.environ.get("MAVLINK_MISSION_MAX_RETRIES", "5")
            ))
        except ValueError:
            self.mission_upload_max_retries = 5
        # When vehicles arrive over separate links, ArduPilot's FOLLOW mode
        # needs the leader position on the follower's own MAVLink channel.
        # Shared Starlink hubs already fan out telemetry; the forwarding path
        # below detects that case and avoids sending a duplicate copy.
        self.follow_telemetry_forwarding = True
        # Same-endpoint relays are not assumed to provide vehicle-to-vehicle
        # fanout by default. AP_Follow requires the leader position to reach
        # the follower, and a simple Starlink/UDP multiplexer may only forward
        # toward this router. Set MAVLINK_FOLLOW_ASSUME_HUB_FANOUT=1 only when
        # the upstream hub is known to relay vehicle traffic itself.
        self.follow_assume_hub_fanout = os.environ.get(
            "MAVLINK_FOLLOW_ASSUME_HUB_FANOUT", "0"
        ).strip().lower() not in {"0", "false", "no", "off"}
        # FOLLOW position traffic is coalesced per upstream follower link: a
        # slow link keeps only the newest leader frame instead of replaying a
        # backlog of stale positions after FOLL_TIMEOUT.
        self._follow_pending_raw = {}  # (input_label, leader_sysid) -> (target_sid, raw)
        # ArduPilot reserves mission item 0 for HOME, so a vehicle reporting a
        # count of 0 or 1 holds no flying mission.  A flying mission needs at
        # least HOME plus one real item.
        self.mission_min_flight_items = 2
        self._follow_flow = {}            # (leader, follower) -> last forward (monotonic)
        self._follow_skip_logged = set()
        # Automatic FOLLOW workflows force leader-position forwarding even
        # when leader and follower share one UDP ingress endpoint.  A shared
        # endpoint can be a simple multiplexer rather than a fanout hub, so
        # assuming it already relays vehicle-to-vehicle telemetry can leave an
        # ArduCopter in FOLLOW mode with no target to follow.
        self._follow_force_forward = set()  # {(leader_sysid, follower_sysid), ...}
        self._follow_flow_lock = threading.Lock()
        # v1.6: leader GLOBAL_POSITION_INT rate requested when an automatic
        # FOLLOW workflow starts (0 = do not touch the vehicle's stream rates).
        self.follow_leader_rate_hz = min(50.0, _env_float("MAVLINK_FOLLOW_LEADER_HZ", 10.0, 0.0))
        self._follow_rate_requested = {}  # leader SYSID -> monotonic time of request
        self._follow_feed_dt = {}  # (leader, follower) -> smoothed frame interval (s)
        # v1.6: request the telemetry the gateway needs when a UAV is not
        # streaming it (MAVLINK_AUTO_STREAMS=0 disables).
        self.auto_stream_requests = os.environ.get(
            "MAVLINK_AUTO_STREAMS", "1"
        ).strip().lower() not in {"0", "false", "no", "off"}
        self._msg_seen = {}              # (sysid, message name) -> monotonic time
        self._vehicle_first_seen = {}    # sysid -> monotonic time of discovery
        self._stream_requests = {}       # (sysid, message name) -> (attempts, monotonic)
        self._stream_service_last = {}   # input label -> monotonic time
        follow_dist_max = _env_float("MAVLINK_FOLLOW_DIST_MAX", 100.0)
        self.follow_dist_cap = min(1000.0, _env_float("MAVLINK_FOLLOW_DIST_CAP", 1000.0, 100.0))
        self.follow_profile = {
            "FOLL_OFS_TYPE": 1.0,      # offset follows the leader heading
            "FOLL_ALT_TYPE": 1.0,      # relative-to-home altitude
            "FOLL_DIST_MAX": follow_dist_max,   # AP_Follow treats a farther target as lost
            "FOLL_YAW_BEHAVE": 2.0,   # same heading as the leader
            "FOLL_TIMEOUT": 3.0,      # hold if target updates stop
        }

    def set_routes(self, routes):
        """Apply a validated route table. Failed edits leave active routes intact."""
        normalized = _normalise_routes(routes)
        # Validate before mutating the active table. This catches duplicate or
        # busy 14550/14551-style ports even when routes are added after UAV
        # discovery while the gateway is already running.
        self._validate_gcs_routes(normalized, skip_owned=True)
        stale_threads = []
        with self._lifecycle_lock, self._route_lock:
            previous = self.routes
            self.routes = normalized
            active = {
                (sid, route.host, route.port): route
                for sid, values in normalized.items()
                for route in values if route.enabled
            }
            # A changed rate starts a fresh budget, even on the same port.
            self._rate_buckets = {
                key: bucket for key, bucket in self._rate_buckets.items()
                if key in active and active[key] in previous.get(key[0], ())
            }
            # Close stale bidirectional GCS sockets when a route is changed.
            with self._output_lock:
                for key in list(self.output_socks):
                    if key not in active:
                        try:
                            self.output_socks[key].close()
                        except OSError:
                            pass
                        self.output_socks.pop(key, None)
                        thread = self._gcs_threads.pop(key, None)
                        if thread is not None:
                            stale_threads.append(thread)
                        self._gcs_peers.pop(key, None)
                        self._gcs_probes.pop(key, None)
                # Failed binds have no socket. Forget their backoff too.
                for cache in (self._route_retry_after, self._route_error_last_log):
                    for key in cache.keys() - active.keys():
                        del cache[key]
                self._gcs_rejected_peers = {
                    item for item in self._gcs_rejected_peers if item[0] in active
                }
                self._gcs_rejected_targets = {
                    item for item in self._gcs_rejected_targets if item[0] in active
                }
                self._gcs_drop_last_log = {
                    key: stamp for key, stamp in self._gcs_drop_last_log.items() if key[0] in active
                }
            self._stopping_gcs_threads = [
                t for t in self._stopping_gcs_threads if t.is_alive()
            ] + stale_threads
        self._join_workers(stale_threads, 0.35)

    def set_fanout_rate_hz(self, rate_hz: float):
        """Set the default downstream rate for routes without a rate item.

        A value of zero disables throttling.  Route-specific fourth tuple items
        or ``FanoutRoute.rate_hz`` values override this default.
        """

        rate_hz = float(rate_hz)
        if not math.isfinite(rate_hz) or rate_hz < 0.0:
            raise ValueError("fanout rate must be finite and >= 0")
        with self._route_lock:
            if self.default_fanout_rate_hz != rate_hz:
                self.default_fanout_rate_hz = rate_hz
                self._rate_buckets.clear()

    @staticmethod
    def _normalise_role_config(config):
        """Accept a mapping, JSON file/string, or ``1=leader;2=follower:1``."""
        if config is None:
            return {}
        value = config
        if isinstance(config, (str, os.PathLike)):
            text = str(config).strip()
            try:
                candidate = Path(text)
                is_file = candidate.exists() and candidate.is_file()
            except OSError:
                candidate, is_file = None, False
            if is_file:
                try:
                    value = json.loads(candidate.read_text(encoding="utf-8"))
                except (OSError, ValueError) as exc:
                    raise ValueError(f"invalid UAV role file: {candidate}: {exc}") from exc
            else:
                try:
                    value = json.loads(text)
                except ValueError:
                    value = {}
                    for part in text.replace(",", ";").split(";"):
                        if not part.strip() or "=" not in part:
                            continue
                        sid_text, role_text = part.split("=", 1)
                        try:
                            sid = int(sid_text.strip())
                        except ValueError:
                            continue
                        bits = [item.strip() for item in role_text.split(":")]
                        entry = {"role": bits[0].lower()}
                        if len(bits) > 1:
                            try:
                                entry["leader_sysid"] = int(bits[1])
                            except ValueError:
                                pass
                        value[sid] = entry
        if not isinstance(value, dict):
            raise ValueError("UAV roles must be a mapping")

        def number(entry, name):
            try:
                result = float(entry.get(name, 0.0))
            except (TypeError, ValueError, OverflowError):
                return 0.0
            if not math.isfinite(result):
                raise ValueError(f"invalid non-finite role setting {name}")
            return result

        result = {}
        for sid_text, entry in value.items():
            try:
                sid = int(sid_text)
            except (TypeError, ValueError):
                continue
            if isinstance(entry, str):
                entry = {"role": entry}
            if not isinstance(entry, dict):
                continue
            role = str(entry.get("role", entry.get("mode", "standalone"))).strip().lower()
            if role not in {"leader", "follower", "standalone"}:
                continue
            try:
                leader = int(entry.get("leader_sysid", entry.get("leader", 0)) or 0)
            except OverflowError as exc:
                raise ValueError(f"invalid leader SYSID for {sid}") from exc
            except (TypeError, ValueError):
                leader = 0
            result[sid] = {
                "role": role, "leader_sysid": leader,
                "ofs_x": number(entry, "ofs_x"), "ofs_y": number(entry, "ofs_y"),
                "ofs_z": number(entry, "ofs_z"),
            }
        return result

    def load_uav_roles(self, config=None):
        """Load startup roles and apply each role once its UAV is detected.

        ``config`` may be a dict, a JSON object/string, a JSON filename, or a
        compact ``SYSID=role[:leader];...`` string.  The environment variable
        ``MAVLINK_UAV_ROLES`` is read automatically by :meth:`start`.
        """
        parsed = self._normalise_role_config(config)
        self.startup_roles = parsed
        self._startup_roles_applied.clear()
        self._startup_roles_loaded = True
        for sid in list(self.detected_uavs()):
            self._apply_startup_role_if_ready(int(sid))
        return dict(parsed)

    def _load_startup_roles_from_env(self):
        if self._startup_roles_loaded:
            return
        spec = os.environ.get("MAVLINK_UAV_ROLES", "").strip()
        if spec:
            try:
                self.load_uav_roles(spec)
            except ValueError as exc:
                self.event.emit({"kind": "log", "text": f"Startup UAV roles ignored: {exc}"})
        else:
            self._startup_roles_loaded = True

    def _apply_startup_role_if_ready(self, sid):
        cfg = self.startup_roles.get(int(sid))
        if not cfg or int(sid) in self._startup_roles_applied:
            return False
        with self._vehicle_lock:
            ready = int(sid) in self.vehicles and self.vehicles[int(sid)].source in self.command_queues
        if not ready:
            return False
        ok = self.apply_role(
            int(sid), cfg["role"], cfg.get("leader_sysid", 0),
            cfg.get("ofs_x", 0.0), cfg.get("ofs_y", 0.0), cfg.get("ofs_z", 0.0),
        )
        if ok:
            self._startup_roles_applied.add(int(sid))
        self.event.emit({"kind": "startup_role", "sysid": int(sid), "role": cfg["role"], "accepted": bool(ok)})
        return bool(ok)

    def add_udppci(self, host, port, bind_port=0):
        """Add a fixed-peer UDP client input (Mission Planner-style UDPCl).

        ``host`` and ``port`` are the remote UAV/relay endpoint.  By default
        the gateway binds an ephemeral local UDP port.  ``bind_port`` may be
        supplied for simulations/relays that must return traffic to a known
        local port (for example the Starlink simulator used by the launcher).
        """
        host = str(host).strip()
        if not host:
            raise ValueError("UDPPCI remote host is required")
        port = int(port)
        if not 1 <= port <= 65535:
            raise ValueError("UDPPCI remote port must be 1..65535")
        bind_port = int(bind_port or 0)
        if not 0 <= bind_port <= 65535:
            raise ValueError("UDPPCI local bind port must be 0..65535")
        self.inputs.append(("udp_pci", host, port, bind_port))


    def add_serial(self, device, baud):
        self.inputs.append(("serial", device, int(baud)))

    @staticmethod
    def _network_input_parts(inp):
        """Return ``(host, port)`` for new and legacy network input tuples."""
        if len(inp) >= 3:
            return str(inp[1]), int(inp[2])
        return "0.0.0.0", int(inp[1])

    @staticmethod
    def label_for_input(inp):
        if inp[0] in {"udp", "udp_pci"}:
            host, port = Gateway._network_input_parts(inp)
            prefix = "UDPPCI" if inp[0] == "udp_pci" else inp[0].upper()
            return f"{prefix}:{host}:{port}"
        return f"{inp[1]}@{inp[2]}"

    @staticmethod
    def _endpoints_overlap(host_a, port_a, host_b, port_b):
        if int(port_a) != int(port_b):
            return False
        a, b = str(host_a), str(host_b)
        return a == b or a == "0.0.0.0" or b == "0.0.0.0"

    def _validate_gcs_routes(self, routes=None, skip_owned=False):
        """Fail early on duplicate/busy Mission Planner route ports."""
        claims = {}
        for inp in self.inputs:
            local = _network_input_local_endpoint(inp)
            if local is None:
                continue
            protocol, host, port = local
            if protocol == "udp" and int(port) > 0:
                claims.setdefault(int(port), []).append((f"input {self.label_for_input(inp)}", host))

        if routes is None:
            with self._route_lock:
                route_map = {sid: list(values) for sid, values in self.routes.items()}
        else:
            route_map = routes
        route_items = [
            (int(sid), route)
            for sid, values in route_map.items()
            for route in values if route.enabled
        ]

        with self._output_lock:
            owned = set(self.output_socks) if skip_owned else set()

        # All route listeners bind either loopback or the wildcard address.
        # Only owners of the same port can conflict with a new listener.
        owned_ports = {key[2] for key in owned}
        for sid, route in route_items:
            bind_host = self._gcs_bind_host(route.host)
            port = int(route.port)
            key = (int(sid), str(route.host), port)
            label = f"Mission Planner {self.route_label(sid)} route {route.host}:{port}"
            for old_label, old_host in claims.get(port, ()):
                if self._endpoints_overlap(bind_host, port, old_host, port):
                    raise RuntimeError(
                        f"local UDP port conflict: {label} overlaps {old_label} "
                        f"on port {port}"
                    )
            if key not in owned and self._gcs_allowed_hosts(route.host, port) == set():
                raise RuntimeError(
                    f"cannot resolve Mission Planner peer {route.host}:{port}"
                )

            # Do not probe a socket we already own. If a changed route reuses
            # a port held by a stale route, that socket will be closed by
            # set_routes() immediately after this validation.
            if port not in owned_ports:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                    _prepare_listener_socket(probe)
                    probe.bind((bind_host, port))
            claims.setdefault(port, []).append((label, bind_host))

    @staticmethod
    def _join_workers(threads, timeout):
        """Give a group one shutdown budget and retain any workers still alive."""
        current = threading.current_thread()
        deadline = time.monotonic() + timeout
        for thread in threads:
            if thread is not current and thread.is_alive():
                thread.join(timeout=max(0.0, deadline - time.monotonic()))
        return [thread for thread in threads if thread.is_alive()]

    def _close_gcs_listeners(self):
        """Detach listeners while holding the lifecycle lock, then wait without the socket lock."""
        with self._output_lock:
            workers = self._stopping_gcs_threads + list(self._gcs_threads.values())
            for sock in self.output_socks.values():
                try:
                    sock.close()
                except OSError:
                    pass
            self.output_socks.clear()
            self._gcs_threads.clear()
            self._gcs_peers.clear()
            self._gcs_probes.clear()
            self._gcs_rejected_peers.clear()
            self._gcs_rejected_targets.clear()
            self._gcs_drop_last_log.clear()
            self._route_retry_after.clear()
            self._route_error_last_log.clear()
        self._stopping_gcs_threads = self._join_workers(workers, 0.35)

    def start(self):
        with self._lifecycle_lock:
            if self._running:
                raise RuntimeError("gateway is already running")
            if any(thread.is_alive() for thread in self.threads):
                raise RuntimeError("previous gateway input is still stopping")
            # A validation failure must not inherit a previous device error.
            self._startup_events = {}
            self._startup_errors = {}
            # A previous abnormal shutdown may have left a lazy listener open.
            # Never clear the stop event while any old worker can still use it.
            self._close_gcs_listeners()
            if self._stopping_gcs_threads:
                raise RuntimeError("previous gateway listener is still stopping")
            with self._automation_lock:
                self._automation_threads = [
                    t for t in self._automation_threads if t.is_alive()
                ]
                if self._automation_threads:
                    raise RuntimeError(
                        "previous automation is still stopping; start again after it exits"
                    )
                # A new Event object is critical: an automation from an older
                # session keeps its captured, already-set event forever.
                self._automation_stop = threading.Event()
                self._session_generation += 1

            self._load_startup_roles_from_env()
            inputs = [(inp, self.label_for_input(inp)) for inp in self.inputs]
            counts = Counter(label for _, label in inputs)
            duplicate_labels = sorted(label for label, count in counts.items() if count > 1)
            if duplicate_labels:
                raise RuntimeError(
                    "duplicate gateway inputs: " + ", ".join(duplicate_labels)
                )
            self._validate_gcs_routes()

            # Reset all session-derived state. Configuration (inputs, routes,
            # startup roles and FOLLOW profile) deliberately survives restart.
            self.command_queues = {}
            self._frame_cache.clear()
            self._sequence_state.clear()
            self._vehicle_event_last.clear()
            self._source_identities.clear()
            self._rate_buckets.clear()
            with self._vehicle_lock:
                self.vehicles.clear()
            with self._role_lock:
                self.role_checks.clear()
                self._role_overrides.clear()
                self._role_probe_requested.clear()
            with self._mission_lock:
                self.mission_uploads.clear()
            with self._follow_flow_lock:
                self._follow_flow.clear()
                self._follow_force_forward.clear()
                self._follow_pending_raw.clear()
                self._follow_rate_requested.clear()
                self._follow_feed_dt.clear()
            self._follow_skip_logged.clear()
            self._msg_seen.clear()
            self._vehicle_first_seen.clear()
            self._stream_requests.clear()
            self._stream_service_last.clear()
            self._startup_roles_applied.clear()
            self.swarm_plan = None
            for key in self.forward_stats:
                self.forward_stats[key] = 0
            for key in self.receive_stats:
                self.receive_stats[key] = 0
            with self._metrics_lock:
                self.route_forwarded.clear()
                self._link_status.clear()

            self.stop_evt.clear()
            self.threads = []
            pending = []
            try:
                for inp, label in inputs:
                    self.command_queues[label] = queue.Queue()
                    ready = threading.Event()
                    self._startup_events[label] = ready
                    t = threading.Thread(
                        target=self._worker, args=(inp,),
                        name=f"mavlink-input-{label}", daemon=True,
                    )
                    t.start()
                    self.threads.append(t)
                    pending.append((label, ready))

                # A worker signals after its socket/device is open. Keep the
                # wait bounded so a missing serial device or invalid bind cannot
                # hang a headless launcher forever.
                deadline = time.monotonic() + 2.0
                for label, ready in pending:
                    if not ready.wait(timeout=max(0.0, deadline - time.monotonic())):
                        raise RuntimeError(f"gateway input did not become ready: {label}")
                    error = self._startup_errors.get(label)
                    if error:
                        raise RuntimeError(f"gateway input failed to start: {label}: {error}")
                self._running = True
                for sid in list(self.startup_roles):
                    self._apply_startup_role_if_ready(int(sid))
            except BaseException:
                # Another input may already be serving traffic. Roll back all
                # resources and keep references to any delayed device opens.
                self.stop()
                raise

    def _signal_input_ready(self, label, error=None):
        """Release :meth:`start` after a worker opened or failed its input."""
        if error is not None:
            self._startup_errors[label] = str(error) or type(error).__name__
        ready = self._startup_events.get(label)
        if ready is not None:
            ready.set()

    def stop(self):
        with self._lifecycle_lock:
            self.stop_evt.set()
            self._automation_stop.set()
            self._running = False
            with self._follow_flow_lock:
                self._follow_pending_raw.clear()
            self._close_gcs_listeners()
            with self._automation_lock:
                automation_threads = list(self._automation_threads)
            self._join_workers(automation_threads, 2.5)
            with self._automation_lock:
                self._automation_threads = [
                    t for t in self._automation_threads if t.is_alive()
                ]
            self.threads = self._join_workers(self.threads, 1.5)

    def queue_param_set(self, sysid: int, name: str, value: float):
        if not self._automation_command_allowed():
            return False
        with self._vehicle_lock:
            vehicle = self.vehicles.get(sysid)
            source = vehicle.source if vehicle else None
        if not source or source not in self.command_queues:
            self.event.emit({"kind": "log", "text": f"SYSID {sysid}: no active input for {name}"})
            return False
        self.command_queues[source].put(("param_set", sysid, name, float(value)))
        return True

    def queue_param_read(self, sysid: int, name: str):
        if not self._automation_command_allowed():
            return False
        with self._vehicle_lock:
            vehicle = self.vehicles.get(sysid)
            source = vehicle.source if vehicle else None
        if not source or source not in self.command_queues:
            return False
        self.command_queues[source].put(("param_read", sysid, name))
        return True

    def queue_gcs_packet(self, sysid: int, raw: bytes):
        """Send one raw MAVLink datagram from a GCS back to a vehicle.

        The Mission Planner route socket is tied to one SYSID, so the route
        itself determines the target vehicle even for broadcast-style GCS
        messages whose MAVLink payload has target_system=0.
        """
        return self._queue_gcs_to_vehicle(sysid, raw) == "queued"

    def _queue_gcs_to_vehicle(self, sysid: int, raw: bytes):
        with self._vehicle_lock:
            vehicle = self.vehicles.get(int(sysid))
            source = vehicle.source if vehicle else None
        return self._queue_gcs_raw(source, int(sysid), raw)

    def queue_gcs_broadcast(self, raw: bytes):
        """Send one untargeted GCS frame once on every vehicle input.

        Used by the ALL-UAVs route for HEARTBEAT and other frames without a
        target_system.  Two UAVs behind one Starlink/UDPPCI input receive a
        single copy (the relay fans it out), not one copy per vehicle.
        """
        sources = {}
        with self._vehicle_lock:
            for sid, vehicle in sorted(self.vehicles.items()):
                if vehicle.source and vehicle.source not in sources:
                    sources[vehicle.source] = int(sid)
        results = [self._queue_gcs_raw(source, sid, raw) for source, sid in sources.items()]
        if "queued" in results:
            return "queued"
        return results[0] if results else "no_input"

    def _queue_gcs_raw(self, source, sysid: int, raw: bytes):
        """Queue a GCS frame on one input: ``queued``, ``no_input`` or ``backlog_full``."""
        q = self.command_queues.get(source) if source else None
        if q is None:
            return "no_input"
        # An input worker drains its queue continuously, even while the radio
        # link is down; a long backlog means the worker stopped.  Replaying a
        # stale command burst later is worse than dropping it now.
        # Multiple route threads may feed one input. Serialize admission
        # without blocking the input worker or other internal queue users.
        with self._gcs_enqueue_lock:
            if self.stop_evt.is_set():
                return "no_input"
            if q.qsize() >= self.gcs_backlog_limit:
                self.forward_stats["gcs_backlog_dropped"] += 1
                return "backlog_full"
            q.put_nowait(("raw", int(sysid), bytes(raw)))
        return "queued"

    @staticmethod
    def _copy_vehicle(v: Vehicle, *, include_params=True) -> Vehicle:
        return Vehicle(
            sysid=v.sysid, compid=v.compid, source=v.source,
            vehicle_type=v.vehicle_type, mode=v.mode,
            last_seen=v.last_seen, lat=v.lat, lon=v.lon, alt=v.alt,
            heading=v.heading, params=dict(v.params) if include_params else {},
            param_types=dict(v.param_types) if include_params else {}, received=v.received,
            sequence_lost=v.sequence_lost,
            sequence_out_of_order=v.sequence_out_of_order,
            forwarded=v.forwarded, role=v.role,
            leader_sysid=v.leader_sysid, source_addr=v.source_addr,
            armed=v.armed, armable=v.armable,
            prearm_reason=v.prearm_reason,
            last_statustext=v.last_statustext,
            command_ack=v.command_ack,
            command_ack_result=v.command_ack_result,
            gps_fix_type=v.gps_fix_type,
            satellites_visible=v.satellites_visible,
            ekf_ok=v.ekf_ok, battery_remaining=v.battery_remaining,
            mission_current=v.mission_current, mission_count=v.mission_count,
            landed_state=v.landed_state, sensor_health=v.sensor_health,
            takeoff_state=v.takeoff_state, last_seen_mono=v.last_seen_mono,
            landed_state_mono=v.landed_state_mono,
            battery_voltage=v.battery_voltage, battery_current=v.battery_current,
            gps_hdop=v.gps_hdop, groundspeed=v.groundspeed,
        )

    def detected_uav(self, sysid: int, max_age: Optional[float] = None):
        """Return one locked snapshot without copying the entire fleet."""
        try:
            sid = int(sysid)
        except (TypeError, ValueError):
            return None
        with self._vehicle_lock:
            v = self.vehicles.get(sid)
            if v is None:
                return None
            if max_age is not None and _vehicle_age_s(v) > float(max_age):
                return None
            return self._copy_vehicle(v)

    def detected_uavs(self, max_age: Optional[float] = None, *, include_params=True):
        """Copy UAV snapshots. Displays may skip the two large parameter maps."""
        with self._vehicle_lock:
            return {
                int(sid): self._copy_vehicle(v, include_params=include_params)
                for sid, v in self.vehicles.items()
                if max_age is None or _vehicle_age_s(v) <= float(max_age)
            }

    def auto_leader_sysid(self, exclude=None, max_age=None):
        ids = sorted(self.detected_uavs(max_age=max_age))
        if exclude is not None:
            ids = [sid for sid in ids if int(sid) != int(exclude)]
        return ids[0] if ids else None

    @staticmethod
    def _command_params(params):
        values = list(params or ())
        if len(values) > 7:
            raise ValueError("MAVLink COMMAND_LONG accepts at most 7 parameters")
        values.extend([0.0] * (7 - len(values)))
        return tuple(float(value) for value in values)

    def queue_command_long(self, sysid, command: int, params=None,
                           confirmation: int = 0):
        if not self._automation_command_allowed():
            return [] if (sysid is None or isinstance(sysid, (list, tuple, set, frozenset))) else False
        broadcast = sysid is None or (
            isinstance(sysid, str) and sysid.strip().lower() in {"all", "*"}
        )
        if broadcast:
            ids = sorted(self.detected_uavs())
        elif isinstance(sysid, (list, tuple, set, frozenset)):
            ids = []
            for value in sysid:
                try:
                    sid = int(value)
                except (TypeError, ValueError):
                    continue
                if sid not in ids:
                    ids.append(sid)
        else:
            try:
                ids = [int(sysid)]
            except (TypeError, ValueError):
                ids = []
        values = self._command_params(params)
        accepted = []
        for target in ids:
            with self._vehicle_lock:
                v = self.vehicles.get(int(target))
                source = v.source if v else None
            if not source or source not in self.command_queues:
                self.event.emit({"kind": "command_failed", "sysid": int(target),
                                 "command": int(command),
                                 "reason": "No active MAVLink input for vehicle"})
                continue
            self.command_queues[source].put((
                "command_long", int(target), int(command), int(confirmation), values
            ))
            accepted.append(int(target))
        return accepted if (broadcast or isinstance(sysid, (list, tuple, set, frozenset))) else bool(accepted)

    def queue_mode_command(self, sysid=None, mode="land", altitude=10.0,
                           confirmation: int = 0):
        key = str(mode).strip().lower().replace("-", "_")
        key = {"take_off": "takeoff", "nav_takeoff": "takeoff",
               "nav_land": "land", "landing": "land"}.get(key, key)
        if key == "takeoff":
            altitude = max(0.0, float(altitude))
            params = (0, 0, 0, 0, 0, 0, altitude)
            command = MAV_CMD_NAV_TAKEOFF
        elif key == "land":
            params = (0,) * 7
            command = MAV_CMD_NAV_LAND
        else:
            raise ValueError("mode must be 'takeoff' or 'land'")
        result = self.queue_command_long(sysid, command, params, confirmation)
        targets = result if isinstance(result, list) else ([int(sysid)] if result else [])
        for target in targets:
            self.event.emit({"kind": "mode_command", "sysid": target,
                             "mode": key, "command": command})
        return result

    def takeoff(self, sysid=None, altitude=10.0, confirmation=0):
        return self.queue_mode_command(sysid, "takeoff", altitude, confirmation)

    def arm(self, sysid=None, force=False, confirmation=0):
        """Arm one, several, or all detected UAVs.

        ``force`` is opt-in and is passed through to ArduPilot's documented
        force-arm parameter.  The automatic helpers use the safe value 0 and
        report pre-arm blockers instead of bypassing them.
        """
        return self.queue_command_long(
            sysid, MAV_CMD_COMPONENT_ARM_DISARM,
            (1.0, 21196.0 if force else 0.0), confirmation,
        )

    def disarm(self, sysid=None, confirmation=0):
        return self.queue_command_long(
            sysid, MAV_CMD_COMPONENT_ARM_DISARM, (0.0, 0.0), confirmation,
        )

    def start_mission(self, sysid=None, confirmation=0):
        return self.queue_command_long(
            sysid, MAV_CMD_MISSION_START, (0.0, 0.0), confirmation,
        )

    def set_message_interval(self, sysid=None, message_id=0,
                             interval_us=0.0, confirmation=0):
        """Set a vehicle's MAVLink stream interval in microseconds.

        ``-1`` stops a stream and ``0`` restores the autopilot default, as
        defined by MAV_CMD_SET_MESSAGE_INTERVAL.
        """
        return self.queue_command_long(
            sysid, MAV_CMD_SET_MESSAGE_INTERVAL,
            (float(message_id), float(interval_us)), confirmation,
        )

    def set_mode(self, sysid=None, mode="GUIDED", confirmation=0):
        names = {"STABILIZE": 0, "AUTO": 3, "GUIDED": 4, "LAND": 9,
                 "FOLLOW": 23, "RTL": 6, "LOITER": 5}
        try:
            custom = int(mode)
        except (TypeError, ValueError):
            custom = names.get(str(mode).strip().upper())
        if custom is None:
            raise ValueError(f"unknown ArduCopter mode: {mode}")
        # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED is 1 for ArduPilot's command_long
        # DO_SET_MODE path.  This works on both MAVLink 1 and MAVLink 2.
        return self.queue_command_long(
            sysid, MAV_CMD_DO_SET_MODE, (1.0, float(custom), 0.0), confirmation,
        )

    def _action_targets(self, sysid):
        if sysid is None or (isinstance(sysid, str) and sysid.strip().lower() in {"all", "*"}):
            return sorted(self.detected_uavs())
        if isinstance(sysid, (list, tuple, set, frozenset)):
            result = []
            for value in sysid:
                try:
                    sid = int(value)
                except (TypeError, ValueError):
                    continue
                if sid not in result:
                    result.append(sid)
            return result
        try:
            return [int(sysid)]
        except (TypeError, ValueError):
            return []

    def _automation_cancelled(self):
        """Return True for a stopped gateway or an automation from an old run."""
        event = getattr(self._automation_context, "cancel_event", self._automation_stop)
        generation = getattr(
            self._automation_context, "generation", self._session_generation
        )
        return (
            event.is_set()
            or self.stop_evt.is_set()
            or generation != self._session_generation
        )

    def _automation_command_allowed(self):
        """Block commands while stopped and from stale automation threads."""
        if not self._running or self.stop_evt.is_set():
            return False
        generation = getattr(self._automation_context, "generation", None)
        if generation is None:
            return True
        return not self._automation_cancelled()

    def _automation_wait(self, seconds):
        """Interruptible replacement for sleeps inside automation workers."""
        event = getattr(self._automation_context, "cancel_event", self._automation_stop)
        event.wait(max(0.0, float(seconds)))
        return self._automation_cancelled()

    def _start_automation(self, name, callback):
        with self._automation_lock:
            self._automation_threads = [t for t in self._automation_threads if t.is_alive()]
            cancel_event = self._automation_stop
            generation = self._session_generation

            def runner():
                self._automation_context.cancel_event = cancel_event
                self._automation_context.generation = generation
                try:
                    if not self._automation_cancelled():
                        callback()
                except Exception as exc:
                    self.event.emit({
                        "kind": "log",
                        "text": f"Automation {name} ERROR: {exc}",
                    })
                finally:
                    for attr in ("cancel_event", "generation"):
                        try:
                            delattr(self._automation_context, attr)
                        except AttributeError:
                            pass

            thread = threading.Thread(
                target=runner, name=f"mavlink-{name}", daemon=True
            )
            # Publish only started workers so a concurrent stop can join safely.
            thread.start()
            self._automation_threads.append(thread)
        return thread

    def auto_arm(self, sysid=None, force=False, retries=5, retry_interval=2.0, timeout=None):
        """Arm and retry transient failures while exposing the actual blocker."""
        targets = self._action_targets(sysid)
        if not targets:
            return [] if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else False
        attempts = max(1, int(retries))
        interval = max(0.2, float(retry_interval))
        budget = float(timeout) if timeout is not None else attempts * interval + 5.0

        def run():
            deadline = time.monotonic() + max(1.0, budget)
            remaining = set(targets)
            attempt = 1
            while remaining and not self._automation_cancelled() and time.monotonic() < deadline:
                for sid in list(remaining):
                    v = self.detected_uav(sid)
                    if v and v.armed:
                        remaining.discard(sid)
                        self.event.emit({"kind": "automation", "sysid": sid, "action": "arm", "state": "armed"})
                        continue
                    # ArduCopter intentionally rejects arming in AUTO and
                    # FOLLOW.  Always move a disarmed target to an armable
                    # mode first, then wait for its heartbeat to confirm the
                    # mode before sending ARM.
                    if v is None or str(v.mode).upper() != "GUIDED":
                        self.set_mode(sid, "GUIDED", confirmation=min(attempt, 255))
                        continue
                    if attempt <= attempts:
                        self.arm(sid, force=force, confirmation=min(attempt, 255))
                if remaining:
                    self._automation_wait(interval)
                    attempt += 1
            for sid in sorted(remaining):
                diag = self.diagnose_uav(sid)
                self.event.emit({"kind": "arm_failed", "sysid": sid, "diagnostics": diag,
                                 "reason": "; ".join(diag.get("reasons", [])) or "no heartbeat/ACK"})
        self._start_automation("auto-arm", run)
        return targets if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else bool(targets)

    def request_mission_count(self, sysid=None):
        """Ask each target for its stored flight-mission count.

        This is intentionally a lightweight MISSION_REQUEST_LIST probe: the
        vehicle answers with MISSION_COUNT, which is enough for AUTO TAKEOFF
        to decide whether to start an existing mission after becoming airborne.
        """
        targets = self._action_targets(sysid)
        accepted = []
        for sid in targets:
            with self._mission_lock:
                upload = self.mission_uploads.get(int(sid))
                upload_in_progress = (
                    upload is not None and upload.ack is None and not upload.error
                )
                upload_accepted = upload is not None and upload.ack == MAV_MISSION_ACCEPTED
            with self._vehicle_lock:
                vehicle = self.vehicles.get(int(sid))
                source = vehicle.source if vehicle else None
                if vehicle is not None and not upload_accepted:
                    # Require a fresh response instead of relying on a stale
                    # count observed earlier in the session.
                    vehicle.mission_count = None
            # Do not interrupt an active upload with a simultaneous mission
            # download handshake. Once the upload is accepted, its local
            # MissionUpload state is already authoritative.
            if upload_in_progress or upload_accepted:
                accepted.append(int(sid))
                continue
            if not source or source not in self.command_queues:
                continue
            self.command_queues[source].put(("mission_request_list", int(sid)))
            accepted.append(int(sid))
        return accepted if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else bool(accepted)

    def _known_flight_mission(self, sysid):
        """Return (known, has_mission, count, takeoff_altitude, source)."""
        sid = int(sysid)
        with self._mission_lock:
            upload = self.mission_uploads.get(sid)
            if upload is not None and upload.ack == MAV_MISSION_ACCEPTED:
                takeoff_alt = None
                for item in upload.items:
                    if int(item.get("command", 0)) == MAV_CMD_NAV_TAKEOFF:
                        try:
                            takeoff_alt = float(item.get("z", 0.0))
                        except (TypeError, ValueError):
                            takeoff_alt = None
                        break
                return True, upload.count >= self.mission_min_flight_items, upload.count, takeoff_alt, "uploaded mission"

        vehicle = self.detected_uav(sid)
        if vehicle is not None and vehicle.mission_count is not None:
            count = max(0, int(vehicle.mission_count))
            return True, count >= self.mission_min_flight_items, count, None, "vehicle mission inventory"
        return False, False, 0, None, "mission inventory unavailable"

    def auto_takeoff(self, sysid=None, altitude=25.0, retries=5, retry_interval=2.0, timeout=None):
        """Arm safely, read mission availability, take off, then act per UAV.

        A UAV with a stored flight mission starts/resumes that mission only
        after it is airborne. A UAV without a mission climbs to 25 m in
        GUIDED and waits for a later mission or operator command.
        """
        targets = self._action_targets(sysid)
        if not targets:
            return [] if sysid in (None, "all", "*") else False
        requested_altitude = max(0.5, float(altitude))
        hold_altitude = 25.0
        interval = max(0.2, float(retry_interval))

        # Read mission inventory before flight. If the router itself just
        # uploaded an accepted mission, _known_flight_mission() will use that
        # authoritative state and does not depend on this probe.
        self.request_mission_count(targets)
        self.auto_arm(targets, retries=retries, retry_interval=retry_interval, timeout=timeout)

        def run():
            budget = float(timeout) if timeout is not None else max(45.0, retries * interval + 35.0)
            deadline = time.monotonic() + budget
            inventory_deadline = time.monotonic() + 10.0
            pending = set(targets)
            last_command = {}
            decisions = {}

            while pending and not self._automation_cancelled() and time.monotonic() < deadline:
                snapshots = self.detected_uavs()
                now = time.monotonic()
                for sid in list(pending):
                    v = snapshots.get(sid)
                    if v is None or not v.armed:
                        continue

                    if sid not in decisions:
                        known, has_mission, count, mission_alt, source = self._known_flight_mission(sid)
                        if not known and now < inventory_deadline:
                            continue
                        # If a vehicle did not answer the inventory probe, do
                        # not guess that a mission exists: use the safe 25 m
                        # hold behavior requested by the operator.
                        if not known:
                            has_mission, count, mission_alt, source = False, 0, None, "no mission-count response"
                        target_alt = (
                            max(0.5, float(mission_alt))
                            if has_mission and mission_alt is not None and float(mission_alt) > 0.0
                            else (requested_altitude if has_mission else hold_altitude)
                        )
                        decisions[sid] = (has_mission, count, target_alt, source)
                        self.event.emit({
                            "kind": "automation", "sysid": sid,
                            "action": "mission_check",
                            "state": "mission_ready" if has_mission else "no_mission",
                            "mission_count": count, "source": source,
                            "takeoff_altitude": target_alt,
                        })

                    has_mission, count, target_alt, source = decisions[sid]
                    airborne = v.alt is not None and v.alt >= max(1.0, target_alt * 0.75)
                    if not airborne:
                        if str(v.mode).upper() != "GUIDED":
                            self.set_mode(sid, "GUIDED")
                            continue
                        if now - last_command.get(sid, 0.0) >= interval:
                            self.takeoff(sid, target_alt)
                            last_command[sid] = now
                        continue

                    if has_mission:
                        # Mode changes are asynchronous. Confirm AUTO in a
                        # heartbeat before issuing MISSION_START so the mission
                        # cannot race the GUIDED->AUTO transition.
                        if str(v.mode).upper() != "AUTO":
                            if now - last_command.get(sid, 0.0) >= 0.75:
                                self.set_mode(sid, "AUTO")
                                last_command[sid] = now
                            continue
                        self.start_mission(sid)
                        self.event.emit({
                            "kind": "automation", "sysid": sid,
                            "action": "takeoff", "state": "mission_started",
                            "mission_count": count, "altitude": v.alt,
                        })
                    else:
                        # GUIDED holds current XY after the takeoff command.
                        # Reassert it in case another command changed the mode
                        # while the aircraft was climbing.
                        if str(v.mode).upper() != "GUIDED":
                            self.set_mode(sid, "GUIDED")
                        self.event.emit({
                            "kind": "automation", "sysid": sid,
                            "action": "takeoff", "state": "holding_for_command",
                            "altitude": v.alt, "target_altitude": hold_altitude,
                        })
                    pending.discard(sid)

                if pending:
                    self._automation_wait(0.25)

            for sid in sorted(pending):
                self.event.emit({"kind": "takeoff_failed", "sysid": sid,
                                 "diagnostics": self.diagnose_uav(sid)})

        self._start_automation("auto-takeoff", run)
        return targets if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else bool(targets)

    def auto_land(self, sysid=None, retries=5, retry_interval=1.0):
        """Land selected UAVs vertically at their current XY positions.

        LAND flight mode is used instead of a NAV_LAND mission command with
        coordinates, so no UAV is sent toward a different landing waypoint.
        """
        targets = self._action_targets(sysid)
        if not targets:
            return [] if sysid in (None, "all", "*") else False
        attempts = max(1, int(retries))
        interval = max(0.2, float(retry_interval))

        def run():
            pending = set(targets)
            for attempt in range(attempts):
                snapshots = self.detected_uavs()
                for sid in list(pending):
                    v = snapshots.get(sid)
                    if v is None:
                        continue
                    # FIX v1.6: only a DISARMED aircraft counts as landed.  The
                    # old takeoff_state shortcut skipped a flying aircraft when
                    # EXTENDED_SYS_STATE reported IN_AIR (mis-mapped) or its
                    # height above home read <= 0.8 m (flying over lower
                    # ground).  LAND on an armed aircraft that is already on
                    # the ground is harmless: ArduCopter simply disarms.
                    if not v.armed:
                        pending.discard(sid)
                        self.event.emit({"kind": "automation", "sysid": sid,
                                         "action": "land", "state": "landed"})
                        continue
                    if str(v.mode).upper() == "LAND":
                        # Confirmed by heartbeat; LAND is self-contained.
                        pending.discard(sid)
                        self.event.emit({"kind": "automation", "sysid": sid,
                                         "action": "land", "state": "landing_current_position"})
                        continue
                    self.set_mode(sid, "LAND", confirmation=min(attempt, 255))
                if not pending:
                    break
                self._automation_wait(interval)
            if pending and not self._automation_cancelled():
                # The last LAND command was sent one interval ago; credit it.
                snapshots = self.detected_uavs()
                for sid in sorted(pending):
                    v = snapshots.get(sid)
                    if v is not None and (not v.armed or str(v.mode).upper() == "LAND"):
                        pending.discard(sid)
                        self.event.emit({"kind": "automation", "sysid": sid, "action": "land",
                                         "state": "landed" if not v.armed else "landing_current_position"})
            if pending:
                # Retry window over and LAND still not confirmed by heartbeat.
                self.event.emit({"kind": "land_pending", "sysids": sorted(pending),
                                 "reason": "LAND mode not confirmed by heartbeat"})

        self._start_automation("auto-land", run)
        return targets if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else bool(targets)

    def auto_arm_and_start(self, sysid=None, mission_path=None, altitude=None,
                           leader_sysid=None, follow=True):
        """Configure follower roles, arm every target, and start its mission."""
        targets = self._action_targets(sysid)
        if not targets:
            return []
        if leader_sysid is None and follow:
            leader_sysid = self.auto_leader_sysid(exclude=targets[0] if len(targets) == 1 else None)
        if follow and leader_sysid:
            for sid in targets:
                if int(sid) == int(leader_sysid):
                    continue
                self.apply_role(sid, "follower", int(leader_sysid))
        if mission_path is not None:
            for sid in targets:
                # Keep the upload independent of arming.  The automation
                # loop below waits for its accepted ACK and for the vehicle
                # to be armed before issuing MISSION_START.
                self.load_mission(sid, mission_path, start=False)
        self.auto_arm(targets)

        def run():
            deadline = time.monotonic() + 45.0
            pending = set(targets)
            last_command = {}
            while pending and time.monotonic() < deadline and not self._automation_cancelled():
                for sid in list(pending):
                    v = self.detected_uav(sid)
                    if v and v.armed:
                        if mission_path is not None:
                            upload = self.mission_status(sid)
                            if upload is None or upload.get("ack") is None:
                                continue
                            if upload.get("ack") != MAV_MISSION_ACCEPTED:
                                self.event.emit({
                                    "kind": "mission_start_failed", "sysid": sid,
                                    "reason": upload.get("error") or "mission upload rejected",
                                })
                                pending.discard(sid)
                                continue
                        # A mission cannot be started reliably from GUIDED or
                        # FOLLOW.  When an altitude was requested, keep the
                        # vehicle in GUIDED until the takeoff is confirmed;
                        # then confirm AUTO on a heartbeat before sending the
                        # mission-start command.  This also fixes the common
                        # follow_leader(..., start_mission=True) path, where
                        # the leader is armed in GUIDED first.
                        if altitude is not None:
                            target_altitude = max(0.5, float(altitude))
                            airborne = (
                                v.alt is not None
                                and float(v.alt) >= max(1.0, target_altitude * 0.75)
                            )
                            if not airborne:
                                if str(v.mode).upper() != "GUIDED":
                                    self.set_mode(sid, "GUIDED")
                                    last_command[sid] = time.monotonic()
                                elif time.monotonic() - last_command.get(sid, 0.0) >= 1.0:
                                    self.takeoff(sid, target_altitude)
                                    last_command[sid] = time.monotonic()
                                continue
                        if str(v.mode).upper() != "AUTO":
                            if time.monotonic() - last_command.get(sid, 0.0) >= 0.75:
                                self.set_mode(sid, "AUTO")
                                last_command[sid] = time.monotonic()
                            continue
                        self.start_mission(sid)
                        pending.discard(sid)
                        self.event.emit({"kind": "automation", "sysid": sid, "action": "mission", "state": "started"})
                if pending:
                    self._automation_wait(1.0)
            for sid in sorted(pending):
                self.event.emit({"kind": "mission_start_failed", "sysid": sid,
                                 "diagnostics": self.diagnose_uav(sid)})
        self._start_automation("auto-arm-mission", run)
        return targets

    def follow_leader(self, leader_sysid, followers=None, auto_arm=False,
                      start_mission=False, mission_path=None,
                      takeoff_altitude=None):
        leader = int(leader_sysid)
        targets = self._action_targets(followers) if followers is not None else [sid for sid in self.detected_uavs() if sid != leader]
        if not targets:
            self.event.emit({"kind": "swarm_failed", "reason": "no follower UAVs selected",
                             "leader": leader})
            return []
        offsets = self._follower_formation_offsets(leader, targets)
        for sid in targets:
            ox, oy, oz = offsets[int(sid)]
            if not self.apply_role(sid, "follower", leader, ox, oy, oz):
                self.event.emit({"kind": "swarm_failed", "sysid": int(sid),
                                 "reason": "follower role transaction could not start",
                                 "leader": leader})
                return []
        self._request_leader_position_rate(leader)
        if auto_arm:
            # Follow mode is deliberately entered only after the leader and
            # every follower have armed in GUIDED.  ArduCopter rejects ARM in
            # FOLLOW by design.
            self.arm_all_then_follow(leader, targets)
            if start_mission or takeoff_altitude is not None:
                # ``arm_all_then_follow`` is asynchronous.  Starting the
                # leader mission immediately races that worker: the leader
                # could enter AUTO while followers are still disarmed or
                # before FOLLOW has been confirmed.  Wait for the same
                # heartbeat state that the operator-facing swarm workflow
                # requires, then start the leader mission.
                def start_after_follow():
                    deadline = time.monotonic() + 90.0
                    while (
                        time.monotonic() < deadline
                        and not self._automation_cancelled()
                    ):
                        snapshots = self.detected_uavs()
                        leader_state = snapshots.get(leader)
                        followers_ready = all(
                            sid in snapshots
                            and snapshots[sid].armed
                            and str(snapshots[sid].mode).upper() == "FOLLOW"
                            and int(round(float(
                                snapshots[sid].params.get("FOLL_SYSID", 0.0)
                            ))) == leader
                            and float(snapshots[sid].params.get("FOLL_ENABLE", 0.0)) > 0.5
                            for sid in targets
                        )
                        if (
                            leader_state is not None
                            and leader_state.armed
                            and followers_ready
                        ):
                            if start_mission:
                                options = {
                                    "leader_sysid": leader,
                                    "follow": False,
                                }
                                if mission_path is not None:
                                    options["mission_path"] = mission_path
                                self.auto_arm_and_start([leader], **options)
                            else:
                                # Run the leader takeoff only after the
                                # follower modes are confirmed.  Starting
                                # auto_takeoff concurrently with the arm/
                                # FOLLOW worker can pull the leader back to
                                # GUIDED while the fleet is still arming.
                                self.auto_takeoff(
                                    [leader],
                                    altitude=float(takeoff_altitude),
                                )
                            return
                        self._automation_wait(0.25)
                    self.event.emit({
                        "kind": "swarm_failed",
                        "reason": "follow readiness timeout before leader mission",
                        "leader": leader,
                        "followers": targets,
                    })

                self._start_automation("follow-leader-mission", start_after_follow)
        else:
            # ``START FOLLOW`` is also a valid action after the operator has
            # armed both vehicles separately.  Previously this branch only
            # handled ``start_mission`` and silently left an already-armed
            # follower in its current mode, which made the UI stay at
            # "waiting for armed follow action" forever.  Do not arm or
            # change the leader here; wait for the role readback, confirm the
            # follower is airborne, then command FOLLOW and verify the
            # heartbeat mode.
            def start_armed_follow():
                deadline = time.monotonic() + 45.0

                def is_airborne(vehicle):
                    helper = getattr(self, "_vehicle_is_airborne", None)
                    if callable(helper):
                        return bool(helper(vehicle))
                    return (
                        str(getattr(vehicle, "takeoff_state", "")).lower() == "airborne"
                        or (
                            getattr(vehicle, "alt", None) is not None
                            and float(vehicle.alt) >= 1.0
                        )
                    )

                # The role transaction is asynchronous.  Do not issue a mode
                # command until all core FOLL_* values have been read back.
                while time.monotonic() < deadline and not self._automation_cancelled():
                    snapshots = self.detected_uavs()
                    role_ready = all(
                        sid in snapshots
                        and sid not in self.role_checks
                        and float(snapshots[sid].params.get("FOLL_ENABLE", 0.0)) > 0.5
                        and int(round(float(snapshots[sid].params.get("FOLL_SYSID", 0.0)))) == leader
                        for sid in targets
                    )
                    if role_ready:
                        break
                    self._automation_wait(0.25)
                else:
                    self.event.emit({
                        "kind": "swarm_failed",
                        "reason": "follower role verification timeout before armed FOLLOW",
                        "leader": leader, "followers": targets,
                    })
                    return

                snapshots = self.detected_uavs()
                disarmed = [sid for sid in targets if not snapshots[sid].armed]
                grounded = [sid for sid in targets if not is_airborne(snapshots[sid])]
                if disarmed or grounded:
                    details = []
                    if disarmed:
                        details.append("disarmed: " + ", ".join(map(str, disarmed)))
                    if grounded:
                        details.append("grounded: " + ", ".join(map(str, grounded)))
                    reason = (
                        "armed FOLLOW requires airborne followers; "
                        + "; ".join(details)
                        + ". Arm/take off the follower, then press START FOLLOW."
                    )
                    for sid in targets:
                        self.event.emit({
                            "kind": "role_status", "sysid": sid,
                            "state": "ready",
                            "text": "Follower role verified; start follow when armed and airborne",
                        })
                    self.event.emit({
                        "kind": "swarm_failed", "reason": reason,
                        "leader": leader, "followers": targets,
                    })
                    return

                self._report_follow_preflight(leader, targets)
                for sid in targets:
                    self.set_mode(sid, "FOLLOW")
                    self.event.emit({
                        "kind": "swarm_status", "sysid": sid,
                        "state": "follow_commanded", "leader": leader,
                    })

                follow_deadline = time.monotonic() + 20.0
                attempt = 0
                while time.monotonic() < follow_deadline and not self._automation_cancelled():
                    snapshots = self.detected_uavs()
                    pending = [
                        sid for sid in targets
                        if sid not in snapshots
                        or not snapshots[sid].armed
                        or str(snapshots[sid].mode).upper() != "FOLLOW"
                    ]
                    if not pending:
                        for sid in targets:
                            self.event.emit({
                                "kind": "swarm_status", "sysid": sid,
                                "state": "follow_confirmed", "leader": leader,
                            })
                        self.event.emit({
                            "kind": "swarm_ready", "leader": leader,
                            "followers": targets,
                            "armed": sorted([leader] + targets),
                        })
                        if start_mission:
                            options = {"leader_sysid": leader, "follow": False}
                            if mission_path is not None:
                                options["mission_path"] = mission_path
                            self.auto_arm_and_start([leader], **options)
                        return
                    attempt += 1
                    for sid in pending:
                        self.set_mode(sid, "FOLLOW", confirmation=min(attempt, 255))
                    self._automation_wait(0.5)

                self.event.emit({
                    "kind": "swarm_failed",
                    "reason": "FOLLOW mode confirmation timeout",
                    "leader": leader, "followers": targets,
                })

            self._start_automation("armed-follow", start_armed_follow)
        return targets

    def stop_follow(self, followers=None, mode="LOITER"):
        """Stop FOLLOW on selected vehicles and leave them in a safe hold mode.

        ``FOLLOW`` is a role as well as a flight mode.  Merely changing the
        mode leaves ``FOLL_ENABLE`` armed for the next mode transition, which
        is surprising when an operator wants to take control in Mission
        Planner.  This helper exits FOLLOW first, then clears the follower
        role and confirms each transition through the normal role verifier.

        ``mode`` defaults to ``LOITER`` so an airborne vehicle holds its
        current position.  Callers may choose ``GUIDED`` when they intend to
        issue a position command immediately afterwards.
        """
        targets = self._action_targets(followers)
        if not targets:
            self.event.emit({"kind": "swarm_failed", "reason": "no follower UAVs selected"})
            return []
        safe_mode = str(mode).strip().upper()
        if safe_mode not in {"GUIDED", "LOITER", "BRAKE", "STABILIZE"}:
            raise ValueError(f"unsupported stop-follow mode: {mode}")

        def run():
            for sid in targets:
                # Leave FOLLOW before disabling its parameters.  This avoids
                # issuing a mode transition while the autopilot still regards
                # the vehicle as a follower.
                self.set_mode(sid, safe_mode)
                if not self.apply_role(sid, "standalone", 0):
                    self.event.emit({
                        "kind": "follow_stop_failed", "sysid": int(sid),
                        "reason": "standalone role transaction could not start",
                        "mode": safe_mode,
                    })
                    continue
                self.event.emit({
                    "kind": "swarm_status", "sysid": int(sid),
                    "state": "follow_stop_requested", "mode": safe_mode,
                })
                # ``apply_role`` schedules a PARAM_SET transaction and its
                # return value only means that the transaction was accepted.
                # Wait for the same readback that the role verifier uses
                # before reporting FOLLOW as stopped to the operator.
                deadline = time.monotonic() + 35.0
                while time.monotonic() < deadline and not self._automation_cancelled():
                    vehicle = self.detected_uav(int(sid))
                    with self._role_lock:
                        pending = int(sid) in self.role_checks
                    if (
                        vehicle is not None
                        and not pending
                        and "FOLL_ENABLE" in vehicle.params
                        and float(vehicle.params.get("FOLL_ENABLE", 1.0)) <= 0.5
                    ):
                        self._release_follow_forwarding([sid])
                        self.event.emit({
                            "kind": "follow_stopped", "sysid": int(sid),
                            "state": "standalone", "mode": safe_mode,
                        })
                        break
                    self._automation_wait(0.25)
                else:
                    self.event.emit({
                        "kind": "follow_stop_failed", "sysid": int(sid),
                        "reason": "standalone role verification timeout",
                        "mode": safe_mode,
                    })

        return self._start_automation("stop-follow", run)

    def detect_flight_missions(self, sysids=None, timeout=8.0):
        """Probe each UAV's stored mission and classify it.

        Returns ``{sysid: {"known", "has_mission", "count", "source"}}``.
        BLOCKS up to ``timeout`` seconds, so call it from a worker thread
        (the public workflows below already do).  A vehicle that never
        answers is ``known=False`` and is never assumed to hold a mission.
        """
        detected = self.detected_uavs()
        targets = [sid for sid in self._action_targets(sysids) if int(sid) in detected]
        self.request_mission_count(targets)
        deadline = time.monotonic() + max(0.0, float(timeout))
        result = {}
        while True:
            for sid in targets:
                known, _has, count, _alt, source = self._known_flight_mission(sid)
                result[int(sid)] = {
                    "known": known,
                    "has_mission": bool(known and count >= self.mission_min_flight_items),
                    "count": count,
                    "source": source,
                }
            if (
                all(item["known"] for item in result.values())
                or time.monotonic() >= deadline
                or self._automation_cancelled()
            ):
                return result
            self._automation_wait(0.25)

    def _log_mission_detection(self, states):
        for sid, item in sorted(states.items()):
            if not item["known"]:
                verdict = "no mission-count reply"
            elif item["has_mission"]:
                verdict = f"flying mission ({item['count']} items)"
            else:
                verdict = f"no flying mission ({item['count']} items)"
            self.event.emit({"kind": "log", "text": f"Mission detect SYSID {sid}: {verdict}"})

    def start_mission_uavs(self, sysids=None, timeout=90.0, probe_timeout=8.0):
        """Detect UAVs that hold a flying mission, then AUTO + ARM + START.

        ArduCopter refuses ARM while in AUTO (unless AUTO_OPTIONS allows it),
        so each UAV is armed in GUIDED and moved to AUTO immediately after;
        MISSION_START is sent only once a heartbeat confirms AUTO.  UAVs
        without a mission, or that never answer the probe, are left alone.
        """
        targets = self._action_targets(sysids)
        if not targets:
            self.event.emit({"kind": "log", "text": "Start mission UAVs: no UAVs selected or detected"})
            return []

        def run():
            states = self.detect_flight_missions(targets, probe_timeout)
            self._log_mission_detection(states)
            pending = {sid for sid, item in states.items() if item["has_mission"]}
            if not pending:
                self.event.emit({"kind": "log", "text":
                                 "Start mission UAVs: no UAV with a flying mission was found"})
                return
            deadline = time.monotonic() + max(15.0, float(timeout))
            last = {}
            arm_attempts = {}
            auto_attempts = {}
            was_armed = set()
            while pending and time.monotonic() < deadline and not self._automation_cancelled():
                snapshots = self.detected_uavs()
                now = time.monotonic()
                for sid in sorted(pending):
                    v = snapshots.get(sid)
                    if v is None:
                        continue
                    mode = str(v.mode).upper()
                    if not v.armed:
                        if sid in was_armed:
                            # FIX v1.6: it armed and then disarmed again -
                            # ArduCopter auto-disarms on the ground when AUTO
                            # never engages.  Re-arming would just cycle the
                            # motors until the timeout; stop and report.
                            pending.discard(sid)
                            diag = self.diagnose_uav(sid)
                            detail = v.last_statustext or "; ".join(diag.get("reasons", []))
                            self.event.emit({
                                "kind": "mission_start_failed", "sysid": sid,
                                "reason": "disarmed again before the mission started"
                                          + (f" (last message: {detail})" if detail else ""),
                                "diagnostics": diag,
                            })
                            continue
                        if mode != "GUIDED":
                            if now - last.get((sid, "mode"), -99.0) >= 1.0:
                                self.set_mode(sid, "GUIDED")
                                last[(sid, "mode")] = now
                        elif now - last.get((sid, "arm"), -99.0) >= 2.0:
                            arm_attempts[sid] = arm_attempts.get(sid, 0) + 1
                            self.arm(sid, confirmation=min(arm_attempts[sid], 255))
                            last[(sid, "arm")] = now
                        continue
                    was_armed.add(sid)
                    if mode != "AUTO":
                        if now - last.get((sid, "mode"), -99.0) >= 0.75:
                            auto_attempts[sid] = auto_attempts.get(sid, 0) + 1
                            if auto_attempts[sid] > 8:
                                # ~6 s of refusals: typically "Auto: Missing
                                # Takeoff Cmd" (mission must start with a
                                # TAKEOFF item when launched from the ground).
                                pending.discard(sid)
                                self.event.emit({
                                    "kind": "mission_start_failed", "sysid": sid,
                                    "reason": "AUTO mode refused by the aircraft"
                                              + (f": {v.last_statustext}" if v.last_statustext else "")
                                              + " - a mission flown from the ground must start "
                                                "with a TAKEOFF item",
                                    "diagnostics": self.diagnose_uav(sid),
                                })
                                continue
                            self.set_mode(sid, "AUTO")
                            last[(sid, "mode")] = now
                        continue
                    self.start_mission(sid)
                    self.event.emit({"kind": "automation", "sysid": sid,
                                     "action": "start_mission", "state": "mission_started"})
                    pending.discard(sid)
                if pending:
                    self._automation_wait(0.25)
            for sid in sorted(pending):
                diag = self.diagnose_uav(sid)
                self.event.emit({"kind": "mission_start_failed", "sysid": sid,
                                 "reason": "; ".join(diag.get("reasons", [])) or "arm/AUTO not confirmed in time",
                                 "diagnostics": diag})

        self._start_automation("start-mission-uavs", run)
        return targets

    def follow_missionless_uavs(self, leader_sysid, altitude=10.0, sysids=None,
                                probe_timeout=8.0):
        """Detect UAVs without a flying mission, take them off and FOLLOW.

        Reuses the verified follower pipeline (role parameters, GUIDED arm,
        takeoff, FOLLOW confirmation) with ``include_leader=False``, so the
        leader -- typically already flying its own mission -- is never armed,
        re-moded or sent to a takeoff altitude.  A UAV that does not answer
        the mission probe is included (taking off and following cannot start
        a mission) and a warning is logged.
        """
        leader = int(leader_sysid)
        candidates = [sid for sid in self._action_targets(sysids) if int(sid) != leader]
        if not candidates:
            self.event.emit({"kind": "log", "text":
                             "Follow no-mission UAVs: no UAVs other than the leader are selected"})
            return []

        def run():
            states = self.detect_flight_missions(candidates, probe_timeout)
            self._log_mission_detection(states)
            followers = sorted(sid for sid, item in states.items() if not item["has_mission"])
            unknown = [sid for sid in followers if not states[sid]["known"]]
            if unknown:
                self.event.emit({"kind": "log", "text":
                                 f"Follow no-mission UAVs: SYSID {unknown} did not answer the mission "
                                 "probe; treating as having no mission"})
            if not followers:
                self.event.emit({"kind": "log", "text":
                                 "Follow no-mission UAVs: every selected UAV holds a flying mission"})
                return
            self.arm_all_then_follow(
                leader, followers, takeoff_altitude=float(altitude), include_leader=False,
            )

        self._start_automation("follow-missionless-uavs", run)
        return candidates

    def flight_check(self, sysid=None):
        """Return a read-only flight/arming snapshot and emit operator status."""
        ids = self._action_targets(sysid)
        result = {}
        for sid in ids:
            info = self.diagnose_uav(sid)
            vehicle = self.detected_uav(int(sid))
            if vehicle is not None:
                info.update({
                    "role": vehicle.role,
                    "leader_sysid": vehicle.leader_sysid,
                    "mission_current": vehicle.mission_current,
                    "mission_count": vehicle.mission_count,
                    "battery_remaining": vehicle.battery_remaining,
                    "gps_fix_type": vehicle.gps_fix_type,
                    "satellites_visible": vehicle.satellites_visible,
                    "ekf_ok": vehicle.ekf_ok,
                    "alt": vehicle.alt,
                })
            result[int(sid)] = info
            self.event.emit({"kind": "flight_check", "sysid": int(sid), "status": info})
        return result

    def arm_all_then_follow(self, leader_sysid, followers=None, timeout=60.0,
                            takeoff_altitude=10.0, include_leader=True):
        """Arm a fleet in GUIDED, verify every heartbeat, then enter FOLLOW.

        The ordering is intentional: ArduCopter's FOLLOW mode is not
        armable.  Role parameters are written while disarmed, all vehicles
        are moved to GUIDED and armed, and only then are follower modes set.
        """
        leader = int(leader_sysid)
        targets = self._action_targets(followers) if followers is not None else [
            sid for sid in self.detected_uavs() if int(sid) != leader
        ]
        targets = [sid for sid in targets if int(sid) != leader]
        # ``include_leader=False`` leaves the leader completely untouched (no
        # mode change, arm or takeoff) so a leader that is already flying its
        # own mission is never disturbed while followers join.
        fleet = ([leader] if include_leader else []) + targets
        if not targets:
            self.event.emit({"kind": "swarm_failed", "reason": "no follower UAVs selected"})
            return False

        # The automatic workflow must not rely on a shared upstream endpoint
        # to fan out leader position telemetry.  Force forwarding now and
        # clear prior timestamps so preflight later requires a fresh frame.
        self._force_follow_forwarding(leader, targets)
        # v1.6: make the follower feed independent of Mission Planner's
        # stream-rate settings (stream rate only, no flight command).
        self._request_leader_position_rate(leader)

        def run():
            deadline = time.monotonic() + max(10.0, float(timeout))
            # Start the follower parameter transactions while disarmed.  This
            # lets the verification finish in parallel with safe GUIDED
            # arming, while FOLLOW itself remains deferred until every target
            # is confirmed armed.
            snapshots = self.detected_uavs()
            swarm_offsets = (getattr(self, "swarm_plan", None) or {}).get("offsets", {})
            for index, sid in enumerate(targets, start=1):
                vehicle = snapshots.get(sid)
                stored = swarm_offsets.get(sid, {})
                ofs_x = float(stored.get("x", vehicle.params.get("FOLL_OFS_X", 0.0) if vehicle else 0.0))
                ofs_y = float(stored.get("y", vehicle.params.get("FOLL_OFS_Y", 0.0) if vehicle else 0.0))
                ofs_z = float(stored.get("z", vehicle.params.get("FOLL_OFS_Z", 0.0) if vehicle else 0.0))
                # Avoid commanding multiple aircraft to the leader's exact
                # position when no formation offset has ever been configured.
                # Use deterministic 10 m east slots; existing stored/plan
                # offsets always take precedence.
                if abs(ofs_x) < 0.01 and abs(ofs_y) < 0.01 and abs(ofs_z) < 0.01:
                    ofs_y = 10.0 * index
                    self.event.emit({
                        "kind": "swarm_status", "sysid": sid,
                        "state": "default_offset", "leader": leader,
                        "offset": {"x": ofs_x, "y": ofs_y, "z": ofs_z},
                    })
                if not self.apply_role(sid, "follower", leader, ofs_x, ofs_y, ofs_z):
                    self.event.emit({"kind": "swarm_failed", "sysid": sid,
                                     "reason": "follower role transaction could not start"})
                    return
            # Configure an armable mode before any ARM command is emitted.
            # Preserve an already airborne vehicle's current mode.  In
            # particular, pressing START FOLLOW must not pull an airborne
            # leader out of AUTO (or a follower out of LOITER) merely because
            # the other vehicle still needs arming/takeoff.
            def is_airborne(vehicle):
                if vehicle is None:
                    return False
                if str(getattr(vehicle, "takeoff_state", "")).lower() == "airborne":
                    return True
                try:
                    return getattr(vehicle, "alt", None) is not None and float(vehicle.alt) >= 1.0
                except (TypeError, ValueError):
                    return False

            snapshots = self.detected_uavs()
            for sid in fleet:
                vehicle = snapshots.get(sid)
                if vehicle is not None and vehicle.armed and is_airborne(vehicle):
                    continue
                if vehicle is None or str(vehicle.mode).upper() != "GUIDED":
                    self.set_mode(sid, "GUIDED")
            pending = set(fleet)
            attempt = 0
            while pending and time.monotonic() < deadline and not self._automation_cancelled():
                attempt += 1
                snapshots = self.detected_uavs()
                for sid in list(pending):
                    vehicle = snapshots.get(sid)
                    if vehicle is not None and vehicle.armed:
                        pending.discard(sid)
                        self.event.emit({"kind": "swarm_status", "sysid": sid, "state": "armed"})
                        continue
                    if vehicle is None or str(vehicle.mode).upper() != "GUIDED":
                        self.set_mode(sid, "GUIDED", confirmation=min(attempt, 255))
                    else:
                        self.arm(sid, confirmation=min(attempt, 255))
                if pending:
                    self._automation_wait(1.0)
            if pending:
                diagnostics = {sid: self.diagnose_uav(sid) for sid in sorted(pending)}
                self.event.emit({"kind": "swarm_failed", "reason": "not all vehicles armed",
                                 "pending": sorted(pending), "diagnostics": diagnostics})
                return

            # FOLLOW is meaningful only once the follower is airborne.  A
            # vehicle can report ARMED while still on the ground; issue a
            # takeoff command for grounded members and wait for their
            # heartbeat altitude/state before changing follower mode.  Keep
            # already-airborne members untouched.
            try:
                requested_altitude = max(0.5, float(takeoff_altitude))
            except (TypeError, ValueError):
                requested_altitude = 10.0
            # FIX v1.6: FOLLOW used to be commanded as soon as a member was
            # 1 m off the ground, so the follower started its horizontal
            # run toward the leader while still at ~1 m.  A grounded member
            # now has to complete (90 % of) the GUIDED takeoff first.  The
            # climb has its own time budget instead of whatever was left of
            # the arming timeout.
            climb_target = max(1.0, requested_altitude * 0.9)
            takeoff_deadline = time.monotonic() + max(30.0, 20.0 + requested_altitude)
            grounded = [sid for sid in fleet
                        if not is_airborne(self.detected_uav(sid))]
            takeoff_pending = set(grounded)
            climbing = set()
            takeoff_attempt = 0
            while takeoff_pending and time.monotonic() < takeoff_deadline \
                    and not self._automation_cancelled():
                snapshots = self.detected_uavs()
                for sid in list(takeoff_pending):
                    vehicle = snapshots.get(sid)
                    if vehicle is None:
                        continue
                    if vehicle.alt is not None and float(vehicle.alt) >= climb_target:
                        takeoff_pending.discard(sid)
                        self.event.emit({
                            "kind": "swarm_status", "sysid": sid,
                            "state": "takeoff_complete", "altitude": vehicle.alt,
                            "target_altitude": requested_altitude,
                        })
                        continue
                    if not vehicle.armed:
                        self.event.emit({
                            "kind": "swarm_failed", "sysid": sid,
                            "reason": "disarmed before takeoff completed",
                            "diagnostics": self.diagnose_uav(sid),
                        })
                        return
                    if is_airborne(vehicle):
                        # GUIDED takeoff in progress: just let it climb.
                        if sid not in climbing:
                            climbing.add(sid)
                            self.event.emit({
                                "kind": "swarm_status", "sysid": sid,
                                "state": "climbing", "altitude": vehicle.alt,
                                "target_altitude": requested_altitude,
                            })
                        continue
                    if str(vehicle.mode).upper() != "GUIDED":
                        self.set_mode(sid, "GUIDED", confirmation=min(takeoff_attempt + 1, 255))
                        continue
                    takeoff_attempt += 1
                    self.takeoff(sid, requested_altitude,
                                 confirmation=min(takeoff_attempt, 255))
                if takeoff_pending:
                    self._automation_wait(0.5 if climbing >= takeoff_pending else 1.0)
            if takeoff_pending:
                if self._automation_cancelled():
                    return
                snapshots = self.detected_uavs()
                heights = ", ".join(
                    f"SYSID {sid} at "
                    + ("n/a" if snapshots.get(sid) is None or snapshots[sid].alt is None
                       else f"{float(snapshots[sid].alt):.1f} m")
                    for sid in sorted(takeoff_pending)
                )
                diagnostics = {sid: self.diagnose_uav(sid)
                               for sid in sorted(takeoff_pending)}
                self.event.emit({
                    "kind": "swarm_failed",
                    "reason": (
                        f"takeoff to {requested_altitude:g} m not completed before FOLLOW "
                        f"({heights}); vehicles left holding in their current mode"
                    ),
                    "pending": sorted(takeoff_pending),
                    "diagnostics": diagnostics,
                })
                return

            self.flight_check(fleet)
            self.event.emit({"kind": "swarm_status", "state": "all_armed",
                             "leader": leader, "followers": targets})

            # Verify follower parameters before switching modes.
            role_deadline = min(deadline + 30.0, time.monotonic() + 35.0)
            while time.monotonic() < role_deadline and not self._automation_cancelled():
                snapshots = self.detected_uavs()
                ready = all(
                    sid in snapshots
                    and snapshots[sid].armed
                    and float(snapshots[sid].params.get("FOLL_ENABLE", 0.0)) > 0.5
                    and int(round(float(snapshots[sid].params.get("FOLL_SYSID", 0.0)))) == leader
                    and sid not in self.role_checks
                    for sid in targets
                )
                if ready:
                    break
                self._automation_wait(0.25)
            else:
                if self._automation_cancelled():
                    return
                self.event.emit({"kind": "swarm_failed", "reason": "follower role verification timeout",
                                 "leader": leader, "followers": targets})
                return

            # An already-flying leader may have moved beyond the default
            # FOLL_DIST_MAX while the follower was arming/taking off.  Expand
            # the affected follower's limit (bounded by follow_dist_cap) and
            # require PARAM_VALUE readback before entering FOLLOW.
            distance_problems = self._prepare_follow_distance_limits(leader, targets)
            if distance_problems:
                for sid, issues in sorted(distance_problems.items()):
                    self.event.emit({
                        "kind": "log",
                        "text": f"FOLLOW BLOCKED SYSID {sid} -> leader {leader}: "
                                + "; ".join(issues),
                    })
                self.event.emit({
                    "kind": "swarm_failed",
                    "reason": "FOLLOW distance limit not ready",
                    "leader": leader, "followers": targets,
                    "problems": distance_problems,
                })
                return

            # Do not treat FOLLOW mode itself as success.  Wait for a fresh
            # leader position to be queued onto every follower path and block
            # the mode change if routing still is not ready.
            preflight_problems = self._follow_preflight(leader, targets, wait_s=8.0)
            if preflight_problems:
                for sid, issues in sorted(preflight_problems.items()):
                    self.event.emit({
                        "kind": "log",
                        "text": f"FOLLOW BLOCKED SYSID {sid} -> leader {leader}: "
                                + "; ".join(issues),
                    })
                self.event.emit({
                    "kind": "swarm_failed",
                    "reason": "leader telemetry not ready for FOLLOW",
                    "leader": leader, "followers": targets,
                    "problems": preflight_problems,
                })
                return

            for sid in targets:
                self.set_mode(sid, "FOLLOW")
                self.event.emit({"kind": "swarm_status", "sysid": sid, "state": "follow_commanded",
                                 "leader": leader})

            # Do not report the swarm ready until every follower heartbeat
            # confirms FOLLOW. Retry the mode command because a busy telemetry
            # link may lose one COMMAND_LONG even though arming succeeded.
            follow_deadline = time.monotonic() + 20.0
            follow_attempt = 0
            while time.monotonic() < follow_deadline and not self._automation_cancelled():
                snapshots = self.detected_uavs()
                pending_follow = [
                    sid for sid in targets
                    if sid not in snapshots
                    or not snapshots[sid].armed
                    or str(snapshots[sid].mode).upper() != "FOLLOW"
                ]
                if not pending_follow:
                    # Same per-follower confirmation as START FOLLOW, so the
                    # UAV card stops showing "waiting for heartbeat".
                    for sid in targets:
                        self.event.emit({
                            "kind": "swarm_status", "sysid": sid,
                            "state": "follow_confirmed", "leader": leader,
                        })
                    self.event.emit({"kind": "swarm_ready", "leader": leader,
                                     "followers": targets, "armed": sorted(fleet)})
                    return
                follow_attempt += 1
                for sid in pending_follow:
                    snapshot = snapshots.get(sid)
                    if snapshot is not None and not snapshot.armed:
                        self.event.emit({"kind": "swarm_failed", "sysid": sid,
                                         "reason": "follower disarmed before FOLLOW confirmation"})
                        return
                    self.set_mode(sid, "FOLLOW", confirmation=min(follow_attempt, 255))
                self._automation_wait(0.5)

            self.event.emit({"kind": "swarm_failed",
                             "reason": "FOLLOW mode confirmation timeout",
                             "leader": leader, "followers": targets})

        self._start_automation("arm-all-follow", run)
        return True

    def plan_swarm_mission(self, leader_sysid, followers=None, altitude=10.0,
                           distance=30.0, spacing=10.0):
        """Create independent TAKEOFF/WAYPOINT/LAND plans for a fleet.

        The leader plan is the route flown by the swarm.  Each follower plan
        is shifted east by its formation slot, ready for a later standalone
        transition without re-planning in the GUI.
        """
        leader = int(leader_sysid)
        targets = self._action_targets(followers) if followers is not None else [
            sid for sid in self.detected_uavs() if int(sid) != leader
        ]
        snapshots = self.detected_uavs()
        if leader not in snapshots:
            raise ValueError(f"leader SYSID {leader} is not detected")
        if not targets:
            raise ValueError("no follower UAVs selected")
        altitude = max(1.0, float(altitude))
        distance = max(1.0, float(distance))
        spacing = float(spacing)
        north_delta = int(round(distance / 111320.0 * 1e7))
        east_delta = lambda metres, lat: int(round(
            metres / (111320.0 * max(0.2, math.cos(math.radians(lat)))) * 1e7
        ))

        missions = {}
        offsets = {}
        for index, sid in enumerate([leader] + targets):
            vehicle = snapshots.get(int(sid))
            if vehicle is None or vehicle.lat is None or vehicle.lon is None:
                raise ValueError(f"SYSID {sid} has no position fix")
            slot_east = 0.0 if int(sid) == leader else spacing * index
            lat = int(round(vehicle.lat * 1e7))
            home_lon = int(round(vehicle.lon * 1e7))
            lon = home_lon + east_delta(slot_east, vehicle.lat)
            waypoint_lat = lat + north_delta
            missions[int(sid)] = [
                # FIX v1.6: ArduPilot reserves mission item 0 for HOME and
                # never executes it.  The TAKEOFF used to sit in slot 0, so a
                # vehicle starting this plan from the ground had no takeoff.
                {"command": 16, "frame": 0, "x": lat, "y": home_lon, "z": 0.0},
                {"command": MAV_CMD_NAV_TAKEOFF, "x": lat, "y": lon, "z": altitude},
                {"command": 16, "x": waypoint_lat, "y": lon, "z": altitude},
                {"command": MAV_CMD_NAV_LAND, "x": waypoint_lat, "y": lon, "z": 0.0},
            ]
            offsets[int(sid)] = {"x": 0.0, "y": slot_east, "z": 0.0}
        self.swarm_plan = {
            "leader": leader, "followers": [int(sid) for sid in targets],
            "altitude": altitude, "distance": distance, "spacing": spacing,
            "missions": missions, "offsets": offsets,
        }
        self.event.emit({"kind": "swarm_plan", "state": "ready",
                         "leader": leader, "followers": [int(sid) for sid in targets],
                         "altitude": altitude, "distance": distance, "spacing": spacing})
        return self.swarm_plan

    def start_swarm_mission(self, plan=None, auto_arm=True):
        """Upload the stored fleet plans and fly the leader route in formation."""
        plan = plan or getattr(self, "swarm_plan", None)
        if not plan:
            raise ValueError("plan_swarm_mission must be called first")
        leader = int(plan["leader"])
        followers = [int(sid) for sid in plan["followers"]]

        def run():
            if auto_arm:
                self.arm_all_then_follow(leader, followers)
                deadline = time.monotonic() + 90.0
                while time.monotonic() < deadline and not self._automation_cancelled():
                    snapshots = self.detected_uavs()
                    if (
                        all(sid in snapshots and snapshots[sid].armed for sid in [leader] + followers)
                        and all(
                            sid in snapshots
                            and str(snapshots[sid].mode).upper() == "FOLLOW"
                            and float(snapshots[sid].params.get("FOLL_ENABLE", 0.0)) > 0.5
                            for sid in followers
                        )
                    ):
                        break
                    self._automation_wait(0.5)
                else:
                    if self._automation_cancelled():
                        return
                    self.event.emit({"kind": "swarm_failed", "reason": "arming timeout"})
                    return
            for sid, items in plan["missions"].items():
                if not self.load_mission(int(sid), items):
                    self.event.emit({"kind": "swarm_failed", "sysid": int(sid),
                                     "reason": "mission upload could not start"})
                    return
            mission_deadline = time.monotonic() + 60.0
            while time.monotonic() < mission_deadline and not self._automation_cancelled():
                statuses = [self.mission_status(int(sid)) for sid in plan["missions"]]
                if all(status and status.get("ack") == MAV_MISSION_ACCEPTED for status in statuses):
                    break
                if any(status and status.get("error") for status in statuses):
                    self.event.emit({"kind": "swarm_failed", "reason": "mission upload rejected",
                                     "statuses": statuses})
                    return
                self._automation_wait(0.5)
            else:
                if self._automation_cancelled():
                    return
                self.event.emit({"kind": "swarm_failed", "reason": "mission upload timeout"})
                return
            # The leader executes AUTO; the followers remain in FOLLOW and
            # use their stored shifted plans only if later switched standalone.
            self.set_mode(leader, "AUTO")
            self.start_mission(leader)
            self.event.emit({"kind": "swarm_started", "leader": leader,
                             "followers": followers, "state": "leader_auto_followers_follow"})

        return self._start_automation("swarm-mission", run)

    def resume_own_missions(self, sysid=None):
        """Switch selected followers to Standalone and run their stored plans."""
        targets = self._action_targets(sysid)
        plan = getattr(self, "swarm_plan", None) or {}
        missions = plan.get("missions", {})
        if not targets:
            return []

        def run():
            for sid in targets:
                items = missions.get(int(sid))
                if not items:
                    self.event.emit({"kind": "mission_start_failed", "sysid": int(sid),
                                     "reason": "no stored standalone mission"})
                    continue
                if not self.apply_role(int(sid), "standalone", 0):
                    self.event.emit({"kind": "mission_start_failed", "sysid": int(sid),
                                     "reason": "standalone role transaction could not start"})
                    continue
                # GUIDED is the safe transition mode while FOLLOW is being
                # disabled; the mission is started only after upload ACK.
                self.set_mode(int(sid), "GUIDED")
                loaded = self.load_mission(int(sid), items, start=False)
                if not loaded:
                    continue
                status = self.mission_status(int(sid))
                if status is None:
                    # Allows API users/tests that provide their own uploader;
                    # normal Gateway uploads are ACK-gated below.
                    self.set_mode(int(sid), "AUTO")
                    self.start_mission(int(sid))
                    continue
                deadline = time.monotonic() + 60.0
                while time.monotonic() < deadline and not self._automation_cancelled():
                    status = self.mission_status(int(sid)) or {}
                    if status.get("ack") == MAV_MISSION_ACCEPTED:
                        self.set_mode(int(sid), "AUTO")
                        self.start_mission(int(sid))
                        break
                    if status.get("error"):
                        self.event.emit({"kind": "mission_start_failed", "sysid": int(sid),
                                         "reason": status["error"]})
                        break
                    self._automation_wait(0.5)
                else:
                    if self._automation_cancelled():
                        return
                    self.event.emit({"kind": "mission_start_failed", "sysid": int(sid),
                                     "reason": "standalone mission upload timeout"})

        return self._start_automation("resume-own-mission", run)

    def diagnose_uav(self, sysid):
        snapshot = self.detected_uav(int(sysid))
        if snapshot is None:
            return {"sysid": int(sysid), "available": False,
                    "reasons": ["UAV has not sent a heartbeat"]}
        reasons = []
        if _vehicle_age_s(snapshot) > 5.0:
            reasons.append("telemetry is stale")
        if not snapshot.armed:
            if snapshot.prearm_reason:
                reasons.append(snapshot.prearm_reason)
            if snapshot.gps_fix_type is not None and snapshot.gps_fix_type < 3:
                reasons.append(f"GPS fix insufficient ({snapshot.gps_fix_type})")
            if snapshot.ekf_ok is False:
                reasons.append("EKF is not healthy")
            if snapshot.battery_remaining is not None and snapshot.battery_remaining <= 0:
                reasons.append("battery is unavailable or empty")
            if not reasons:
                reasons.append("arm rejected; waiting for COMMAND_ACK/STATUSTEXT")
        return {
            "sysid": snapshot.sysid, "available": True, "armed": snapshot.armed,
            "armable": snapshot.armable, "mode": snapshot.mode,
            "prearm_reason": snapshot.prearm_reason,
            "last_statustext": snapshot.last_statustext,
            "command_ack": snapshot.command_ack,
            "command_ack_result": snapshot.command_ack_result,
            "gps_fix_type": snapshot.gps_fix_type,
            "satellites_visible": snapshot.satellites_visible,
            "ekf_ok": snapshot.ekf_ok, "alt": snapshot.alt,
            "takeoff_state": snapshot.takeoff_state,
            "reasons": reasons,
        }

    @staticmethod
    def _mission_items(source):
        """Parse QGC WPL 110, JSON, or a compact iterable of mission items."""
        if isinstance(source, (str, os.PathLike)):
            text_source = str(source).strip()
            if text_source.startswith(("[", "{")):
                text = text_source
                path = None
            else:
                path = Path(source)
                # utf-8-sig also accepts a file saved with a BOM by Notepad.
                text = path.read_text(encoding="utf-8-sig")
            if (path is not None and path.suffix.lower() == ".json") or text.lstrip().startswith(("[", "{")):
                source = json.loads(text)
            else:
                # QGC WPL 110 (Mission Planner .waypoints), 12 columns:
                #   0 INDEX  1 CURRENT  2 FRAME  3 COMMAND  4-7 PARAM1..4
                #   8 X/LAT  9 Y/LON  10 Z/ALT  11 AUTOCONTINUE
                # FIX v1.6: the columns were read one position too far to the
                # right (FRAME from COMMAND, COMMAND from PARAM1 ...), so a
                # Mission Planner file uploaded only a corrupted HOME row.
                # A malformed row now aborts the load instead of being
                # silently dropped - a mission with a missing waypoint must
                # never be uploaded.
                rows = []
                for line_no, line in enumerate(text.splitlines(), start=1):
                    line = line.strip()
                    if not line or line.startswith("#") or line.upper().startswith("QGC WPL"):
                        continue
                    fields = line.split("\t")
                    if len(fields) < 12:
                        fields = line.split()
                    if len(fields) < 12:
                        raise ValueError(
                            f"mission file line {line_no}: expected 12 QGC WPL columns, "
                            f"found {len(fields)}"
                        )
                    try:
                        rows.append({
                            "seq": int(float(fields[0])),
                            "current": int(float(fields[1])),
                            "frame": int(float(fields[2])),
                            "command": int(float(fields[3])),
                            "param1": float(fields[4]), "param2": float(fields[5]),
                            "param3": float(fields[6]), "param4": float(fields[7]),
                            "x": float(fields[8]), "y": float(fields[9]),
                            "z": float(fields[10]),
                            "autocontinue": int(float(fields[11])),
                        })
                    except (TypeError, ValueError) as exc:
                        raise ValueError(f"mission file line {line_no}: {exc}") from exc
                source = rows
        if isinstance(source, dict):
            source = source.get("items", source.get("mission", []))
        if not isinstance(source, (list, tuple)):
            raise ValueError("mission must be a file or iterable of mission items")
        result = []
        for seq, raw in enumerate(source):
            if isinstance(raw, dict):
                item = dict(raw)
                params = item.get("params")
                if params is not None:
                    for idx, key in enumerate(("param1", "param2", "param3", "param4")):
                        if idx < len(params):
                            item[key] = params[idx]
            else:
                values = list(raw)
                if len(values) < 4:
                    raise ValueError("mission tuple requires command, latitude, longitude, altitude")
                item = {"command": values[0], "x": values[1], "y": values[2], "z": values[3]}
            try:
                command = int(item.get("command", mavutil.mavlink.MAV_CMD_NAV_WAYPOINT))
                frame = int(item.get("frame", getattr(mavutil.mavlink, "MAV_FRAME_GLOBAL_RELATIVE_ALT_INT", 6)))
                x = float(item.get("x", item.get("lat", 0.0)))
                y = float(item.get("y", item.get("lon", 0.0)))
                z = float(item.get("z", item.get("alt", 0.0)))
            except (TypeError, ValueError) as exc:
                raise ValueError(f"invalid mission item {seq}: {raw!r}") from exc
            # QGC files store degrees while MISSION_ITEM_INT uses 1e7 degrees,
            # but only for commands that carry a location.  FIX v1.6: x/y of
            # every other command are PARAM5/PARAM6 and are sent unscaled;
            # scaling them turned e.g. DO_DIGICAM_CONTROL "shoot = 1" into
            # 10,000,000 and the camera never triggered.
            if command in MISSION_LOCATION_COMMANDS:
                x = int(round(x * 1e7)) if abs(x) <= 90.0 else int(round(x))
                y = int(round(y * 1e7)) if abs(y) <= 180.0 else int(round(y))
            else:
                x = int(round(x))
                y = int(round(y))
            result.append({
                "seq": seq, "frame": frame, "command": command,
                "current": int(item.get("current", 1 if seq == 0 else 0)),
                "autocontinue": int(item.get("autocontinue", 1)),
                "param1": float(item.get("param1", 0.0)),
                "param2": float(item.get("param2", 0.0)),
                "param3": float(item.get("param3", 0.0)),
                "param4": float(item.get("param4", 0.0)),
                "x": x, "y": y, "z": z,
            })
        if not result:
            raise ValueError("mission is empty")
        return result

    def _watch_mission_upload(self, sid: int, upload_token: float):
        """Retry a lost initial MISSION_COUNT and bound a stalled upload."""
        sid = int(sid)
        while not self._automation_cancelled():
            retry = False
            fail_reason = None
            source = None
            count = 0
            with self._mission_lock:
                upload = self.mission_uploads.get(sid)
                if (
                    upload is None
                    or upload.ack is not None
                    or upload.started_mono != upload_token
                ):
                    return
                now = time.monotonic()
                idle = now - upload.last_activity
                source = upload.source
                count = upload.count
                if idle >= self.mission_upload_timeout_s:
                    upload.error = "mission upload stalled/timeout"
                    fail_reason = upload.error
                elif (
                    upload.requested == 0
                    and idle >= self.mission_upload_retry_s
                    and upload.count_retries < self.mission_upload_max_retries
                ):
                    upload.count_retries += 1
                    upload.last_activity = now
                    retry = True
                elif (
                    upload.requested == 0
                    and upload.count_retries >= self.mission_upload_max_retries
                    and idle >= self.mission_upload_retry_s
                ):
                    upload.error = "mission upload handshake retry limit reached"
                    fail_reason = upload.error
            if fail_reason:
                self.event.emit({
                    "kind": "mission_upload", "sysid": sid,
                    "state": "failed", "reason": fail_reason,
                })
                return
            if retry and source in self.command_queues:
                self.command_queues[source].put(("mission_count", sid, count))
                self.event.emit({
                    "kind": "mission_upload", "sysid": sid,
                    "state": "retrying", "count": count,
                })
            if self._automation_wait(min(0.25, self.mission_upload_retry_s / 4.0)):
                return

    def load_mission(self, sysid, mission, start=False):
        """Upload a mission using MAVLink MISSION_COUNT/REQUEST(_INT) flow."""
        targets = self._action_targets(sysid)
        items = self._mission_items(mission)
        accepted = []
        for sid in targets:
            with self._vehicle_lock:
                vehicle = self.vehicles.get(int(sid))
                source = vehicle.source if vehicle else None
            if not source or source not in self.command_queues:
                self.event.emit({"kind": "mission_failed", "sysid": int(sid),
                                 "reason": "No active MAVLink input for vehicle"})
                continue
            with self._mission_lock:
                upload = MissionUpload(
                    int(sid), source, [dict(item) for item in items],
                    start_requested=bool(start),
                )
                self.mission_uploads[int(sid)] = upload
                upload_token = upload.started_mono
            self.command_queues[source].put(("mission_count", int(sid), len(items)))
            self._start_automation(
                f"mission-upload-{int(sid)}",
                lambda sid=int(sid), token=upload_token: self._watch_mission_upload(sid, token),
            )
            accepted.append(int(sid))
            self.event.emit({"kind": "mission_upload", "sysid": int(sid),
                             "state": "started", "count": len(items)})
        return accepted if isinstance(sysid, (list, tuple, set, frozenset)) or sysid in (None, "all", "*") else bool(accepted)

    def mission_status(self, sysid=None):
        with self._mission_lock:
            if sysid is None:
                return {sid: dict(vars(state)) for sid, state in self.mission_uploads.items()}
            state = self.mission_uploads.get(int(sysid))
            return None if state is None else dict(vars(state))

    @staticmethod
    def _param_matches(name: str, expected: float, actual: float) -> bool:
        # ArduPilot parameters are transported as float32. Integer-like role
        # parameters need a tight tolerance; formation offsets allow a little
        # float32 rounding.
        tol = 0.01 if name in {"FOLL_ENABLE", "FOLL_SYSID", *IDENTITY_PARAM_NAMES} else 0.05
        return abs(float(expected) - float(actual)) <= tol

    @staticmethod
    def _default_param_type(name: str) -> int:
        """Return the ArduPilot MAVLink type for role parameters.

        PARAM_VALUE is normally seen before a role transaction starts, but a
        fresh vehicle may not have advertised the parameter yet.  These
        defaults cover the AP_Follow declarations and avoid sending the
        integer parameters as REAL32 (which ArduPilot rejects).
        """

        # v1.6: FOLL_ALT_TYPE / FOLL_YAW_BEHAVE are AP_Int8 and FOLL_OPTIONS
        # is AP_Int16 in AP_Follow; they were previously sent as REAL32.
        if name in {*IDENTITY_PARAM_NAMES, "FOLL_SYSID", "FOLL_OPTIONS"}:
            return mavutil.mavlink.MAV_PARAM_TYPE_INT16
        if name in {"FOLL_ENABLE", "FOLL_OFS_TYPE", "FOLL_ALT_TYPE", "FOLL_YAW_BEHAVE"}:
            return mavutil.mavlink.MAV_PARAM_TYPE_INT8
        return mavutil.mavlink.MAV_PARAM_TYPE_REAL32

    def _param_type_for(self, sysid: int, name: str) -> int:
        with self._vehicle_lock:
            vehicle = self.vehicles.get(int(sysid))
            reported = vehicle.param_types.get(name) if vehicle else None
        # ArduPilot currently supports INT8/INT16/INT32/REAL32.  Ignore
        # unknown/unsupported values and use the role-specific safe default.
        supported = {
            mavutil.mavlink.MAV_PARAM_TYPE_INT8,
            mavutil.mavlink.MAV_PARAM_TYPE_INT16,
            mavutil.mavlink.MAV_PARAM_TYPE_INT32,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        }
        try:
            if int(reported) in supported:
                return int(reported)
        except (TypeError, ValueError):
            pass
        return self._default_param_type(name)

    def apply_role(self, sysid: int, role: str, leader_sysid: int = 0,
                   ofs_x: float = 0.0, ofs_y: float = 0.0, ofs_z: float = 0.0):
        role = role.lower().strip()
        if role == "follower":
            if leader_sysid in (None, 0):
                leader_sysid = self.auto_leader_sysid(exclude=int(sysid))
                if leader_sysid is None:
                    self.event.emit({"kind": "log", "text":
                                     f"SYSID {sysid}: no detected leader UAV"})
                    return False
            if leader_sysid <= 0 or leader_sysid == sysid:
                self.event.emit({"kind": "log", "text": f"SYSID {sysid}: invalid leader SYSID {leader_sysid}"})
                return False
            # Keep FOLL_ENABLE last. Python dictionaries preserve insertion order.
            expected = {
                "FOLL_SYSID": float(leader_sysid),
                "FOLL_OFS_X": float(ofs_x),
                "FOLL_OFS_Y": float(ofs_y),
                "FOLL_OFS_Z": float(ofs_z),
                "FOLL_ENABLE": 1.0,
            }
        else:
            expected = {"FOLL_ENABLE": 0.0}

        with self._role_lock:
            self._role_overrides[int(sysid)] = (role, int(leader_sysid or 0))

        with self._vehicle_lock:
            vehicle = self.vehicles.get(sysid)
            source = vehicle.source if vehicle else None
        if not source or source not in self.command_queues:
            self.event.emit({"kind": "role_failed", "sysid": sysid, "reason": "No active MAVLink input for vehicle"})
            return False

        # FIX v1.11: do not restart an identical in-flight transaction.  The
        # GUI leader-combobox auto-apply is debounced but can still call this
        # repeatedly for the same target; each restart reset the step timers,
        # which a two-step leader/standalone transaction survives but a
        # six-step follower transaction may never finish.
        superseded = False
        with self._role_lock:
            existing = self.role_checks.get(sysid)
            if (
                existing is not None
                and existing.source == source
                and existing.role == role
                and existing.leader_sysid == int(leader_sysid)
                and existing.expected == expected
            ):
                # Same transaction already running; let it finish untouched.
                return True
            if existing is not None:
                superseded = True

            check = RoleVerification(
                sysid=sysid, role=role, leader_sysid=int(leader_sysid),
                source=source, expected=expected.copy()
            )
            # Force the first sequential probe immediately in the worker.
            check.last_read = 0.0
            check.last_set = 0.0
            self.role_checks[sysid] = check

        if superseded:
            self.event.emit({
                "kind": "log",
                "text": f"SYSID {sysid}: superseding in-flight role verification; "
                        f"restarting ({role.upper()})"
            })

        self.event.emit({
            "kind": "role_status", "sysid": sysid, "state": "applying",
            "text": "Verifying vehicle identity..."
        })
        self.event.emit({
            "kind": "log",
            "text": f"SYSID {sysid}: sequential role transaction started ({role.upper()})"
        })
        return True

    def _process_role_param(self, sysid: int, name: str, value: float, source: str):
        completed = None
        status = None
        log_text = None
        with self._role_lock:
            check = self.role_checks.get(sysid)
            if check is None or check.source != source:
                return

            current = check.current_name()
            if current is None:
                return

            # Ignore unrelated PARAM_VALUE traffic while a sequential role
            # transaction is in progress. Only the current step may advance it.
            if name != current:
                return

            matched = False
            if name in IDENTITY_PARAM_NAMES:
                check.identity_value = float(value)
                matched = self._param_matches(name, float(sysid), float(value))
                if matched:
                    check.identity_ok = True
            else:
                matched = self._param_matches(name, check.expected[name], value)
                if matched:
                    check.confirmed[name] = float(value)

            if matched:
                seq = check.sequence()
                done = len(check.confirmed) + (1 if check.identity_ok else 0)
                total = len(seq)
                log_text = f"SYSID {sysid}: CONFIRMED {name}={float(value):g} ({done}/{total})"
                check.step_started = time.monotonic()
                check.last_set = 0.0
                check.last_read = 0.0
                check.attempts = 0
                check.mismatch_value = None

                next_name = check.current_name()
                if next_name is None:
                    completed = self.role_checks.pop(sysid)
                else:
                    status = f"Confirmed {name}; verifying {next_name} ({done + 1}/{total})"
            else:
                check.mismatch_value = float(value)
                if name in IDENTITY_PARAM_NAMES:
                    expected_value = float(sysid)
                else:
                    expected_value = check.expected[name]
                status = f"{name}: got {float(value):g}, need {float(expected_value):g}; retrying"

        if log_text:
            self.event.emit({"kind": "log", "text": log_text})
        if status:
            self.event.emit({
                "kind": "role_status", "sysid": sysid,
                "state": "verifying", "text": status
            })
        if completed is not None:
            elapsed = max(0.0, time.monotonic() - completed.started)
            self.event.emit({
                "kind": "role_verified",
                "sysid": sysid,
                "role": completed.role,
                "leader_sysid": completed.leader_sysid,
                "elapsed": elapsed,
                "expected": completed.expected.copy(),
                "identity": completed.identity_value,
            })
            if completed.role == "follower":
                # FOLL_ENABLE is the AP_Follow enable flag.  ArduPilot hides
                # the remaining FOLL_* group from parameter browsers while it
                # is zero, so apply the optional profile only after the core
                # role transaction has confirmed FOLL_ENABLE=1.  These writes
                # are best-effort: older firmware may omit one of the newer
                # tuning parameters, but the required target/offset role is
                # already verified above.
                self._queue_follow_profile(completed.sysid)
                # FOLL_ENABLE is deliberately the final verified parameter.
                # Do not enter FOLLOW here: ArduCopter's Follow mode is not
                # armable, so an automatic mode switch would make the next
                # ARM command fail.  The explicit swarm/follow action enters
                # FOLLOW after the vehicle has been armed (and, when used by
                # the swarm runner, after takeoff).
                self.event.emit({
                    "kind": "role_status", "sysid": completed.sysid,
                    "state": "verified",
                    "text": "Follower role verified; press START FOLLOW after arming and takeoff",
                })

    def _queue_follow_profile(self, sysid: int, profile=None):
        """Write the standard ArduPilot Follow profile after enabling it.

        The writes go through the normal per-vehicle command queue, which
        keeps the operation valid for UDPPCI and serial inputs.  A readback
        is requested for each item so the GUI refreshes its visible parameter
        state after Mission Planner would normally require a parameter refresh.
        """
        values = dict(profile or self.follow_profile)
        with self._vehicle_lock:
            vehicle = self.vehicles.get(int(sysid))
            source = vehicle.source if vehicle else None
        if not source or source not in self.command_queues:
            self.event.emit({
                "kind": "follow_profile_failed", "sysid": int(sysid),
                "reason": "No active MAVLink input for vehicle",
            })
            return False
        for name, value in values.items():
            self.command_queues[source].put(("param_set", int(sysid), name, float(value)))
            self.command_queues[source].put(("param_read", int(sysid), name))
        self.event.emit({
            "kind": "follow_profile", "sysid": int(sysid),
            "state": "queued", "parameters": values.copy(),
        })
        return True

    def _service_role_verifications(self, label: str, send_param_set, send_param_read):
        """Perform one low-bandwidth, sequential parameter transaction per vehicle.

        At most one role parameter per vehicle is in-flight. MAV_SYSID is read
        first, with an automatic SYSID_THISMAV fallback for older firmware. Each FOLL_* value is then PARAM_SET and confirmed before the next
        parameter is attempted. FOLL_ENABLE is always last for Followers.
        """
        now = time.monotonic()
        actions = []
        failures = []

        with self._role_lock:
            for sid, check in list(self.role_checks.items()):
                if check.source != label:
                    continue

                current = check.current_name()
                if current is None:
                    continue

                # Overall timeout is deliberately generous for a low-bandwidth
                # telemetry radio.  FIX v1.11: the budget now scales with the
                # number of sequential steps -- a follower transaction is six
                # probes and must not share the flat 35 s budget of a
                # two-step leader/standalone transaction (72 s for followers).
                total_budget = max(35.0, 12.0 * (len(check.expected) + 1))
                total_age = now - check.started
                step_age = now - check.step_started
                if total_age >= total_budget or step_age >= 10.0 or check.attempts >= 8:
                    total_steps = len(check.expected) + 1
                    done = len(check.confirmed) + (1 if check.identity_ok else 0)
                    if current in IDENTITY_PARAM_NAMES:
                        expected_value = float(sid)
                    else:
                        expected_value = check.expected[current]
                    details = (
                        f"step {done + 1}/{total_steps}: {current} "
                        f"expected {expected_value:g}"
                    )
                    if check.mismatch_value is not None:
                        details += f", last read {check.mismatch_value:g}"
                    else:
                        # No PARAM_VALUE for this step was ever observed: the
                        # command (or its reply) is not reaching the gateway.
                        details += ", no PARAM_VALUE readback received for this step"
                    if check.send_errors:
                        details += (
                            f", {check.send_errors} send error(s) "
                            f"(command path down or no learned peer)"
                        )
                    failures.append((sid, details))
                    self.role_checks.pop(sid, None)
                    continue

                # Identity: prefer MAV_SYSID (ArduPilot 4.7+). If there is no
                # PARAM_VALUE after three probes, retry the same identity step
                # with legacy SYSID_THISMAV for older firmware/simulators.
                if current in IDENTITY_PARAM_NAMES:
                    if (
                        current == IDENTITY_PARAM_PRIMARY
                        and check.attempts >= 3
                        and check.mismatch_value is None
                    ):
                        check.identity_name = IDENTITY_PARAM_LEGACY
                        check.step_started = now
                        check.last_read = 0.0
                        check.attempts = 0
                        actions.append((sid, "identity_fallback", check.identity_name, None, 0))
                        continue
                    if now - check.last_read >= 0.7:
                        check.last_read = now
                        check.attempts += 1
                        actions.append((sid, "read", current, None, check.attempts))
                    continue

                # For a role parameter, SET no faster than every 1.0s. After SET,
                # a named readback is requested after 250ms if the PARAM_VALUE ACK
                # has not already arrived. This avoids burst traffic on RFD900.
                if now - check.last_set >= 1.0:
                    check.last_set = now
                    check.last_read = now
                    check.attempts += 1
                    actions.append((sid, "set", current, check.expected[current], check.attempts))
                elif now - check.last_read >= 0.25:
                    check.last_read = now
                    actions.append((sid, "read", current, None, check.attempts))

        for sid, action, name, value, attempt in actions:
            try:
                if action == "identity_fallback":
                    self.event.emit({
                        "kind": "log",
                        "text": f"VERIFY {label} SYSID {sid}: MAV_SYSID unavailable; "
                                f"falling back to SYSID_THISMAV"
                    })
                    send_param_read(int(sid), name)
                    self.event.emit({
                        "kind": "log",
                        "text": f"VERIFY {label} SYSID {sid}: READ {name} attempt 1"
                    })
                    with self._role_lock:
                        pending = self.role_checks.get(sid)
                        if pending is not None:
                            pending.last_read = time.monotonic()
                            pending.attempts = 1
                elif action == "set":
                    # Pass the vehicle's advertised/native AP_Param type.
                    # ArduPilot rejects a PARAM_SET whose type differs from
                    # the stored parameter (notably FOLL_SYSID: INT16).
                    param_type = self._param_type_for(int(sid), name)
                    send_param_set(
                        int(sid), name, float(value),
                        param_type,
                    )
                    self.event.emit({
                        "kind": "log",
                        "text": f"VERIFY {label} SYSID {sid}: SET {name}={float(value):g} "
                                f"type={param_type} attempt {attempt}"
                    })
                else:
                    send_param_read(int(sid), name)
                    if attempt <= 2 or attempt % 3 == 0:
                        self.event.emit({
                            "kind": "log",
                            "text": f"VERIFY {label} SYSID {sid}: READ {name} attempt {attempt}"
                        })
            except Exception as e:
                # FIX v1.11: a transport-level failure (typically "no learned
                # UDP peer for SYSID n") is NOT a value mismatch.  Count it so
                # the failure reason can distinguish a dead command path from
                # a rejected value.
                with self._role_lock:
                    pending = self.role_checks.get(sid)
                    if pending is not None:
                        pending.send_errors += 1
                self.event.emit({
                    "kind": "log",
                    "text": f"VERIFY {label} SYSID {sid} {name} ERROR: {e}"
                })

        for sid, reason in failures:
            self.event.emit({
                "kind": "role_failed", "sysid": sid,
                "reason": "Sequential role verification failed: " + reason
            })

    @staticmethod
    def _is_vehicle_source(sid) -> bool:
        """Return whether a MAVLink source ID can represent a vehicle.

        The gateway is intentionally one-way for telemetry.  Mission Planner
        command packets that arrive on a UDP input are ignored here and are
        never bridged to a radio or another laptop.  This also prevents a GCS
        heartbeat from being learned as a vehicle peer.
        """

        try:
            sid = int(sid)
        except (TypeError, ValueError):
            return False
        return sid > 0 and sid not in GCS_SOURCE_SYSIDS

    def _frame_was_seen(self, raw: bytes, label: str, remember: bool = True) -> bool:
        """Deduplicate the same MAVLink frame arriving on two input paths.

        A lead vehicle can be visible through Starlink and a local RFD link at
        the same time.  Forwarding both copies makes every downstream GCS see
        duplicates and causes unnecessary processing.  The cache is bounded by
        age and stores a digest rather than packet bytes.
        """

        if not raw:
            return False
        now = time.monotonic()
        # MAVLink sequence numbers are per-channel.  The same vehicle frame
        # can therefore arrive over Starlink and RFD900 with different seq
        # bytes.  Normalize only the fingerprint; the original raw frame is
        # still forwarded unchanged.  Strip a MAVLink 2 signature from the
        # fingerprint as well, since a routed copy can be signed per channel.
        if raw[0] == 0xFE and len(raw) >= 8:
            fingerprint = bytearray(raw[:-2])
            fingerprint[2] = 0
        elif raw[0] == 0xFD and len(raw) >= 12:
            signed = bool(raw[2] & 0x01) and len(raw) >= 25
            fingerprint = bytearray(raw[:-15] if signed else raw[:-2])
            fingerprint[2] &= 0xFE  # Signing flag is channel-specific too.
            fingerprint[4] = 0
        else:
            fingerprint = raw
        normalized_key = b"N" + hashlib.blake2s(fingerprint, digest_size=16).digest()
        exact_key = b"E" + hashlib.blake2s(raw, digest_size=16).digest()
        with self._frame_lock:
            normalized_previous = self._frame_cache.get(normalized_key)
            exact_previous = self._frame_cache.get(exact_key)
            if exact_previous is not None and now - exact_previous[0] <= self.duplicate_window_s:
                return True
            if (
                normalized_previous is not None
                and normalized_previous[1] != label
                and now - normalized_previous[0] <= self.duplicate_window_s
            ):
                return True
            if not remember:
                return False
            cache = self._frame_cache
            seen = (now, label)
            cache[normalized_key] = cache[exact_key] = seen
            if normalized_previous is not None:
                cache.move_to_end(normalized_key)
            if exact_previous is not None:
                cache.move_to_end(exact_key)
            # Expire in arrival order. Avoid a full dictionary rebuild and
            # bound memory during bursts of unique packets.
            cutoff = now - self.duplicate_window_s
            while cache and (len(cache) > self._frame_cache_limit
                             or next(iter(cache.values()))[0] < cutoff):
                cache.popitem(last=False)
        return False

    def _note_follow_skip(self, leader, sid, reason):
        """Log, once per cause, why leader position is not reaching a follower."""
        key = (int(leader), int(sid), reason)
        with self._follow_flow_lock:
            if key in self._follow_skip_logged:
                return
            self._follow_skip_logged.add(key)
        self.event.emit({
            "kind": "log",
            "text": f"FOLLOW: leader {leader} position NOT forwarded to SYSID {sid}: {reason}",
        })

    def _forward_follow_telemetry(self, leader_sysid: int, label: str,
                                  msg, raw: bytes, source_addr=None):
        """Deliver leader position frames to followers on distinct links.

        ArduPilot FOLLOW consumes the leader's ``GLOBAL_POSITION_INT`` (or
        ``FOLLOW_TARGET``) as a vehicle-to-vehicle message.  A router that
        only fans telemetry out to Mission Planner leaves the follower with
        no target even though both aircraft appear in the GCS.  The original
        frame is queued for every configured follower so its source SYSID
        and sequence number stay intact.

        v1.18: reads only the fields it needs (no per-frame Vehicle copies),
        caps the per-link backlog so stale positions are never replayed, and
        reports once why a configured follower is being skipped instead of
        failing silently.
        """
        if not self.follow_telemetry_forwarding:
            return
        if msg.get_type() not in {"GLOBAL_POSITION_INT", "FOLLOW_TARGET"}:
            return
        leader_sysid = int(leader_sysid)
        with self._vehicle_lock:
            candidates = [
                (int(sid), str(v.mode).upper(),
                 v.params.get("FOLL_ENABLE", 0.0), v.params.get("FOLL_SYSID", 0.0),
                 v.source, v.source_addr)
                for sid, v in self.vehicles.items() if int(sid) != leader_sysid
            ]
        with self._role_lock:
            overrides = dict(self._role_overrides)
        now = time.monotonic()
        for sid, mode, enable, foll_sysid, target_source, target_addr in candidates:
            try:
                override = overrides.get(sid, (None, 0))
                configured = (
                    mode == "FOLLOW"
                    or (float(enable) > 0.5
                        and int(round(float(foll_sysid))) == leader_sysid)
                    or (override[0] == "follower"
                        and int(override[1]) == leader_sysid)
                )
            except (TypeError, ValueError):
                configured = False
            if not configured:
                continue
            shared = (
                (source_addr is not None and target_addr == source_addr)
                or (source_addr is None and target_source == label)
            )
            with self._follow_flow_lock:
                force_forward = (leader_sysid, sid) in self._follow_force_forward
            if shared and self.follow_assume_hub_fanout and not force_forward:
                self._note_follow_skip(
                    leader_sysid, sid,
                    "leader and follower share one ingress endpoint, so a hub is "
                    "assumed to fan out (automatic FOLLOW overrides this; set "
                    "MAVLINK_FOLLOW_ASSUME_HUB_FANOUT=0 to always forward)")
                continue
            if not target_source or target_source not in self.command_queues:
                self._note_follow_skip(leader_sysid, sid, "follower has no active input")
                continue
            pending_key = (target_source, leader_sysid)
            pair = (leader_sysid, sid)
            with self._follow_flow_lock:
                if pending_key in self._follow_pending_raw:
                    self.forward_stats["follow_coalesced"] += 1
                self._follow_pending_raw[pending_key] = (sid, bytes(raw))
                previous = self._follow_flow.get(pair)
                self._follow_flow[pair] = now
                # v1.6: smoothed leader-feed interval for the GUI health column.
                if previous is not None:
                    dt = min(max(now - previous, 1e-3), 10.0)
                    old = self._follow_feed_dt.get(pair)
                    self._follow_feed_dt[pair] = dt if old is None else 0.85 * old + 0.15 * dt
            self.forward_stats["follow_forwarded"] += 1

    def follow_feed_status(self):
        """Leader-position feed per follower: ``{follower: (leader, age_s, rate_hz)}``.

        ``age_s`` is the time since the newest leader GLOBAL_POSITION_INT /
        FOLLOW_TARGET frame was queued toward the follower's link and
        ``rate_hz`` a smoothed delivery rate (None until two frames arrived).
        Read-only diagnostics; the GUI shows them on the follower's UAV card.
        """
        now = time.monotonic()
        with self._follow_flow_lock:
            flows = dict(self._follow_flow)
            intervals = dict(self._follow_feed_dt)
        result = {}
        for (leader, follower), last in flows.items():
            age = max(0.0, now - last)
            dt = intervals.get((leader, follower))
            rate = (1.0 / dt) if dt else None
            current = result.get(int(follower))
            if current is None or age < current[1]:
                result[int(follower)] = (int(leader), age, rate)
        return result

    @staticmethod
    def _ground_distance_m(lat1, lon1, lat2, lon2):
        """Great-circle distance in metres (haversine)."""
        p1, p2 = math.radians(lat1), math.radians(lat2)
        dp = p2 - p1
        dl = math.radians(lon2 - lon1)
        a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
        return 2 * 6371000.0 * math.asin(min(1.0, math.sqrt(a)))

    def _follow_preflight(self, leader, targets, wait_s=6.0):
        """Return ``{sid: [problems]}`` that would stop a follower following.

        Checks, without ever blocking FOLLOW itself, that (1) the leader's
        position is actually being delivered on the follower's link and
        (2) the follower is inside FOLL_DIST_MAX.  These were previously
        invisible: the follower simply entered FOLLOW and sat still.
        """
        leader = int(leader)
        with self._follow_flow_lock:
            self._follow_skip_logged.clear()
        deadline = time.monotonic() + max(0.0, float(wait_s))
        while True:
            now = time.monotonic()
            snapshots = self.detected_uavs()
            leader_v = snapshots.get(leader)
            with self._follow_flow_lock:
                flow = dict(self._follow_flow)
            problems = {}
            for sid in targets:
                sid = int(sid)
                issues = []
                follower = snapshots.get(sid)
                if follower is None:
                    issues.append("follower not detected")
                elif leader_v is None:
                    issues.append(f"leader {leader} not detected")
                else:
                    shared = (
                        (leader_v.source_addr is not None
                         and leader_v.source_addr == follower.source_addr)
                        or (leader_v.source_addr is None
                            and leader_v.source == follower.source)
                    )
                    last = flow.get((leader, sid))
                    delegated = shared and self.follow_assume_hub_fanout
                    if not delegated and (last is None or now - last > 2.0):
                        issues.append("leader position is not reaching the follower link")
                    if None not in (leader_v.lat, leader_v.lon, follower.lat, follower.lon):
                        dist = self._ground_distance_m(
                            leader_v.lat, leader_v.lon, follower.lat, follower.lon)
                        limit = float(follower.params.get(
                            "FOLL_DIST_MAX", self.follow_profile.get("FOLL_DIST_MAX", 100.0)))
                        if limit > 0 and dist > limit:
                            issues.append(
                                f"{dist:.0f} m from leader, beyond FOLL_DIST_MAX={limit:g} m "
                                "(AP_Follow treats the target as lost)")
                if issues:
                    problems[sid] = issues
            # Distance problems cannot clear by waiting; only wait for delivery.
            waiting = any(
                any("not reaching" in i for i in issues) for issues in problems.values()
            )
            if not waiting or time.monotonic() >= deadline or self._automation_cancelled():
                return problems
            self._automation_wait(0.25)

    def _report_follow_preflight(self, leader, targets):
        problems = self._follow_preflight(leader, targets)
        for sid, issues in sorted(problems.items()):
            self.event.emit({
                "kind": "log",
                "text": f"FOLLOW WARNING SYSID {sid} -> leader {leader}: " + "; ".join(issues),
            })
        return problems

    def _force_follow_forwarding(self, leader, targets):
        """Force leader position frames onto each follower's command path.

        This is intentionally scoped to automatic FOLLOW workflows.  It fixes
        the common Starlink/UDP-multiplexer case where several SYSIDs arrive
        from one upstream endpoint but that endpoint does not itself fan leader
        telemetry back to the other vehicle.  Clearing the previous timestamp
        also makes the subsequent preflight wait for a *fresh* leader frame.
        """
        leader = int(leader)
        with self._follow_flow_lock:
            for sid in targets:
                pair = (leader, int(sid))
                self._follow_force_forward.add(pair)
                self._follow_flow.pop(pair, None)
                self._follow_feed_dt.pop(pair, None)
                self._follow_skip_logged = {
                    item for item in self._follow_skip_logged
                    if not (item[0] == leader and item[1] == int(sid))
                }

    def _request_leader_position_rate(self, leader):
        """Ask the leader to stream GLOBAL_POSITION_INT at the follow rate.

        AP_Follow on the follower can only be as smooth as the leader position
        it receives, and that rate otherwise depends on whatever stream rates
        Mission Planner requested on the leader's link (often 2-4 Hz).  This
        sends one MAV_CMD_SET_MESSAGE_INTERVAL to the leader - a telemetry
        setting, never a mode/arm/flight command.  MAVLINK_FOLLOW_LEADER_HZ
        sets the rate (default 10 Hz); 0 leaves the stream rates untouched.
        A later Mission Planner stream-rate request on the same link replaces
        it, exactly as for any other message interval.
        """
        try:
            rate = float(self.follow_leader_rate_hz)
        except (TypeError, ValueError):
            rate = 0.0
        if rate <= 0.0:
            return False
        leader = int(leader)
        now = time.monotonic()
        with self._follow_flow_lock:
            last = self._follow_rate_requested.get(leader, -1e9)
            if now - last < 5.0:
                return True  # one request per workflow start is enough
            self._follow_rate_requested[leader] = now
        interval_us = int(round(1e6 / rate))
        if not self.set_message_interval(leader, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, interval_us):
            return False
        self.event.emit({
            "kind": "log",
            "text": f"FOLLOW: requested leader SYSID {leader} position "
                    f"(GLOBAL_POSITION_INT) at {rate:g} Hz for the follower feed",
        })
        return True

    def _release_follow_forwarding(self, followers):
        follower_ids = {int(sid) for sid in followers}
        with self._follow_flow_lock:
            self._follow_force_forward = {
                pair for pair in self._follow_force_forward
                if pair[1] not in follower_ids
            }
            for pair in list(self._follow_flow):
                if pair[1] in follower_ids:
                    self._follow_flow.pop(pair, None)
                    self._follow_feed_dt.pop(pair, None)

    def _prepare_follow_distance_limits(self, leader, targets, timeout=10.0):
        """Increase FOLL_DIST_MAX when current leader separation requires it.

        AP_Follow treats a leader farther than FOLL_DIST_MAX as lost.  For an
        already-flying mission leader, the follower can therefore arm, take
        off, enter FOLLOW, and simply hold.  Raise only the affected follower's
        limit, use a 20%/25 m margin, cap the automatic change at ArduPilot's parameter limit, and require a
        PARAM_VALUE readback before allowing FOLLOW mode.

        Returns ``{sysid: [problems]}``; an empty mapping is ready to proceed.
        """
        leader = int(leader)
        snapshots = self.detected_uavs()
        leader_v = snapshots.get(leader)
        problems = {}
        requested = {}
        if leader_v is None:
            return {int(sid): [f"leader {leader} not detected"] for sid in targets}

        for sid in targets:
            sid = int(sid)
            follower = snapshots.get(sid)
            issues = []
            if follower is None:
                issues.append("follower not detected")
            elif None in (leader_v.lat, leader_v.lon, follower.lat, follower.lon):
                issues.append("leader/follower position unavailable")
            else:
                dist = self._ground_distance_m(
                    leader_v.lat, leader_v.lon, follower.lat, follower.lon
                )
                try:
                    current = float(follower.params.get(
                        "FOLL_DIST_MAX", self.follow_profile.get("FOLL_DIST_MAX", 100.0)
                    ))
                except (TypeError, ValueError):
                    current = float(self.follow_profile.get("FOLL_DIST_MAX", 100.0))

                # A non-positive value is treated as unrestricted by this
                # workflow; otherwise enlarge only when the leader is outside
                # the currently confirmed radius.
                if current > 0.0 and dist > current:
                    margin = max(25.0, dist * 0.20)
                    desired = math.ceil((dist + margin) / 10.0) * 10.0
                    desired = max(current, desired)
                    if desired > float(self.follow_dist_cap):
                        issues.append(
                            f"leader is {dist:.0f} m away; required FOLL_DIST_MAX "
                            f"{desired:.0f} m exceeds automatic safety cap "
                            f"{self.follow_dist_cap:.0f} m"
                        )
                    elif self.queue_param_set(sid, "FOLL_DIST_MAX", desired):
                        self.queue_param_read(sid, "FOLL_DIST_MAX")
                        requested[sid] = desired
                        self.event.emit({
                            "kind": "follow_profile", "sysid": sid,
                            "state": "distance_override",
                            "leader": leader, "distance_m": dist,
                            "FOLL_DIST_MAX": desired,
                        })
                    else:
                        issues.append("could not queue FOLL_DIST_MAX override")
            if issues:
                problems[sid] = issues

        if problems or not requested:
            return problems

        deadline = time.monotonic() + max(2.0, float(timeout))
        last_retry = {}
        pending = set(requested)
        while pending and time.monotonic() < deadline and not self._automation_cancelled():
            snapshots = self.detected_uavs()
            now = time.monotonic()
            for sid in list(pending):
                vehicle = snapshots.get(sid)
                try:
                    actual = None if vehicle is None else float(
                        vehicle.params.get("FOLL_DIST_MAX")
                    )
                except (TypeError, ValueError):
                    actual = None
                desired = requested[sid]
                if actual is not None and actual >= desired - 0.5:
                    pending.discard(sid)
                    self.event.emit({
                        "kind": "follow_profile", "sysid": sid,
                        "state": "distance_verified",
                        "FOLL_DIST_MAX": actual,
                    })
                    continue
                if now - last_retry.get(sid, -99.0) >= 1.5:
                    self.queue_param_set(sid, "FOLL_DIST_MAX", desired)
                    self.queue_param_read(sid, "FOLL_DIST_MAX")
                    last_retry[sid] = now
            if pending:
                self._automation_wait(0.25)

        for sid in sorted(pending):
            vehicle = self.detected_uav(sid)
            actual = None if vehicle is None else vehicle.params.get("FOLL_DIST_MAX")
            problems.setdefault(sid, []).append(
                f"FOLL_DIST_MAX override not confirmed (wanted {requested[sid]:g}, "
                f"readback {actual!r})"
            )
        return problems

    def _follower_formation_offsets(self, leader, targets):
        """Distinct (x, y, z) offset per follower.

        Stored plan offsets win, then offsets already on the vehicle, and an
        all-zero result falls back to 10 m east slots so followers never
        stack on the leader or on each other.
        """
        snapshots = self.detected_uavs()
        planned = (getattr(self, "swarm_plan", None) or {}).get("offsets", {})
        result = {}
        for index, sid in enumerate(targets, start=1):
            vehicle = snapshots.get(int(sid))
            stored = planned.get(int(sid), {})

            params = vehicle.params if vehicle else {}
            x, y, z = (
                float(stored[axis] if axis in stored else params.get(param, 0.0))
                for axis, param in (("x", "FOLL_OFS_X"), ("y", "FOLL_OFS_Y"), ("z", "FOLL_OFS_Z"))
            )
            if abs(x) < 0.01 and abs(y) < 0.01 and abs(z) < 0.01:
                y = 10.0 * index
            result[int(sid)] = (x, y, z)
        return result

    @staticmethod
    def _source_identity(label: str, source_addr=None):
        """Return a stable identity for one ingress stream.

        UDP source ports are part of the stream identity.  ``Vehicle.source``
        remains the configured input label so command queues and the GUI keep
        their existing API, while this private key prevents two UDP peers on
        one listening socket from interleaving telemetry for one SYSID.
        """

        # Network listeners need the endpoint component.  Without it, two
        # UDP peers carrying the same SYSID would be merged into one source
        # stream and the source hold-time could not suppress duplicate or
        # stale packets from the inactive connection.  Serial inputs have no
        # address and therefore retain their label-only identity.
        if source_addr is not None and str(label).upper().startswith(("UDP:", "UDPPCI:")):
            try:
                return (str(label), str(source_addr[0]), int(source_addr[1]))
            except (TypeError, ValueError, IndexError):
                pass
        return (str(label),)

    def _allow_forward(self, sid: int, route: FanoutRoute, now: float, msg_type=None) -> bool:
        """Consume one token from the optional per-route downstream budget.

        Protocol frames (``RATE_LIMIT_EXEMPT_TYPES``) always pass and do not
        consume a token, so a bounded stream only thins periodic telemetry.
        """

        rate = route.rate_hz if route.rate_hz > 0.0 else self.default_fanout_rate_hz
        if rate <= 0.0 or msg_type in RATE_LIMIT_EXEMPT_TYPES:
            return True
        key = (int(sid), route.host, int(route.port))
        # A two-second burst allows a normal telemetry burst (e.g. HEARTBEAT +
        # GLOBAL_POSITION_INT) after an idle period without increasing the
        # sustained packet rate.
        burst = max(1.0, min(20.0, rate * 2.0))
        with self._route_lock:
            bucket = self._rate_buckets.get(key)
            if bucket is None:
                bucket = _RateBucket(tokens=burst, last=now)
                self._rate_buckets[key] = bucket
            else:
                bucket.tokens = min(burst, bucket.tokens + max(0.0, now - bucket.last) * rate)
                bucket.last = now
            if bucket.tokens < 1.0:
                return False
            bucket.tokens -= 1.0
            return True

    def _record_sequence(self, sid: int, cid: int, label: str, msg, source_addr=None, *, identity=None):
        """Record one accepted frame and estimate sequence-number loss.

        MAVLink sequence numbers are eight-bit counters.  A forward jump of
        ``N`` (up to half the counter range) implies ``N - 1`` frames were not
        observed on this ingress stream.  Backward/large jumps are counted as
        out-of-order/reset observations and do not inflate the loss estimate.
        The method returns ``(lost, out_of_order)`` for the per-vehicle row.

        This is intentionally an observation metric, not RF packet-loss truth:
        a frame may be delayed, filtered upstream, or lost after the gateway
        received it.  The ingress identity is part of the key because
        Starlink/RFD900 channels and independent UDP peers maintain separate
        MAVLink sequence counters.
        """

        try:
            seq = int(msg.get_seq()) & 0xFF
        except (AttributeError, TypeError, ValueError):
            # A custom/non-MAVLink message without a sequence number still
            # counts as received, but cannot contribute to the gap estimate.
            with self._metrics_lock:
                self.receive_stats["received"] += 1
            return 0, 0

        key = (int(sid), int(cid), identity or self._source_identity(label, source_addr))
        lost = 0
        out_of_order = 0
        with self._metrics_lock:
            self.receive_stats["received"] += 1
            previous = self._sequence_state.get(key)
            if previous is None:
                self._sequence_state[key] = {"last": seq}
                return 0, 0

            delta = (seq - int(previous["last"])) & 0xFF
            if delta == 0:
                # A distinct payload using a repeated sequence is unusual but
                # can occur after a sender restart; do not call it packet loss.
                out_of_order = 1
            elif delta <= 127:
                lost = max(0, delta - 1)
            else:
                # Delayed frames and sender restarts move backward in the
                # modulo-256 sequence space.  Keep the stream alive while
                # avoiding a huge, misleading loss count.
                out_of_order = 1
            # Do not move the high-water mark backward.  A delayed frame
            # arriving after this one should not make the next normal frame
            # look like a 100+ packet loss burst.
            if delta <= 127:
                previous["last"] = seq
            self.receive_stats["sequence_lost"] += lost
            self.receive_stats["sequence_out_of_order"] += out_of_order
        return lost, out_of_order

    @staticmethod
    def _loss_percent(received: int, sequence_lost: int) -> float:
        """Return the observed MAVLink sequence-gap percentage."""

        denominator = int(received) + int(sequence_lost)
        if denominator <= 0:
            return 0.0
        return 100.0 * float(sequence_lost) / float(denominator)

    @staticmethod
    def _route_host_items(peer_host):
        """Split a route host field: ``"127.0.0.1, 192.168.1.50"`` -> two hosts."""
        return [
            item.strip() for item in str(peer_host).replace(";", ",").split(",")
            if item.strip()
        ]

    @staticmethod
    def route_label(sid) -> str:
        """``ALL UAVs`` for the ALL route, ``SYSID n`` otherwise (for logs)."""
        return "ALL UAVs" if int(sid) == ALL_UAVS_SYSID else f"SYSID {int(sid)}"

    @staticmethod
    def _gcs_bind_host(peer_host: str) -> str:
        """Bind localhost GCS routes to loopback; remote routes to all IPv4 interfaces."""
        items = Gateway._route_host_items(peer_host) or ["127.0.0.1"]
        if all(item.lower() == "localhost" or item.startswith("127.") for item in items):
            return "127.0.0.1"
        return "0.0.0.0"

    @staticmethod
    def _gcs_allowed_hosts(peer_host: str, port: int):
        """Resolve the configured Mission Planner peer(s) to an IPv4 allow-set.

        A network item (``192.168.1.0/24``) stays an ``IPv4Network``; see
        :meth:`_gcs_peer_allowed`.  ``None`` means any source inside
        ``MAVLINK_GCS_ALLOWED_NETS`` (route host ``0.0.0.0``).  An empty set
        means nothing resolved (fail closed).
        """
        items = Gateway._route_host_items(peer_host)
        if any(item in {"0.0.0.0", "*"} for item in items):
            return None
        allowed = set()
        for item in items:
            if "/" in item:
                # One whole network: 'Allow second laptop' opens the network
                # of the selected GCS host interface this way.
                try:
                    allowed.add(ipaddress.IPv4Network(item, strict=False))
                except ValueError:
                    pass
                continue
            try:
                allowed.add(str(ipaddress.IPv4Address(item)))
                continue
            except ValueError:
                pass  # Hostname. Resolve only non-literal addresses.
            try:
                allowed.update(
                    str(info[4][0])
                    for info in socket.getaddrinfo(
                        item, int(port), socket.AF_INET, socket.SOCK_DGRAM
                    )
                )
            except (OSError, ValueError, OverflowError):
                # One laptop name that does not resolve must not lock the
                # others out; if none resolves the route fails closed and
                # _get_gcs_socket surfaces the error.
                continue
        return allowed

    @staticmethod
    def _gcs_peer_allowed(host, allowed_hosts) -> bool:
        """True when ``host`` is an allowed IP or inside an allowed network."""
        host = str(host)
        if host in allowed_hosts:
            return True
        try:
            address = ipaddress.IPv4Address(host)
        except ValueError:
            return False
        return any(
            isinstance(item, ipaddress.IPv4Network) and address in item
            for item in allowed_hosts
        )

    def _announce_gcs_peer(self, route_key, sock, peer, count=1):
        try:
            local_port = sock.getsockname()[1]
        except OSError:
            return
        self.event.emit({
            "kind": "log",
            "text": f"Mission Planner UDPCl registered: {self.route_label(route_key[0])} <- "
                    f"{peer[0]}:{peer[1]} via router local UDP {local_port} "
                    f"(client {count}/{self.gcs_max_clients})",
        })

    def _service_gcs_peers(self, route_key, sock, now=None, *, heartbeat=False):
        """Expire quiet clients. Pending local probes only receive heartbeats."""
        now = time.monotonic() if now is None else now
        expired = []
        with self._output_lock:
            if self.stop_evt.is_set() or self.output_socks.get(route_key) is not sock:
                return []
            peers = self._gcs_peers.get(route_key, {})
            pending = self._gcs_probes.get(route_key)
            if not peers and not pending:
                return []
            if pending:
                for peer, expires in list(pending.items()):
                    if now >= expires:
                        del pending[peer]
                if not pending:
                    self._gcs_probes.pop(route_key, None)
            for peer, seen in list(peers.items()):
                if now - seen >= self.gcs_peer_timeout_s:
                    del peers[peer]
                    expired.append(peer)
            live = list(peers)
            probes = list(pending) if heartbeat and pending else []
            if not peers:
                self._gcs_peers.pop(route_key, None)
        for peer in expired:
            self.event.emit({
                "kind": "log",
                "text": f"Mission Planner {self.route_label(route_key[0])} client "
                        f"{peer[0]}:{peer[1]} timed out "
                        f"({len(live)} still connected); waiting for UDPCl reconnect",
            })
        return live + probes

    def gcs_client_list(self):
        """Every Mission Planner client per route.

        ``{(sid, host, port): [(peer, age_s), ...]}``, most recently heard
        first; an empty list while the route listens and waits.  SYSID 0 is
        the ALL-UAVs route.  Read-only, for status displays.
        """
        now = time.monotonic()
        with self._output_lock:
            keys = list(self.output_socks)
            peers = {key: dict(value) for key, value in self._gcs_peers.items()}
        result = {}
        for key in keys:
            clients = sorted(peers.get(key, {}).items(), key=lambda item: -item[1])
            result[key] = [(peer, max(0.0, now - seen)) for peer, seen in clients]
        return result

    def gcs_clients(self):
        """Mission Planner clients per route: ``{(sid, host, port): (peer, age_s)}``.

        ``peer`` is the most recently heard ``(ip, port)`` UDPCl client, or
        ``None`` while the route listens and waits; ``age_s`` is the time
        since that client was last heard.  Kept for callers written for one
        client per route; :meth:`gcs_client_list` returns all of them.
        """
        result = {}
        for key, clients in self.gcs_client_list().items():
            result[key] = clients[0] if clients else (None, None)
        return result

    def route_forwarded_counts(self):
        """Frames sent per route key (each Mission Planner client counts once)."""
        with self._metrics_lock:
            return dict(self.route_forwarded)

    def link_status(self):
        """UDPPCI link supervision per input label (for status displays).

        ``{label: {"up": bool, "peer": "ip:port", "last_rx_age": s or None,
        "outages": n, "longest_outage_s": s, "down_since_age": s or None}}``
        """
        now = time.monotonic()
        with self._metrics_lock:
            items = {label: dict(state) for label, state in self._link_status.items()}
        result = {}
        for label, state in items.items():
            last_rx = state.get("last_rx")
            down_since = state.get("down_since")
            result[label] = {
                "up": bool(state.get("up")),
                "peer": state.get("peer", ""),
                "last_rx_age": None if last_rx is None else max(0.0, now - last_rx),
                "outages": int(state.get("outages", 0)),
                "longest_outage_s": float(state.get("longest_outage_s", 0.0)),
                "down_since_age": None if down_since is None else max(0.0, now - down_since),
            }
        return result

    def _gcs_drop_log(self, route_key, reason, text):
        """Log a recurring GCS drop at most once per route/reason per interval."""
        now = time.monotonic()
        key = (route_key, reason)
        with self._output_lock:
            if now - self._gcs_drop_last_log.get(key, -1e9) < self.route_error_log_s:
                return
            self._gcs_drop_last_log[key] = now
        self.event.emit({"kind": "log", "text": text})

    def _gcs_rx_worker(self, sid: int, destination, sock: socket.socket, route_key, allowed_hosts):
        """Receive and isolate Mission Planner packets for one routed SYSID.

        SYSID 0 is the ALL-UAVs route: its frames are sent to the vehicle
        named by ``target_system`` and untargeted frames once per input.
        Several Mission Planner clients may share the route port (v1.8).
        """
        # Keep bounded, independent stream state for each source endpoint, so
        # a partial frame from an old session cannot consume a new heartbeat.
        parsers = {}
        all_route = int(sid) == ALL_UAVS_SYSID
        route_name = self.route_label(sid)
        rx_label = f"Mission Planner UDPCl {route_name} port {destination[1]}"
        last_rx_error_log = -1e9
        rx_interrupted = False
        try:
            while not self.stop_evt.is_set():
                with self._output_lock:
                    if self.output_socks.get(route_key) is not sock:
                        break
                self._service_gcs_peers(route_key, sock)
                try:
                    data, addr = sock.recvfrom(65535)
                except OSError as exc:
                    if isinstance(exc, socket.timeout) and exc.errno is None and getattr(exc, "winerror", None) is None:
                        continue
                    with self._output_lock:
                        still_owned = self.output_socks.get(route_key) is sock
                    if self.stop_evt.is_set() or not still_owned:
                        break
                    retry, last_rx_error_log = self._retry_udp_receive(
                        rx_label, exc, last_rx_error_log
                    )
                    if retry:
                        rx_interrupted = True
                        continue
                    self.event.emit({
                        "kind": "log",
                        "text": f"{rx_label}: UDP receive stopped ERROR: {exc}; "
                                "listener will reopen on vehicle telemetry",
                    })
                    break
                if not data:
                    continue

                if allowed_hosts is not None:
                    source_ok = self._gcs_peer_allowed(addr[0], allowed_hosts)
                    expected = str(destination[0])
                else:
                    source_ok = _gcs_source_permitted(addr[0])
                    expected = "an address in MAVLINK_GCS_ALLOWED_NETS"
                if not source_ok:
                    reject_key = (route_key, str(addr[0]))
                    with self._output_lock:
                        # Bounded: spoofed sources must not grow this forever.
                        first_reject = (
                            reject_key not in self._gcs_rejected_peers
                            and len(self._gcs_rejected_peers) < 512
                        )
                        if first_reject:
                            self._gcs_rejected_peers.add(reject_key)
                    self.forward_stats["gcs_dropped"] += 1
                    if first_reject:
                        self.event.emit({
                            "kind": "log",
                            "text": f"Mission Planner route rejected unexpected peer "
                                    f"{addr[0]}:{addr[1]} for {route_name}; expected "
                                    f"{expected}",
                        })
                    continue

                if rx_interrupted:
                    self.event.emit({"kind": "log", "text": f"{rx_label}: UDP receive resumed"})
                    rx_interrupted = False

                peer = (str(addr[0]), int(addr[1]))
                now_peer = time.monotonic()
                # Mission Planner opens UDPCl with a single NUL, then listens
                # for heartbeats before it sends its first MAVLink frame.
                if data == b"\x00" and peer[0] == "127.0.0.1":
                    with self._output_lock:
                        if self.stop_evt.is_set() or self.output_socks.get(route_key) is not sock:
                            break
                        if peer not in self._gcs_peers.get(route_key, {}):
                            pending = self._gcs_probes.setdefault(route_key, {})
                            if len(pending) < self.gcs_max_clients:
                                pending.setdefault(peer, now_peer + 8.0)
                    continue
                previous = parsers.get(peer)
                if previous is None or now_peer - previous[1] >= self.gcs_peer_timeout_s:
                    parsers.pop(peer, None)
                    if len(parsers) >= 16:
                        oldest = min(parsers, key=lambda endpoint: parsers[endpoint][1])
                        parsers.pop(oldest, None)
                    parser = mavlink_codec.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=1)
                    parser.robust_parsing = True
                else:
                    parser = previous[0]
                parsers[peer] = (parser, now_peer)
                try:
                    messages = parser.parse_buffer(data) or []
                except Exception as exc:
                    parsers.pop(peer, None)
                    self.forward_stats["gcs_dropped"] += 1
                    self._gcs_drop_log(
                        route_key, "parse", f"Mission Planner parse error for {route_name}: {exc}"
                    )
                    continue

                frames = []   # (target SYSID or None = every input, raw frame)
                for msg in messages:
                    if not _is_decoded_frame(msg):
                        self.forward_stats["gcs_dropped"] += 1
                        continue
                    target = getattr(msg, "target_system", None)
                    if target is None and msg.get_type() == "MANUAL_CONTROL":
                        # The only message whose target system field is "target".
                        target = getattr(msg, "target", None)
                    try:
                        explicit_target = None if target is None else int(target)
                    except (TypeError, ValueError):
                        self.forward_stats["gcs_dropped"] += 1
                        continue
                    if all_route:
                        if explicit_target in (None, 0):
                            deliver_to = None
                        else:
                            with self._vehicle_lock:
                                known = explicit_target in self.vehicles
                            deliver_to = explicit_target if known else -1
                    else:
                        deliver_to = (
                            int(sid) if explicit_target in (None, 0, int(sid)) else -1
                        )
                    if deliver_to == -1:
                        reject_key = (route_key, msg.get_type(), explicit_target)
                        with self._output_lock:
                            first_target = (
                                reject_key not in self._gcs_rejected_targets
                                and len(self._gcs_rejected_targets) < 512
                            )
                            if first_target:
                                self._gcs_rejected_targets.add(reject_key)
                        if first_target:
                            reason = (
                                "no such UAV detected" if all_route
                                else "this route carries only that SYSID"
                            )
                            self.event.emit({
                                "kind": "log",
                                "text": f"Mission Planner {msg.get_type()} dropped on {route_name} "
                                        f"route: explicit target_system={explicit_target} ({reason})",
                            })
                        self.forward_stats["gcs_dropped"] += 1
                        continue
                    violation = _gcs_policy_violation(msg)
                    if violation:
                        policy_key = (route_key, "policy", violation)
                        with self._output_lock:
                            first_policy = (
                                policy_key not in self._gcs_rejected_targets
                                and len(self._gcs_rejected_targets) < 512
                            )
                            if first_policy:
                                self._gcs_rejected_targets.add(policy_key)
                        if first_policy:
                            self.event.emit({
                                "kind": "log",
                                "text": f"Mission Planner command blocked on {route_name} "
                                        f"route by gateway policy: {violation}. Set "
                                        "MAVLINK_GCS_ALLOW_DANGEROUS=1 to permit.",
                            })
                        self.forward_stats["gcs_dropped"] += 1
                        continue
                    frames.append((deliver_to, bytes(msg.get_msgbuf())))
                # Garbage and wrong-target traffic cannot claim or keep alive
                # a telemetry route. MP connects using a valid GCS heartbeat.
                if not frames:
                    continue

                # v1.8: admit every client up to gcs_max_clients.  A full
                # route replaces its quietest client only after that client
                # was silent for gcs_peer_hold_s (typically the same Mission
                # Planner reconnecting from a new ephemeral port).  Frames of
                # a client that was not admitted are never sent to a vehicle.
                evicted = None
                with self._output_lock:
                    if self.stop_evt.is_set() or self.output_socks.get(route_key) is not sock:
                        break
                    peers = self._gcs_peers.setdefault(route_key, {})
                    is_new = peer not in peers
                    admitted = not is_new or len(peers) < self.gcs_max_clients
                    if not admitted:
                        quietest = min(peers, key=peers.get)
                        if now_peer - peers[quietest] >= self.gcs_peer_hold_s:
                            del peers[quietest]
                            evicted = quietest
                            admitted = True
                    if admitted:
                        self._gcs_probes.get(route_key, {}).pop(peer, None)
                        peers[peer] = now_peer
                        if is_new:
                            self._route_retry_after.pop(route_key, None)
                            self._gcs_rejected_peers.discard((route_key, "route-full", peer))
                        client_count = len(peers)
                    else:
                        reject_key = (route_key, "route-full", peer)
                        first_reject = (
                            reject_key not in self._gcs_rejected_peers
                            and len(self._gcs_rejected_peers) < 512
                        )
                        if first_reject:
                            self._gcs_rejected_peers.add(reject_key)
                if not admitted:
                    self.forward_stats["gcs_dropped"] += len(frames)
                    if first_reject:
                        self.event.emit({
                            "kind": "log",
                            "text": f"Mission Planner {route_name} route is full "
                                    f"({self.gcs_max_clients} clients); {peer[0]}:{peer[1]} "
                                    "waits until a client goes quiet (raise "
                                    "MAVLINK_GCS_MAX_CLIENTS for more)",
                        })
                    continue
                if evicted is not None:
                    self.event.emit({
                        "kind": "log",
                        "text": f"Mission Planner {route_name} quiet client "
                                f"{evicted[0]}:{evicted[1]} replaced by {peer[0]}:{peer[1]}",
                    })
                if is_new:
                    self._announce_gcs_peer(route_key, sock, peer, client_count)
                for deliver_to, frame in frames:
                    # A callback or a concurrent edit can revoke this route
                    # during registration, or between frames in the datagram.
                    with self._output_lock:
                        if self.stop_evt.is_set() or self.output_socks.get(route_key) is not sock:
                            return
                    if deliver_to is None:
                        result = self.queue_gcs_broadcast(frame)
                    else:
                        result = self._queue_gcs_to_vehicle(deliver_to, frame)
                    if result == "queued":
                        continue
                    self.forward_stats["gcs_dropped"] += 1
                    if result == "backlog_full":
                        self._gcs_drop_log(
                            route_key, result,
                            f"Mission Planner frames for {route_name} dropped: the vehicle "
                            f"input has {self.gcs_backlog_limit} unsent frames (input stopped?)",
                        )
                    else:
                        self._gcs_drop_log(
                            route_key, result,
                            f"Mission Planner packet for {route_name} dropped: "
                            "no active vehicle input",
                        )
        finally:
            # An old worker must never remove a replacement bound to the same
            # route. Fatal receive failures otherwise leave a cached TX socket
            # with no receiver, making all later reconnects fail permanently.
            with self._output_lock:
                if self.output_socks.get(route_key) is sock:
                    self.output_socks.pop(route_key, None)
                    self._gcs_threads.pop(route_key, None)
                    self._gcs_peers.pop(route_key, None)
                    self._gcs_probes.pop(route_key, None)
                    self._route_retry_after.pop(route_key, None)
                    self._route_error_last_log.pop(route_key, None)
                # Keep exclusive-port release inside the lock: otherwise a
                # replacement can try to bind before this socket is closed.
                try:
                    sock.close()
                except OSError:
                    pass

    def _get_gcs_socket(self, sid: int, destination, *, route=None):
        """Return a live listener, or None if an edit removed this route."""
        key = (int(sid), str(destination[0]), int(destination[1]))
        with self._output_lock:
            if self.stop_evt.is_set():
                return None
            sock = self.output_socks.get(key)
            worker = self._gcs_threads.get(key)
            if sock is not None and sock.fileno() >= 0 and worker is not None and worker.is_alive():
                return sock

        # DNS can block. Never hold up other listeners, the GUI or stop()
        # while resolving. Recheck ownership before publishing a new socket.
        allowed_hosts = self._gcs_allowed_hosts(*destination)
        bind_host = self._gcs_bind_host(destination[0])
        with self._route_lock, self._output_lock:
            if self.stop_evt.is_set() or (
                route is not None and route not in self.routes.get(sid, ())
            ):
                return None
            sock = self.output_socks.get(key)
            if sock is not None:
                worker = self._gcs_threads.get(key)
                if sock.fileno() >= 0 and worker is not None and worker.is_alive():
                    return sock
                sock.close()
                self.output_socks.pop(key, None)
                self._gcs_threads.pop(key, None)
                self._gcs_peers.pop(key, None)
                self._gcs_probes.pop(key, None)
            if allowed_hosts == set():
                raise OSError(f"cannot resolve Mission Planner peer {destination[0]}")
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                _prepare_listener_socket(sock)
                _prepare_udp_socket(sock)
                sock.bind((bind_host, int(destination[1])))
                sock.settimeout(0.20)
                self.output_socks[key] = sock
                t = threading.Thread(
                    target=self._gcs_rx_worker,
                    args=(int(sid), destination, sock, key, allowed_hosts),
                    name=f"mavlink-gcs-{sid}-{destination[1]}",
                    daemon=True,
                )
                self._gcs_threads[key] = t
                t.start()
            except Exception:
                self.output_socks.pop(key, None)
                self._gcs_threads.pop(key, None)
                sock.close()
                raise
            local = sock.getsockname()
        self.event.emit({
            "kind": "log",
            "text": f"Mission Planner UDPCl listener ready: {self.route_label(sid)} on "
                    f"{local[0]}:{local[1]} (expected peer host {destination[0]})",
        })
        return sock

    def _forward_message(self, sid: int, label: str, msg, raw: bytes, source_addr=None):
        """Fan accepted vehicle telemetry to bidirectional Mission Planner routes.

        A frame goes to the vehicle's own routes and to the ALL-UAVs route,
        and on each route to every registered Mission Planner client.
        """

        with self._route_lock:
            if not self.routes or self.stop_evt.is_set():
                return
            routes = [(int(sid), route) for route in self.routes.get(int(sid), ())]
            routes.extend(
                (ALL_UAVS_SYSID, route) for route in self.routes.get(ALL_UAVS_SYSID, ())
            )
        input_port = None
        if label.startswith("UDP:"):
            try:
                # Labels include the bind host (``UDP:<host>:<port>``).
                # Splitting at the first colon leaves ``<host>:<port>``
                # and silently disables the ingress-port loop guard.
                input_port = int(label.rsplit(":", 1)[1])
            except (TypeError, ValueError):
                pass

        try:
            msg_type = msg.get_type()
        except AttributeError:
            msg_type = None
        now = time.monotonic()
        source_endpoint = None
        if source_addr:
            try:
                source_endpoint = (str(source_addr[0]), int(source_addr[1]))
            except (TypeError, ValueError, IndexError):
                source_endpoint = None

        sent_total = 0
        for route_sid, route in routes:
            if not route.enabled:
                continue
            destination = (route.host, int(route.port))
            if source_endpoint == destination or (
                input_port is not None
                and destination[1] == input_port
                and destination[0].lower() in {"127.0.0.1", "localhost", "0.0.0.0"}
            ):
                self.forward_stats["loop_dropped"] += 1
                continue
            if not self._allow_forward(route_sid, route, now, msg_type):
                self.forward_stats["rate_limited"] += 1
                continue
            route_key = (route_sid, str(destination[0]), int(destination[1]))
            with self._output_lock:
                retry_after = self._route_retry_after.get(route_key, 0.0)
            if now < retry_after:
                continue
            try:
                sock = self._get_gcs_socket(route_sid, destination, route=route)
                if sock is None:
                    continue
            except (OSError, RuntimeError) as e:
                should_log = False
                with self._route_lock, self._output_lock:
                    if (self.stop_evt.is_set() or route_key in self.output_socks
                            or route not in self.routes.get(route_sid, ())):
                        continue
                    # Start backoff when a potentially slow lookup finishes.
                    failed_at = time.monotonic()
                    self._route_retry_after[route_key] = failed_at + self.route_retry_s
                    last_log = self._route_error_last_log.get(route_key, -1e9)
                    if failed_at - last_log >= self.route_error_log_s:
                        self._route_error_last_log[route_key] = failed_at
                        should_log = True
                if should_log:
                    self.event.emit({
                        "kind": "log",
                        "text": f"Route {self.route_label(route_sid)} -> "
                                f"{route.host}:{route.port} ERROR: {e}",
                    })
                continue
            # Do not send to the router's own 14550/14551 listener. Wait for
            # Mission Planner UDPCl clients to register their source endpoints.
            sent = 0
            for peer in self._service_gcs_peers(route_key, sock, now, heartbeat=msg_type == "HEARTBEAT"):
                try:
                    sock.sendto(raw, peer)
                    sent += 1
                except OSError as e:
                    if self.stop_evt.is_set():
                        return
                    # Per client: a laptop that left the LAN must not pause
                    # telemetry to the other clients of this route.
                    self.forward_stats["gcs_send_errors"] += 1
                    self._gcs_drop_log(
                        route_key, "send",
                        f"Route {self.route_label(route_sid)} -> Mission Planner "
                        f"{peer[0]}:{peer[1]} send ERROR: {e}",
                    )
            if sent:
                sent_total += sent
                self.forward_stats["forwarded"] += sent
                with self._metrics_lock:
                    self.route_forwarded[route_key] = self.route_forwarded.get(route_key, 0) + sent
        if sent_total:
            with self._vehicle_lock:
                vehicle = self.vehicles.get(int(sid))
                if vehicle is not None:
                    vehicle.forwarded += sent_total

    def _infer_vehicle_role_locked(self, vehicle: Vehicle):
        params = vehicle.params
        try:
            enabled = float(params.get("FOLL_ENABLE", 0.0)) > 0.5
            leader = int(round(float(params.get("FOLL_SYSID", 0.0))))
        except (TypeError, ValueError):
            enabled, leader = False, 0
        if enabled:
            vehicle.role, vehicle.leader_sysid = "Follower", leader or None
            return
        override = self._role_overrides.get(int(vehicle.sysid))
        if override and override[0] in {"leader", "standalone"}:
            vehicle.role, vehicle.leader_sysid = override[0].title(), None
            return
        is_leader = any(
            int(other.sysid) != int(vehicle.sysid)
            and float(other.params.get("FOLL_ENABLE", 0.0)) > 0.5
            and int(round(float(other.params.get("FOLL_SYSID", 0.0)))) == int(vehicle.sysid)
            for other in self.vehicles.values()
        )
        vehicle.role = "Leader" if is_leader else "Standalone"
        vehicle.leader_sysid = None

    def _emit_vehicle_event(self, sid: int, force=False):
        """Throttle generic per-vehicle UI/events while preserving fresh state."""
        if not self.emit_vehicle_events:
            return
        now = time.monotonic()
        with self._metrics_lock:
            last = self._vehicle_event_last.get(int(sid), -1e9)
            if (
                not force
                and self.vehicle_event_interval_s > 0.0
                and now - last < self.vehicle_event_interval_s
            ):
                return
            self._vehicle_event_last[int(sid)] = now
        self.event.emit({"kind": "vehicle", "sysid": int(sid)})

    def _handle_incoming_message(self, label: str, msg, raw: bytes, source_addr=None):
        sid = msg.get_srcSystem()
        cid = msg.get_srcComponent()
        if not self._is_vehicle_source(sid):
            if sid in GCS_SOURCE_SYSIDS:
                self.forward_stats["gcs_dropped"] += 1
            return None
        identity = self._source_identity(label, source_addr)
        pid = None
        param_value = None
        mission_request_seq = None
        mission_ack = None
        with self._vehicle_lock:
            # Choose and publish the source with its timestamp in one step.
            # Two workers must not both take over the same stale vehicle.
            now_mono = time.monotonic()
            v = self.vehicles.get(sid)
            current = self._source_identities.get(sid)
            held = (v is not None and current is not None and current != identity
                    and now_mono - v.last_seen_mono <= self.source_hold_s)
            if self._frame_was_seen(raw, label, remember=not held):
                self.forward_stats["duplicate_dropped"] += 1
                return None
            if held:
                self.forward_stats["source_dropped"] += 1
                return None
            sequence_lost, sequence_out_of_order = self._record_sequence(
                sid, cid, label, msg, identity=identity
            )
            is_new_vehicle = v is None
            if is_new_vehicle:
                # setdefault would eagerly construct a Vehicle on every packet.
                v = self.vehicles[sid] = Vehicle(sysid=sid, compid=cid)
                self._vehicle_first_seen[sid] = now_mono
            if current != identity:
                self._source_identities[sid] = identity
            v.last_seen = time.time()
            v.last_seen_mono = now_mono
            v.source = label
            if source_addr is None:
                v.source_addr = None
            else:
                try:
                    v.source_addr = (str(source_addr[0]), int(source_addr[1]))
                except (TypeError, ValueError, IndexError):
                    v.source_addr = source_addr
            v.received += 1
            v.sequence_lost += sequence_lost
            v.sequence_out_of_order += sequence_out_of_order
            typ = msg.get_type()
            if typ in GATEWAY_REQUIRED_STREAM_NAMES:
                self._msg_seen[(int(sid), typ)] = now_mono
            if typ == "HEARTBEAT":
                try:
                    hb_type = int(getattr(msg, "type", 0))
                    hb_autopilot = int(getattr(msg, "autopilot", 0))
                except (TypeError, ValueError):
                    hb_type, hb_autopilot = 0, MAV_AUTOPILOT_INVALID
                # FIX v1.6: only the autopilot's heartbeat defines mode/armed.
                # A gimbal/camera/companion heartbeat with the same SYSID
                # used to flip the vehicle to "STABILIZE / DISARMED".
                if hb_autopilot != MAV_AUTOPILOT_INVALID and hb_type not in NON_VEHICLE_MAV_TYPES:
                    v.compid = cid
                    try:
                        v.vehicle_type = mavutil.mavlink.enums["MAV_TYPE"][hb_type].name
                    except Exception:
                        v.vehicle_type = str(getattr(msg, "type", "Unknown"))
                    custom_mode = int(getattr(msg, "custom_mode", 0))
                    v.mode = COPTER_MODE_NAMES.get(custom_mode, f"MODE {custom_mode}")
                    armed_flag = getattr(mavutil.mavlink, "MAV_MODE_FLAG_SAFETY_ARMED", 128)
                    v.armed = bool(int(getattr(msg, "base_mode", 0)) & int(armed_flag))
                    if v.armed:
                        v.armable = True
                        v.prearm_reason = ""
            elif typ == "GLOBAL_POSITION_INT":
                v.lat = msg.lat / 1e7
                v.lon = msg.lon / 1e7
                v.alt = msg.relative_alt / 1000.0
                hdg = getattr(msg, "hdg", 65535)
                v.heading = None if hdg == 65535 else hdg / 100.0
                try:
                    v.groundspeed = math.hypot(float(msg.vx), float(msg.vy)) / 100.0
                except (AttributeError, TypeError, ValueError):
                    pass
                # The autopilot's own landed state (EXTENDED_SYS_STATE) is
                # authoritative while it is being received; height above
                # home is only a fallback (it is negative over lower ground).
                if now_mono - v.landed_state_mono > 3.0:
                    v.takeoff_state = "airborne" if v.alt is not None and v.alt > 0.8 else "ground"
            elif typ == "GPS_RAW_INT":
                v.gps_fix_type = int(getattr(msg, "fix_type", 0))
                sats = getattr(msg, "satellites_visible", None)
                v.satellites_visible = None if sats in (None, 255) else int(sats)
                eph = getattr(msg, "eph", 65535)
                v.gps_hdop = None if eph in (None, 65535) else int(eph) / 100.0
            elif typ == "SYS_STATUS":
                health = getattr(msg, "onboard_control_sensors_health", None)
                if health is not None:
                    v.sensor_health = int(health)
                battery = getattr(msg, "battery_remaining", None)
                v.battery_remaining = int(battery) if battery is not None and 0 <= battery <= 100 else None
                voltage = getattr(msg, "voltage_battery", 65535)
                v.battery_voltage = None if voltage in (None, 0, 65535) else int(voltage) / 1000.0
                current = getattr(msg, "current_battery", -1)
                v.battery_current = None if current in (None, -1) else int(current) / 100.0
                # SYS_STATUS is retained as generic sensor-health information.
                # It is not an EKF-health report: gyro/accel/GPS health cannot
                # prove that the estimator has a usable navigation solution.
            elif typ == "EKF_STATUS_REPORT":
                flags = int(getattr(msg, "flags", 0))
                # Require attitude + horizontal velocity + at least one
                # horizontal-position solution and reject an explicitly
                # uninitialized estimator. This is substantially safer than
                # treating any non-zero EKF flag set as healthy.
                attitude = int(getattr(mavutil.mavlink, "EKF_ATTITUDE", 1))
                velocity_h = int(getattr(mavutil.mavlink, "EKF_VELOCITY_HORIZ", 2))
                pos_rel = int(getattr(mavutil.mavlink, "EKF_POS_HORIZ_REL", 8))
                pos_abs = int(getattr(mavutil.mavlink, "EKF_POS_HORIZ_ABS", 16))
                uninitialized = int(getattr(mavutil.mavlink, "EKF_UNINITIALIZED", 1024))
                required = attitude | velocity_h
                v.ekf_ok = bool(
                    (flags & required) == required
                    and (flags & (pos_rel | pos_abs))
                    and not (flags & uninitialized)
                )
            elif typ == "EXTENDED_SYS_STATE":
                v.landed_state = int(getattr(msg, "landed_state", 0))
                # FIX v1.6: MAV_LANDED_STATE 2 is IN_AIR (was "ground"), so a
                # flying aircraft could be skipped by AUTO LAND ALL.
                if v.landed_state == MAV_LANDED_STATE_ON_GROUND:
                    v.takeoff_state = "ground"
                    v.landed_state_mono = now_mono
                elif v.landed_state in MAV_LANDED_STATE_AIRBORNE:
                    v.takeoff_state = "airborne"
                    v.landed_state_mono = now_mono
            elif typ == "STATUSTEXT":
                text = getattr(msg, "text", "")
                if isinstance(text, bytes):
                    text = text.decode(errors="ignore")
                text = str(text).rstrip("\x00")
                v.last_statustext = text
                lower = text.strip().lower()
                # ArduPilot arming refusals start with "PreArm:" or "Arm:".
                # Match whole words only: a bare substring test on "arm" also
                # hit "alarm", "disarmed", "warm" ... and latched armable=False.
                words = set(re.findall(r"[a-z]+", lower))
                is_prearm = lower.startswith("prearm")
                is_arm_refusal = (
                    re.match(r"arm(ing)?\b", lower) is not None
                    and bool(words & {"fail", "failed", "check", "denied", "not", "refused"})
                )
                if not v.armed and (is_prearm or is_arm_refusal):
                    v.prearm_reason = text
                    v.armable = False
            elif typ == "COMMAND_ACK":
                command = int(getattr(msg, "command", 0))
                result = int(getattr(msg, "result", 0))
                v.command_ack = command
                v.command_ack_result = MAV_RESULT_NAMES.get(result, f"RESULT {result}")
                if command == MAV_CMD_COMPONENT_ARM_DISARM and not v.armed:
                    # MAV_RESULT: 0 ACCEPTED, 1 TEMPORARILY_REJECTED, 2 DENIED,
                    # 3 UNSUPPORTED, 4 FAILED, 5 IN_PROGRESS, 6 CANCELLED.
                    # Only a definitive answer changes armable; IN_PROGRESS and
                    # TEMPORARILY_REJECTED are not evidence either way.  The ACK
                    # does not say arm vs disarm, so it is ignored while armed
                    # (a refused disarm must not mark the vehicle un-armable).
                    if result == 0:
                        v.armable = True
                    elif result in {2, 4}:
                        v.armable = False
                if result == 0 and command == MAV_CMD_COMPONENT_ARM_DISARM:
                    v.prearm_reason = ""
            elif typ == "MISSION_CURRENT":
                v.mission_current = int(getattr(msg, "seq", 0))
            elif typ == "MISSION_COUNT":
                # FIX v1.6: a geofence/rally download (mission_type 1/2, e.g.
                # Mission Planner reading the fence) is not the flight
                # mission and must not make a UAV look like it has one.
                if int(getattr(msg, "mission_type", MAV_MISSION_TYPE_MISSION)) == MAV_MISSION_TYPE_MISSION:
                    v.mission_count = int(getattr(msg, "count", 0))
            elif typ in {"MISSION_REQUEST", "MISSION_REQUEST_INT"}:
                # Ignore fence/rally protocol traffic if it shares the same
                # MAVLink channel; this uploader owns flight missions only.
                # FIX v1.6: also ignore requests addressed to another GCS
                # (Mission Planner uploading through its route).
                if (
                    int(getattr(msg, "mission_type", MAV_MISSION_TYPE_MISSION)) == MAV_MISSION_TYPE_MISSION
                    and int(getattr(msg, "target_system", GCS_SYSID)) in (0, GCS_SYSID)
                ):
                    mission_request_seq = int(getattr(msg, "seq", 0))
            elif typ == "MISSION_ACK":
                if (
                    int(getattr(msg, "mission_type", MAV_MISSION_TYPE_MISSION)) == MAV_MISSION_TYPE_MISSION
                    and int(getattr(msg, "target_system", GCS_SYSID)) in (0, GCS_SYSID)
                ):
                    mission_ack = int(getattr(msg, "type", 0))
            elif typ == "PARAM_VALUE":
                pid = msg.param_id
                if isinstance(pid, bytes):
                    pid = pid.decode(errors="ignore")
                pid = str(pid).rstrip("\x00")
                value = float(msg.param_value)
                if math.isfinite(value):
                    v.params[pid] = param_value = value
                    try:
                        v.param_types[pid] = int(msg.param_type)
                    except (AttributeError, TypeError, ValueError):
                        pass
                else:
                    # NaN/Inf cannot be converted to an integer role ID.
                    # Invalidate the cache entry but still relay the raw frame.
                    v.params.pop(pid, None)
                    v.param_types.pop(pid, None)
            # Role derivation depends on FOLL_ENABLE/FOLL_SYSID, not on high-rate
            # position/heartbeat traffic. Recompute only when a vehicle appears
            # or one of those parameters changes.
            if is_new_vehicle or (typ == "PARAM_VALUE" and pid in {"FOLL_ENABLE", "FOLL_SYSID"}):
                for candidate in self.vehicles.values():
                    self._infer_vehicle_role_locked(candidate)

        if param_value is not None:
            self._process_role_param(sid, pid, param_value, label)

        # Probe existing AP_Follow state at discovery.  This both populates the
        # role column on startup and lets a configured startup role supersede
        # it through the normal sequential verification transaction.
        if is_new_vehicle and (self.startup_roles or os.environ.get("MAVLINK_LOAD_EXISTING_ROLES", "").strip().lower() in {"1", "true", "yes", "on"}):
            with self._role_lock:
                probes = getattr(self, "_role_probe_requested", set())
                if int(sid) not in probes:
                    probes.add(int(sid))
                    self._role_probe_requested = probes
                    if label in self.command_queues:
                        for name in ("FOLL_ENABLE", "FOLL_SYSID", "FOLL_OFS_X", "FOLL_OFS_Y", "FOLL_OFS_Z"):
                            self.command_queues[label].put(("param_read", int(sid), name))
                        self.event.emit({"kind": "role_loaded", "sysid": int(sid), "state": "probing"})
        # Retry a follower startup role when its configured leader appears
        # after the follower heartbeat.
        self._apply_startup_role_if_ready(int(sid))
        if mission_request_seq is not None:
            with self._mission_lock:
                upload = self.mission_uploads.get(int(sid))
                if upload is not None and upload.source == label and 0 <= mission_request_seq < upload.count:
                    upload.requested += 1
                    upload.last_activity = time.monotonic()
                    if label in self.command_queues:
                        self.command_queues[label].put(("mission_item", int(sid), mission_request_seq))
        if mission_ack is not None:
            start_after_ack = False
            start_source = None
            with self._mission_lock:
                upload = self.mission_uploads.get(int(sid))
                if upload is not None and upload.source == label:
                    upload.ack = mission_ack
                    upload.last_activity = time.monotonic()
                    if mission_ack != MAV_MISSION_ACCEPTED:
                        upload.error = MAV_MISSION_RESULT_NAMES.get(
                            mission_ack, f"MISSION RESULT {mission_ack}"
                        )
                    elif upload.start_requested:
                        # Queue the start on the same input worker after the
                        # ACK is observed.  The queue preserves ordering and
                        # avoids sending COMMAND_LONG from the RX callback.
                        start_after_ack = True
                        start_source = upload.source
                        upload.start_requested = False
                    self.event.emit({"kind": "mission_upload", "sysid": int(sid),
                                     "state": "accepted" if mission_ack == MAV_MISSION_ACCEPTED else "failed",
                                     "ack": mission_ack})
            if start_after_ack and start_source in self.command_queues:
                self.command_queues[start_source].put((
                    "command_long", int(sid), MAV_CMD_MISSION_START, 0,
                    self._command_params((0.0, 0.0)),
                ))
                self.event.emit({"kind": "mission_upload", "sysid": int(sid),
                                 "state": "start_queued"})

        self._emit_vehicle_event(int(sid), force=is_new_vehicle)
        self._forward_follow_telemetry(int(sid), label, msg, raw, source_addr)
        self._forward_message(int(sid), label, msg, raw, source_addr)
        return sid

    def _drain_follow_pending(self, label: str, send_raw, max_items: int = 32):
        """Send only the newest pending leader frame for each follower link."""
        if send_raw is None or self.stop_evt.is_set():
            return 0
        try:
            limit = max(1, int(max_items))
        except (TypeError, ValueError):
            limit = 32
        with self._follow_flow_lock:
            keys = [
                key for key in self._follow_pending_raw
                if key[0] == label
            ][:limit]
            batch = [
                (key, self._follow_pending_raw.pop(key))
                for key in keys
            ]
        sent = 0
        for key, (target_sid, raw) in batch:
            if self.stop_evt.is_set():
                break
            try:
                send_raw(int(target_sid), raw)
                sent += 1
            except Exception as exc:
                # Keep the freshest frame if no newer one arrived while TX
                # failed. The next worker loop gets another chance.
                with self._follow_flow_lock:
                    self._follow_pending_raw.setdefault(key, (target_sid, raw))
                self.forward_stats["follow_dropped"] += 1
                self.event.emit({
                    "kind": "log",
                    "text": f"FOLLOW TX {label} ERROR: {exc}",
                })
        return sent

    def _drain_command_queue(
        self, label: str, send_param_set, send_param_read, send_raw=None,
        send_command_long=None, send_mission_count=None, send_mission_item=None,
        send_mission_request_list=None, max_items: int = 128,
    ):
        """Send queued commands without starving the telemetry receive loop.

        Mission Planner can emit a continuous stream of control packets.  An
        unbounded ``while queue`` loop would keep a busy input worker in TX
        forever and let its UDPPCI/serial receive path starve.  A bounded batch
        preserves FIFO ordering while guaranteeing that the worker returns to
        RX regularly; the next batch is handled on the following iteration.
        """
        if isinstance(send_command_long, int) and max_items == 128:
            max_items, send_command_long = send_command_long, None
        q = self.command_queues[label]
        try:
            limit = max(1, int(max_items))
        except (TypeError, ValueError):
            limit = 128
        # Send the freshest FOLLOW position first so a busy GCS command stream
        # cannot starve AP_Follow past FOLL_TIMEOUT.
        self._drain_follow_pending(label, send_raw, max_items=8)
        processed = 0
        while processed < limit and not self.stop_evt.is_set():
            try:
                cmd = q.get_nowait()
            except queue.Empty:
                break
            processed += 1
            try:
                if cmd[0] == "param_set":
                    _, target_sysid, name, value = cmd
                    param_type = self._param_type_for(int(target_sysid), name)
                    send_param_set(
                        int(target_sysid), name, float(value),
                        param_type,
                    )
                    self.event.emit({
                        "kind": "log",
                        "text": f"TX {label}: PARAM_SET SYSID {target_sysid} "
                                f"{name}={value:g} type={param_type}",
                    })
                elif cmd[0] == "param_read":
                    _, target_sysid, name = cmd
                    send_param_read(int(target_sysid), name)
                elif cmd[0] == "raw":
                    _, target_sysid, raw = cmd
                    if send_raw is None:
                        raise RuntimeError("raw GCS forwarding is unavailable on this input")
                    send_raw(int(target_sysid), bytes(raw))
                elif cmd[0] in ("command_long", "command_long_quiet"):
                    _, target_sysid, command, confirmation, params = cmd
                    if send_command_long is None:
                        raise RuntimeError("COMMAND_LONG is unavailable on this input")
                    send_command_long(int(target_sysid), int(command),
                                      int(confirmation), params)
                    if cmd[0] == "command_long":
                        self.event.emit({"kind": "log", "text":
                                         f"TX {label}: COMMAND_LONG SYSID {target_sysid} "
                                         f"command={int(command)}"})
                elif cmd[0] == "mission_count":
                    _, target_sysid, count = cmd
                    if send_mission_count is None:
                        raise RuntimeError("mission upload is unavailable on this input")
                    send_mission_count(int(target_sysid), int(count))
                    self.event.emit({"kind": "log", "text":
                                     f"TX {label}: MISSION_COUNT SYSID {target_sysid} count={count}"})
                elif cmd[0] == "mission_request_list":
                    _, target_sysid = cmd
                    if send_mission_request_list is None:
                        raise RuntimeError("mission inventory read is unavailable on this input")
                    send_mission_request_list(int(target_sysid))
                    self.event.emit({"kind": "log", "text":
                                     f"TX {label}: MISSION_REQUEST_LIST SYSID {target_sysid}"})
                elif cmd[0] == "mission_item":
                    _, target_sysid, seq = cmd
                    if send_mission_item is None:
                        raise RuntimeError("mission upload is unavailable on this input")
                    with self._mission_lock:
                        upload = self.mission_uploads.get(int(target_sysid))
                        index = int(seq)
                        item = (
                            upload.items[index]
                            if upload is not None and 0 <= index < upload.count
                            else None
                        )
                    if item is None:
                        raise RuntimeError(f"no mission item {seq} for SYSID {target_sysid}")
                    send_mission_item(int(target_sysid), item)
                    with self._mission_lock:
                        upload = self.mission_uploads.get(int(target_sysid))
                        if upload is not None:
                            upload.sent += 1
                            upload.last_activity = time.monotonic()
                    self.event.emit({"kind": "log", "text":
                                     f"TX {label}: MISSION_ITEM_INT SYSID {target_sysid} seq={seq}"})
            except Exception as e:
                self.event.emit({"kind": "log", "text": f"TX {label} ERROR: {e}"})

        # Control/mission/GCS commands retain FIFO priority. FOLLOW telemetry
        # is then sent from its coalesced latest-frame buffer.
        self._drain_follow_pending(label, send_raw)

    def _service_stream_requests(self, label: str):
        """Request telemetry the gateway needs but a UAV is not sending (v1.6).

        Called from each input worker.  For every live UAV on this input that
        was discovered more than 5 s ago (time for a Mission Planner to
        request its own rates first) and has not sent one of
        GATEWAY_REQUIRED_STREAMS for 8 s, one MAV_CMD_SET_MESSAGE_INTERVAL is
        queued for just that message - at most 3 times, 20 s apart.  Streams
        that are already arriving are never re-rated, so Mission Planner's
        own stream settings are left alone.
        """
        if not self.auto_stream_requests:
            return
        now = time.monotonic()
        if now - self._stream_service_last.get(label, -1e9) < 1.0:
            return
        self._stream_service_last[label] = now
        queue_ = self.command_queues.get(label)
        if queue_ is None:
            return
        with self._vehicle_lock:
            live = [
                int(sid) for sid, v in self.vehicles.items()
                if v.source == label and now - v.last_seen_mono <= 3.0
            ]
        for sid in live:
            if now - self._vehicle_first_seen.get(sid, now) < 5.0:
                continue
            requested = []
            for name, msg_id, interval_us in GATEWAY_REQUIRED_STREAMS:
                seen = self._msg_seen.get((sid, name))
                if seen is not None and now - seen < 8.0:
                    continue
                attempts, last = self._stream_requests.get((sid, name), (0, -1e9))
                if attempts >= 3 or now - last < 20.0:
                    continue
                self._stream_requests[(sid, name)] = (attempts + 1, now)
                queue_.put((
                    "command_long_quiet", sid, MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    self._command_params((float(msg_id), float(interval_us))),
                ))
                requested.append(f"{name} {1e6 / interval_us:g} Hz")
            if requested:
                hint = (
                    " - no GCS seems to have requested telemetry on this link"
                    if any(item.startswith("GLOBAL_POSITION_INT") for item in requested) else ""
                )
                self.event.emit({
                    "kind": "log",
                    "text": f"SYSID {sid}: requested {', '.join(requested)} for the gateway "
                            f"(not being sent on {label}{hint}; MAVLINK_AUTO_STREAMS=0 disables)",
                })

    def _worker(self, inp):
        if inp[0] == "udp_pci":
            self._worker_udppci(inp)
        elif inp[0] == "serial":
            self._worker_serial(inp)
        else:
            label = self.label_for_input(inp)
            error = RuntimeError(f"unsupported input transport: {inp[0]}")
            self._signal_input_ready(label, error)
            self.event.emit({"kind": "log", "text": f"{label} ERROR: {error}"})

    def _retry_udp_receive(self, label, exc, last_log):
        """Retry temporary network failures with bounded, interruptible backoff."""
        if self.stop_evt.is_set() or not _udp_error_is_recoverable(exc):
            return False, last_log
        with self._metrics_lock:
            self.receive_stats["udp_receive_errors"] += 1
        now = time.monotonic()
        if now - last_log >= self.route_error_log_s:
            self.event.emit({
                "kind": "log",
                "text": f"{label}: UDP receive interrupted; retrying after network error: {exc}",
            })
            last_log = now
        return not self.stop_evt.wait(0.25), last_log

    def _worker_udppci(self, inp):
        """Fixed-peer bidirectional UDPPCI client for UAV/relay telemetry."""
        if self.stop_evt.is_set():
            return
        label = self.label_for_input(inp)
        remote_host, remote_port = self._network_input_parts(inp)
        bind_port = int(inp[3]) if len(inp) >= 4 else 0
        sock = None
        try:
            # Resolve once so command traffic and source filtering use the same
            # concrete endpoint even when the GUI was given a DNS hostname.
            info = socket.getaddrinfo(
                remote_host, remote_port, socket.AF_INET, socket.SOCK_DGRAM
            )
            if self.stop_evt.is_set():
                return
            if not info:
                raise OSError(f"unable to resolve UDPPCI peer {remote_host}:{remote_port}")
            peer = info[0][4]

            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if bind_port:
                _prepare_listener_socket(sock)
            _prepare_udp_socket(sock)
            # UDPPCI is an outbound/fixed-peer transport.  Normally an
            # ephemeral source port is used.  A configured bind_port keeps a
            # stable local port for simulators/relays that send to a fixed GCS
            # endpoint instead of learning it from the first heartbeat.
            sock.bind(("0.0.0.0", bind_port))
            sock.settimeout(0.08)
            mux = UdpPeerCommandMux(sock)
            parser = mavlink_codec.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=1)
            parser.robust_parsing = True
            # Perform one real UDPPCI write before reporting READY.  If Windows
            # or endpoint security rejects outbound UDP with WSAEACCES, the GUI
            # can diagnose it immediately instead of showing a running gateway
            # that never exchanges MAVLink traffic.
            if self.stop_evt.is_set():
                return
            mux.heartbeat(peer)
            opened = time.monotonic()
            if self.stop_evt.is_set():
                return
            self._signal_input_ready(label)

            local = sock.getsockname()
            self.event.emit({
                "kind": "log",
                "text": f"Input opened: {label} (UDPPCI fixed-peer client -> "
                        f"{peer[0]}:{peer[1]}, local UDP {local[1]}, PID {os.getpid()})",
            })

            def send_set(sid, name, value, param_type=None):
                effective_type = (
                    self._param_type_for(int(sid), name)
                    if param_type is None else int(param_type)
                )
                mux.param_set(peer, int(sid), name, float(value), effective_type)

            def send_read(sid, name):
                mux.param_read(peer, int(sid), name)

            def send_raw(sid, raw):
                sock.sendto(bytes(raw), peer)

            def send_command_long(sid, command, confirmation=0, params=None):
                mux.command_long(peer, int(sid), int(command), int(confirmation), params)

            def send_mission_count(sid, count):
                mux.mission_count(peer, int(sid), int(count))

            def send_mission_request_list(sid):
                mux.mission_request_list(peer, int(sid))

            def send_mission_item(sid, item):
                mux.mission_item(peer, int(sid), item)

            # The startup write was the first heartbeat. Continue at 1 Hz.
            last_probe = opened
            last_probe_error_log = -1e9
            last_rx_error_log = -1e9
            rx_interrupted = False
            # v1.8 link supervision (see link_status()).
            last_rx = None
            link_up = False
            outages = 0
            longest_outage = 0.0
            down_since = None
            resolve_name = not _is_ip_literal(remote_host)
            last_resolve = opened
            foreign_logged = set()

            def publish_link():
                with self._metrics_lock:
                    self._link_status[label] = {
                        "up": link_up, "peer": f"{peer[0]}:{peer[1]}",
                        "last_rx": last_rx, "outages": outages,
                        "longest_outage_s": longest_outage, "down_since": down_since,
                    }

            def check_link_timeout(now):
                nonlocal link_up, down_since, outages, parser
                if link_up and now - last_rx >= self.link_timeout_s:
                    link_up = False
                    down_since = last_rx
                    outages += 1
                    # An outage can span multiple 8-bit counter wraps. Start
                    # a fresh baseline for this peer only, retaining totals.
                    identity = self._source_identity(label, peer)
                    with self._metrics_lock:
                        for key in list(self._sequence_state):
                            if key[2] == identity:
                                del self._sequence_state[key]
                    # A partial frame from the old stream cannot be completed.
                    parser = mavlink_codec.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=1)
                    parser.robust_parsing = True
                    publish_link()
                    self.event.emit({
                        "kind": "log",
                        "text": f"{label}: LINK LOST - no valid MAVLink from {peer[0]}:{peer[1]} for "
                                f"{now - last_rx:.1f} s (outage #{outages}); heartbeats "
                                "continue, vehicles resume automatically",
                    })

            publish_link()
            while not self.stop_evt.is_set():
                now = time.monotonic()
                check_link_timeout(now)
                if now - last_probe >= 1.0:
                    try:
                        mux.heartbeat(peer)
                    except OSError as exc:
                        if now - last_probe_error_log >= self.route_error_log_s:
                            self.event.emit({"kind": "log", "text": f"{label} probe ERROR: {exc}"})
                            last_probe_error_log = now
                    last_probe = now
                    if resolve_name and not link_up and now - last_resolve >= self.udppci_resolve_s:
                        # A dynamic-DNS / VPN name can move to a new address
                        # after a Starlink reconnect; follow it while silent.
                        last_resolve = now
                        try:
                            info = socket.getaddrinfo(
                                remote_host, remote_port, socket.AF_INET, socket.SOCK_DGRAM
                            )
                        except OSError:
                            info = []
                        if self.stop_evt.is_set():
                            break
                        if info and tuple(info[0][4][:2]) != tuple(peer[:2]):
                            old_peer, peer = peer, info[0][4]
                            parser = mavlink_codec.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=1)
                            parser.robust_parsing = True
                            self.event.emit({
                                "kind": "log",
                                "text": f"{label}: {remote_host} now resolves to {peer[0]} "
                                        f"(was {old_peer[0]}); UDPPCI peer updated",
                            })
                            publish_link()

                self._drain_command_queue(
                    label, send_set, send_read, send_raw, send_command_long,
                    send_mission_count, send_mission_item, send_mission_request_list
                )
                self._service_role_verifications(label, send_set, send_read)
                self._service_stream_requests(label)

                try:
                    data, addr = sock.recvfrom(65535)
                except OSError as exc:
                    if isinstance(exc, socket.timeout) and exc.errno is None and getattr(exc, "winerror", None) is None:
                        continue
                    retry, last_rx_error_log = self._retry_udp_receive(
                        label, exc, last_rx_error_log
                    )
                    if retry:
                        rx_interrupted = True
                        continue
                    if not self.stop_evt.is_set():
                        self._signal_input_ready(label, exc)
                        self.event.emit({
                            "kind": "log",
                            "text": f"{label}: UDP receive stopped ERROR: {exc}",
                        })
                    break

                if self.stop_evt.is_set():
                    break
                if not data:
                    continue
                # Ignore unrelated datagrams that happen to reach the ephemeral
                # local port.  This also prevents another simulator from being
                # accidentally selected as the command source.
                if addr[0] != peer[0] or int(addr[1]) != int(peer[1]):
                    # v1.8: say so once per source.  A relay that answers from
                    # another address or port otherwise looks like a dead link.
                    source = (str(addr[0]), int(addr[1]))
                    if source not in foreign_logged and len(foreign_logged) < 32:
                        foreign_logged.add(source)
                        self.event.emit({
                            "kind": "log",
                            "text": f"{label}: ignored UDP from {source[0]}:{source[1]} - "
                                    f"only the UDPPCI peer {peer[0]}:{peer[1]} is accepted. "
                                    "If that is your Starlink/relay device, set it as the peer.",
                        })
                    continue
                # The timeout may have elapsed while recvfrom was blocked.
                rx_now = time.monotonic()
                check_link_timeout(rx_now)
                # Empty, partial, malformed or unsupported frames cannot
                # establish a live MAVLink link or extend its timeout.
                try:
                    messages = [msg for msg in parser.parse_buffer(data) or ()
                                if _is_decoded_frame(msg)]
                except Exception as exc:
                    self.event.emit({
                        "kind": "log",
                        "text": f"{label} parse error from {addr[0]}:{addr[1]}: {exc}",
                    })
                    continue
                if not messages:
                    continue
                if rx_interrupted:
                    self.event.emit({"kind": "log", "text": f"{label}: UDP receive resumed"})
                    rx_interrupted = False
                if not link_up:
                    if last_rx is None:
                        message = f"LINK UP - first data from {peer[0]}:{peer[1]} after {rx_now - opened:.1f} s"
                    else:
                        outage = rx_now - down_since
                        longest_outage = max(longest_outage, outage)
                        message = (
                            f"LINK RESTORED after {outage:.1f} s outage (#{outages}, "
                            f"longest {longest_outage:.1f} s)"
                        )
                    link_up = True
                    down_since = None
                    last_rx = rx_now
                    publish_link()
                    self.event.emit({"kind": "log", "text": f"{label}: {message}"})
                else:
                    last_rx = rx_now
                    with self._metrics_lock:
                        self._link_status[label]["last_rx"] = last_rx
                for msg in messages:
                    raw = bytes(msg.get_msgbuf())
                    self._handle_incoming_message(label, msg, raw, source_addr=addr)
        except Exception as exc:
            if self.stop_evt.is_set():
                return
            self._signal_input_ready(label, exc)
            self.event.emit({"kind": "log", "text": f"{label} ERROR: {exc}"})
        finally:
            with self._metrics_lock:
                state = self._link_status.get(label)
                if state is not None:
                    state["up"] = False
            try:
                if sock:
                    sock.close()
            except Exception:
                pass

    def _worker_serial(self, inp):
        if self.stop_evt.is_set():
            return
        label = self.label_for_input(inp)
        conn = None
        try:
            dev, baud = inp[1], inp[2]
            conn = mavutil.mavlink_connection(
                dev, baud=baud, source_system=GCS_SYSID, source_component=1
            )
            if self.stop_evt.is_set():
                return
            self._signal_input_ready(label)

            def send_set(sid, name, value, param_type=None):
                conn.mav.param_set_send(
                    int(sid), 1, name.encode("ascii")[:16], float(value),
                    self._param_type_for(int(sid), name)
                    if param_type is None else int(param_type),
                )

            def send_read(sid, name):
                conn.mav.param_request_read_send(
                    int(sid), 1, name.encode("ascii")[:16], -1
                )

            def send_raw(sid, raw):
                conn.write(bytes(raw))

            def send_command_long(sid, command, confirmation=0, params=None):
                conn.mav.command_long_send(
                    int(sid), 1, int(command), int(confirmation),
                    *self._command_params(params)
                )

            def send_mission_count(sid, count):
                conn.mav.mission_count_send(
                    int(sid), 1, int(count),
                    getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
                )

            def send_mission_request_list(sid):
                conn.mav.mission_request_list_send(
                    int(sid), 1,
                    getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
                )

            def send_mission_item(sid, item):
                conn.mav.mission_item_int_send(
                    int(sid), 1, int(item["seq"]), int(item["frame"]),
                    int(item["command"]), int(item.get("current", 0)),
                    int(item.get("autocontinue", 1)),
                    float(item.get("param1", 0.0)), float(item.get("param2", 0.0)),
                    float(item.get("param3", 0.0)), float(item.get("param4", 0.0)),
                    int(item.get("x", 0)), int(item.get("y", 0)),
                    float(item.get("z", 0.0)),
                    getattr(mavutil.mavlink, "MAV_MISSION_TYPE_MISSION", 0),
                )

            self.event.emit({
                "kind": "log",
                "text": f"Input opened: {label} (gateway PID {os.getpid()})"
            })

            while not self.stop_evt.is_set():
                self._drain_command_queue(
                    label, send_set, send_read, send_raw, send_command_long,
                    send_mission_count, send_mission_item, send_mission_request_list
                )
                self._service_role_verifications(label, send_set, send_read)
                self._service_stream_requests(label)
                msg = conn.recv_match(blocking=True, timeout=0.20)
                if self.stop_evt.is_set():
                    break
                if not msg or not _is_decoded_frame(msg):
                    continue
                raw = bytes(msg.get_msgbuf())
                self._handle_incoming_message(label, msg, raw)
        except Exception as e:
            if self.stop_evt.is_set():
                return
            self._signal_input_ready(label, e)
            self.event.emit({"kind": "log", "text": f"{label} ERROR: {e}"})
        finally:
            try:
                if conn:
                    conn.close()
            except Exception:
                pass


# =============================================================================
# Operator console GUI (v1.7 redesign)
# -----------------------------------------------------------------------------
# Visual design from a Google Stitch concept ("avionics" operator console):
# uppercase mono section labels, outlined status chips, cyan = leader,
# violet = follower, green / amber / red = state.  Every element shown is
# driven by real gateway data - nothing decorative is simulated.
# =============================================================================

# Shift Geophysics logo (PNG, base64) so the program stays a single file.
# App-bar mark: survey drones over the geophysics wave (262 x 80).
_LOGO_MARK_PNG = (
    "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"
)
# Window / taskbar icon (128 x 128).
_LOGO_ICON_PNG = (
    "iVBORw0KGgoAAAANSUhEUgAAAIAAAACACAIAAABMXPacAAA/9ElEQVR42u29eXxU1f0//Dnn3klmJguTZQhZCSEQQAhLQKgk"
    "omUT3EC0iLhh9RH1W/nqz4qt1Fa/0K9trZbWrT9ULG6liqAouwUkWJaEJSwhgSxkJZlsZJlJ5t5zzu+Pz71n7kwSoL/n+b2e"
    "5/W8cl8tzkzu3Dnns74/yzmHCCFg4Pp/76IDJBhgwAADBq4BBgwwYOAaYMAAAwauAQYMMGDgGmDAAAMGrgEGDDBg4BpgwAAD"
    "Bq7/85fa3x+EEEIAoYQE3srKAcF/iOV+Qsj/92drLX4Iy/+NGVgnC2C+w7vE/6E5kt4FGSEE41xVKADhQgDnjHObzXbliQnB"
    "hcChEwAAwQEACAUAAgKHTggJnYOw0IAQY55ABAGCTxIGs+U4iXGbwX9JR7yh9wAIGLQjAIQiVfumI+ecc04ppZQCAGMMP1QU"
    "hVKKMxSch07QOlOTgUS+JQSE6GPiV2AAXh1er6exflj6cPxeXVNzbYcX/xRH/ABgj3QBQJTTAQB2m01VVEKvLiCCcxyTVZtC"
    "GGBQyHyHQw8Zpzkv43Mk2VXlX9P1bk0DgA6vr7uzDQCaRZicVFpquqooONnuzrZhacOI+VivXwujRFWV/pjX3y9yIRgXCiX9"
    "jTCIAUIIQkiH19vh9c1b9kJxyfknlsxasWzJk7//KP/wcX/HZY1TG+UAEBY1SH5reNJgfKHEJQx2qgCQ5TYsmzslDQAmxVO/"
    "e2RycuKohLhIh8P6iwSIAEEAhIX6V1dbQsD4miHd9c0ttR3e2tr6ME/psSbuqanCO0s8Or5o9OoAwJobAKCsrlE+yjqp0Vkj"
    "Xl75GADcv2INALywfNEjC2/9YPO3n399IGSCco44QQAYO3oUvkhOTowjfnukK8rpiHA46NWsVpAP4EIohHx37PTp4nNFxWXQ"
    "3v6PwxfdKQf/uWefxim0twOAFu0CAO1yB7S34beKqquN70e7ACBiUNRJ9+DEITjWKjnE/oSEWKW9T3IbKiJMxcA3AizfiHI6"
    "oMMLAJL6JR69vroWad1lGW3ginZJGKK1tQNAccn5dz/dluVWu6qrIdqVf7zcU/POn9/50nJ/mfz2TsuTIgZFydddlzvwbZR7"
    "MAAgHZbfN39B7vWMc6WXHoSaIFSCuqbmecteKKtr/OltU9a+vEoIKKis/vjDv73/zVF/x2XUgOFJgxNTk7PcKpJ47OhRycmJ"
    "yVHOKKcjyuEA0q+dDaIsIcTi5frgD6AzIH2xJGC1+lNwTdO6Nc3TWF9U0wwAp4vPeWqqSjx6o1dnzQ1ldY3+jsthUYNyp05c"
    "ft/860cNT4qP25J/5Ne/W9eowfuPz5i/8P7yyrJPdx/8/OsDRcVl0IvoXZc7rAyIcg8ebDMUxUoZfDLS9koMQBe0Jf/Iu59u"
    "A4D66tqbJg0FgPsffmjKsFTpGADAPTjRGW5XFHoFbyaAWD0hIeR/C0YIENAfOwOcQAwAQb6aUKr07xu8fq2tvb27s80e6UqK"
    "j8MPV6/bIDl01/SRnpqq1SufjXI6O7ze746dfvfTbfXVtQCQmJqMVsidkobGR1oe96DoKwOWKzFAZ0xVlNXrNvzqxT+h0iFv"
    "X1i+6Jc/vb+ruzvK6bQ6GMaFsEq0hcT9kdoq0cSCAYUQnPMAqDBxhfTdAECp0vdTe6mIlRMimDEAQCilhFiRia7rhNCG1tb0"
    "GxahOQKAiNTUrssdmz989fYf5eA35M2qql4BZXAhuIDARAAQR11rHDApntpc0SjKQe5Btem6LoCYsJJQQoBS0Qe5RQjNrTIL"
    "FnwtAATnQgibzaYoCo62r3EqqFiMMSstApCoD0dt/LJ5M+2NT4LIREQIuEAjjuTTNE0iaUoIYzrnAnqFQSZbiUIAQAEDSV9J"
    "8/vmpNbWbvLAvE9RVINAwDlnXIBgUqAgxLoFaC4Cr4UxEGGxVAKITVUR+R05V3a6+Bz+ScIYK8y4bdok1G5N0yhRDA0xsWov"
    "PSCBMQACWRCCW7VBURRKbUGe3LysnDByBoQAIcIw5ASJYVFo0QdCJUQIcWWzq/Zmo989MiI11d9xWWtr1zgFgC8PlgJskG42"
    "IWaQTVV7iapgjEsfGxx5WdyMCIQBqMjo5d7adKDD09jXCI9a8e49d+StWHo3WkJd100rQiQtUB0xKhMiEC5RShSF9k69oCc4"
    "cq4szFO680RlFyK6aJd2uSPKPXjkuHFmYEXQkJFeTsjkOgnxTMLMJoAAVbk2H8C5oJQcraj2nNjvd49E2JB/vPxkee2lC2WI"
    "5Gyu6LiMEeMzkqULQq7053wYYwHkY5p4m00FIEcrDGSF0E2qfN+BoccAlEMyhz+1KO++2dMz0ofrjBlOyOI8KPreXlaxw+uz"
    "wqH84+WNXr3+UkOHpxFxqs0VPTprxE2Tht48ew5+B29DEKlpGlUUEiLpvcSfmykblRJyDeFhv044e2oODiU7Jc49OLHD60MT"
    "kX+8HPF1AFxHuyIGRVlRaRAktfhteZVXlt39m/XH838IwXBXZYCBtaurIdr19NIf//5XvwjvS7owlsTQTELPk+W1Bq3Na0jm"
    "8PEZybkTM8aOHiWnWdvh3blnb/7x8vzDx3GOm798FxmgKLTPSBgBGCVB4S4X4nRTW3nJ+b27d908e841xQHIgG2bP7718dch"
    "2iVFXsoF4lnU3DO1lzwn9u88UXngYnfpqVOhwY7JFSUuIW+oXSJiAHj30225EzMmxdOdJyr3HbuI+PpaNECC7pHjxt01feSk"
    "eHqsiaOEorSi88AQrFGDEHJLKUGKy7l0eL3nGpoDRLfElTbKtbb2b//67PyF92s6UwK5loDIo2+QjD/X0LyrqmH/+dKm/LP1"
    "lxpw5L94/VcvzpiM5L1WBqAbAACN0wBlo11SaubOunny0GTUMl3Xq2ouFtU096EiRsAJUl3whdQwANi7e9c/Dl+8qrYmDkm4"
    "a/rIsaNHhXlK/7z7giGh8rIMUnI0cYjB/rmzbh6VECfVEX3+3t279h27WFxyXkJP+V1rZLv5w1cX5F6v63oIlBRCUEJ8OjtT"
    "e6m2tv4Mo6L07PdEvVHoAEBGjpmUmhRP2BXsc98M2JJ/ZOHDL0QMiuq63GGjXON0SObw9x+fgQJbVtcoZSQiNTV36sQQgbLO"
    "ENUfVQS9elAawDS799yRh1brygyora1HVl06VmjJJRiXjfLRWSPQDM6dkO6eMOO65CHOMJsMiU/UXEIxP1leazwheBaemqo/"
    "f/JP+bS4jBEAMD4jeevaF0lw3GC4fAAiRFdPT4fXhyDqWpI/16YBP/8A81MISdEIItPrmluk7FiZIS0VituElCFWnqNuoskq"
    "8egovMhdqRBKXAImy/q8lLiE0lOn0Prj2LS2dlQj9DrZKXGpyWnWH5VCEGpbAIZMypHWX4qOpmmT73qyqLgMn48M+Pqdl6YM"
    "SzURF2KhQNpZAAQcPsYWnFsLKZhtpJTSa0lHYyriaEX19LkPIACF9ra5d9+x/a1f67puAAyLFet3hhZLhaQZNjTDGihsyT+y"
    "8K7l1lBjdNYIACgqLrOqv9UOZI8ejqkbKRbZU3PyN661OnlpzT01VSHygUT/ydShvc0RAGg60zh3htlwYNIQvbB80arHHtQZ"
    "UygVQoAQ1PTDQgjGGNLaGvQilWT9gFiis2uqByAPVq/b8MofPsBgZO8Xb6IIUEoEEAxcr84Mi0+2KgfyIyN9OGIt5IHGafbo"
    "4YmpyTt3fd8nAwDgp7dNeeezPZg6RqtY+uVaZ7j9YnWF9D0ny2ubyy0G3fQ0fRJd13U5EaQO1l7mPfXyP/fsA4CxN+Tuf/uX"
    "EXY7F0KhBMtNDT4/dHvB7nTbw2z9w3tNZwQEBjqMc/pvFWQY54SQS80t+DYpPo4xRkwtAyJDWjOBA0AIsaZH+tYM02QjGnl5"
    "5WOni8/96sU/RaSmdlVXZ0/NueeOvFff3dTnKKPcg59alPfKHz5A2Y9ITS3a9DomKYtLzktl7W0JrW4AjYwUUmMKltwUBrnd"
    "OrtUV4UJxyiHgxkVJAP1nGm+XF5y/nTxue+JSo+VAgCfNFJ63esUDgAoYQBwtKI6OcqZFBfLhbimgoylvhj4gs4YtVC/V8iH"
    "cYiQV3/MQJWyuuLNX76LPEBP+PHaF+9fsSYI2AAgFsDgS96594s3P/7wb0amPtoVMSgKs8r/WHWPe8IMq/sRQqDxBELpFbKx"
    "kgcAlAAx84AoeYE0shBUUfD2U02t5SXn3z53AeGmDFNQ9efefUfuxIxX390U5R588N0XMtKHcyH6dAP9MAAF24wvgJA+M2sQ"
    "yGsSa30Esy44bjSI0uBIz4mu+B+r7jnWxD//+kBiavJ//fynv/rD+72H2OjV84bab54959e/WwcAL698bO/uXe98tufHs27K"
    "cqsYSKPbrPxhU1J8HBeC6XogEWIULi3/gX4TtWDmB0Mr2MJIoSBZZN0YAHp0VlRdh/hKJqtzJ2bkHy/f+cXX6Hhunj3nztzr"
    "+bUUZCQDemeMe/FA9BkWCqMkLaRSX2ppHTn3EUmmc7veRw3FOnNOeooUDc7Yjq8/O9YU5NPGjh61IPd6xjghQAnp8PnONTRL"
    "24JRC7L26SfuWvvyKk1nCgkUyEFA/1TvPZeg8oOZW7KmeI3EAxboOaHhaiA89vq1cFVBKq9et+HVdzflTp349OxMv3vkgtzr"
    "0b9eAwNMEeitoASMnBRcG9plXNhUI7eBtv6/1vznqscetA4UEZ4Qwuf3f3fstAQh0odnT83Zvv7VwTEuRVGEnIMQOmNCCEVR"
    "Jt75eNHhwojUVAAo2vT6sKEZRtY6KBkLMjksCLHYfcC2iQDDgAQl1SU/AtwwPhfoG8BIaxMzB9Xp9d7z3O9lIbr+UsM7qx5D"
    "GepdwqJ9G0QI6fkRZspcmGVcYRmi6F2oMgJFSrx+7fOvD0C0Cz3tLx65X2csXFFACMa5zhiaqca2y7mLV/zkkedtrmgb5RGD"
    "oiJSU22uaJsruqyuceTcR1794BMQwBjTGdN1XQhQFAUIpZS+9+eXEE11VVevXf9ZsMQSIyEphxWgvjByxYaNFYGxC/O1tRiH"
    "FklgNZog49DCUUqoolBCGGMERIfXl3/4+D/37Ku/1FB66tSlY4WYJhHBaPUqnXEiiJ5yWCTQliVMHpDgeov5BzR5+77dWHS4"
    "EI3Pe39+SVGweGA8VGatuzvbEM/g/9CbhUUNMl5XV+cfL8ffwZyXICCEUCjRdDZlWOpLP3+kq7ra5op+/5ujdU3NiqJYa5OW"
    "ZhdiKdaE+GRy5QqPhRgm16ToCQipA0a5B2uc9pNgv9bWRBLKi951KBHa0GCRNKOQ9IsP9kO0Cw30lGGpms4MG9KrQ0pra5dm"
    "B7EQ/iuDrxA1RVIolDDOVyy9O3tqjsZpV3X1B5u/JYTw4FopsSh3QLoN+HalBphe7rF3N6Dok25DModHuQdHuQcPmZRDRo7p"
    "j6/X2htKrjC+XtMjBNAKf3v4eNHhQoxCV698lnFOe3U1IrHcgxP/a81/zr37DpmKkf+GRQ16+om7lt83HyAITQtZ7+U8yunE"
    "lh6Idr216UCH16soSi/JCCaBHHwQFUV/NtkIf4xmpKDWpqBioBBYWbt0oay5/Hxz+flLxwpF6Vnop/ODXqkdob83VrcGovf0"
    "hACqKDpjCByhve2dVY9FOZ2cGxQ0MWvgC5EOx6rHHvzglZ/ZKIf2NrQ8mCnKnTpx7curFuRez7kIKnGQgKrpur4g9/q5c26E"
    "9rZLxwoP7PySUso4v5okkV6vyNW1gRDrbVbOoeRFOZ1PLcqT2hyRmjp31s3YVPBvBGLQq13w2i/OuaqqRl4FYO7dd+x4+ze6"
    "rpsjECSYqSiKOtMBoLq2SrYLGr1mUU5XdLSNgKIoIcAY4ZPp8GnFxfLsRc+it//Xprft/aUKjElZAI/hXftDd0H9G735FCg6"
    "o78h4O3uTsxbgikABH59YtCrMoD0rZJw5YjG+OvkR146vm0bpg2GDc3gnGN8QIK9iokUBQB06wwAFFN42/y6K0wFALtCDawS"
    "0iFq6Wm0Ql4Ms/tM4l95Xv13QgaaWwix9heQ/uTvaEX1zj17AWDF0rsj7PZA7/U1MSDUZfXVhBP8Qs6JMWaz2bbkH/nJI89r"
    "be3If2s5KSRsDpSWKKnr9DX5ugGgtsNn0QBHvMOeFOlgnBOZ/hBmUBIUgYsexn+06Mmiw4XZU3OObflrSA99iBKYLQvEMrNQ"
    "mkol68dEk6DODPMjLoQlUylE/50ptN/cyJUsjwhCn0YWRVihwbufbsOsw8qHlzCZTQJi7VSRv4ARQ12nr9bTJEmfHGU0icQ7"
    "7CcbW02DHog8RKhjIkIIZ5jt5ZWP2VzRRYcLt/6rQKEUu8x7WQ0RAsRIH2/JFf0iCbJgJMgrEAK6rmuapmkaY/x/D4b2cj9m"
    "qweIPp0VQTuA2ocZ3ZdXPmaz2YQQlkRYYNzEjICQlH8/dzHZHV/c0g4A+G97dzcAnGxsTY5yfHGuUqGUG7EIBkBy+YDBT0oN"
    "b/zEklkoBIwx6fpEfzOzrlEIIPtA/gj66j25Ks2wOaO/7s0rMYD07oQVAeBPQvFsUESD6PpXf3gfgf+C3OsR+JuRiuyrCQQM"
    "XAhVUTaeLU92hgGAr6tT/nvB0zJ+cMzW8ppsd8wFT0uRp1VVFCEfYradWbC+IIRwLlb+7ImI1NSdX3y99V+FikIZF30IspQn"
    "0ncIRkxrLKQ96N/tkX6N1FX6YWmfLtT6W0FdhoSENHqZEFnIggaKf0Rq6sqfPcG5oCRI6UVQyGygl7pO31cltXeNSl9feCbT"
    "HdvT2Vmr8cxBkWdafEmRDgAo8rQuy7nu1fzTXr9GCOGmiRSWtkJz2IQxPSk+7oXli1AJ+qIbgauCTusSEjNcl0ma3gG06FN2"
    "ryFj1n8qQlicgdUfiL7RMcGIhJCPP/yb1tb+j1X3JMXHcc6IXKVkGmqZEMDmU0rI0h0H78xKVgnd42nLS0ss92nJNuoMs9Wz"
    "Ho3zGUnxr+afTop0TE51P/rtIUoI50EpMwKCWIalKApjbOWypRPnz9/5xddHK6pVRWFcBOIp68j7cnWi325fIbveevniQH4j"
    "pN/+yjCeXoX9aKaJNfrvlfwxUKDRUfHnd76MSE2dkDcPpRu9mQC5pIUgJQgBxrmN0tcLzgHA4jEZOyrqACAp0rG/rskREYnP"
    "L26+PD99yInO1rpO37OTRwHAmv0FNlVhFigrwNBL2ZkthLCpyuo7RwHAo0+/4vVrCiW9o8UrAv++E+6iv3QNMZOswmiYsKgZ"
    "+b/rhEPHKsQVEibZU3Nyp040Gl2FBIoELOiTADDObSot8rSuyT+9dkYOAPz+2Nnb01MEQFtHj3zanosNUU7nTYlDVh86BQDv"
    "3Trt9eOVrxecs1GqcW6NyQmxJg1BCOF3j8yempOYmsx0DUUhdNRSffttbg9ZPEJCph5ShBKBTl5LqvFqxA29OOdM1xljjDFd"
    "1/1+v9/v1/AT83PrxY3/cOzIkBd+xjiXfzU+YVzXmabrfsZGb/jqj0eLhRAnG1vsqzfWdng556M3fLWtrFYI8cTuw0/sPsy5"
    "ONnYEvvG57UdXiHEkfIqx/Mb8Aa/pnMuh2H8kHUwWDMwBmPOCBPacvyWKenm57rxMb7XdT104n3QAYnDTXowpnPjjR5CGet1"
    "pXQ040JRFJvNZrPZVEURfeazLQAOmce5QXqZryWm8zWCGmIgn4e+OggAaFjePXl+WlZsUqSjvqu7odmPQUCmK7q4rZ0QyHbH"
    "zB2a8NzuAgCYMix1/UPT7/osv8jTalMVnWGZxFQvS2zBOUdV44GozVyvatFmYrXqwXBTWKsj0uuL4AhE3mCJh4ipLuJq4LWf"
    "NUZCAIBNVeqamrfkH1m9bsPRimpFUQxvFkL50MDNWI0kAiV7Ehg2IUwIm6psPFu+5VDl32/JE0LUdfrWH658ftIYAVDracLg"
    "CwDy4iJON7V3eL1CiBdyx24+W1/kaeVCLB6TsSo3Y9pr3yAPGFgrh8ISZxFL7Cf6j3GIkVQXAZdmJbIwfaGQKM4KXCnp7RvE"
    "tYKgvhjAhVBVlQCs2V9w23NvPLF63ZcHSx9/+a+r122oa2q2qQpjLFA0w5b5YERhirwEhwZVCADn3EZpkaf14c0F6x+anu2O"
    "IYQ8t7tgWJp9XkYSATjQ3JUQF5YY4QCAZHc87+b5l9oIQLY7ZtnU9BX7CykhGucvzpi8YFq6wQNKmSEXstIT4qtEb3AZar7N"
    "zhRhpmc4x1VTRKEUV72Z0YAxsz4dYvCq33+fAUIIhdK6puZnXv7tm//9V2yJxT99ebD0tufe2JJ/xGazoRkJSpeaC0iCMpzW"
    "/AghjHNKaIfXe/Mn3y0ck7h4TAYXosjTuuVQ5a9zxuJXC6o9EyJjCAGN86RIR0Jc2NbyGkEI4/x3N4w9VNKCHtjr1z5dmLtg"
    "WvrNn3yHeqAxboqDudy+ryUrpK96k2UVmfF9zrlNVWw2GyVE03VVVVVV5QjmBAgSiDxCnmeG9sJqm6/AAOU3v/mNJY0nCCUF"
    "FdX3vfhm1WU9KjKy9xf+ufv75q62vEnZqqIYuUZC+opEjHqHCJYHqtBbvtrf0N69b+ksEKAq9JldBYMSHb+fkcMZ79b1p/YU"
    "3jtu2I+S4nXGVUrb2jqOtFx+eEwG59wRHj4i3vH0N8fvGJ2UHOXUhfjJmPST9c3P/ePInMzYtDiXn3E1iMKiL5Aje7FEoEJp"
    "jpsLEILbVFVRlLqm5j8fPbtp/fq/bNpfWVeVEhcZHxuHC8soIaSPmp4ILisQ6x19u2DOQ/utCUBtbT02tgf1NzQ3YOdsYmry"
    "lwdLn335t3VNzTabjXGr5FiDkmChAOAEVEV5as+Rw0fr9y6daVdV9ASbz9avnZGDbZf7azxtnM8amiB/9/Yxw083tRd5WhVF"
    "6dHZ4jEZ07Ji791xAB+q6exvd06fOiVxxrv7tpfXhauKDkKmJfowC5hKMpOgpqQaCJJzrlJis9nqmppXr9vwyEt/2bR+y4GL"
    "3Y1e/fOvD9z9m/Vb8o8oikIJ4TL13zsqCC2lBBaJEYtFEKZruaY4IG+o/Z478u65I0+2Why42P3IS3/Zkn/EpiqKQg3YY3ZB"
    "haTshDBirjX7Cz7cXbLp8ZnZ7hiNc69fe3hzwbKp6dnuGJ+mEwIfnSzLctuz3TFcCBulnItx8S53hPpq/mkCQCkRAj65Zbqn"
    "S39qzxEMBYgQ3y2auWBa+l2f5W88W26jVIDgPBAWkNDwJUA7GTlwzimhNputs7sbPd9bmw7gTGVvNgA8sXrd6nUbGGOqouB8"
    "RWiaQAAhAp8vZKJQohUBof0BwSZIgKCEnKuq/fb7Y2h/6i81PPyz+3/78L035oy/MWf87AlD6yvOHS6pjYqM7NL4/mMlHk9N"
    "5tAUV1Qk1j04kzG/MDsqicZ5mKpsPFv+P744tvqeKQ9eN6xHZ+GqsmJvYWlb+467bwJCbJRe6up+4pvCn08b86OkeF0IhVBs"
    "7I632V4pKH1sXMag8DBdcFd42LjYQb/YUTQi3jFxSLzGhUrp3aOH1vm7Xv7yuCMmfHqym1KiM06RwFajKFWTgBCCCxCcq4qi"
    "KEqnz7f98PGVf/yw4OhZAOjT/EZFRhZXN5cUHR4/7rpBkZGyZz1QHJGaZU2lhZRPruADcMnHuaraY6W1SP2nFuWtumseYwx3"
    "/YiPjZs7I2/EsCH7j5UAwGCnWlDu2ZNfgCbS5YpRFEWhVKHUWAstQOM8XFU2ni1f9reDD8/OWp073uvXHDZ1e3ndL3YUbbx7"
    "+ph4V4+mh6vqyu+Pl7a1f3rbjxRCqJGrpgLE2MGx+2rr/1XRePfooVwInfFRcYOI8D2764zpDDgIcfvwFEdM+Is7i842t8wZ"
    "6naEh+tCUNm7YS7gQjuNI1QoVRSlwyT9tsPFXRq/sjEY7FSLm/x78guyxgxPjYsRArixG01QgZOYTUWWPp6+o+Kgcg+uItuS"
    "f+SV977GH/vg9yuHOMM555QqAAI7TCmlRZ7W999868DF7hBL5U5Jk03CMyeNddrtCqXby+sW/fW7BdPSP1mY59dZmELru7qH"
    "r926bGr627Ou10xgOvV/7v5w4eTFYzLMdmA0Z0AJKfK0Tvxo9zcLcudlJPXoDADCVeW+zQd2Xmw49eitSZEOjXMKoFCKnHYk"
    "Oj6+44Z5GUkgRA/jNkq54L6eHrvNZrPZhOCdvm5cMSmXS16V7tL8yuulR+8w1q3IxaCmSaeEBFqqRXDxKggJB9fbsHcOd6tQ"
    "4hLwB2Q1UZYAsfqq6ez3B49vWr+FNTegiZTXXdNHytZwpP7UKYm77voxFaALYVPozE3fNfi8x5fcKjM04z/5JsHh3Hv3LFzU"
    "SsxIigNwLsJV5fWCcz//vuj4A7Oz3TE9OsMvzvnynw0+7+FFs6KcTvQHqqIUeVrv3XGg8vTlh2dnvXbjRGeYTWfMz/iuI8fl"
    "isne1LwC6ZffN3/mpLG4ThRF0ypz1rWLVlvCGA6y7z5aWVTvmwFPrF6XOCThm9eeSYyLRW8TKI0SQsx1HLivygebv7U20s6c"
    "NFaug0B5nDolcceCm20K1RgPV5Un9xxZf7iybMXtiREOn6Y5w2xP7jnyj+r6onvmuJ3hVEDvKhJqnlXke3QWpip+nd2yZW+D"
    "z1uweJ4zzCaVo0dnz+wr/HB3ScSwiA1zps3LSAIAjXNPSyuurzpwsbu33PR5ffGbZRnpwyW9jlZU/+oP7zd69cFOVbJQ7o0i"
    "N+7AFnmshoa0WIf0M/Rtgp5Yve6pRXm4OocGYnwC1j5WAVzw3usuER3aTLs/dUrit3fMcNhUP+MoyKs+P7r+oemLx2R4/Zoz"
    "zPZ6wbkXdxZ9uSQXydSjs39WNWwtr2nr6KlnPaNd0bdnpMxIcSN9b9my91RHV9E9c9Ds2Cjt8HqnbtoDAHsWzkbGKAQUSgkh"
    "RyuqH8o/XlHVvXBM4gu5Y7PdMXKE5ZVln11sbfznjitzwrABmkYoJYRwxmw2W4fXu/aTL748WHpVvVmQe72pCjS0z9mEwv36"
    "gG9ee2ZIbGzwVgdyayViZpuAGyuhBCFUCM6AqEAUla7ZX7BmW/GCael/u3O6jVKEPUcrqm/89F+rcjNenDEZqb+9vO62Lfl/"
    "uDEbU3Lby+v+x8GCiqpuf2DXBgjzwbA0+69zxiLPJm/c3qiL3jzwdOkn75+HH6qEcC4UhWqc/+VY6Ys7i0h7z4Jp6SFs0Div"
    "rjJWOMldaqRE4yY9uMDIXHsCjINNVYQQa977yMoDuZOW1bjdNX0kbqygaZoSJKkC5EojHdUEgBCK3Qlb8o8AgNmSH8hwye1H"
    "LPvomXU6wYFQVAip/kh9BQgCIXSzC8ckfrowD/kR8skz+wr/WlQpx+iitI1z/BfZsHBM4muzJ7vC1Mkbt1tFPlyhXk2/9ev9"
    "p5va0eDojKHgqIQQQuo6fesLz6zOLweAaVmxy8dk3J6Zal26hFauy+fDBacAgDadMW54KSGkFcftLmgwWuntUfDDvKH2FcuW"
    "ZKQP13RGSa8+5v6bXoBzEWg6MPpaRGjmzWjTAc65IATBDDrA1fdMeXbyKAGgc26jtK7TN+69b7NTXLvu+jE61bpO3/iPt7sj"
    "1ILF8wDg0W8PbT5bbxV86+WiFADaOM9y2/9+S17moMjJG7cnOJxo3HQhVCCEkif3HPlrUaXUJ1QFXQgbpQBQ1+n7+7mLa/JP"
    "++p9jkTH4rFpt2ek5A5x9bmZAmNcCGsvG5F5HgGBXoJr4YE0R3JXRiscIkfKq2pr68OTUsYPjkmKdAgzKKdmJxqReRUZfBOj"
    "VYIQ4EJwAJzhxrPlD28uAABEk4xxTgATZyizhxfNinA4GOMa57d+vb+opm3v0pmj4wbN+fKfh0paQqjvopTaKe/mbWaLZ0xM"
    "eGtrT6xT/W7RzfEOe/bnu8ZFRXy3aKYQQudCIYDdFfftKLgxLfaTW6ZjQV/jHLjgALiUhTG+6+KlreU1n1+o6aroEtHh07Ji"
    "b09PmTU04bq4QYq5+kPDzJUwss1EmEtniFkxNl1gn245hAdojp59aIkzzIaoUoo+mfjQi7j+f+aksRF2hwUkQaCIYWkolECW"
    "Cw4A6ISLPK0r9hcePlo/dUoiztwEJNTr1ydv3N7Q7JfoBSH8lkOVmx6fOS8j6b7NB6yy76J08di05eNHYEkAAGo9TevL6jee"
    "rpKccFG6486pye74ce99O3dowqcL85i5qguDhhX7C7+vanklJ+OZH413htkAhGaWMWymUGucn7hYu6uqYY+n7VBJC2nvcSQ6"
    "5g5NuDMrOS8tEZmHX6QAtFcXHhKGc6aqal1T8+/+8s6Bi91WTyCdgYwh8obazc3fhKbpVFE4AGnv6pI6KESgMTQkcBNyd1QB"
    "QImcRpGn9d2T5z/cXSKiw9fMDeg+ThXdYwj10T+/OH/0izMmr9lfsDq/XFJ/8bDE12ZPRooXm4spZ7ldt48ZjlUz6SRclO5d"
    "OjPeYR//8fZ7MlPennU9N1tjMFHzp2Ol/11wFgB+MXnMvaOGGgQVosfsUwtTAjtv1XX6DlTV769r2ld/qfL0ZVSL5WMy5qcP"
    "MfYmYgzMvXQDXQ+EEEIY56qiWKGRZIOVAfLtomULnp4yBh/LOSc6Yz06UygNUxRCIDRr0U9DEoLFj06WbTlUKaLD0T0mRTqw"
    "FMsEoJWftXl3Q7N/79KZ2e4YhD1opoal2fcsnH2ysfWuz/Il9f9wY/a9o4Y+t7tgY0V9b6N8Y1rs2hk5tR2+B/YfbW3tiYkJ"
    "Jz3su0U3A8DEj3Y/np3+9swpAICmQwFCKenwetedrfrtqRIAmOOKfWD8cISzVhSEWyRJeRKcn2q+vPVs2SdVdciJZVPTl48f"
    "gdgJF1SRkB5hQpDrAGB1CUhxK/WtH8pNGoOccI/OGOdM1xTVJhdUonYzXevg5GRja3FLe0G1Z+fFBl+9DwAenp0lx8cYBwKc"
    "C5uqHK2ovuWrwwlxYQGsoirby+uQ4o9np6+aNm78x9tbTKP56S2TR7tjfvzN962tPQAQ61RFeAC3kR6GdyKTlu44+H1VC+rB"
    "qUdvbfJ1T/xo9+Jhie/dOs0ZZtM4V7DwSSlOakvpxXfPlhfVtJFBtjmu2Mmp7llDEzIHRVqYIXp0jqhJhoGo3OsPV4ZAWI1z"
    "JXhFgeyhUyjFDcBCVCHkkq4ib6id/PFo8YW29uK29gaft6HZ7+3iAOCMCMSi3i7ujKD4OWnvAYDetlLTGWZArN54Wlbs1/Nv"
    "iHI6Jei8+ZPv2jiPiQkvumfO6kOn/lpU6aLU28XXzM3Oi4uYtvlf0tP2HjSKfItXRzMlFSXLbT+8aFZFV8+Pv/l+XFTE2hk5"
    "Bpl0w9bIHZ2sdqah2U/tdGx8NAZ6ViyE9hN1CABQjRA7LZiWjooOQuiIZ0SgvABCYGM6qgLG2/0FCtI5E/vqjZFx6tj46EQl"
    "3BUVnmyjsikKGzRrNS4/HB0bnRzlyIqJlrNC/ZAgpMPrfXxn4eaz9cumpr85cwolBKmPMNTbxf0O+PSWyRkO27TN/0JaP56d"
    "vnz8iJmb9rZ4dUn9mJjwwSqZEBkDACc6W0s83fghALS29iDIsfKgYPG8C5c78SGoXqYXBS6ExjiYKAgJVd/Vc7Kx9Vh13R5P"
    "W4PPCwATImPuzEqWRr9HZxSAEANleP3au0VlL+4sAoBVuRnPTZ8YripmmoAIc5UCwe3OCaD9KK8sK6pp3rt7lwzxelsnUtvh"
    "TYwIv8bKjNVYyaZ+lHrG+RfnKp/cdQwA3p4zafGYDM65xkW4Qjt8vqmb9lRUdWMc9O0dMyZv3I40RVLO2ry7xNON1L8xLfb2"
    "9JS8uIhkd7wkYpGndevZsjfKa9H6t7b2ZLntexbOljy4MS322ztmtPl1aZ0ez06/AszHKZS0thd7WvfXNbV19Oxu8CAqtRp9"
    "TLKiUUUdWn3o1Ie7S9LHDvrj9MkyxaSaPWdGlCoE5o9Rh4QQ9c0t1t2TrGph+AB0R6HBCCpjrxUmCgFKAq1mXr+29UL1y4Wn"
    "SzzdaB9wMQXnQqFU4/yWLXsPlRhbf5StuB2NT0xMuLis7V06E7FNrFNF4f3dDWOjnE40Fxc8LQCQ6Y4d7Y5BVIrflW756/k3"
    "3LHtB6Q4vg0LC0eLjx/GxISPi4qQyl2rcQmuTnV0DVbJTYlDbs9IGT84BgCafN17Lja8V1xaUdW9bKqhRoILnXNFodKpYIqp"
    "8vRlaZGQUNSaLgNjWbAQYN06XdO06toqaxqcdGt6GKXXsvN8CG8avD0nG1u3ltcgQl88LJDwMgZEiC7EQ18d3FhR76LUV+9b"
    "/9D0aLv9ti35KMWf3jLZ+hYjWHR9aKYNJbNTd4Sa4HAiHi32tD656xjGBOh4pT6hWpxsbMX1HXsuNmytrDnd1I4OHJkx2hWd"
    "6YrGVngAqPUavyKhqhDiH8UVLxeerqjqXpWb8XzeJBulms4oJUIIAkRRKBfiT4UlL+4sckZQVHfTOZuLrghu20yCVn0RotAg"
    "7HvkxCkihPD6tQuXO2s7fO3d3bVe/4W2dmt3poG7o8LxBSYpG3zeRl0AwGCVLE1LWpZzXSDsBMC8vNevYYIBffjCMYl/nZuT"
    "sWEHkgONBmbWSA9DLL/xbPnLhac9XToAuCPUlJ5OzTUYbTReni79F5PHzBqacO+OAziAn6Qmrpo2btx73yJLEK1uPVt2psX3"
    "wPjhcpmNQe4On7T7yODsFBcAFNW0UTv9z9FpEqELId4oLFn1+dH0sYP+fktetjtG0xklhFKCuXFiRnyHj9ZLVRBcMMEVSqxn"
    "G8iypMxhIM5H70KWfPm99HLyinWqiBCsRE9UwiUzMl3Ro2OjMXshdQJ/TwYBS3ccPFTSEhmntnj1LLf95NLbUBvQ2hx/YDaa"
    "9cEqwSzFtspL6EIQYmU4AoC93Kftr2syagynqxaPTVs1bdyszbsbdYGqM2towsSPduMNmC/ac7Hh598XhfkgMk51R6ieLr2z"
    "Wfc7IMwXHMu29wCAiA7HcCTLbaRdMRjCWRw+Wm+ktgRwwRVCOIC0SJhOB4A1c7P/MyeLmvlNhRC5nEX00wQvhCD21RvxvTOC"
    "JsSFJTicACBpfV2sY1JqUkj8Yr10xpgAm0KZEJyLcIUCIZiSq6jqdkbQNs5jnerJ++f9/dzFn39fJG39suGJGCg06uKX47Jm"
    "DU2YuWnvRLX7pzdMy3DYcOdHw9YLfcT0XFwwAwBz0hKeLywZ7YpGHqDofLMgFwDQmuG3PpoxJTnKgZnBnoRwa4oJIXXI5XcY"
    "+dcwHyybmv67G8ZGORyY/UESLxyTuP72G8JVBeMAAoSDwORHXafvud0FWw5VWp2zGTzTftdHYRJ69b6jme7YDIctPLgPoKez"
    "s0koxS3tF9ra99VfSnA4b09PCcT0ZsrQWKxlsWvrC8+8frzSmkk+/sDs2g6ftPWxTvXk3TOW7juOtiXB4Vw7I+feHQduShyy"
    "atq4IydO4bIWPmnkjBEjAUCUns0/Xo5vERMvu27YcwfOAsALuWNnbtrLuzkAnHr01pONrQ/sN7Y6bm3tQbe052LDfxecRbsn"
    "hxRySbXAAMjbxYel2dHyYACPQYyMKzHPijk6xjhipO3ldQ/uOtRV0WWN2vpjg1xgS7aV1VrNIoZdVr+H7Cn3aRhMZqe4MHcY"
    "77DH2Q1X1tztR4f8+YUa61QxYyOpj3T59JbJtV7/1soaW1tjYWfYsxPT958vnTFi5IszJmNmEQCwDIvmWO44iVty4r+PLLz1"
    "4S07Z4wYmemOfXLXsYS4MLRj+ZfaHtx1iHdzaqctXj3Wqb5544TR7pitZ8v+VFwlx2aY1l7MsP7JRQ0Hq5kZ9Vmbd1dUdWPx"
    "TuOcCrlPtcC8JNZ/1uSfRp8n2cC5YCAUs83Amskgjuc3SAvYp2jINOED44fHE/bGiUpMXmKslOBwokOW4SsaGWmLiz2t9+0o"
    "wLeNuhgXFbF8TMYFTwsSLifSHx+X6ooKf3vW9XWdvt/94Y/FqRnvzpqakT6cMyaw+mHufodR/vdERbv0yJJ7Hv775p/eMO2C"
    "pwV9SUpP52t3zgOAe3ccKPF0xzpVAGjx6jemxT4/aQzioveKS6XDc11xb2dkzx9uzF6ePRwtcIfXe8e2Hw6VtGDaUXDh59xm"
    "pOiILoSNECBERm2Yw3hg/HA0SghS0EGba3lAUefdCwCKDswWRHe1pUftYqSHiehwTRPnPJ0flVWVer1PTsx69oasZBscau1o"
    "rOkp9/qavXp3N5Pf9WkcAF7JyXjjx9M2FpX8x4EzYT4YNEidHhtXfrnzvqEJpy53/Tp3wrrT5U3MF838TuegN2dPUSj984bP"
    "jpc1r75/wdhh6cY6T7PFCJ18XEzc9AljB3X3dB4v8LZfDouIeip3yq937/9Z3vX1jR2X/N3nL8PpipLUuPgnxmcB8PyaFoeN"
    "prnCKi/7NpfVHPO0ZLmiV4xKWzAqPSqMVnR0tvpZtxB2QqidEpUIPchSOx2Kw0a/vlBf7rmsCzY6bpA9LGzpqPRLmvf1rUVn"
    "OtvnZyZhOQhZgJVLnXG7qvwo2b1i8jDX4Mj1pyo+2Vf6yaWL8Tbb0IhwR1gYBlBmlz8hsW98nhPpz0zPnJEUH223y59v7+6+"
    "4GnZ42mTONqamESBKva0flVSe6Kz1dOlt3h1F6XZKS5E6z2dnc8Xlnxf1YIK8UpOxidVdQBwU+KQ5eNHDIsIX/TpFnzaa3fO"
    "y3bH1DU1P/LSX3InZqx67EEB0FF/oe5iacOJXQCQMGFO2JAs3OVM0zSbzYa7AHhqqlYsW3LUS97/4dCamXkvfndAjjAzPXPZ"
    "8MQmofz+2NnTTe0IanGQsU51doIbUVa5T/uqpHZ3gwcnGOvs/1yMcGWOK9Y0KWLN/sI124olQpUxs1kpFzJ4lqlADEUXjkl8"
    "ZkL6xLQks5lBkJONLQBQ7Gm94Gk50+KrZz2IgiTWTI5y1Hb4tpbX/KO6HjMBaMqz3PZHR49EZ4D7C8hV7R+dLMMMgaR+rcY3"
    "nq5KiAtbmpb04ozJG8+Wv//DIQBA0w8A2zZ/vPNE5eqVz4rLdce/ehPpnjR0JABYOTFq2nzkQXll2dr1nwHAn379i98eOC5K"
    "z+bMnLX2tf/JJ43Ex55p8V0X68DA7eXC05h9c0eoACBf35Q4BMWuvbtbcqJPNmBqVlzWFo9Nw14jLL2hjXpqwohwVdF0RghQ"
    "Qk1DDwyEtXCCfqizWXdGUCyIzkhxk5s+332qo8tqweXvGfkKM1632lBZpJWeAG9u8HnRwmI+ubW155WcjEx37H98fwIDq033"
    "LYiwO/77QCGizE33LYh0Oju93lW/e/3m2XNmThp7bMMvU2/5WUb6cHlgUHy4IIOSaov2nf/mLSVnyfyF9+MWy8iDuRPS5y+8"
    "f/W6DdiT8/a5CzgS9A3o3uekJRxo7iqo9uxu8OBfJScAICEuDCcYT9iB5q6tlTUYl4lwhfSwECU40dkKABgroFuuPH25D/RJ"
    "qcxSMwBqZnQY58cu1mKBD0vTZPSGrwAAo0qZdpepR+s1Lipilts1Jy0BEdH3VS3yHtLDEHiIcGWwSjxdOu/mZJDtranjou32"
    "/3GwAG9Dha1ran54y056rBRL1ehd167/bOXPnmi/cDg5+yZneNjOr//OCj+TPx2dMgIVYv9bK6JTRtz4f73OBVcU9dyhbe9s"
    "P7Zi2ZK01PRXP/jkvtnTi2qaJQ+eHJWZnJy4vqz+QuWFzPTM2zNSAOBYdd3+86XHdbtkAwbYADA2PhoBXm2H76OTZb0Vwh2h"
    "Pjp6JAD89lTJYJX8cfrkH6clvHbw+EuF5ZgXkbBHCKELQa0rogUXhKgmZOecn26+vPVsGYl943OMldwR6oTImOtiHTIdDQCY"
    "lsDcA5I1IS4MLQ/apX31l/BzKTL4+p7MlOXjR6D6p/R01oRHPjp6pFzoe2DjN1ludfXKZyPsdkrpts0fA0De3LsAAE1Qe835"
    "3nYgOmXExDv/Y/9bK1APGNMBIH/dc+0152/65ed2m+3bw8evHzW8tsP78Yd/w/7D3IkZ982e3hkRu/VsGeocIlcA2F/XVNzW"
    "frqpXbIBOYGmadnwxPDIyHdPnv/8Qg0KE0bsjbr4SWri8vEjtp4te/14ZXaK6/lJYwBAWt3FwxIfGD98bvoQxA6azoASRVol"
    "ANQpyQkyesNXS9OSJqUm5Q5x2e12j7en1tNU7tNqvX6sB2BJAAAwj4igE+0SjrK2w1fc0i5vxuRlT2fn+rL6zy/UTFS7a8Ij"
    "0fRLYS/x6EanhhCdl8r2v7VixG1PjZo2v8PrPbbhl31SP4QHeD9nrLOxQqqFztiJmkvXJQ9pa2//YPO32GuFTYP3zZ6empxW"
    "3NaJaSL0cMnOMMx9oRhh6IPhoadLRxkCAKxQ4qzRcCXEhaH4o4NNVMInp7rxOTLNvnxMhqW4DzpjQgA1d5HGrb2ZANKt6Vhd"
    "EZz7dNbmDwAeuXUP0hdzudbUGACk9HSiTGHqBoPngmpPU3Ng2/IZI0Y+P32iTVW8fu31v33mqalyp6StfHgJbnJ87tC289+8"
    "hSL8w/s/l9RXcpZkJMaGDcnyXyppOLHL+vmoiT86897TM55aGzl4GFWU8sqyM+89reQsmbdgKbarDol1UUKPVtYgWDIMSEqa"
    "bF0NSXdjnsNanLku1oEIENkQ77CvLzzzRnkt6WGoMcghTJ6jg63VOFoL6VOz3Hb0LtZcjuw+NjrAhRBGbRpAbgfu9Wttfh0Z"
    "EE94lNMRYbczAI83tJCU0tN55cT1k6My77xhMqFUZ2zX15/tPFEJACt/9kRSfJyms25/z7ENv+xKmDx/4f3ICSMH9eifke74"
    "NmHCHACQfx1x21Pl9S0RDQW5j72GB+bhd5WcJbfceR+lFFsBKaWMsWNVdVY2AMDcCemjJv7I2L2304caH223xxOGXSoNPm+C"
    "w7l8TEa03f77Y2dPdXTNccU+MyFdGiV0dfi0R0ePxEhN47y4+TLiyT2eNiu0kZwILhAJxgUx6mqEgBBFTW17LjbIErFUt5Se"
    "zvi41OtiHZnu2LzBg5Li43DDZGvKrI8+BqHPnXWzPAPxwM4vkfpGzyXT0Yue/+atGU+tBYD9b60wNOaptXUXSyW5JdHDhmSd"
    "ee9pec/xr95EYIqP2rb5Y1b4WXTKiEkP/jbK6RScc8EJVTBKsp7oIRVCDg9H2MFJFBUVXT1ocwAAM+21nqbnC0uKatrmDk14"
    "IXcsNsjsq78k3cbY+OiQdkfM8GO5DT2NzA5MiIyxdgUYFbGjFdXry+qxDJIT6QcAzBBgFamto8dqUuLjUn/iDseuCi7EpeaW"
    "A42XL3haROlZ3CDzOoVnZBlVPS5E5cXyT3cfxJk/MW+SSTKlw+uT4o/kQ0JbhT2EB/JP0hnMeGptdGImYzpV1O0mDxDIQq8z"
    "mrEgde74v1AUUBsm5M2T3f1ev2ZXKFUUrAuhD8NQEUlU3NY+2hVt9Q3oPHpXlXsXr9A4n+hslfB3QmQMOdnYgvyUqbfR7phh"
    "EeGRdjuxdMt0dndXdPWgflkTxYGzQ1Q1pH2orqm5/cLh8voWOVtsU2WMAQiU2YiGgkkP/lYiH0nW/rQKBR/9AfKj4cQufAIZ"
    "lBTldJ47tA0dhpKzJHfatOjETMMH6roQQlUUnFSIQtw8e86d06cIAUIwIBSbLTlnn5+7+P4Ph2rCI40igaW1ItlG56QlhEdG"
    "Yt1NukYp4BKPMs5Vy7lmsvyF/CCjN3yV0tP50xumWV22ccJjYO+PoAMg5GFNovSsVaMnxQdyW9ZTla2CpmkapUQaHwQzkmpo"
    "3K0RQH8oSL7GsBl5AAARg9O9Pf7aon34QAwghufMttlsAoAzhBgEm8XxjNS9u3fhCPPm3hXldOLKFsYFAVAUBRPsn1TV3ZQ4"
    "BF0u0qfI01bsaQWAvLRE3Fdta3kNmm6JZUOMvlE7oUE7t5C/nymTxgurWsRyAGFgG3WjRz6QmwTzdFvZX9+bXnMnpAOA9HiI"
    "3BVFba+/IKFke/0Fa+6hvyDAaojQA+Nb5AeafnG5ru5iadLQkY74ob6mi5jDkGxIzr4pyukUAMzcr11VFCCkrqn5xIHtO09U"
    "ulPSHll4qykllAAwYQCToxXVb5yobGqufubHN8nUprHqxtvjClOdYTbsqpN2X1Y7RruiZyTF56UlJjjCA4t/hNCYAYcExgvm"
    "vnpE7hLX36kbWJnDqpv1DDN5UDte9khXQswgRVGtpAcAKftZ0+brmvbD+z/H+yc9+NsDO7/MSIzt0wFYGYB8Spgwp+HELsk2"
    "ZEZ0YmZ7/QXJhm5NQ22QaAq1gTEdO3GE4DgqzHVjgi8jfbhxAyHC3C5CZ2xTycX3fzg0Y8TIZdcNMxYQcK4QIgT3c1DMMi9S"
    "Ay22ZEaCw4kZthlJ8RkOW7I7Ps4eFq4qhHFO5IZcZuW+P5oiWV3R0SEVyqCFA8F/YJxZVR7JgegFs56SdiiwSFYU297Ub685"
    "jxgJaYrfwpwdqg5qFWN6V2MlAKBjAADkyvlv3kLDFZ2YaR4BbUxdUVRN03Z/s3HniUpECkIIzhmlCgZN2NCAjXIF1Z7rYh2S"
    "DcLcKZyb+29Ye3k0nXm6/U2+bvSgtZaVsMk2GrrLOJgHW9TW1od5SgEAT/UMlAo8hgfGKAkA3IMTI8LDqdLvkUIYr1qpFp2Y"
    "icdBnz+6q+HErol3/kfE4PT8dc9JqyJvtl4yP4o8k3pjt9koJYQqpYe3W39C+l554FNvCeBMJ0azv1AUhRBSXllWveMvXQmT"
    "59x+r6qqnDPjrAYAw2oBdHi92yovyRp1yFFB5s5Vhv+0Be8qKtvCmrv9AEAYY0AIFhPqm1uQ9Nkpcf2dzo3H4ngut3d3tvkv"
    "lYRW0IZkxYcHyhp1Fw1uSVsRlZgJANwMApD60YmZmIQIIXTvy5qalo81jLsQhBBN08oKd+PnI6bMURSVMZ2YS3mohQ3l9S3o"
    "dTlnxpZPQqBFYkw/f3RXeX0L4igBIBgDc5tlbjoGIcSpJsMVA4A0LGEKsZ5lbGzLEXSOAaH4fyAEl1J2dXfLw+ItywWEdRtj"
    "Ytkb0cpSxnRvj19crmvqIb1ZgqR0xA9FXnLGgFLB2fmjuwAAaceYDoSeP7IDCScpey0tYsnZNyH+wWgAIy9kA/56VGKmwIV2"
    "iO1AoNGXriI6MZNzYTSPCCFAUKoQQvAGOUiBg5c7Ywkh2wMR6Tf5uns6OwEgPDIy3mGPosIeFm4sQhAgLFtQy02ShRCEc+7T"
    "dKZruIocaSSsm2Vad5uRm31wbtmhhtCrHZxrrJ0QHAC6Gitx5lFDhhP0crhHFyFdDeVSaa6R+pFOJ2d6V2MlGZQU6XBIKUZJ"
    "R95EDh4G5lJnAgQ3iVAUlXPW2VCB4NXojjXXRsg+5/b6C009BGsSEeHhIZuJ9nmQLXb54xIVlVLL3ltmC6+1PYLpOuD3pVcC"
    "y7kflhPOhBBwxQ3VQ8/cCN3ElABAp88nLtehQjDGCJ6IHtgYjHLOurp7kHBXuPAJXAjBGSGUUKprGnoCU5Q5VVQC0OH12m02"
    "VVXNtV1SpTlKOt6gqKrcrMxyaA9I5wEAzvAwQpX+NgKVW3RTyyFMohfBQt4Tc29rXOj7bx8VEPJQ65buIsDFwPpiIYBSGiCc"
    "7CuWW7/goTihpwv02mcMmz3Mre+FAIJnOmKjktVyUkWAAM5DTrSX4I0oiqnQlm0FJKtwURZVgIQeLgVX3gf/2o5eIIbBCfQw"
    "Gut/IWhHMuvDBAQ67qwKE6ofcimPkAcfgmVRibnq1cI5WbYQ1u0VzO29hdGJD5a9SYxlnCJkP4b+6PJvnRvw7x0y8O+Lqbm5"
    "nvh/9lcGrn/vogMkGGDAAAMGrgEGDDBg4BpgwAADBq4BBgwwYOAaYMAAAwauAQYMMGDgGmDAAAMGrgEG/P/++l+RzQ1d/e6K"
    "EQAAAABJRU5ErkJggg=="
)
# Full logo with the SHIFT GEOPHYSICS word mark (300 x 155).
_LOGO_FULL_PNG = (
    "iVBORw0KGgoAAAANSUhEUgAAASwAAACbCAIAAABXpzFbAACuhElEQVR42sW9eYBV1ZE/XnXufe91001300A3HUG2bmTTCApG"
    "XAIuYBbE0Yxxy8SoSZTJMl91oo75Gr6OjpqJTpIxxsQlZqLRcaIRyaLEiHHBKApGQQjdKJvTdLM1TTfNe++eU78/6t5z69x7"
    "X4Mzmfm973zN4/Vb7nLqVNWnPvUp1FqD+0BEIgIARABCAuAXEAEA+C8AFL4ZAAAIAJH/FP4V+fMUvQMofBvYt4U/Fn5j9KPi"
    "ixARgIj4CxGAgH8cAYkIw99FIvFX5+ic30FUkPUIguBgf+/+ouns7dfd72/cWQKADzq7+a+biyUAwK3tADC2bdoZZ5wys3Xs"
    "315zw7KV6z99wdnf+9vPP/7r3z/wxLMvvb4GAKB6aEsVAkBh5CgAGNNQw18yZWSejmwDgHGFPAAc0dLEr08amQcAr2k8ALTU"
    "1TQNH6aU4qscnQFfTKTkhcs+zdRlC8+9v7eHTxAA7Dlmnub6nSUA2NbTDwDFnTv4r50HqaUKW9smXn7egs9+6rSv/eDffvXY"
    "0wvnTPnOP/2/nn29P3vymS3t69bvLA1ymvYc1ZCaupxXlc8hIlR4GGMyT8yuHj5FACRxTcQKhOyP2+t1qLdmfjJeolnX334l"
    "AlK00tFaDpE1BUQAfo89HK01gjUWJAS0SwAh/hdGVskf/RCnYC+ec9QY/YWP0h4URqab/UMIQPKEAfg5v0QECt2PIIBBVKVA"
    "r9vyAa+/Dzq7NxdLcsHxaus8SAAAA/t1OQh3DqUAAI2hUgnKJSiW/Oamh+64/tIlPwh2dY0ZPeorn//MdTfcDgBQW4v5PCgE"
    "zyet448AQDFc8VDIAwDW1Hp1w8aNaWETnXzctHGF/BEtTVOmHXX0uNG+h9L++H8oug52K5RrIDI5TG+j9p87du7e3rF2xdvb"
    "NxdLG95cx6fcubdXlwPq70sfJOTyUFWFnhdeh/5+Pn0o5O9YcvWN331QlwOvbthDS/72htvv2bahAwp5yOUxnyel7Kf44VXX"
    "8pOWKuS9Kb09WaOdMu2olrqa5hGN0VIGcZaHYyqDvTlc/R/G/OhwfhjEwWb9KFHl3QCAAHxnnTv2GR5C6HEoaRBE5Gxm7jpw"
    "XuDtIHKibJEUvQmFqWH0vWC9IhCfo/3O6JuR5OVkx4gY7f0YuZNwv1QALXU127ujE93avn5nKVyLB0n39dDBYnwZosWEAKQ1"
    "lUoAMGb8kZ++4OwvzJowunV6SxVuA2htm7j4wk+eccYp69f9+YEnnl2x4hXo6+PlqKqrPjJ6VGHkKF5tU0bmx7ZNO6KliX1C"
    "S11NQ31dNS9354oZecMoWjfRbUFE5+bEq4TfB/FVlTeciFqaRrQ0zZ01J/6hg6WgZ1+vdf5yY+po3wQAnXt7A63h4EEol7y6"
    "ulPnnXT5eQvYSO7+6S/+c3fPuDEtU6Yd9cSdf/fQE88uW7l+e/ceyOVQWB0/9EAfP9k+ALB3P/918zYYN6YltENo3xzZoVhb"
    "lZZV6l3oxFp8jTKNh0Q0Nsj3yoWNmYZONrbiO2NtP8PBkvC+HCDak6PIflEbXdmM7bYKkSHif2sLiVcRJfauSqEDnydSZIuU"
    "sdNnul50YzoEzIx/yuVg196exFpkX2HjMQ7Dzjj9lOba6s7uXc+/uvqVzds3vLnurDkzjmhpOu3EmS1NI4DM6k3b1q/7s42+"
    "QkvL5yrcbDKG+GGvjY2y3AUw2M5NcXiWik+juJ3fJq4GKgSlvErfOVAsSfsEgCnTjprZOhYA+PQ/6Oy+7zcvf/GTJ9vT59cf"
    "eOLZjvZNnXt7OSyXexC7u0NuQzIcHcT8EmdK5LgI/iBWiHftMoqufhhOxW8Pt3IaJGDOsG8E98ZReDcJCSm2OTJ8ZPa+ERGS"
    "MQBg2GvYO0UEiIZIIfJfAYAzKgOgED2F4ZUC9BQOeqUcexTWJSPUyI2Rjb/tfhOmfHxHiACQrDFmLtD0q3xVyURLMbq4CkEp"
    "lX2tifp69+4vGjWkprm2ml/S2pz5hW+sWPYs1NZCVZVfWw8AXzpt6ve/fUsp0JlLSuuASHomBCKlEDJ/Vd7L1LZqiKJUz1mh"
    "vGRQ2duQ2gDlco6ex0uQyGZgClEheF6GfRbLga/U175x4z0PLoPaWgDwRzTrgb65s4/93U++bT/S2b2LM09O/5pqqrCyIzPG"
    "GHEMCgAVInD2LjxOZGl8xHy0KlrDSimFmGmvxpgIoKCEL0CsGLWGR8U/FN0CDyFM1w/poEUOGe4PLl4CNoeKcjK/GGiF6HtK"
    "Hb7dAwCR8v0Q2NCaj4kI2G7ZZBQA8NVMeUhKogyE4mpJDCLa5BBtnko2QafMBCjhJBHCL8bw4fx0tOnG8XIYaShVWz+sFhAA"
    "tNZEpAnyfMq1tX7NkEAb8ZsKQAda806GGN1pcK1DBibRjXSiehTez+6eRMaQUuh73uAusRRoXzkOIFwq8s5a0429J3rOT4Mx"
    "mu2dF6KK/hj+t7HRy/lB/4GWKuyEWgBQyisHGgA8T7U0jWhpGiG8vQm0e7MREcMQmo9BIQAoT+wONvkJDAGQr9AYyuX8wV33"
    "bvBLvfs6BjQAtFZ7LXU1I4cPUwkkIspidnTv7uzt5zfz+/N19cMhaKivq8r5mZfaGKO1QQSlFF8WCyWicLAyKSCb5Nmzi24v"
    "WrCFwN+zt+elrt7yex2b60d+8Kc18lcTGBc/chNaW6u9aeNG/+LXv3/giWcvP2/BxYvmV1oXgTE2UogiBIGsRkAPIhBjgOnU"
    "M7Qi+yJBwoDdvUa6Vkis6Kw4ViFSnEOi3HbZphgmUkqRNuEqzOcZrYGB/VA9lI5sUwqrC3kC0EGgAYA4aiCo4AVIAgXZ4EO4"
    "HANDhZzveQBEqzu2MLb5/tAjx+/fCgD8hIHHKWNa2BUXy4HdtkW6hInNm2JsLOk5icAY4qjH3rhc9J1UKkHO96qrCiNHwbbO"
    "aFMhz1NApLUW0HYYbgAqm6ynnYbcHYjIULg15n2v4IV/9zwYKJbWb+vMhtYKw8+cPgoATho3mtcnh7tpvxLtbdQ4rEENqckf"
    "KL7btaf8Xsdznd2bi6Xfrd0BANC11WJmbAUcRR9/4sd5IzDG+J5XLgeepwjA6BDM9RiBRzfP4hQQ01cZ7V7jjxo5/Nzhw8qT"
    "RveW9QejGzsGdPm9Ds55flcYDl1bN2/rBADdu5fxCcznvbphX7x00X0/fFgDvvRO+OYE0NdSVzNiWEPm7kXSD0aHghR5OAmC"
    "osD9qGK2KU0rKl2QxWbSyYOMJiQOgrFfiryYsAfPU6Fb3rOHwdNgxAgfYMOb6zq7dw0tqCFDG3zf99OxjYnjGqX4ZnCwwDaA"
    "jB25vshoAja/gWLpyWde4HTLviEEciPUkYsiX/zkyZ879yx2RFprQ+ApuY+FABnbDCJStBsTEQeEHoLnKaWSASkZs2PXns7e"
    "/vU7S1Au6XKeSiVeGHy0SikigxAFGxXzpQSSiRwLMCKlFHrilweKpX/9yeMA8Llzz/rHR5/+1WNPb9vVg8ZQfx/W1E6cNnV+"
    "27Cz5swYd9Kcqc2NE+uHJNIBiXKFRawISQeAvKeaa6uba6unNzXA0RP4bX379mzcub9jQG9+ZeUzK9fc99DSYFeXBdvGjB51"
    "2/WLX9m8/Xe/f/3n118wa85cIoMAnrvItTa8hbHDSST6cjuIa4HaGIRKW7az/byyeTtubacj2xghPPWKbxZ37iiMHLXk8nMf"
    "eOLZF15ZBQBe3bDYkY5pgeYjz5w+SlqmGlIzorqgVLgM3DgF4jJFuHeHJTKkQbDlsJImiymUEbhnJJCDALxu1Epc5PjFb563"
    "5bUt7euWt+/dvK0z6NuHxng5v2VYXWvbxMnHTTtp3GiGH44Y1dQ0pIBKpX9Xax2nN4gWGDCGEIFtubN718+efOa+37y8aWM7"
    "AIweNtRC/OnH5m2deqBv4qS2M0+ffcWnTmccRWttDG8fMTpjooTKU6hSx6a12TVQ/GBHt7zp4Znu6uJUcNyYljNPn8239YPO"
    "7iNami741Gmo0Jr4YElptJMaQ4bIVygtnlNKxrc+6Oy+/p9/DLnc7X/3hWdWruE9qLVt4llzZpxxxikfHT9afpDIaG3Y3BVC"
    "akUnDomivRWI4k8l9p6+fXuWvvDGyhdXsL9lH3Pjdx8MuroXX7YQAJa37x3TUGOh7ynTjrLxSCIeDFNAlQWfIKAt1rNrJDIc"
    "T3BIk75JfKVuuePO9TtL7K9PGjf64kXzV3ds4WtnH7YQzA8Oa3MTWj8+vqWpporIqXzJEr0Fm7Mrqm6ZBTgBZRA/rBPih6tj"
    "Wj+FmJFwExGip9RAsXTU3PO3d++ZOG3qmafPPmncaN5WeNGsfHHF8va9mzdutDVGyOVGDxva2jbRYoPzjhnNwGDjsIZCVozA"
    "LgUAVq18gXH/tMdLPKxZWr/Ej1OObr38vAUXLjxTKdRaYzYcSl19Bz/Y0W3DH1u52bytk2MfrKnxqmtPObqVNxc+ZQDY3rH2"
    "J6ve2/Dmupfe6Rg3puXPv/wBOIWl7PIA595KoSfWVVffwB/e72Tn09G+afve/dTVNW/hgsvPW3DD7fcAwFM/+97M1rHlclA8"
    "0FtbN8wGrlpraz+DBv5YAc/EjHcTGYY2ANJxHK/8ZSvX33b94kkj8xfd/ljH668DADYM49KLdTwcGE9tbmwbVpu412QowXnB"
    "NGMmOr6wOMUXjhGXQOu8799538+vu+H21lNOhuYjN7/xGgzs3/ri4yIdP/SKN0QSnLBcgAgdpUTmSE7Ch4DEFBIb59h7nIYB"
    "MaumdFgoF8VeWSk1UCwd89df44vO5Wx/RPMpR7eeNWfGvGNGT5l2TG19o9ame/ceW8MIl1TPXi5zc5neYveJ6H1oQdXWN67u"
    "2MIu6IEnnn3pnQ490Md3V1a6K3lCWZebOKnti588ed4xozfuLH32U6cppbp27cmsxITpxkAflMscyzCRgK3uoyfOnjx8qO95"
    "HBM999xLbCrb3t8KADC0Do2ZOG3qhl/+AJVyggex9pN0JaK1O/e927Xnhedf+N3aHTblsQEUH/lDTzxr2RRLLj/34kXziUgb"
    "Q4ZQoUrgWBbucrLNmNORqOhwEFRpt+a/EteRABFBoXrrva3nfO7rrW0TtxWGQ9fWL37y5G9ceckjS5fzxeQPhlmleMhklcPm"
    "fM5HN4fyAUC7IawtsQOGcQsB+BwOKuV5anOxBIU8NB/JN2/0sDqOo4rlsvWctp7B4ZbI0V3KRwSf8j0LyyZJfk0UucbMmAh9"
    "IbJ1jSynTQzYiloZSDScY2JjiBeQ3QxkfEwCr+Oyod/QAAAaUA/0rVjxyoplzwKAN3LEqR87bvJx074wa8JpJ860YFVn9y6m"
    "qtjwdXv3Hnp/awfAiuUrIJdnV2Pzus0bNwb9B+bNO+ny8xZcft6CDzq7n1m55qV3OjoPEri+LhlGDvR51bW8gjnoWPniijk/"
    "+g/du/eBJ56NaQkDfVxsQWNIKb+2ns17ftuwsW3T5h0zenTrdLufdnbvev7V1+/ZvJ09XrCri0EpyOX8ljHMLgoOHnQg39gG"
    "YoAm0LTn4AC73M2vrIwhEIAzp48ad9yRR7Q0SUClupD/9r0P3/PgMr+5CaqHBp3bPvjkydqYUjnIecr3PYjy2ATUlHKCmGCu"
    "REs/LOLFkHgCpo4WKHqeMaYc6Kq8AoBtGzq2793vVdcGmzdtaRsGAJVQSWNMsRz0lrU50M+wLQCUevf1QNA4rCHvK5lc+QCQ"
    "870QmTbGCJtxCqBhkZcAgGGYD9paj2jv4H16aEEphXnfUxEEzOfjRSfqkqoke4jiEioBU2PIrauSYKyCtSeMcUUCUggDxdKm"
    "fQf4bDlkGlpQuSF1hcrQtt1EjTGolDEm0KQYEkImwIXZWhDo6kL+0xecfe/3H4LqobyUldFYM4Sqq0792HEd7ZvYIH8IALW1"
    "Y0aPWjhnypxT502ZdtTME06dNUdJm+RcyzqioG/fts5eKJZgQwc2NmJVYcXyFSuWrxgz/siFc6Zcft6CO65cuOLt7WxaiSA/"
    "HfC/snn73RGVDBuGQS63YsUrlnTm1dV9ZHiDzF2l1Rmt33p/O3NBl7fv3bSxnbq6mMs2ZvyRrfNOeumdDjb4oG/fmBENhTGT"
    "Nm/r/OInT/Y8VQ50qmIcAmu79ux9qauXXzrjjFPydfV3pnAUkZRqrfURLU1sgTH9TSn7kSAI+NZE/hDTIEGEg5JLxUWMk4+4"
    "HksOkk3WM+V8pTyPKxbr1/3ZHzdx3PEnQNfWzQB0ZBsRHSyVlVKcR4TFOQBEpRRW53PVhTzUVrcAQFODtM8EBRWN1mve2wYA"
    "R4xqaq6t5jxSZZUyichTaqBUPmru+du276j+6tVHvPz8po3to4cNffeZB4cMHaaNqRCdHwbVRsApFbl/lVM9RDxYKm/ad4AR"
    "51c2b0/HBmOKuy3DmNObB3547/Leobd+7YLzj54QaJ2oDpExOgqbOdncNVA6+aL/wzAJ6EAh6t7eefPnPf9vdzKw9txzL21p"
    "X7ds5fpt728N2Zi1tWNGj2I4IeFnLO61ft2fY6Rn48ag/wAzAXTvXtqzBwDGTG79yuc/c8gw/5mVa1a8+ibs74Vc3q8ZwrxQ"
    "v2WMDC+nTDtq0sihtfWNMs9hXx3Gmdt3QF9f5pE3jxh+xqXXrljxCtbUUH//mNGjCiNHQfORb999bSGfM1q7wQjFNeksRgRD"
    "okTEyx2i8IQIcr73yNLln7v6Fq9u2ClHt0rCTQL8YOQJI79hf0UbQqAUVu14qrI2nrIfjdkL8oN8W/kG2aLIS+90BJ3b7lhy"
    "9TeuvKRYDsLabBZt05ay7S6gRLWQeTKoFBLR315zwz2PPNs6e/aZp8/+1uUXNtdUBcYoW8WLXI4h8D2vs3vXkQsuD/r2VX9x"
    "cfnRR/RAHxthzdB6FHuSNkRAKOuBgIcDmEicszIWKinLlsumUOzExUDv2bOXURMO6kK8YaCP+vv9miFf+tQJ9zy+wh/RPO74"
    "E8YUd2/r6ZcrNcmrIlMMTCHnP7J0+SVfucmvGWJ/6LVf/WRm61iLqUjTYrRm07p32Zagtpahxfltw9hJJuwhCIKde3q2d6w9"
    "75rvbu/eo6IKg+7tbZ09e9PGdtLa0qM5BtEDfaQ1HDzYOuPYTevehVzO8vGoVHr47ptPO3FmgiCWOLzNGzcGPT1yy1g4Zwr3"
    "i8jD42htdceWEz79BV5AWFM/bkzLrbd+4/yjJ+ioiMqhD0VsKkPEpT5NYIzxVcSIiSoZRJbfGvfpMDXiE5dft2LZs9jYOLqp"
    "0WbR9ixOGjc6JAwKF8ppke97/OVdfQPmQD8AMImHy/H85lEjh/N7mGqC7Lyic7DkRFswt/Ds9u49tGfPmMmt7z7z4JChDWEQ"
    "G9f8IK4CUTYJxEvxe5CIVq18Yfa5V2PDMOrvv+raL33r8gubhxR0qiHBGOP7/qqVL8z+7PVYU1N12ZfLjz4CAOOOP+GXty4G"
    "gJFDCgBQl/OU5+UQmJwVmklYtUEuj3wYbo7YVSzHw5Z93J3V7mTM3kj0Ltlil+5+f8q0YwDgupv/mTHeL8yacN29yzhx4t09"
    "TFcKeU5XPj6+pbm2OtBaIZ5x6d+HzLW+vquWXH3P1y8rlwO+VpoggaolVvz7GzbonbvCZoWhdWNGxJHhlGlHTRt7BAfPqzu2"
    "HHfyX0Eu71VXGeVBuXzVOSdxSpnGSLnPaOGcKT/+9Wvado719z98982csfCJy9Q0PgwAXuXW8BIgexAEmkI6GzMH/vaaG+55"
    "cBmXzq669kv3fP2ycqB9T9lb4Ck1COdah5RZUApNlNkrT6GoQRljPM/r79279IU3AOC0E2c+/+rqJQ88uXnjxpZhdXyoDCxx"
    "5eALsyYwMGav+bKN2194/oXf/f71SgtqTEPN5ectsGbMCadFnmxBgn/lpXc6GG1eNPf4jTv36+73OaLhCjAKX0dESqlAm5BP"
    "l1VcsO7BknswCHRgzPTzvrJpY7tXXRvs6rrq2i/deeUl1XlfRzxFCNlbJseu4MvX+y1jchdeHBphFO3YJcskIMcslcp7iEpZ"
    "1MpExVSU0XrK9LiQkyAWsp0ZY7Qh+3oYXiu0CaeJSvX8Q7IkxVCnNbkzp4+65+uXDdh2HoDesgYA3kcBgGmQWmtU6k/vbbv/"
    "17/nDXLxhZ+Mt0OIU33eyxWA3ZWZLP7Olg/Wr/szJ4Qvvb4m6Oq2DUQcNzJAwp0Zl3z5esa+g85tiy9ewIFQ5pLiwt0Pv/Nj"
    "r7oKlQp6eh7+0e2nnTjTZnfFnTt4Cw+7rmpqJk5qsw45YXjlcmAiHqloYgudYdeuPT978hnGA//vhWePGjlca62UIgKl4GAp"
    "WLZxOxOwxu3byYvBZukN9XVVOQ9TxRJDRgcGMWKAARFlBJOrVr5w3b3LVixfgTW1c0+addacGQDAdtLRvmnhnCmXX3UlWxFf"
    "KNuoUQlP5ut2xadOX7/uz0seeBIA+PpzbP/CK6uoVJo376Q7rlw4a87cTJa5oXh9ep6nFA4US/Ziru7YwuUfi6BKROqIj874"
    "xOjGKWNasFQq53L+t+99+Lold/kNDUH/gTGjR33nx3ctmjI2pyIiBxEglnUUj0VGePBHdytPYU297t0bLlZPfWR4A6NtdGQb"
    "I7MAMLU5DrrYMhsKuULOi2lbBFxrjXYUMEQ5L7WXkCkHBgB8D+W95A3bD6McjLxvTBu1dDci8BR27dpz5Knnc1Nc7sKLR/zy"
    "5+8+82BtfeMgJQtjDEPWicWhtXYjd0yEz0aHibg0SGPorfe2Wg9Z3Llj+979HFhySvbwQ3cBwOeuvsXL+UFPz+KLF9CRbfc9"
    "tLSlChPFw86DxJWS8A52dd9x2/VnnHHKCZ/+QtDVzaURyOU8oHGTJmUaHgEE5cCExCusyC3HkPQjzzHuR42oP8VAs/N/ZfN2"
    "W4HgAppNzicfN+3/Xng2FxvHFfLf+PLFst5QLmveBUIqMoI25Lkchrt/+ott72/1Gxq+9KkTuFa+uX7kQ4/8dvMbr9l63aEj"
    "LD6240+Y9qmTL5o4mtGEXz329LYNHX5z0xevusTSHpj5hIiBIU49fE95KUe3+HsP/u73r3OJ5aLbH0sUb/moLr34E4umjp8u"
    "oBoMgkB53o7uXbwoIZej/v5580668u//9rxp40CUU9gTrlr5wuzPL2mdMvmDk087eN8PwPM5+MGaGpmNxH4/aqvLdJXWLOty"
    "XsH3lKcSi7izexdTWzlA3/Dmum2F4WOKu22DDAdyMyceyXcxCIKYIx+1M1u0FhE51Ons3nXCoiu279rr1TawEb629P5RTSOC"
    "QCtM0DktlEaS0hmCyzFhmio3oEGiD4CjZbm/nPY316xY8QqjKUyDYlsCgOuW3AXFEhevL/nKTfY627a9YFfXvHknTT5u2g+X"
    "3AW1tXfc+JUjWpouufRqSzT3a+u5Bfm1pfdLdjWvdc/B0rBCsd0J++3pewqdqhMRAchw1FYX73tzK6/4oG8fHDwIAPPmnbSt"
    "p3/Tune5OTjsLZx2VEtdzagRw+QOyxQ8G9FwxG7ZfFwiuuO26+97cysATPvUyau6d/MHZzUNH+REVnXvHrJq/YFZUwBgyKr1"
    "Z04fteHNdSuWPdt6yslLLj930dzjOb4tloOQF6qUikKtNK62uVgaV8jf/dNfbNvVM2ZEw8I5U3hv7TxI7G8TSSyfFCIoRNRa"
    "a0M53/vba2645/EVfs0QDcjJ4eILz53eVF8OjG33Vkp1du868tTzx51yxgdtrQd/dPfopkZLqNu07l3q77O1LwkbWIjcb2hg"
    "epcl+9iIxYbIDAe/EpWn0qEXAIT7XNdWTpO45c+eZLEcpKOpeJVYI+zew56w/Ogjr/3H92e2juWsLw3SWiZ3Bh8YMRMHHowG"
    "gGGsXNIm73urX3tp9mevx6oC7d8/ZvyRT/3se3wFVr644tLzFgDAxp0lXp3Pv7o68/umTDuKP8IZ1C133MkxLQBce/P3V6x4"
    "xauu0jt3PfzQXRcuPIObkjybsccEpQy+mdPWSJBBJ4KY/x63BgCYMJZBy9RZ293zp1dfZ5rbaSfObB7R+NW/v/Gex1fMm3fS"
    "WXNmXP/dn1B/P+NkMlo7YlRTc21VlMWY0BqNsfEIU7VWvrjingeXeSNHfGR4Q2H67C8edwg3yDazuVj63e9fZ0aeV131T1df"
    "Me+Y0cd/7FRmGtpV5EW+oVgO2vf2vdu1p333vg/+tOZ3a3ew4w369vm19bd++a+fWbnmxT+++eWFJ/7gztssC6+lrsbaXqC1"
    "NhSFbNHOrbVm57Bm09bZn/y84UtWLo9uavzybd9iv2mXpiHyPW/x9x6876Gl/KW3fvmvv3HlJXLPC8lH3XuYaMuBUGj9fCnZ"
    "Vfb1ybJVwiZ/u33Pqp79APCRLR32VCVZOb6cwhptiM8hRLkc+L4yFJJ/dNjcAJ7vvdvdc+zJ5xhtrBGu/MH/mTVnblTscldj"
    "BXuy1YsIds6wRkzpEcRaPYh8PU/7m2tWLF/hNzRwLifrvzLB4KTootsfc7L8nTtuu36x/Eg50GHhN1qjsz/5eaMNKdU6ZfLb"
    "//H9Qj4HxiSwZahI+8LkYVtiB7mMP8nFJdt8FpK0lBu8FcvBL37zPO/dMg3jXupEJMkG2Ta8/pTmusZhDRJuBYDqQp4ZhdxM"
    "rAf6PKBTZs9YseIVAAgVRiKSU3SNSlAsjZncWhg5qmPNW1hT4wEFXd0Ms3EwFTLjCIwxPft6X+rqtYaXvkzMU7N1pjNPnw0A"
    "dh1a2/MQZOtjvH6M1hRtLbwasGEYR5jz5p10+mWXsB1qY1TUV4q+/+bKF3h7ntk61uZjFvbo27dn/bq3Q27h62uCnh6rWeJV"
    "1/JlStpkucTVLUmDnjLtqHxd/dSmhrc6ttz/69/zpsXO0KrCOI4RYPMbr1lTzNfVl3r3cdzLRXx+sMvd/MpKANjSvu4nzTPK"
    "jz7y0JK/vXjRfO5PsRhsGoTNaBsTvQIIaKzPdEw3w0Tt3nfcvM/6NUOC/gOLz5/3gztv414k/rSnVEkbBbBrbw+TuTtefx2G"
    "1gEAB3VQLrXOnv3FT558xhmnHDN+dDnQhZzP5WClVCkImH1y3ZK7/JYxwa4uhkzD04zr1G6XSmyTUYMHZHRCZFA0QyuMWBeu"
    "OgCXBI0xed9f/dqLc/72X8LMrWvrpnXv3v73X/rGlZd0du9SQ2oyEvID/WpIzfAhBT8Lb+SiIlN5eEVddc5JEitOPDwgpiVt"
    "6+lnI2TK3tyTZj3ynRsa6usSmVEx0D0HSwwxVrsyHIz5K4WrVr4w57Kbx02aFJLpe/f+7K5vXnT2maVA5zxlWZOZ+7kvCcx3"
    "XLnwhFdWhautpmbFilcmHzdtKcDE+mmFfM7wFVYKjJ41Z+4sgSYrAgAKgrAIU1vfOGvO3Flz5mpt/vT+No4Wlq1cv21XT9C5"
    "DXJ5XVXgZDLkQOV8gCEaUANs37t/24pXVixf8cNiiYvU9xRLV3zq9Hu+fhl8/bLH33mPoWcLToRJf9dWNkUOZu57aOnvfv/6"
    "ksvPnTQy/7Wbl9mztZpO1p0Wd+44YvrQzZKJwru4Q78S0Sxmk6Tivv+YkScTRdkFj9HfEBEf+OG9HGeNGT3qm9ddY4i8kBgZ"
    "At9c83j+1dXX3XA7Njb6DQ0a0Kuuhdp6PdAHULN5W+d1N9x+B8DMKy8pB5pRcuZn5X1Pa/3VL5x/329e3rTuXSiXHnji2QsW"
    "nuHZZZGIM6OQUvYfVWhClxsNWr8fCnRhyGiSvlEhKg81cHQHQee2jr59/rZO7g4LI52RjURwMCJ8cX2P983ye6uZMCT179ZH"
    "snFXfu1S3Nr+o2WvGm3428ZNmuQUTgEooklrz4Oqqikj81z6o5698+bPm3zctA1vrjv1im9aESpZlpS9tYw1ct4EkYbAxp2l"
    "oKu7o6cHa2oZE5k0Mo+hRoBNmykBIfBK8SlsmlRam2NnnTxx2tRN6971cr4GxKrCrx57+ssfnXHXq+tunHtsMTA5T3FPWjkI"
    "IT+R1nO5E4BAR9boKTWzdezM1rEXL5r/zagA+rvfv84JKwfTaIylkIeIThRCLJwz5ZmVa154/a37Hlo67vgTlnz6+IsXzT//"
    "6Aldl1/4h/c70/TfcVGAyqa45IEnzzx99llzZjCSFl4dG59s3wFVVbC/t3X67JQ5xS25ocpUpFsClVsZky7TLmg3sI2EAcj3"
    "1OqOLT/+9Wt+zZCgq/srV1/R0jTCumJH6or3iEKe70u8o1fX6oE+GNgf9yhHFWfbE2aMqS7kf379BbM/e71XV7dixSur//ji"
    "rDlzbdDlaA3ELfR0KMITZv0j6f+F4hbGzd0AXtN4LsnwNuqPm3jfm1s3f+/BwywbjyvkoW3aES1NrFwV6dacPefU1Zd8+Xo2"
    "zvltw+5ZU0JhhOEheh4A+LX1Y9um/eeyV6Gvb97CBY9854bO3n49a4IVg8zsBwq3gM3bAeCF1NvmLVwAkVrk5m2dG3eWZgEY"
    "AE8oe0omq71PvoTgczl/yeXnXvLl13XDME6etm3f8fsHHz79sktufeGtG+fO0NqwhpKvMFJTEj1FCIEhbchow3U2ANh5oMjR"
    "YMeAzk1onTuhde5pc8vvdax8ccWPn393zIiGzr29ANAyrI69EzdohffwyLaXnl86cVLb5m2dm9947dI3XlvywJNf/OTJn7/k"
    "vPOPnnD+0RNkI4zF32Bb57jjT/igrRXaWn+3tgMAbrt+8QNPPMuE6THjj+QKyvL2vR2vv27zBIYxMmqV8ep0OjuSpMR01if/"
    "66CsIU7KbpBj9XkLF1x9xQVBEHheWuoi5oVC9VBP6JfZJ7ERJvjLiEp5QRDMmjN38fnz7nl8Bebz19277PcnfhyzNC8ymhBc"
    "ZmbSHDFDFC2K4kH4/7jRgYtFuvt92fwxbkzL5jdeu/elPg+IV0KiUSvzwUGNjWg6D9KXTpt6x5Krr7vh9o72TWfN+QyUnwWo"
    "SZgfu75xk9oAQO/ctfiyhXNOnXfCoitiQH5vL19qt7N2f/ziwH55kInOMj6joHNbulVOXkMUihEYau1EW32xXD5q7vlMFQ8Z"
    "911dVy25+j/Htl40cfRnpo9nWrOtlXOsLC0NANp3hwmY1ctgckOYdkeXnvr3WVSGX5fKs/HtiRydLZElyJC25NXVN/DBjm5G"
    "VgFgafUwANjbUz6ivYNTZ+Yrc8s/M7A0IJetv3v7PyqnG5TEGkrJuR4eozVNzLfIqFJqx87dYVkI4I1nf8bZdSRLgeSKjRbL"
    "wfptnQ/88F6rsxR1nvbNW7jgOzd9bcqYlqp8joiySiOACrt27uaqDBhK/Nzg7PZBOvFsP5oraREXhjKvCZ/7CYuu2LZ9h1dd"
    "ZYjoYPGqa7/E2EZmtCnF70IjAQi04V6Q8GCMoT17bC3n4btvvnTJD9L7FGMw3JW7fmfp8vMWfO7qW6i/D4cOBUMQQRstw+qk"
    "gjMvUSmRCkK7mYHrz119Syi7Wi6Pbmp8ben9o0YO5+oiOm0JyYwGDbf9IgJRoI0t3GPDMGU0KsVHc+ut3+APtFZ70tKkLE0M"
    "HHGGluo0TRhVKLOby4VlDA5Ec3lgHZdcThmNNfWHDE5aqrAwffa0T518y5xjbA3UGNp54KDcHaY2N04eUecrxVBVIedzEXL8"
    "/q3Tj5tTlc8ZYyrkP+hy5g6Xij4Ie9j3/cXfe/CH3/kxlEtX3fAVBuWU8jCuGSQlnpXC1R1brr35+4lvY5mfULUahVQwhsJ0"
    "XIjy/ZD4CgCMAIl6TOY5fAiFy8HtVmbVAMglsW/f+/B1N9zuj5sYdG5jEvwhu1BLgWGsMnRZvf0AcP+vf//D2+5mVG/cpEkd"
    "r7/OCd5J40Y/8MSzL7z+llddG0fs1UMBINi8iWuwAHD3T3/B8Rf3mnCJiNs7D6MFx3kwoc8fNzHY1XXHjV/5xpWXxMlFmiEt"
    "OvPipt5oj8euXbsvvvY2JjQnPit9lIyIbFVQFpHTm1Cimm+b09J7lWV7Mkt486CtdCy4lLvw4mENuX858aPnR5Ih6cfa7p7J"
    "I+owktawcC5FlHbpwdJieRV6/Q+t5jCIKxgzetSq3z06YkjBqZcnJZ0RgMraFHwv85u59JeStouVzZl0gohnXvr3zApg3nlE"
    "9zm8HaXieUUiJGEZb5CSf6x0M7C/Z8bn/qFj/YYxIxqe+tn3jp0whs/CyNCacyerXYOhgqz8RuY5jBk96qmffW/KmJaefb3P"
    "v7r6tBNnNg5rWLflg/t//XuOwhLbFvPa17650msaf/TYI6zvgVyeAWQKe01D+UN7442I+SMlTiICz1Ndu/acsOiKzr294yZN"
    "evH+W5pHNBKZSsMX4tQEyO2sRyRDnqeYAlt+ryOdmx7OY3PRyW45tJABp3xw+wzrR4FVlGL4JJe38p6HfOQuvJifzJ8UJhIf"
    "2dKRQLfGnTTnr6aMVQwYIBoT6os4jXCHkpSEQYXNM7kzJPKi2A+IW868pYTogdD4QALyFHb1HbTBv+QbNddWaUNolQcSdB/h"
    "fjkIZx7cD+68zYlIHYmdtKTPIC1mTtkmqlOQKzcbMQKiNj/P8zh94Fq2sx1ImQzBB4h1ugDKga7K537+9O8uufRqKOS5vlou"
    "B5Y9z2fz7XsfZkJ2TGwYmb/jpr+vrW/UWvMuzOSVnO+xPbfOOHbtE3f7SgEQVJZfSl8Zll/o2dfLbStGa0AcPEbiS+cnvg0R"
    "tNbVef/8oydAZZfyl3kQAeLi7z34wyV3jZ7cykwRq7/AM0bYSjkVZAkGB0G15deqKnj0EX76a+GleYgCA3Fnnj77c811nkKr"
    "/5udEQ1+4cLV5XoqV/wZk2VuUGHdDInI97Bv3567f/oLpm6FFhhqQ0hRgSghZN0AxK6+g9b8OMBmlHwn1ANAc221NsZRlHT1"
    "CZTnBUEws3XsF6+65Ie33f3j59/9Zvcum7QkTtzO20kogpMcASR2pbiD1lJPKzFwIiPXOmiurW6OBKkE/xYTQqmYIvgjQM5T"
    "pUAz63re/HkXnR0WP1kkljeRsjZHtDRZJIKzysnHne1V1TLpvFwOmA3Le8N3bvraCe90dKx56xe/ef7iRfOL5SCnMHsDSs9V"
    "AdBaVxdy1U0jWPpRKRTC+1llLXaDmRozVu5GEjs4NkhIcduwwVTIfBJqF1bTib9WIRbLAQu3JJgiCfroLXfcec8jzy6+eMHl"
    "V13JwFoCSp4UQTvX3bvsxT++yUGsrSK+eP8tcfN4auLPYKlPSsb0MOb5DPZ9WmTdfsuY1/7j+zMmHqmNiUJJdJNB28lJvuc9"
    "/s57U5sb3+3aw/9lWvy7XXs+Pr7lD+93LpoyNuepDB+dbHWDA/t7pp512bYNHZYgMig8k0n94ToLxuJ4RP+lTTik0tpZVNmm"
    "m76MhnK+xy14fkPDa7/6yYyJR7Jn4/Bba5Pz1d9ee+OPf/0as2ctzxbz+YnTpv77XTeE0FQU7Aba5HyPXULrKSezM3REIYRI"
    "xCDiNFFdEFP+O7nVU6Tq6acXFn/aE/CyF10UTyDXnohbsqWhEympaMMlwMCQ56u1b67kTPqCT58RBEHYeRTZrfJUoA0nqK2z"
    "Zy9v3ws/vJdZebMq3J6z3t7O+l/MoQnWvDXm6FauvxmHb12h4CWuABElxE4JgDJcoxgfRVn6muIOeZ4K3WCxdOuX/5pFxDzm"
    "QYeFbgE8Yogw+Z63trvHfo9l//CTD3Z0T21uXLp+y/lHTyhr43kK5bgmsYkgojG6tr7xtusXX/Ll63/12NPcixQ7Qzd1Y8Uh"
    "R4bEKrIA2JS5ggVmcU3lYlBWiXswtqozBCfe98kYc929y6BYuvXvLrOXkXcHw7r+qNbvLAX9B7gDO9jVhTU1LN3fseateEl6"
    "ivcChWCM+fal5/zqsac7XnqZnWG5nCwaWd2wbCZjoqITMyIyLoA9RQUIRB+yzdYVWh90E02HFfwUFQAiPvTEs1AsfeemrzGI"
    "5HnK81TOUzlPcZunMaajfdOmde9u3ta5aWP7spXri+WgHOhiOShH/1csB8VyMFAsaW2OaGnSA32bNrZ/0Na6+Y3XoK9v8nHT"
    "iMgA5NSh24lRcKyc7FnKBmesNRBCwVKhyrihASmllr7wxrYNHa2nnPzVL5yvQ0kIJBIT6GLPFVIGioH+5sq3F04avfTd9y06"
    "zTySj49v+e32PdObGtp371vdsSXne6HmOTqtVRTRPZVS5UBfvGj+vPnztm3o+NmTz7DUVeKcZA9h8tZX1lZyLqNrgYkZNw6K"
    "66wrdJdMhgVqQ57vv/nHF1csX+FeRrCtpLHAZ8TN8Ec0W8jQCiMIwjlHyIZ3KAB44IlniUh5ahBM5XAyRsoyHYc/CuQtuelb"
    "gy1IPKxfGnRJZ0eqXKn74uJvzVu44PrLzw+CwHNHmiCiISrk/JOntrS2tv3NwnknTJ903d/MHzN2PAH5SinFyqjIvFhPKUQ8"
    "ZvLEtiNbmtvGHeuXarT+xEWL7rzyEk+FXf7p7eZwTo1SxcNU40S40OOLnLVhKYUHS+VzrvhG7/6+Z/71mrHjJxpjwuIkoK0O"
    "RrspAoI2xve8O17809wjmo79yPC73mq/8rgpv964bfiQqqnNjSu37vjEpDF3vdU+vbH+lLGj/v6P784b3TS0kDeG3MNwZqjy"
    "VTjmmMkPPLV8/cb3Ljj7jLqhNa4kZPL48TCroHJpYXZXlzuKBTEl0xR3dVRCyIiUUp+78V83v7vxmR9+Q1xGZ75VEOhPnDqr"
    "qXnk8qXPGt9T+SouTsw77eSXH/3++FFNirWPxegDboo/ZnLrS+vfW7F8xadOmjz6yPGBNspt9Yr3lEGTE6xA+sdIFd9iv34a"
    "95PsepQgweEBLQk4H+OhajFWwUFsS13Nww/dddqJM+3tZBfE8yGIwPO8gVL5yGNO+PrsU3K+F6oJ8KyoqIcd0RXKInPxovkX"
    "u4dlTITXpdoCDieZwZSntFEGyU0xjayK55zGPPnMC9s2dCy+bOGsOXPDHIbiolxINYmgQW1Mzvcef+e9ezZu3vbFcx5/530A"
    "qC7kV/Xs/8ToRgDgRpNZDUO/ufLtp8459aKJo7/83KonF52aIls7QbTyvECbma1j/+nqK6674fafPfnMN668hIW6U+q9gm6W"
    "tr9MKQTB3k7mpqnBn1JWxulp5AtRYdCS73mrO7asWPYsX8Y4pxXCSoioPNXSNGLxhZ+UoD1ubb/8qisZjIXUTDX+baXwOzd9"
    "7bgVr1x377Ln58xFh7ZBJNa2oEY4QF04doYyBKxJHqfVHaXEjYqnxaAdleZOcYkmdbqv25OPslM5iDCs+fAOjdE3tzSNsCIo"
    "EZTEOQAC8Bg3ZAE1SRJYOGl0Vc43dlNx+YpEUCwHKt6mMA5CpeTpYP6P0M6AyoBJAJLQu5glUXmcpe+pvn17WFJ6zqnziGct"
    "YfI2SagDEbv6Bv7Pq39adtpMhfjzTdsvmjia35avqx85pLCqe3dX38AVx0++5+fPdPUNnH/0hPbd+85d+uJT55xaDrSnlP0m"
    "B0EhUghENO+Y0QBw/T//mGeApxGawScEOgXVlBuTQQJZJWn3bLGStEmStEQJ5/zAD++F2tpvXndNRrQcHYdCNMYMqW/kVjtb"
    "5TPG6CBQnkcUT1+zs0E8zysHembr2Kuu/dIPl9y1aqVj5yRDXkcgkFLwTGi0UtE0yWeKrpxK1rMilBmJ5DiUGGlzhjlTYo4F"
    "JSawiOGVUZ6P9ueNMeVywHN83E+RAfSUWtvdwxYIUf8RAGzadyDUPxVBjZz/l/PQ88JBC9wciMk4iypH7SxRk/aCWCkLJrtz"
    "V06UQhXWqtqvfP4ziy9bOGXaUYDIw2Eguc2Fdq0NeUp9+blVs5qGz2wdu7a7Z1X37o+PbxkolrhzfGRNFaMyzbXVs5qG3//G"
    "BgC49uRjVnXvvvWFNTnf05HkWVR8So7+GN06ffFlC6/82qUtdTUUzaJ0jcQVDRA8b0pMRJYUcJe85s5YNMksEbO5skQZNQBu"
    "2VndseWeR56948avtLASgkrHtuGUPlTq3e6e1R1bHn/nvdUdW9Z297zVsWXDrl70/Hjmgujj4kvEgwO+fek5fnPTdfcuS1dH"
    "aLAbncQ/M8GERP0RjTZy6CaAbNAEgHihyHWC5By33SAQM5DBCnhuOJQn3YagKcQDrQUmHlObG6c3NQiZvTgwJKpMcTyscBrS"
    "U8QqRd1c67dQs0oOn3GU4AFBqrmGgCTFri+OygiCKBD9P6/+qePzn6ou5G99Yc2qnv1PnXPq2u6eBU+tWH3RWc211ec89eJF"
    "E0f/9fQJ63b2zH5o+fuLFzbXVq3t3jf7oeUPfeL484+eUAx0PsZKMUIbw+1Z+j0iY6ceJEbVRq1d6Lo5AiFNiW5knomOOncn"
    "+jJ0YtfBp75iWetCzj/tb67paN/U/uIvWHIiC+xGFn2rtIR4/TBrL6JTOz8cyyldevWbq3597IQxZW1yLkiDlaGpJGnCRaMs"
    "cRujS6zS0Zac0hgPTHVK0o5uiojinM0gUh0FyvA/0QJ1gTkSFshIIL9un9jiWLEcOMwVciLuJIT7YVHfhE8Q48KjZIa0Id/3"
    "c74X/tfztKHBODNEhigIAnb+MaeEyVhRnEJEmkzO99Z291z62zeWnTazupDv6hu49fX2iyaOJgBeVY1VYV3055u2I8L0pob5"
    "k0Z9+blVADi9qeHlc0+49LdvPP7OewXfKxmKYEaK7x2r0RnD8LIxBghJuhPboUaEGKPpQO5ZYToyt2vGkc9I+kR7vhWgREzd"
    "PmN0SPd9fc0Td/5dIReqAWIC86Cwd3GgWHq3a49cOXYtvdu1p6tvQKGyPtw9LfAVFsvBxYvmz1u44Nqbv6+UKuS8RL2BkgeP"
    "chwkcE8lJKd+yQ5TinYzlYG1WzFvl7EAmATAEhEXWuzNXpxwrEYaSkIbjjjRCpHveV19A0vffX/R1PHMuuYUSF7Bqc2N33nl"
    "HU8p4zTCUUJrNStK/1AoDMqlhtF+ogmUUjnfW92x5dv3Prz4ew8+snR5Z/eunO+RmHuRURUi8DzP85QYhBA7TTuRlBfQ7IeW"
    "3zi7jfUR7n9jw7CG3LnTxiFA++59s5qGs4DFRRNHr+reHRhDxtwy55jlG3es7e4xRDNbxz70ieOtHZbDodRRLRJie+OakKSq"
    "ppuVecilXRz2fsYYXjzSAMmpUbD5qcqRCFZC0sndAZn48cjS5ScsuqJlWN2M2ScTUc6yDe0uGelBIeKyjdtlOYetkV+Z2tx4"
    "/xsbWPg00WRr7zzHNZeft2DFsmf/9pobOrt3K7neMhITgng4QwhEORwqUXIgu50RAZAcTCH8SLRMKDXuNkYsECRC5iSDkcdN"
    "NNQ4JidD5UgmlC3wy8+tuuL4yZYawpePmzbsNW0bXv/4O+/l/ND/hIg+YuasxYyRucltmSoXeQjju4xlQznfO1gqf/vehz97"
    "9W33/ebl3/3+9SUPPHnqjT9+ZOlyz/OUUkyVzvCx3EYo0LU4BI6uMNcSL/ztH4c15K49+RitDbvBfznxo6zssKpn/6yGoTYo"
    "2NtT3rCrFyB0hgueWqEQi4E+/+gJN85uu/S3b6zu2FLwvbKx7E7MugiUaQwRLBe2P1opSb7ZRKasDQD4vu95njZkhbdDF5UM"
    "pcDtfAIAkwDwBnkopT7o7G5tm/jpC84u21nlYtCyRaGZXSRXi93H83X17bv3seimXD+ptcHjgmjSyPziyxau31nq7O13i4rZ"
    "JTixl4UeQUIqMp2W2KySiCEKTNSK2JPbdh2vcgLK9jDxeA1y55Nl3f6Q3sPXji3wljnH7DxQbN+9r61x6M83bZ82brRdc+27"
    "9318fMvSd99nJNBeR3LO/zDqlRHnI+6xrIRuRUUvQ0BEBd9b3bHl2n/41n2/eRmajxzTUDOmoYbZOUseeHLx9x7s7j+YfWud"
    "4M25JhT9ftmYnO/d+sKa5Rt3PHvOvIKvPE8x4rJoylhjiFGZtuH1vGe1Dasd1pB7t2sPKKWN+dEZs/b2lG99YU3B9waKpRvn"
    "zrhxdtvJT75m/aEU3cBUDFYJTxICMtwOjgQQGON5Hnf6dHbv6uobyOV83/fJGJdcQ2k2CcYIHkISNsTMi8ZDV75x5SXP/9ud"
    "93z9Mts5GZl9HElxJM/rpH33PrmDA8C7XXsWTR1//xsbvnHyMT/ftL2rbyDne5RZIEckMrPmzP3Bnbc9/293zmwdy/ujPS0r"
    "0Jqc5YSYxn6j6DKRuEXTyigKrAkT2mEZxVTEmE0iMpmMnTW+rJFMBAJWKmSye2ELvGn62In1Q7658u2rT5y2dP2WWQ1DC5F2"
    "2NSR9at69jdU5QFgbXfPDR8/VtqhTGoPL+60ziFZLxKRM8YZoOcpxEeWLv/sHY8s7x3KhretMJx1UMcUd49pqPnd71+/+Vs3"
    "r+3uyfleWRs7PIpcuD36OZTc3rKhgu89/s57t77e/tAnjp/e1GAI1nb38D8LvoeI67d17u0pf3x8CwCwptOspuE/37QdAQJD"
    "zbXVD33i+Ftfb1/b3VNdyJcDzXZo41JtiGJqQRz7pIhjLswdQYicWAbGeAoLOf9gqfzI0uVfvfunF19724WLv/ntex/u6hvw"
    "fT8I7VDWLjJCdLuw5AGQW+wgF6oOtC6XgyAIEnwmG0nxLNdvrnz7iuMn3//GBpnRjBxSaK322nfvm97UsKpn/56DpZumj/3y"
    "c6uCGJWI77/Fm7TWQRCUA+1SrMMaXIhEpqxAcNgpWZkIl4RzxVVcFbVlusRBIRBGo7cpw/NmA7RujEtIVKEwwItvbXfPl59b"
    "ddHE0TNbx1742z/eNH1sdSH/803bF00dz29b1bNfIc5qGLpu8/Yrjp+89N33DdG1Jx9j7dBQEpKhdLiF2Zm0Q+NwBt+Fk4Ny"
    "vtfZvetv//Uhpu07j66t23r6t/X0bysMH9NQs7x36F/deM8jS5cXcr5SKrDjCsgdL+zm2tqYQgTG3Di77fyjJwwUS4i44KkV"
    "8yeNiv4Jv92+Z1hDbmRNtY7iMU4Lu/oG8p7iKJSD0sAYVFgsBzfOnTF/0ii2w5zvmVBEzkVy3ZzBlqlIXBAiKGuDAIWcf7AU"
    "PLJ0+ae+eMOSX73xu7U7eCe67zcvX7j4m6s7thRyvh1xQINwt+ySE6pSiaFeCeaNQlSeQqEBbmcdhcxYIl48vGAm1g9p371v"
    "Yv2QVT37hw8p5OvqV/XsB6CLJo6+/40NM1vHzmoYeseLf/KVcjZxIMlKUwo9SXhE58dtDVZEWOF0QIuEJGLXuO0rcmZK0tOi"
    "4MhqyUcujdyV7LyjUuwnC2uUWccmAh1Z4DdXvn3LnGPOP3rCrS+smdUwdGbr2MffeW9Ww1AuRXAQbwwtmjr+t9v3NNdWtw2v"
    "f3Ld5oLvXXfqRzm+9z0PEU12HIqHwkkpkRJHCQb4nsc96afe+OPfrd2RFlc/8/TZSy4/d8nl5545fZT1ikseePLb9z58sFRm"
    "tKZshJcldHrnCZi/v7a7Z/ZDy+dPGnXj3BnFQFcX8v/xznt7e8q3zDmGCHhW7q2vty+eNI4ngnMctWjykYzchMJeBD86YxYA"
    "fObpl32ljDHFQD91zqnsD299YY2vlIeojYmC8DTxhWIUJrogLLldyPmBodD8HnhyW08/S6HzY0xDzbae/s9efdsjS5f7vq8U"
    "hvOYM9NvlEN0YyKpTHAwK0C1w9DTCImn1HlPv8yLh5OaZRu3QzRWxFeqrXEoAKzt3rdw0uhVPfu7+gZunDtjVc/+qKxKmdy0"
    "lKpOdMgu5h/3JtiMMaoSRpuYldlBN54l71vf+lbUfO0Q/9Bh26JVG8Mw7c6s54igHzDD87gXjoC4Gva9t9t/dMasCcOGPv7O"
    "e8927rpnweyiNt96bd3imZNH1lQZMkPy/vtdeyePbBg/bOiO/QMjaqpmjx75bncPIY6qrZ7WPGxd99513XvbhtfnPc8QYUXH"
    "nM0ECSmb4ZirUOaYiHK+39m967r7H3vwiefA7S0eU9zdu3vXkgtOv+Hznzlm8sRjJk88bca0ZlV6+tW3ew+WxzTUrOgud2x9"
    "r7+mfnpzo+8ppRQPPOSZFjbMZ25aV9/AKf/xXHWV9+JnTgOAnKe6+w/Oe/SFG2e3fWba+FIQ5HP+L9dvearjP/9t0Um1+Ry7"
    "BW1M3vcO7j946+vtVx/flsv5hqiukJ9XP+TGl//cVld97EdGaEMI8PHxH4Fy6dbX21ft3P1XbWPyvlfSxgvVAyg7dyUwRNqQ"
    "pzyOrp98d/OPHl/64Msbe/0hY3JBfVUeAOr1QK8/BADsi0+/13PwP7ecMGN6jn8lUsUnitNCAsu0OVRVNouXmrp34Cl16wtr"
    "jqgq3Dh3xuPvvFdF9Jlp459av3nR1PE9u/ccKJlTx7X4Sj22YcuofO7Yj4zYtGPP6v/cdeq4ls9MGvPdP3Wosj6mZThfkwyO"
    "ziDUUKx8tOi0wsUxqpvuEYD3rZtuyoglMVYHs7uRCForeUCpCIEAFW2BgVCl8PF33m/fve/OeTMbhlQ9/s577bv3/csZs3zP"
    "e3LdZr6OWmtNkPe8lzbvGNMwtLmmihAPlHVzbfWImqo3tu+c0FDjeWp6cyMhvrx5x4iaqqGFfCyyN8j9dBvJQTCYy9rkfV8p"
    "9fg7733utp++9867aQfYu3vXmafPvuHznwmCgBdr3veOmdJ68qyj9wWlNXvMmOLuXZ07f/mbFzbs3NlfU9+Ium5oracUT6Hg"
    "5WjI5DzV1X9w5s+f2dtTXn/ZpxqGVAXaKOV97revThxee/eCjwVaK4XFcvCpX710zTETPzFpDMuEY9Rn9LExTT9e3xEMlD8+"
    "vkVrE2gzZmQjlEvX/GHtorYjPjJ0CGs0zJ3wkba66jtf2/jj9R0LxrR8ZOgQbUw4ET2MuxSywSDyMXpK+Z46WCr/cv2WH3/n"
    "O/f9x+/fOxDm573+kF5/SL0eSNghP1/duW/jlk0zJ4xpqKvVcYGE5KRKSIaih2L9pwgYIbSoQCl16wtrAODGuTO6+gZue3PD"
    "t07+aH8pWP2fuz4zbfyDb7/fNrx+WvMwAFBl/fNN2y+YPHZWy/Dvr31vemP9qNrqReNblrz+rirrj8Z2mKYAHKIJDhFlkwS4"
    "leaYk4K2sBC/6N30rW+l2bqWlsmOIZv4gk6NNEHEEeSe5GBxikoR31u5dviQqqtOmJLzvdUdW1/r6rn25GMKvmev45Ccz5i+"
    "p9SO/QP1ptTS2FBfyL28eUdr49D66gIhvrK1a2rTMEM0qrZ6QkPN9r6D3f0HG6vyvqcODdCIeWZ89AbAEORzoQO87/7HobYe"
    "MvU1ausf+vpFtUOqiYjpcURgjD5iROMZxx3dhMWn3+up1wP1Vfk1e8zzT//muRdfe23rB+veWvfKG29v/mBH4PvNw+p8zxso"
    "lac9/Nu9PeXXL50/YdjQgWKpKp/7pz+seejtrY8unNNcWxUYyvvet19+e/mmnf+26KSanC8H1hFRzvPm1Q/5wnNvf6K5dvSI"
    "YdoYTTRvwkdW7dx9/e//dMVHJ9RV5Q2AITp6VOOitiP+9Y/t9721qa2u+uhRwxUiLzsC2Nl/sL8U5BSCoV0DxY1b//OlD/b8"
    "+pe/vvmeh3/55nubioUxuaBeD1iTs1a3rad/TC444dgJ73X39fpDxhR31+uBNes3P/fia0cfPfmIEcOUUgrBEJmwwAFEIFRx"
    "XWdYsb0ws6qsNMFtf3iLLRAAvrdy7dwjmk4Y0/S9lWvZ9l7avOOE4TUtjQ1ANKKm+lfv/ee80U0NQ6pUWX/v7fYLJh+Z8/15"
    "o5tue3ODa4eHW1LGSGNHgKEkbSMh7OooryEAgPet2AgdxxWq6lAmDyxxFNbTOhXKNBrPk648z1vb3fPonzoWTR0/b0ILAK7t"
    "3verTZ1XHD+5rpBDRHsdNQ8MRlSIhPjnngPTmof5ShHinoOlppqqppoCodp5oDiqtjowpuB7TbXVRLS198BQ3/NTM9TTFkgi"
    "eS4byvu+N6gDtGDMkgtOn3Pc0YE2nvJCdpAChUobk/O8Yya3njz1yG3vrlnzn73Qvw+aj+zdveu9A97qzn3Dh1dPnDnz6DGj"
    "hhbyXX0DbIEvn3vCR8eM4skTj7/z3jV/WPvQJ46fN6GlGGjOmf/m16se+sTxJ4xp0hEZAKNCS1mbMSOGQbn0hefeXtR2xEfq"
    "hmhDZOizk8e+uWvPt/74ziVHjasr5A2R1qZl6JArPjph/b7eO1/buGrn7umN9R8ZOoTz0k0f7PjlU8/8+x9Xf/fenz/x6+eX"
    "/+G1X/7mhdXtW3vrW6TJseuT3m/JBad/46tfOPuEY+efdOye7m1r1m+ur8rXV+W3FYb/4pV3Nrzf3l9TP6Kmuq4q7yll/4/k"
    "sFfBcs5slZIiPbIrZaBY/s4r77QNr7/qhKkMDewZKF51wtSuvoEfvfv+P3xsKir87p86LjpmUm3OK2qqr8o/tmFLHaqpTcOm"
    "Nw97bMMWVTbTmofV5vx5Y5qtHbrtSxWddOjNKkygRofS7OZ6iJLPnCFvIb8CHYZgti26DPGK7AgOQYuBXrp+CwDw7FsuNix9"
    "9/0rjp88sjqvPG91x5bfbt9z49wZVpCPv7+kTfue/VNG1PFL7+7c19Y4NKeUUshd59NG1htjCMBXqAlKLB/ieTk1iAJfXOFl"
    "wvfa7p57Hn3yd79//RDT7bq2vnj/LaNGjjBGR3R3Rxc4PNlysHTDVh56AQDjTppzSnOdFdro6hvgKPTlc0+Y2Tq2GOiCp9bu"
    "3MfwzFPnnFosBznP23ng4MyfPzOraTi/4orwkU0sCeAzT7+8qns300qLgc57Xknrz/7qFfkiABQ8BYiPv/Pepb99AwCYZco3"
    "9mApnuqzracfmo9k6GVbYbjNhOVl2NbTv+Tyc1mbzN6pR5YuX/KrN+yb+bM8k5Bn4wHAlGlHHTthjFIq1bpBEQkZK4WjDHJY"
    "biPPSiFj1u3qXfru+xxMcbH+/KMndPUN3P/Ghhs+fqwxRhPwn36+aftT55yqjdl1oMgQztQR9Tzf88Lf/vGiiaPPP3oCR9EV"
    "JCGtip3tCUrhvhkyI247BcawEyuOUaL8IFqEIhqgmFPgkGot8zhkA5A7PZjL3OQholKsls30WaO1Urh2Z+/Sd9+/+sRp1YV8"
    "oPXugdL9b2y4+sRphXxOkkt46t3a7p6RQwpNQwoI0HWguPNAcXpTQ2CMr1RX3wAADK/KsVdTgKhAGwq0AURfoTuvLCoTE2lD"
    "COT7Ps+7W/KrN6Br6yEt8MzTZ9/z9cuYApqaZhjGA8YYLzVuEQDYuVkLDJnW5SDnqWI5aP3prwHgvcvODgdIeercpS+t6t79"
    "3mVn5zylEPka/nxTOE59VsPQtuH1i6aMtd8JAGxyfGV4YUk79BEZyWBQevnGHaFU5PRxEOnz2aHtG95cJyclWSPcVhjO1+Hu"
    "r36B5xggKibIcrv2tTd/306SjD8iUeXpo3huEasKYkrMm7IR9XAcN5OzeSs3RMVS+a5X111x/OTm2upiOfjOK+9ccfzkptrq"
    "NR1bOgb0+UdP4N4uRChp89lfvfKjM2aNrKlSiGyTT5x9cmCo4KmA6I4X/wQA//DxYxFxEGlW2chg7cJydBNjgxCxAkhBQFaB"
    "WwAxDlWeJAW+gpdzlacS3E2WZCwGun3P/ne79iycNLq6kOf1wU7PWiAi3v7in8IhUK4eJgF4iF39BwGguaYQaOP7XlffQZ6S"
    "o43xEAdK5d6yZgFPYwwg+syKJBNosjNf0enZAt/zOIz5w0P3LW/fe1jjXQFevPVLo0aOCMWC0Z3uAfFcIgIKOy0iuRcDUMj5"
    "qzu2nPzkawBgfaCn0FfqnKdeXL5xx/uLFzbVVB0slasLeX7l9UvnT29qKAb6Oy+/fc/GzXt7yonjsYKrg9vhs+fM423LQ9RE"
    "zIPjXo29PeX5k0ZdNHH0+UePl6tFiprj1napWHn5eQs+88nT8r4XbrWGGHrhQLGze9c/Pvr0737/elq9Vtrkkk8ff8HCMzyl"
    "oqF04Ki8RYiqrZF5CgeKZeaFfnTCGE8hT15Yun4Lb+58RuwG+XnYc2MM8rRp37MoDkcW8T8DzbEVY4Rs0oNKJMdaO2B9D0bN"
    "ISStCTNi7KieEY5GS8h0ZzYMo2DNxMIqSR/qtFt5CIDY1Xfwgx3d+br66U0NbB8sJt0xoP9qylhfQcmEcUJ8vbIsvWSo52Cp"
    "qaZgok1j14HiyJoqFpb3EA1AWRsPwonWA8VSb1k3FHIpHeV4V1odDV2zm/3gPhCaj/z36y6e2TpWa5Pm/mI0lwiZ6YFOK7VS"
    "CgFsHGhNCwB4Zdz6env4YrQ4mC5z/tETrNca5OjmTxr1758+qedgie2w4/Ofqi7kioHJe4q3/+Ubd/C3aWOMCUV1PaWkeQ9r"
    "yC2eNI7XX+L7WVSTn4fSmpHhOeVABKMNBxfX3PvwIHbIAe2Zp8/+1uUXNtdWlwOtMCVME343MnrU3R+vJZ6MopT6j2jlcDAV"
    "as8p1IZ+uX7Lwkmjqws5E2rvECrc2V/88nOrfnTGrBFDCsYQUwXbhtdz85eHqViXyETkmNjpsb65HRtnZ3LZTl5BNrAqjG6t"
    "JUJMYwVuqTULsQiOvcQYW77tA8M0b4YicgMiDhRLm/YdAIC2YbWFnF8OdM7Doqal67e0VnszW8eSoVJEFnm3a8/5R08QqWDE"
    "So8IQh5CV3+xoSpf8JQ2pBBKhozWVfkc/y5rH8SmtXaHzUZ4agVPsQKAnQeK73btsXOdDsv8AOa3Dbv8qiujgb4sJhqG4Ahh"
    "pBCm41J3gIhZQdqY21/8062vt8+fNOpHZ8ziXZYIcpEF2tC0kPPZVm+c3Xbj3BncQ5h2gJl2yMV6TiN/cfbJClFrwyUH/hX+"
    "TmD+JyKzvThOXrp+C3tF/qqLJo62qXs6LGT0ImEzGGlp6igr/t4Dj9335tZEMpl+fOemr7EieExodkcZHSwHvJZ4lkHoORHf"
    "2rSVbdKCWExnJ4DuvoE/vN/Jmw6K/D9hdTmliuXyXa+uY5MrBxoAuHj7h/c7AeC8aeM8paKVadviMbaDuOsdLQ+GBxCE6BPJ"
    "KSapOoPWRno+SDdepjp04zWGLt05+hmFWNSm52Bp54HixPoh1YU8EJW1yfmqq+9gnBYaIoibL/96+nhDJOR9CFBJoRp2hkbr"
    "6nzORF2nOsqetQ6r3v/vgUdj04qmYmQ4umik4eGY35iGGo6+eCuxsGu8V9tGTjd/1sbkvDCHYVfG/qrge+VAczws7Y0tkONV"
    "hmeYSXM4QfKwhhy7smfPmTdySGH8Pcv4GwJjWEaWqRGX/vaN+ZNG2bkdfBiaIO8x6yaEymzcO3/SqFkNQxdNHc87Kd8abSLJ"
    "UFRCa5/k3s2zFgHwkaXLH3ji2UMe/+XnLbjo7PmIYA2M7345mjvUUJUv+B4RcSwdGBN1kNQXA1PwsKvfQQqsQbr93wCINods"
    "qqkKopVz/xsbbAgKAHZDZ1W75tpqMmSAMCtmlG3xJARKIEulzzrDkEIYTWVy/+Bq3aY8abLVXmaNgaE9cqwpgx8KLajA5xME"
    "ASrlKdXVN7DzQHHqyHo4PM2lkiEWL4x4+KHqASI+/s57N37/scPybIdheGx7k4+bNve0uYsmH1nI+UTEE4tDaqW9CKmMmoCM"
    "ITa/gWLprlfX3fp6u4UijSFtjIEwCI8tMNrLZz+0fFhDruPzn+ota8ZvpKUtnjRu0dTxTOVjl/7zTdtlpMp2CAAWaA2MUaGW"
    "fozH3Di7LQw7icraoAqHINgUiK1xVc9+++XsHm32xe6UP4WU1rMIxRaY9nDvP/9g8Ku+rTD8zOmj/u+FZ7c0jeCZXwrRUKgb"
    "WVBIPAqCxdSM2bCrl0cABNooVAZow67eifVDuMeCse6J9UOq875xQUem46+OMBtrcnJ96oj0qwSgeFTjUKsboqT2cej+jZzk"
    "FcunZ7JtQuGBcDSadvRCACR3JIF2VtZaDn+yVA56y7ou51Xlc5yqcTKtDa3f1QsAbY1DC74XaI0AnqdY2n3yiDou3aokwTN7"
    "xA/jNCwTHhBx586//uTx+37z8mE5t0ENj3H5s+bMGHfSHBmMhSGobc9CAFLu4PZQJ4BjPwDgEoWFPTgE5VvIqUjCAvO+d7BY"
    "av3pr7l239Y4dMKDT0sLZLP5YEf3b7fvYak15nBzo4BMGqUd8vebcII8+UoB0eNr3+cDi00RAIiKETU8F50FZ4Prt3X+dvse"
    "6x7tXsDWyNGpp7LkcRGN1jwG44Ef3ru8d+ghQ1MbdAAAy9rHXGgkRFXSpudgqaGQK/gqMKRQKYWMkPMVZqBu074D05vqtaY0"
    "Nsl4u4Qh+MY5fiIaEc8ukf0qmz1z+iqU7dwyhGsyMn+Ox/dqoyVFjSDd7YC2FjKIWIsh0gQAkFcYdt8xyK5woFjetO/AyCGF"
    "5tpqCmewkBI+EMPEN1sSppKYhzFGKY8xnhBc+VDm50aqMnWcNvaIcAUYUyoHSinfU55iNQRAFiYgskohaX0+GdHJWVEc+zEc"
    "IjO0YqB5mgDDJ/wiv8F+58vnnpCvq68Ez7CR/+H9TkZ92E5WX3TWzgPFyA6P5aI8ADAljV30PRs3A8CspuEXTRzN2HXcOmQM"
    "05ptNxmfmvS9ElMlw41Oym3CQUJiqCZMFgaFaqxLPGnc6DNOP0VmpFy70wRG60LO512eSXYMwjXXVjMwzmEXADTXVjF6lGjZ"
    "4syzu/+gmCAAhkzCHwZaWyl8pUKQHwAm1g+pDpGIiqINjr0l4TshV0uUUazPnIMpHCNnnOnmfs6nrZB0GDp3HyjazDDKj1Ep"
    "4AFDTbXVQIZcihtmqc0nfivQppATxb3DNjZbdOaJ5Fw+/uiJs9lFR+ZNCglSQ60MkTHGQ0TbTENkCLQxgdaszti+e590F/9y"
    "4kc5rY8hck8ZgNv+8Ja1QI7ocr7HBQn+FABIc3r2nHnvdu2Rr8gDkz83tbnRojhsh2yZNhcNjOEwj0sU7K7ZqIY15NgapzY3"
    "ygtiPaQXFXW4enH/GxvkRvPX08cjYlTmVnEgg4SAobRpVBBanzWYOgGcZo6C5QMqlzWq8P8R0c7+gyOq8yomjOHO/oMja6oq"
    "F9bCyVBru3tKvfsY7oaoNsue/4hRTaFV22KbQkAsBtrmqHkPExmc04E1mIWS7VYNjVCokkejJRNc7phqiynF1MyZT2FFgSt7"
    "AKij5gZlK37hLgWVqTbkOkIM0S1PAWIY3lQq7kW4i3VxuQmtrdUeA6TDq3JcxqjED2Zcl42KAz8WGqz0yEzbOFTTxgSGuFrD"
    "vIIvP7fKVgvKgTaiRGF9mkwFX790vrVARl/SkIw9Bg4v7ceHNeTeu+zspeu3pPEYADDCy1kawKru3WxXs5qGMxlAhuVcU/EV"
    "sscjov+IItuEz/eUEqgxRAMM0fNUV9/Ac79/6XDQGkvc4U3TMUgiTaSUKgXaU+jZNnyAojZG6zAbzNTdiyYd2TkfHJQq5M0C"
    "A0NWN4SMMUKf2kMAQP4J5Xl+2JOLUcd0pE5XSfBIlrOsEWZN8yUhAyxrI9aLZieH1mKK5aC3rKNygkGMpVWK5QAAqvM5U+EA"
    "MWNObZhPAxFHNT99+InsDDCyPY5nUjtovAuWtAEiD8FaI69C6crsEp/VNNwyVGyTsX2DffEToxt5+7Q32pDhxnyOb22RkMv0"
    "LLpq4Rn+rY7Pf+rC3/6R/RJTatgrSkvj53xUbDPSFBNmPH/SqKcWncKEOGul9iB5j5Axp2VW8AbEuw97SGuNvHcogFz0KVn0"
    "l6bueyg7yxFQG20Lucs2bt/8ysrECMHBI1UOZC4/b8G5Z82tLuSL5UDx/KKIP4jMSmezzHIVyalviO/u3GfHPCoEY4DxJI5p"
    "G6ryBZVoVQ27KnQ4TAZTq5cVsYTatbOkrZokILl1Qoh2rIhQk1EGTJQy0mUMsj2gnuJJLFZ31wCUyoHyvIKHjH0d/kAtLu/w"
    "zc6GQLu2Wts77cSZlqIJQFpTInb3Q8kzKAf6z3v2S0ReeoCpzY1hieXDPIyhMoOoABZstA7QIjS2TG8tkOHT1mrv5CdfYwu8"
    "cXbboqnjGSy1Bma90/AhBT/CEmySxh9M2+Evzzl1XVRvtL7aiTlTj2Kg123eziCQNXVpY6G+MIXQiNxlbpzdFnKhjFHOIFGk"
    "cCYaye3P8nJ4sG7moOh0lT8kvmmtCXxPyS50ddj3i422fc9+zvQMxd5TRdkmuxOTkNBOTvmolM85QaXL6iYgFDPrRbHd4ZcS"
    "pUfzuZMm4jiYCAwQMyZNquuibMhT6CP/KQNxzeTXWfPLZleLOt5HT5wtZtYb5oVy8x5Fkwk5pTEEb23acvPaLXJthdWw1Lo0"
    "RKG8lxiewN+moo5V+VACILUgza2vt8tojTEPlo1iCltIefnUnAk/WWYPyRqStUl2YraODABTmxtHDinU5bxN+w5I2CZth0+e"
    "fXKxHCzbuN1W5O2OAwBtw+tZEEmG3zZFBIBS7z4LkEpT5Hq3AVKAjFLe/8YGPt9lp81k1cZAa08pIGduqVWIlKlBZ/eul7p6"
    "N7+ycnOxlJ50PQiUamkeZNuL4LCKXgbAQyxq075nf1vj0IKHhmKyCvMZOHxjNIgq9ylYdJgyp6y7M41jEWWttWS+2dDUHZgi"
    "WQKQmexGbBGqJLYdDftOG1pFDEYbYpcVxp9vbs0MO+eeNtfCeiYK320nlSHDrJQ0blmBF0KBNlaa31NooYgPV/IQDoo9D3sG"
    "3k21kLSwH3l/8UL2luz3nj1nnrVeS/W2xy9/i+NSPhFrANZopR3+6IxZOw8UedBvpcDb2qT8CXmJVndsuXntFunVA625UdXu"
    "mKs7tix8fnWiNsP0a6KMXlPDQzKUsk0VgdZvv7/dusdKvlG6RCKjtRlk5qmYyJB80TJMhg8peKlcTiEUNTE0pdy+mbS7ExUI"
    "kuIBUXYcW2FoTZwTUkxlk6MQYxX8RGvw4Cc5aNuQY9NA2QAPi70qpYrl4Be/ed5pbsgKO4moFGhfKSsdTSwCS8CIHKcfCWBd"
    "IvJaG1sXlhigBWnswk2fjl2v1pOwG7GsaK71R04DrbaVJKPZ3M+WBG0gai2Q865BLH9W0/Bb5hzDKI794NTmRmvqbBL3v7Fh"
    "Vc/+W+YcM3JIgW0SImXOBBZl004ASHBKbRLIxxaVChUAGCA/oqRKloIFbKKh42JYZiyfHc4z8kL9gXDr/NOrr4fW6DZnSJfI"
    "WSKTwFJKhFE9AZ1pwOQ2CWTbYTgvhihzQbvc2UTAGDH5XRNFy+qOuyjcaYmQKByGLLiwmQuyFPbdvDBpikycy5hgniEuYoxh"
    "Jo0x5hfrNof0zsj7jWmoOWvOjDPOOOXYiUdathqBGGaC4TCQhOvjpZBkJ0dxplLhFiPxdwZppEVlQjUJ1JRfT4OK5UCraN54"
    "zs0DLVgy/p5lssT35edW2ZjwqXNOZfjUVhEgUpXmrcECRYy7cqGCD1tCO9Y1WYcpT+SQ9FQZUfP2xGSg+ZNGPfqJj3E3DNuh"
    "JuKBk5KvF0WwVA5Ye4bsPNKMOjSRiQoD7NyMobfe2ypTx8Rj8nHT2CUCQBAEsTTooUggKEggZW0CrfM5Xw06Blzo81BW+1Cm"
    "dWSNRgXOCSERq8cpZOLo5cj5ZFDqpIlO3H+YgzjJGERWZXebG0TYaZc1EWmtEZXQ3EZtNBFwAYOhc+n6bpo+dubEI62OkzEG"
    "IbaKTJg+sxIgzWxqc+P0kfVCZNGgW10MtObasdbG1gMSVXhmlnGR0Nblf7t9DxsJACw7bWbHgGYf+C8nfrS12vvt9j0f/ClE"
    "FBkEtl66bXj9/3n1T1wwtA7QFjlsgfHZc+aVevdxxPhhI20bYZYDnYvSWi5mMm9TxVoKxvc8IvqnP7zFp2wBG2PIkLGSmxK2"
    "SZsHB6ue8lChZfA899xLW9rXpeuNaVMMc8WUc0BAyiKHEGDZmHC4urvO0+s5al0D2dkcT9ahbMIJSivjVqZMnEdWCDPrG4O0"
    "OR4i23P/rA35SvH1leZna7US7WSXEoad0SAhAmL5pHQRWbo+AigF2sNQ0dm6PhusStuTMGlrtWfnYUA0lUX6n4smjubOWnuQ"
    "JuKyJ0CaBOVl/qRR//Hpk/76V6/YmgR7DPZjNsJc8NQKPpE/vN/J0cGZ00fJazmukC9PnraqZz/jKPz+tuH1svLBXssCrex+"
    "2SV+WDu0LpElORLFT+4ODUMVigEbm/Hayn7YjaEQMxeLA+pzyYfsPiutMY3inDVnxufOPYuXTaA1ECVGOEmRKcqKzwyAx71p"
    "h2I1ux0S8RArd0BRPOxM+jAEQKO1hGRsy0XUW+9O+UKpZGjnO6WmacTSlTAI2S28oL7HUWgYfP7+9cxKgw4CQlQ8IyACghjs"
    "tjGkXOKcjP3VlLH8/dw466EiMmVDttacwGlsyMoVP6ZHJ+r1CU9oMUPOmqJSYZUMeHitSDDW/lbCNthHfXPl2/bn/uXEj/58"
    "0/ZZDUNZzO/G7z82v27/nFPnnXbizMZhDcaYnn293AXPpri5WDriozMWTR2/4KkV/3LiR9t377Nh51PnnMphsLVDBjAHYcMN"
    "/mDGTznQOV8ZwHOfetFy7riAYfdrmyBYUIdN8TPTxnGoWQ50aIrxIJPkhm69mYBVPf4LX+EYxSkMt8mLNUVjDE+kyx5knSB5"
    "QnIwbyUwxmGTSCE/SnJp3EnWcZ8hGqPBtu3hoJ0McQnRsfHI9u2Qw7CxNZkcop0sgkSgol40VlJ44IlnLWNQ2p4hMjbsjFJ5"
    "A0CGrIdJgC6JYnRgjO2CtDZPRGs2beXVIP3eTdPHsu0lLHNwn8A1t3e79shmPPmezOCWeWQMXUjvZEsFnGuxwXNX4T2PPgkA"
    "NtYCMoZIqdCZP/nMC2yKNkb97B2P/Pt1F7Px8/bx6Cc+tmzj9gT5hn0vABz+WUs7vPako7nFBDFsWeRaSyHnF8uBH3VlRFxi"
    "p52fTdEiZNzQ4LTtgdNHns68Er5RFjlCpRwAhk9nTDiSoy1tDLE1QkV12uTSTdFTYi4nEFLoMO3Rgu2xcZAnFBq3AHEXReVw"
    "NCMTFe2L6fc6sqmR3gylSooqoiyu2/IBBxIAIPM9ADBah00rEU5ECIwh2To7AK3uiA0pgUMyLYv1OQ2RiaDzhMXayOrj41vY"
    "9mTnzod1C2yKicaizMdDnzj+4+NbODyzRruqezf7Lq4rAMCigb1HfHTGP3z8owdLwb/+5PEt7eu4q9gQyNCK+wYAsbN718+e"
    "fIYv6RWfOr1jQL/w/AuLLzxXBrc3TR9rXZ90ibYkmL4IkqyT7mAMr3wUjVtnyykiuzhrV+wePU8lkvbE1sm3z3ZVJfCKTFdh"
    "K7e2RJFwj5zaJIrJ2bB91gx6qHgAlh8b93I7WKmLhVIiNKWoTkgV+J927umhWdWHcu629rD7YJnpEQCQoJVprQ3ZSx9uM8aQ"
    "iqLHzB4FSdRk16fEZ1EhM5Vlrmh9Ebs+K51koc5K1TPJWavk3wbxKpluk19kBzKrYejVJ07jevqspuEf2dLB0g+rVr5w3b3L"
    "Lj9vwcWL5gNA374969e9zd85unV68/BhyvO0Np7CgVLZusQ7r7zkrlfXWbTG2iHTEhL1RnkwnxjdCADMlZG7VSXerI0j2EWn"
    "pdyCUBQrdAVGBDI2QM0sHQUht7nSyF+5vCJKNHdSpOpMbJAfdHZDpHw3onFYzleWTnU4yxutmlnk3dKJX9QCSG65Qno5DGsG"
    "7BhZKkuS6qKhyu6EmMFgWPcqJN4UB8JY1nrP3p7d4A+HoHFYg5V+4VIvz3AnQwSkCRQ4MQZ7TsvYsGtlRutYFHtnyBJDZOfA"
    "FyWR+FlL4HTOTvyT5Cx+D2d9EomRhUGZENpPJbyK/ayltnywo9uuOVvKY0zIruNbX1jD5sGMEwL453sf3tK+7q47bin37/vl"
    "v/9bCANOPxYANqx9i59PP25OoZA3QeD7/qqVLzz0xLMfO6r5c1/6u8Xfe/CkcaM314986JHfHpg1hb2rhXDkdpYwqlkNQz8x"
    "ujFR1q9kitbCGTi1VVDr4rgS66loagaBIcNdXektkvdHuUFzJzSETb2QQP2hMu4ARBZ1t/FqZ28/Pz9iVNPwqlyivk+iKzJD"
    "eDsKjzN2g7hSD86AQBHVxqM+owojGq0hJV1RAd1Me8NK7J0EsBueFMuZ2N2iHBgn1kX03KS5WA7a9/bJ6Mja3rETxyguBhAF"
    "UXxPUVttCPYQ/UIEPOltns2JF6JFCG3zuDXRwcsV/GaOQm3/QZoUZl2oPRFbxOMlzrgOC7n/vwceZZTl2i9dhIg7du6+5Y47"
    "L7/qykkjh/7y3/9t8vRjZ82Zy2CVIVAKunf3PPfUwwBwxjmXtDSN0EHg+f4jS5evfHHFpectmH7cnGvuffiKT53+2+17Hnrk"
    "twyrzj1tLjv/iyaO5ppHgoWTDlNlo9bgpsjAqSE6d+lLCQyGNaYiRi1rtBpRoaW13fsORWkCMqTJ2MY3zAhaU9y0CMtBRM+z"
    "PWuGxSYHJ9lAoggRS6lRVt0+Q4PXUYexHR1WYzXMCSsVaBwvDG7hMaONiiokt1EHLLDsn+yFSbO9bOe47KlJ34nAGJaC4jBH"
    "a2Oj1jSn2RYb2KG1Da9fOGl0b1nL3ZeTOhtJDhJ6ZXoAuZoTjiUdzllk0q5+60MYArWynADwyNLlpuvdC77wlbdWvTxl2jG1"
    "9Y2rVr7ADtC6xCnTjlm/7u2Hnnj20vMWzJozV+sACH7+4N1//HPXHTf9/f6i+dmTz3zu3LMefHebLTBy0ihNkf9ZqWkrsePI"
    "3cQ+Fk8aBwB8RmyKNjQNS7WtY9mtGSAVc02Qcwcbo3JdXsbDNjbJ0J4i0kQmnNlMIGd3xq5MlvFiuZYob6IEpuF0Q8TOCZ1h"
    "1snyulBFiwJIaVi28IAJEZkwHIUUv1ugO0K15nBnv6PFUitX6rU2uwaK6TJAJdJJTMvGUD6QALQ2NusjQ+t27UsnY7bzIOZA"
    "Et36h7cSWWWpd9/Na7dkopqyTJ94g7Q060XZe2euZrut3DLnGGntHHkWy8H/ueffNry57qw5M6790kWIKgiCx35yN5sZv9OG"
    "o8ki9fRjAeChJ55l8IaI+nv3XnfzP3NQyij0uWfNTYCop50486WuXjZFuU9VOv5Kzj9BnbOs10QJhC/RZ6aPV1EXi8XPwtm7"
    "ABS1jFZiUMhouaWuprFxWIVeEJ4uTIYyFm5sLyDmSUf/EiKDIfUs4qCJwqFtg7DMGRGpgsRpEt1HtsjG327R0QQNPPS/EFtt"
    "mPViPEgb3e1BgKJISCym0FMsA4AlKFpiB5vcR7Z0/OfYVnv7W6u9dJGN5ZVATJBMhJ1p15cAVFgWyX6txMe5Ar7zQJFLc+wQ"
    "ZEFPJoeWaWmHoafbDuQytQGts4gbhn5idCOvS95xGBRlAINzOQBgQ+JXNqx964xzLmka3jDQ1/vLf/+3P/6562NHNadX3B//"
    "3HXpeQs4S/yrz/5NTd0wROQvZPfY2b1re8famSecvPq1l3+y6j37wS/MmjD9uDk9+3rZT/7n2NbDsUbeuQCATyQdkTKb/J6N"
    "my3PLsHddfhPIZgS6+QyGJ7A5BKBUiZbkJkV3FmiPG+QXq0K7C0ydpZyxOcR0wcTTQuRq8RYQ0PYHEo9GRIKjiSATylvYeVk"
    "QAxSjnnbmNVeGIqtZE2Y477exKpluiPThUcOKTRW5XOpa2QiaRNEUFGFUEeCVKJEkV1vyOwHT1TzrfebWD9k2cbtVm6ZEREJ"
    "/Fi9GasvYoEWaYFpHqlsShwOgRpSs/NAUTYE8XtWde/mVJABg3989Gnc2j7n1HkXL5ofaO153sM//i4AXHTZVwDg5w/ebe3t"
    "Y0c1S2DGWua00/5q3fO/BIALvvAVAMjlfGmHffv27C+alqYRVuget7YDAB3ZZiu0fFUTKJQNUxOkWWuKaazVsttYat1eqMQG"
    "94nRjdPGjQ5NhShgplHc2g1We1chJpI3liniSErei49s6UgsKt5ZBiHfy/VpbTjve0ph5e74GLV0FAkpbpoPfZUcG+FkloDo"
    "GGEE6cSsmFTMezgNSOIN8bDgSpuOMZri/n10ZyBahUff/Z50fCJbXaXhMbkx0/y4pMHzLRjNk2+ImW5EpUAbY3K+l93TRNTV"
    "f1AG1ZmUbrsyllYP4wIgvzj3tLnnTx9vAIulElcC6ci2b196TnVtPSrVtXP3c089zEiMzAMnTz92dOv07R1r7a/IFPGMcy5h"
    "nOZzX/o7MjrQ9NhP7mY/OWvOXB0EJW0YdUyYIgCMbZs275jRM2ef7Pk+w/p2A+V9RwpDSUipkldcPGncdad+1DYfy7xD1opS"
    "0qYQyoRbdjBRBOQQt8WpCrACkBkoBb1lbQ707wafQzCOwtL2ZttHeKOsy3lKKS/a+w+DkE3oaNILxXvLV3FHuMhANzZC0feU"
    "mKoQwkBy5rvgjR+mbxd1FHKS5tTkgTCNRHdqJET972kZJZupjxhSsPcj5G0iFiLzs+AnQy9WeYEZ1caY2178Eycw0vyCSLaZ"
    "7wjP/Ulvum4gXc16mImc0Jpc4mGhl4Fi6Rc/veePf+6ygSgjnD/78XfZp+3aG+KfMvez3/Oxo5qt4fGD/SGDpUSmv7eHM0m2"
    "ZyIwJkAMUUGuOq54e/uW9pB+KR2jbeYCAFtikc1Nf3i/k4uQMrVOBAWJfq6egyXZpJLgDEabqchKiIKo3Ueun0hw0tnHQyEu"
    "QPgvPIiyVFfImQIhagmOAneS0w2pRvwkKyZEWyJgRgypcCoRDmyKWaqI6IrRgGSxubw6sF8utxkxpBoilUGOYw8fsOGmJMZd"
    "8wrR5YXa9SHNj4ccsQPkmFAq4bKsNJPCy4H+5fotg8CG1tI45pFulk/BApJhbeqjMxieZXe0umPLuud/yRZosU3P8/v27bEF"
    "CbbGTAvMtEMbqX7m84sLvqc8j7+No9a/+uzf1NY3EoAOAgvZG63fen87l7PZGunINk4XbbFuoFhSnucDPbF+q61t3jLnmGkj"
    "65n+wlcy0ytmqioSEY+XSFSDEmlFU01VenphJK4RL25n7orlWoXbfELJExN9vSAQmsMjoshBUpRK9GKWC4JoZcR00z0ygdux"
    "CGtEkIhnDx2FCnZpPAIyu75vfXEpEsxPAx6yLJ7WeuGplxyZoIprjAkNP0YIQuemw8TSytUwMUUKE1mI3L5HpkOJ1J8DHrtZ"
    "yFQk9CQjGkEp3vvNgX41pGZkbbWKUt+uXXuef3X1yhdDThlbYLkceApRqYfv+x4AXHT5V2wZkEPNW+64k61OpoL8RNohP2cb"
    "7tu3p7a+ke3QWinHnACgdUAEClFFPSVr31y5Ye1bvC987Kjmaaf9Fc8wCx0Fou95UrbUAktWtJs3I5kAS1OUkIy0hoTIXaUc"
    "e+SQwsghhUGKe/ESzMLz4+FrlEDvSfRXoFP3C00oTvwGqRPg4I2I6bYmHqwpausuTc+tSgxSDXVBG7QnWYEGEJusJtKGTJSa"
    "Ks/LCSV2p6RhTGDIXngTtsArK+uxduc+6/qYfWIzfhbbZFEJmyIyLHnu1LG+5zHPWyFLmSPPHrUA5kUTR5/SXDeqaQQOesft"
    "ps6uD7e2c1w3aWTeaxrfUheqM3T29uvu9y2gYv1YS9OIIAgQwPN9C4q2jBz+s/u+J+3qcNDRhB1OmXbM/qLhUUqJ3NI6uiAI"
    "ZC2bOe7SRc884RSlPGM019x9Fc/YYAfIjYIWMON6rKUNyVDCotYsLA/RnNNMtobVNEjgzBDp3PFObdvNeEAAQ6MqrH8A0X8h"
    "NkWpHpqcE2FJ0amxnHFFMOn37Kg0q1oBxArcAFkDCS3mIyqeSft2x8clYk6J9FBY3UjwYq3aL8rmRQaIrSSpzJFtl1omZm1b"
    "+2zMw1OfWKqAb7alR9n4k3N9xULRhmwTqsXWbTLDo0hk7A621kMksTvJVNxcLFnYIx1DsiUc97FTlPKCICCCXM7v7N6VxmMY"
    "jJGJX+YjMyhlY1v75koA4Hrj+nVvS1NkDgAHpdyiqRQq5RHRG6/+gb2ijWO5UxYADEHO9wyZX6zdzJVGW46X6CUATG+qHyiW"
    "WUtfurhMrWGOcaAC9MLyZ4nQKfGQVYp8zleYikYdt5RqNDoEVzwjqBOcGIQESTSTVRO25SMgcWd9NN0L4jEWcbFRBN3pmb5Z"
    "FPT4I3YLyjqOlMfGLNViBAVxxlgONGtdc5xjARIuvkmqYRAN9LB2y+bHkZJFX3gAEOtGsxXx1s7GfO60cb5SxB7YdhJbtCna"
    "/+yBB9qE/jmSDyuWgz17ezp7+5mwbrreDR1+89RJI/OjW6ePGjkcEQ0ZMkYpjyt7bDbHfeyUA/tjpuhfffZvpOVUekjDY1+6"
    "vWMt/5PjUmZ+z5x98kB/b6YpGiLSGhUydV4pr1wO3lr1Mr+TPTbHzICKu+NZojNxeS0mYIwpa5NTcbibjjkPKTNpET41KAMk"
    "HY+yiOjh8rNTZGxK+CVXJyYRBYoh8wlOeOQE0Rmbx+boSB6SaPiP+gsFfokgS5Yo0Je4DxPI9XLSnWd1TqOkHzgFeis8UooG"
    "09kCnX1MbW6UoDYAFYNQrT0hE8ThkDQ/O+CF1dlYqf6JdZt/vmm7bMxh6X6ieBhcMhWhcAxwemVorZU4jMwd1xitNXkeqx+Z"
    "Va++GFrgiR9XkUHy0re2NLgdSiPkMgYz2vhT7Mq4as+m6Pk+W6YkglcX8kZrVvtn0S1EZP/8xz93he1UlvqvlBXVtzmhjEfC"
    "CRzRYk2LaEkEToaa6cq7z4zhWKMkI7By4PfDTtXSmRLZ4eoVvY6VXyIYjM6JQmtYkrmjooWd1BsHWbYuEVokxngTRZObIAW6"
    "EHHgKGVKK41zks7S7UBMyCQjAZXKgf1gBgEiwkUThmeM2Xmg+MGObk4nZEW4GGhfiLJxwMMNNbGVkpxtEp4Umx8PrN3esXZj"
    "St1k0sg8AHD6N7SgmLNimwCiKxe2kamwnwCYit29xyFhM7eYARL2UbbGkKgKJixQmhyjLwP9vTVD63fs2svfzy7RGHNgfw8A"
    "VNfWeZ5vCxXS3dkNmrghM+dbBk9MItexgBVFBiZNUeLYFBUAKNQ0SUabPGo3E6WzVXVOMm0x3ULrCAms8pBIBg0WjkZNCOG6"
    "jF0KkFsnSHUzVZx/kU4xWT0NNXfWWz8pfkjUE+MJmBSL8kcMNkqdrCvRDYfagQQvB2N2XXQ2qGKOvKUC2jejlb0iMETlQNvy"
    "hu0estpqgTFKKSBWZALuSecVAwC2tMAysigGalkRALY9BloAwGItFnEBAN39vnzR2mRhSJ3Pi4aJ7CYoBYbt2dpMGBBqrTxP"
    "LneJpvzVZ/9mf9HISj0/0smeNTmuOhqt33ztJekSCcAE4R6nfB8BtA5Wv/ay/V0CoBA/D/nDSimLsvKX8IhLOzHS+jrucGd4"
    "huuootIQ1+NIcKu9yuyOUIJZJEeeSo7swVhUwjUt69MgUYWobIdy7ifGghXOasd4WHMc1rli406FTgz4lD+PItyK00opHSWb"
    "J2LhDZcEUCmwdqbWVg7JM3UgATOI65HztVcqzFplqYO3SZ7qyl/JY2W50xEjb2knLrCtuuaXEIeEHTt3s4G11NXITshBHuVy"
    "UDzQu3Hn/oRNZj5Gt04fWlC19Y2GwOiwIZBfb2kaQUQ7IupM4lP2edom5dtaRjZG+xbqIFj9+sv8p+M/diqhAtLsk43WqDyl"
    "kKsUbNhsZjYZJjLsOe0eMWP2yb7v85/itYHWy1Fn9+7O3n72bHYmT0MhlwuRbYcPQqIk4JTgQ13teO2RG+GlG32S6SE68+MP"
    "O7G0dUTZYkv2uDENSUYNDyQUe236hk5miBB21iMkB/Q67GwrMEEYV1bsVGRHvCK5FQ0qzZY0sAp2WiGUzx5bqOIAMiSgKjGL"
    "hm8RJ5nMZrLzW7iD2xM66nx9yoHes7cHABjfD2MqRn0wvYnGPIlENkhkDpYCfbDPcZJVtVX5nA2MdRB4nh8EwVurXhYGwMQ+"
    "3Ll77yCWVunBYAwADKmtB0QyRnk+IlhTnDLtmJq6YWLRE5FRykcMA1R+g8VFbMLheSFgw3be1NiAnkchYyI8deOCxsVy0FMs"
    "mwP9ABByxDwvr+zcdQERfDgjqRh0xogGZcA5ickw1l7S/XmyPuHwtyPtFTnBJfwfhEPIZUemxYwZt/+XqdpgBZsgES0Kxjgk"
    "pN1SeawMgxHIRDVQSM9WFgwCt7qSpW7qXIYs+BmzcFo7Loq9JS8OpqdhosklOjZu+vTDorZGaXzopCFS4crdd0KGYGZx2RAB"
    "m7RCIjqwf9/+ohlaUDX1jQBARts+dI4DMwPRSq61pr7R6AA9v1gs6YN9Q4bWI6pQbsvzEGCgWNIH+zhODs8h6vskIs/3jdFd"
    "u/YOLaghbKjSoxijPA8Ry+VgV7RPFXJ+BOg5MBtfAk9hInfLnD2bFo+uKMckNmjHWx2aS4mimfDQ1iy5OOBApFa7SUS+olEq"
    "tYAd3xECSKH4b5TgIcT1RMFwsykBCKNEAdnEXhNEkTJ+v0uciYXhILNHRDj9CkUOSPVgUuzknWCfXCpflGQy2GCSQq4Rp8kG"
    "O5kFUkzVm8BtZ0nWWhM6AxTDQijGzZExxUAX8jlENDqIyqfRdTYGGVckMDoY6O9Nry6vqjbvKc7uOLyMJi14QCaifUQ5NBF/"
    "IWmNqCzQ52r0KVRogsDORaVo1AdFwR8qxdgMac2EwcH6ux39TIIPVUN3mV8I8CEr8LYtI2nUmb2ykYsRs+mJHEeDMnAi15ll"
    "8FekoCjGk3ojI0x5EXG47mwYlDIakbZbPBQxYVOOOr0T6jp/4hRXei3RzggVglE63FCkwsvZkFLcmpUlGuDsY4l9NDpiJ5mv"
    "GE6jhbmkviyiQoowySzZ5mj3Q7TvSGnXkh2aEMf4sc5t4iO8aajB1vPhRIZEhKgOvwZwKBNKzRKsMNVkkE+ltY5ADJwOl6Co"
    "BFS+swk3a0ty6NiFzelstS/RXoghXwUJHRgkrBNCXB0Uga01vhicFNYjtn4Ep4yfaGuUhUBykKZka1WKheAMuJEBc5bIzuFE"
    "LwCVnCplC9lFFctDLR9LlHVhpsNYMRkydlFLWqy7QI46SfwDbpCAGf9jCU+UnYof0puIbCr+ngqX2MHTD8spVbh9QlYi/VPu"
    "hhKHO4nwJPHBCofs6KZRtg+HRG+tjE9j2DQBZ8Z5otDViCUPo4iYrOShaA+2gSZZ+NHZSsBBDSkuLKYbOFLlh2zoJdohRFqZ"
    "iHIPO3BxL/QgCyw9Y4MOb8sfbNHGDn/w6RvO+ssGlyFDYBJTelxZ6TAe2qzC7RShoq4QDc7nkvvCocwjVbuiuP9osMuUPDeS"
    "wTBIOhfihwpNU/sdSQ2XZCgKguUi4zMH6EGQZT33BgoZHUktFYwXopAxkxxBITqbUN6ZxIdt/piaMZqZ3YnWY6ciLyQ0YhxH"
    "zKQ5vMtbYQUcjgkdemYGZNJ9IFmPGnxrEE/CqEDgzBlHEiOuOOjBJm0vM2XNysoAKv4WHXY/nmNNZCcg4GEEBRkX7VC/G80i"
    "CslcGW/OggXIJdQcjq1igrhJMnmUc+Pjn3DH90ZOTXxTFC+ic1ycDERpclwGJEpkDQRxic6Zo0ZhphxCXZS6LpHtRT4Zmbka"
    "elKMZwZHPxMmPeScFx2aSevkUGHQhIdnaeLOU9Lv24JUhjtJ/zpkrP9EUAQRUgXRWAV53BECKfCtjG9OxccZdkmpiA3kVk3u"
    "hXW2UZJTiIDca5KFaDvn6gx3sfVqOtQtg+wLmPCHiBSfb+VrnrilEZkN5IkfEkBlK5C2EN2uSHtJOEsn4EcQIyPEZkVoqxoi"
    "IlAhSsKvC6fHphjn/m6GGhUAwpTPPS0ZZsRbAYaQJEUlFEL27Wwq0XewMlZyNAcgVJD0TpkGynpOErFIkZtSTgMrGFXmGiH3"
    "05QFoLqMJnSsMf0BwvjIIxYfpaYGyUbVjMVK2eCta2xWqzN26ETRCIV4pchjxqyTstBBvHDjLd2+Ayhz+0hmA0mnl9wdbBxB"
    "iK45xRPXo1pfVHAER/LwMFoj7NQTBAqZmkAZ91bsVujqLNnc2EajvNjI/RBGuqlGG4ijXHvAcnyjO+rFAW8yehzTaK+QWxTQ"
    "TTjzKZmW2CIVK5SG/a/Rk8EzCMZ51WEEG/KdSuHgORzLfqUrmUxYFdU/ijOUCuCBE7PFJPf4IhBRYDKWCP+GpzCau5WsPhNR"
    "QM77E1ePhZJipEaU8mxlha+7ld9TWVc5fS+M+3Pp6yyPxwD4qQvOZ60q3KnBv1yJX0lfNOO+IX1ZogUAFUZKH2IohSxLSBjS"
    "1dp26S8JWfu4TujK69vKQKJNIxXGU0ZGKwK1VJEtstCY7i4tE7UxZMgSLP/XHoa5e1l5AREN3sEtP+uMiRw04ZGJFMWROuCg"
    "v0XGUILHEH3hodvMM+afOMlSOLDR9/+XLrg4/cM5+P/p48nMSFNGaKsMILmhFE/Gto44pooN4npDGNwYneSdiTGFziSmuFdK"
    "ZvLZTg9Srt8Z1ZSC44jA8vQTszv+px9nnHHKjIlHcj9h5hseXfZcpSOZd8zo40/8OLcsCdOi2BlSnBiLVpEEkBG6f9/3V3ds"
    "ee65lzJ/64iWps988rScp2IDJuId3fcUq8dnfpBnrbUNrz9v2jiQfGaIG8bsxV/dseV/+sp/7tyzRo0cro3h6qTneTxM6v8v"
    "C+QFYHeo9LB7qjC8NF29kF0Q0R1PRrOyfsg+yLdC25FJhWlAqCJMsmBDkoSK8aBxJ5pyap4SmBGbTMyOivEezOU8O6b3/Q0b"
    "dG/v//jlz+Whr+/hlqaZrWO1IeVhGolTqJY88GTHSy9DbS0AQLkExRIAQCEPxdJVS66eNWcuj69xeOVROdhWijA1Ii6BEGgC"
    "H+C551667obbobYWym6fVLE0ZnLruWfNReaXiWK8JvAB3+3aM8jAXR5UhoCG5Tsi3ktEeSaWJ73u3mUvvb4m6OkJL0659D9x"
    "wecdM7qlaa42BArJkOfB9o614VnzFf5fe4gFYAwpIatCKa2JNARka8sJeNsKd4vW+JggQhIgQwBAHxzuiphxQxF0mcI2IGbK"
    "WMJbZpIWCUxhxKoJsykn9DNEnucR0bfvffjG7z4Y9PRgTS3kcn5Dw//CXQggnf9YxD+E+sY01HTU1vo1QwAAYEj8WV6s0Wel"
    "5n/GWHPxDxVtewCu2gjAES1NUMj7I5phwOlw1eWgMHIUQDwlDC0l9VC48Y2z2/5h7gwEiL29gGe0Nrmc/+17H75uyV2Qy0NV"
    "lbjyQ/7iF1znw5Z5D0EhmmiL90aOiELxIf+bbjCIbD6ESdDy7xP1QIc/LeBThy4d0mgEsEiJbia3wseLzQfZZUXpXhAKKxau"
    "+JRTAMpkCpFrtxUGWBGRp1T/vj1nf/XWFcuexRHD/YYGDQg6CMT0Gsro6gqZr6CQnNq38x75T2DAQ6H9k+d5ct+NInIVS9gJ"
    "gJ6MYcQCPY+09sWoLQPgDVZEs3NaMaLpxQcnxETEY2C/1toeuUKkUqm4cwcfB8RVVQf8yHzwhEA7VIxcJpcmyOX8R5Yuv+6G"
    "27Gx0cv5WmsdDurC7Esqrjk67XoktpVwf+V32lcUIvX3xZCpNM6Bg151lYmdSHxDE7eSnLFGkF4biS9PrB/5WU/0+MdAMFJC"
    "t8IaBcYkBbKWSYK3Au5otJhBBEDosNVRDLb3xaiJCIexvpODVsEpkGADCm5nzLKuxLcmwKRrjraiQJ/91VtXLF/hNzdprQNt"
    "0sbmWrG41kphjD85iyCqJqFcOmDiN4MhQhPGls5mQm7ZQdxOXn9aIxwmY86p8STWlyMTlZ21U3qxChXnmJYxSAg6valhoFjK"
    "+56KeugkTOYhFMvBkgeehNpaL+cH2mCWhbiYY/ZFrlDIEX8yZBRALi/OH7Paixxjk/c08xbLH8o8EgJ5rRxT1JBgApFAnyNO"
    "BclJSXYQCzrJF9oGmujuiGoiOFlIXOYMyyBAPoEktgKGyE9cOUdEWQtCp5qILgQzGH1XFCnCowy0zuX8O+97eMXyFX5Dg10B"
    "YChc5QoxyauixJPMF7N9YLSAnOcpQSFHcBXFlytlexIz6wfgRvYJ7gTIGZGAiW0aK69gPASJJBvZj+ZAVA0US9WFvC09y/4D"
    "Y4zv++ve2/b+hg1YUxO4DlBeUt6zOEoAMao7lIJK+ECTujUmU+shEtqzRqo80IHzo0kQk1gXBCrvWYmdmgT4a4Mg+zYPKEiS"
    "HkLPFhJ3yXbPY5zriblLXMKLUjkhAYGWERFKDkTDXGS9gMEV8G16aHkttnxFstkRSIx/QlEpRknDSKR8tgoRYQnyMpHve53d"
    "u2787oNYU0sWmwKyLksholK2T9QCGN5h1S9QExCgh2A/wPU+hWiUF/6W3ZgjWFOyVTO9TMZ2m2qMgVQVHzNaMZz0TGWtKgKs"
    "5GfiCeSZSeDHZwAREVYXco8sXX7uWXOrC3kyESojDHv9uj/r3l6vrs640V24TG3A5kF4I6KLiUrZKJxdimLpp/TtER+xOWGI"
    "OxgDkVF5QNrzvXQUZSsrXqjvlBGCGiKlPHRqPBrQi9plwVPhAQDyT5BbsJG1XUcnyW3ri6ASlJQ2lM160RFZcMW2w4HkkUSr"
    "DRF8dLEEIsvTIBkfp4hSBEmdUkvfSASlhCQLkGiH1/u+/4+PPh10dfvNTbocgFKJFaB37oJCPrSTcskajP5QSID4YOLjOp+H"
    "vr5EpZ1cwg3KGl0i5xGrCQEroGjOsDmJoB7WRgLpHMmh5yCico+Hk0B2gH379pz91Vs72jdd8OnTKem8U2GLoTj0MOFWGOzv"
    "+RCX+nDeFMX/Ic3RHkNfH2MkwSHxzKqqTE+LQHqgmABXdSU0zmK/9njkzF9RbCOK6uyYRjpsU2AIrslu77j2HulpOMUNgZb6"
    "ic6P0PbdpnAQYbHM7EgoKYL0Iy4AageeyjhbKaWD4He/fx1qaxN7EgFizqf+/sWXLZxz6jyWMPufe4xunZ6sFyPJyXJ2F8co"
    "YEvYoUnQKRKhQCrggcOoRGX+kFulR8nvY0my1y+dP72poRhoVto+75rvbnt/a+vs2QhAxuLqSFkyfk5gqUAh6lJx8cUL5pw6"
    "7y9+wYGIh8grBUQ0unX6ww/ddTifXfniinseeZaTlzgwVqgQ9cDBq6790knjRn/Y45ky7SgiUrGKC8RRmxxM6FqgpMtYQUfR"
    "ZSGHpcUDekGoF1k+tZ+eYciSOnGly+ULZKCcKPnVVtPKLVaIY+KF4ynVuWvP5o0bsapgWPBZhEBBf//i8+f94M7b/tcIEyo8"
    "66jpC5NkZTKDwZC2qTmiCmb36cTTWR17+hAPctwvq34iACyaOn7R1PHTR9YZgoLvffveh//hrvv1wEGOAuLYN57vmoyiHfDD"
    "83V//5jRo+66/R8PR9Xqv8aYsczHlqYRFy+af5ifveeRZ0OQLJUgfGHWBBZi/K8sAKXsMNyIlkLkIIqO3FrUuBbjNELhwVbT"
    "E00ysRnFiodEvry5GE2PSVQoQrZONPIQKZ7MJqZShams9LSIMfkGRDcTL+7tHWuD/gNYU0PWwxgDCrXWUC5det4C1t7MeYpL"
    "a0SVzSCrsOp4kriuaoPvGHGRzVtxZg0khxigUqRNZoiYLqQOSruzbSIZvXtpECIBzEgxojjAMTS9qYGMBlRd3bsuvva2FSte"
    "wZoav2YIFzOJ4QyHdZ7dmJJwv8aYcqDTk4TsE7Qs2PRb0n3SCDx8V7l/0lobQzBoeBAYk/e9BJXHOdpyaePO0kytS4H2nbgm"
    "oTAt6nDc1IPu7RDQS9zGgJCeCZhwYBhub+jSMCQ93c7cpqj0gEDgO5V+Vz1NRrEYGi3FVF8ZdlrU1alCgts+Hi9t6VWU0cbz"
    "QtxfoJde03gWRyKI348IXKxT4HaIRbcwZvqKK8/sWA8BMbS4lA+yW5psbB0sVYsXh9bGmHKUaUlWsXKBE/FPZ6wN/ykwBsXA"
    "Vk7JMKPW46A6/IIhAwY95YUh6IYOv7lJM16Sy0vQbPDhX+GaNsSRN9MDfEuUi+ACBEXgSkZnigTFPARBlQKkJP+VEFl3KksG"
    "SXBBPO8Qg68njcx7npezyUVMm1bW+1OsPsFvUXL0n7s32WXrJiZywgrZcj5JJCau28WDrh1NNAGCoZ8gi4qfczjcGBeZhYJi"
    "XLAUTA6hqZ3gl2Kkm8M/4DWN96qrNAHqAEVQ4XsqyOUf+OG9P7jztnQs9N+MjXj+qxc6v7hZRHAK0Ll/lBGOhodaLI0r5H2v"
    "wgTfD8ugcqELAu56SHldmXZGuSsRlQP9rz95/MbvPqjLAVdcAQC86GqhCuMUFDIIlTaXaJ9ieoCJWONEbgcgByZyK8x0mO4r"
    "iAmuuZPGJMYluDJ+LrSjKoBk8sdJlntDbauorBcad7o/wRb33Na5ZN+9C76lJibZ4gKSaAxzs5KwwxB9OXhNDiWO1FadlJKc"
    "XS9JvyCbUEZEG7SJklOiIMbmpoxp+cjwhu3dexJFvEAbrKm55/EV63dec9acGUe0NNkg5IiWJgBIxCSZL9rXEyn4zNaxzHUJ"
    "gkAplUxhrTVSxREEYa3IGCjkn1m5Jv0rmQdzyGP7oLP7iJamlS+ugEKejKkU9NrYPmJQhDjzv/96+XU33I7NzZDLBVrzOlRG"
    "6wxPmtDShATBRb6WHszy339EeBLJ9vskOyxdZbYP95BiwSKAjTtLs8KWwuTu4ohjZyoZEFF2WhN32VulUTkqGLOkCFDI7onN"
    "JaaVWeluAvDJcaWQ1NtA0ZqRwADlfiXaigWiQ5kpAT/TWlcX8gvnTLnnkWe9ujqj3XyvXMaqworlK1YsX/EXvP1+Q8Mps2dc"
    "ft4CrpuxHabu9SCDp6LL43laaxhat2LFKyuWPQt/qZVaLEEhjw3DtNZ2Yk/lYr1F8dCavQfE4qgpAyYUJceI31HZGQJiPg8A"
    "jyxd/hc3wgs+fTqiyjwrKZ/pdqHi4aQG4pVE+GCrZXH5NzPpiDI3V0cvrPVZvozTKhQTNcnhAjnWLExGtByH7tO3umexr4tF"
    "o4QsQSwORZmgSFwJEc448ZHYrqPJ9Jeet+CeR55FFZKQQ8hLIQMSXl0d/kU7zQJtVqx4ZcXyFa2zZ//8+gtmzZkbBAGrtVfU"
    "9LenFJUoAAB0wJfZq67CmiFkzF/qODUgRb+S6QwTyT5hyEA4oqUp7EIQn2VOQoZPOETOC4xXb9vVc8mXr/8LnJWt9BZLd9x2"
    "Pc8YVVGoZVF3230u+8/dhO0wAeTsCMKqEBNkTdsV8jGx2pm0MHfCWAI/cNX4E57U6XFAgaXwG/0QK4qgWVdBW0wDEOdHmTUr"
    "EIWNFFQG4MqCAyjEIAhmzZm7+OIFceVHAIOg0BBBOQjDVEu/jurIkgsqwYxEcOvSiNGvGQIwpGPNW7M/+9bDd9988aL5UVwa"
    "l8Ftt6asNGiXxYohIgKgNRiy3Fn5njSlOOR/CRK5czruFRsk54lGE8Qb3wed3VAucQsCHaLuUYFNr1AGeCHFuaHhv7nFhB+v"
    "Hhrs6rpjydXfuPKScjnwPY/jQncOShjGRdmaW2xOQd9J0kyClepGbrbqlOwkS4r2WoMiOdEo4aMthY0EdGndHaJDt8JYkyLa"
    "Aly1Hl+CtvxJdER3McZj3GMUvYIids0axRfLcEgCAQAiGmPuuOnvl7fv7Xj9db+hQWcSPo3DCQzhCltXlIYXGWq6zM3LHRUw"
    "QdyvGaK15m2e7dBTnqQGpevtymgtKanityqBBGkuK4GdhuYapMtEH/REwNX+ykY4eY0KbqQzKaESHS9N2uSdMQ4BTEjdxCyO"
    "W4KyaztdPKWCzm2LL17wjSsvCYLA8xQJiQenEdzR5qJBe9KpEp8hwXoZrOOuAqFCNuaG4tTCP5ErdhKbYUREA8ffYgLNTohP"
    "I4AKLY2HFsnUTjwJ6b+2spE0yFidIV2rIzcsl013SikiqK1vfPH+W1pnzw66ugnQtwPrVXbGgsaEFcV07KEyWi7SfF8CDLRR"
    "iDh06KXX3b66Y4vnedpoR+8T5TmF4ahjTkqlYYxB4iJnuRhK+PB43zEkW64yShQOYkhpArfTuZMkGAhuFSaDbXAbDrJ7FLIo"
    "9fbNsvXBftzL+UFPz5jxR970/24yxmB4e0loDoTiZBSlPyTIRRUrsoneCJUpiJMCL9KWmo5aZcU4KgRQFnkzDCHF8HQhi+UY"
    "kM3JKK1uB2ERPKZ9WngTINKbspsKOrRHS/dGlErAzu6CWUhT3KFBhIhBELQ0jXj7P76/+LKFaEzQ02O04YGjXs73cr7ylPIU"
    "P/E8z8v5vqe8nO88F3/1oodC9D3le4qfJxyL0cbzvKCn59qbvw/OBkRWTNxBf7PM3kPgn+Bfkc/5n/aJfUN4kNHxe+LBZxo7"
    "2EMFlqFgXYX1lMoJ3cEfic1SnJ1c39I3IlCmy7WxqzVF+wp6XqCN39Dw1M++11xbbYyxzi1qJxDtsCQ04JKNZRn8HqetKcVn"
    "Cm0bnaRJ7kaOALNoqBf1cXY/8UB0JEzBSCIM5G+lxMxpkEwqR9s68q5+5qh4FDoYjkRF1NeUVZpHFMFOPDLSmRKaVCJEJKVU"
    "EATVhfwP7rzt8qu2PPDDe5etXL9t+w5tmbhWTuK/hw1gTQ1oLathWmuvrm7FilfWbNoys3Ws1lqhophzRCm1bEp4Bt3by5Dm"
    "Xww7yuUthYjj5ySBO2bM2I4IqhSOukdOMQjiin9l5p9x37Ow0g+bHGoANOah7/zDzNax5UD7KpYBQMlJicOqOC2XMx0IKiLW"
    "lRi2icJdes5CXAXIGurlQv5gadIJgpaooEr0VZQSJOYeIw6x1QCSL+ZEWbYOxpUOwfa16WoUjzq8cYpnxaQ4Es4lceTY2Oko"
    "5RmtDcDM1rEz77ztjn17Nu7c/5eVG7rvNy93rHkLqwqJahgqBeXSc8+9FKqMePIeib2zXIJqh7yvEHVv77z5886aM+MviN8+"
    "s3LNC6+s8jyVrNmkAvxwqggeFq3H6am2SNmghVDeBT5UF0UGKNrXd8dt11+8aD7TDxNifHH3CSuYCR5CXAwYNNQfhELIAzWl"
    "YraDDFonhuB0JMldgOQFFq1AJGTUhSw/QWJ8WtTvHmWVQImJn2Ex0bfRJUYOlaJr4rT1x7328vOxhmEiCpZKzyTQ3ph27m4P"
    "gMpD0FoTUW1948z6xpmtY/+Ci/urXzj/U1+8YcXyFV5dnUntqc+sXPONKy9BheSiSOiC7HLTRaWgWDprzoxvXHnJX/A4j2hp"
    "WrF8BTY0gDYS1E0STKwjy5q+EusJiHATwHNTecyqf6ANI6FcHt3UeNv13/xvntFFC8/U2rAaSGRc6KZ75KAb5A6MkgMcsrYY"
    "yR1NVEbD+UeIKdZsMjGKadN2UJNtwAXEJJQVTzezTb7gxIhx6xGKXrYoPExKvPjgKKqBHcaLImiRTYUU8VnRLR9K1QGBHEWd"
    "x+SYaxYcRUSgUIECw0QpilT7hXhGDLkmtE/ird5l6PKGDlBdyF9+3oIVK15BpcDqUxjSQACwrae/XA68SDbGYTAOUk8r5DcX"
    "S0EQlLXxPS+LZzHY/GaH80UUGJOTBGU12FhMdMYdZDenZn1SjPkZ1IV6QEGpxNDxf9MIjTEKMSVYjslAEuM5FhStHZTjeyuw"
    "8wdp+EogojEHQNhGxIaNWs+d8X8kEzXZxhDPMHL7bSmFAbl9FylN0LBE4WZtKHAXm4Ym1d5d1W1HuSQxDsCZmJIcFocIxhCR"
    "iVpHyDbmhSk1qnjqaAwH28unJNVTYH5x9zD3aRptjDGTRuahXNJQk3nbWKyJwi+lzKkoGVpGAL7vEwWewnAytx2YjJb7pg45"
    "VBSRIIAEBzUzu3NvbUYvcQULjAb0IkYStYPwguKiaN++PdW19aE8ttQDTPwTKzRSAIQFCWf0qogYXXkBlzRKId/7Q1ECnA0Q"
    "ExOmrQKgrYFgnNqhuM0ZO3AyMSUgaa9OZOuw4SSPJTELkN/nowh3ITG92GL2ifbEStUWSo4FRsIsMmAsAOB56vB06/9bj4JS"
    "APDQE8+GxC6IC/qe5wW5/JiGmkLO19HAWhmgpD1SNgwAVg0kSs7TtJS4jROtiGv83sOxJXEICFjJy2bVCWMVoGzqtlKkY8Kq"
    "F5FOvapaz/MQjRziLCtjEE8ejjyZ02UFAKKVIBnWRT3rFA+ZdlksNAg6OogbdHktIumRFpT8sO1hoKyhkc60tMSBCpONhmQg"
    "CFnnZHjlSIci+GKYWgwXSU3vOL8UvHJn1ppUZCSSQE0mPcrq0CBiZ/euzt7+/2kj1N3vP/TEs/c8vsKrq9PlIBnslUuTj5sG"
    "AMaQ75HcsBPCqxUjH6sHGc+WSM+aJXSEZuzMc8Lk/CgXwMvgjhIOOngsW03MCWLBwe8j8NMZeJmNc9hexng8pQy/orJfdiif"
    "sbYpYSgufABZMG6K1gMsEpWFYaGYYUhiDJ/j0cXA8rhNCeK0j8DOk3ab8uLqoJt2oKgERLwzouyzIQBffiIxwk0quQtExtLT"
    "kIigIsLmegy0gnvh92lDOV/946NP/3DJXdjcDOVy/NlSCQAwf2jcf7B3Rkwafg8AeNVVDDmGnA9jAEB7CABfmDXBOmhXqt8t"
    "1muT6abi0pezBikS9XC7eG28Ie/xh2ywt7MhESvXnZMNVkhgkLBixDo4T9qOsHPZy4k7nh6chclMx7b2CBzQxtZ2SqVYjoNo"
    "+NldI6mbJoY4yONCJwN0MM/YWcdwvpWrcLZVawjOdEk3CAxTx9D+QLDtLW86SlYI/XhofKyjiIIxIAepAcacHiky7NwIMcoq"
    "nq4cR/mYEeN7QFq4JqwqVPI8iZTMvjP7waSTqgKrtmmtHfYMC5P07G2dPXv6cXNY4CBVZaFKMrLJqoGUu493QYqbOVM7kuUK"
    "Vmrtqww5YHpPlb1R4XHqIO4njJOYuL6EKaE2HHxyPbjzK6z7ilB7cpjMTkNKeoqso8AQ7RKW3infn5kEJfgD2eIjJFtnUWg+"
    "phFKUS6PyXRumupAI1bXULju2CGik+TGaIYzD8luZMq2EMYbpAVmMZ4eGmoxIiUU3fluCqQ0NvzobOPAJZyzBpmzJlMMKaZx"
    "WxoXK2oZ4ywUc1hJuyZgQWvJfQNDXHpecvm51YW8nU5lsaFMAbVK4Wh0zURRBhEQ3emRkuAUEQCji3L4rikas+q8eLg1VYLB"
    "QF9DlaEdtHQaSowGJklsIEwWVKJ4myVOHN12svqscdOdEGuIzbwyK0imFQ6XJalJ4U4iimZmWr9HcmxDwuxFShCxZyKF37gR"
    "XgCRdmILJdhwckiL7dS1enlCjJTccYfcd0SSaxbDbARxq4Uj5IqSgcQrzumMCh/jCnmHbhLZW0gNNZTM31z9VlIKDHe2CluV"
    "DEyIejI8X5ofMKexq3vxxQsuXjQ/0Fp5HmZwA2EQP5wEe1P62rI8E9Z17L2PcpSo4R1Sc+EHneeOGVhFOkgLhUDTzLVKHm/Q"
    "dvXIadl7GVUaMZRpifbf9HzvmFKd4qeQG726foeEFEC2qrvYpxLoqGRN2yDU3om4AR0TCVjM7pQ0N8DMyeiElmRsXZWtgRDE"
    "MsIpymDMkCEFGPNzEJ3RtdGEJooJhRSJ39swFclxivLnyG5xsVhAYtVsFir0zNC3LYVOaifaf5JjD5hSrDJo3BARuEk06YFC"
    "5mcGXd2LL1v4vTv+UWujos0ojvkFTyi+E5EBE2So/Upx2JDYYBdnbNJWB0HykOJ2bhtVVqSzCFCBBLn4iJamhLwqAcYsMzIp"
    "aJ3gw0GykT8hsYQwXsIStJN9DKHmOsRKZlmeWUoLxqOsyJH3iz7oTC4QzKd0kZD5mZQKP1FMwwY5OVwK7cbSg7JLAQQuJQoX"
    "ZLsQxTnG0meu8EWsOAMhOgpiLLZM6pBQSnSA1GFEiQBRAvqStWHR85RI5BP3wvO8UM7ZDlrxIPlk8IeX+m9m+atc1v37sab2"
    "jtuu/8aVlxhjQgaTrB4LBNmhaycEb4ql9DJFOxcN5Z5EkGCxiPk5LqIY7uhpUSOWXUIAE3aAoquvEAJUclKNjDBUDImnUqxc"
    "HlUSXrRwFzlAYtgOFyHANuuSLTJiTKZbQ7ZkNHCkwJzKc9wkIgg0Th2nkH19ElsVxk148bzpOAGPTEB0MyqhxERxM76c/WGr"
    "MCIfcLYPCYNJvRkima9Eclfh5fQTG6xjG3F26dZ2QrYAyjqgaIEkdDq4CJ1SSZJoB8WSnTH2P/7I5ceMHrVwzkmXX3UlM7ZZ"
    "gI09bCg8iknAYFtPf6gPLTrEk/dc4BaxPrkooDrcEPn/wxghdFUfdHZbLeqEwYdTmSRyKLKmDzq7ac+egGN7e5zRBxVmlDXj"
    "R4VfhKZGN06UfaqEcZVeqBHZl8JVgiT3fGsVlrqIoohmxzZYzhdK+E8smP4DkHnAKTuUDYAkB0eQGEYmp+I66kLkJrlCVZ6c"
    "6mA8rtOOb5W1KTH+GsSwdKtT6pONTAjldF83IBb9xrHHJFkOFbrgTp0VE6Bu5BIVAhB9YdaEcbdd/79jgEe0NE0amZ8y7Zja"
    "+kYAKAc6bF0kMdUzLgHF7Psll5/7wSdPzvzOeceMhkh+V5DbJUsrapdzdrPEjEYEBF8hEJ1xxil3VD7+fFTHlGUu/vHBP6is"
    "37BsfSREBUBTph11R4VbcERLk+95JFRGpay/gzPG1ojO/HZJtI7RxIQOgXUd0YRMOTdOJBk06PUBgNNOnBlHg5K5bUfEW6En"
    "28ARC3w641IQpTMmkWdCUshTVA7RmQkrpaxERxEqAiNr96i1iT/p0m4SrfQJLDCuH6Y+FbGBCBNaF+KXxTr4334EQcCKppDo"
    "74pxKwe6GHyiuhMIQCJ2SUxGRoEhg9M6htFcLhy8gZBIbt4JqsChDtLxEe7MycESQXL4+pSYN5y6t7K3gASQK5cBJgI2G6Fm"
    "iGw5NZ9DTrc3LJqc8PqWEVGBwyUKoQK7FCoTcRNyVMe3NCFr6IJ3FgtiSCQUkuWoaIForSWTzbYSWuMGeU3l90YMhLDfQpIH"
    "o2XiTGl3rDz088YQGXI4ifazUsUZ0eX0udJ0CenLxEfExDtEUFHxwIkM5FQNh+ILABRot6YSRzmhmDS5EVs8iCq+/5CkQIlu"
    "FlmWJRNJUZOrHY6IQMpTmAD5495TMu6MV8l995TnFg4EXk6ktXHjW5Foqzi3QmEkToRp59mSEHSwrWCWqAJxpiVwgliBKHGN"
    "idye1dCHkTGh7LeDVBIBokJQzDd2E3uQo8QSeoIRgwtT5dzETiN2GRcmFaCNA5yCWyLBJAMkJpoZo2UUKcrOqe1BjkcDqcVB"
    "JPd7SlVZhWa+NT+03Yqu/pslc9mFErWh2nZJyy9IFwYEcQMlDx3TqLiLxlh5LfGbogaNiXyXHFU80bUty7ay3INi6UfZFEQZ"
    "EwlpSdcYnCQDkwCn88xNNpLMqLjX1L7LqaVgorQdV9aS1GGbayR/RwhRI7miogKMIiuEHStEx4gxQnKOAKWqGBjrUQO4Oi7g"
    "tpFLGRsQxGgpZyZHWMtL69QVBHMUpdIoSQKH0JKxNQpnw4oZczHICoCESs7uAkH8sDC5lUkU0b/lu8qRexRnBRhPtpE0c4zn"
    "gqPI6G3blZ3BGYPTYbZrE06h7m3HrAkiRDhviy8AEiT7XkVdBSPIPHK/IsaW9MCoGSMSQiEQKskoWmKiXCjJZpDTCIgoLuuj"
    "VfchTAjDCxpVxOAgMRvLRiKEJIC/+E/pSBEFP59sqQpsRSucLYRC1ISEsWKs7ya5WbGhYDz4kJK6m8kmJLGtRwrR5HAF5cAp"
    "wlQiFCvhohMLhGUTsgBbCFPLTqiIEI0SbAHn1iNJ0CUUViIJa4sjkDKNFCeX9m5hCNqEazV8SvEiD4eEZrGibHHeWBZ3lEKI"
    "MfRyDyECJFuwjcNXSZIltxDjKjuSAJSjzwJYzdXIQONTR7e0B7HLFUREl5lpw6PQ9uLoGh1+B6TEJdFFjEV0LwZiQ7y5i+Am"
    "8iLJ2yjVQ0BK02HCRTjgN4lBerZzQU54thL5DnmFyC0Dx6Ikjo0BCu2MuP6AaGf0YUKdPORqQSLjE+P3nCxBuERZZo5jLkx6"
    "fDeZdYT/RERsa912eC3FqZCr50wpGi5SFKshptnnJEaCxiL6orQX6elj5Fti6UNxFjYMSpFCUGsti4Qyak30gyQnPIHTzEdu"
    "sVFgRG5Cjg7JB8GlUMSYQUxPt/2fVrED3XgARMVSaiRIBnFknyqub6EzbFWw7a3OfNKdWMdHrmkSSU4wINqJoikwLdpglEKH"
    "Vhg1MAvpdDQR6Q/tRKXEjaGoIFax+cFqzseTcMgtXTKYASBYLwQilnYiP3KoGM56TcDpiQUjpTy5JpSWQaEK0nLpLI2vSXTZ"
    "HcQZJaHe1TNKSKtLSgGIYF0in2LiUqzB55y5O6vQRStRpAKUGEsZCQIjIEU5IcWzI1GmZESJUgW5dZ0ECpgqjskKQMWmRF4o"
    "vu8fqnWAMsA7KwVwOArNkvFOSRpfmAMZg0plonDc8V8JoIsnmSMc8mB473MkwEiOZ0MgsiwQYwymIBN5JBWbPEWqwV8iKPVx"
    "0qUw8T1iAEl0f7UxnucNfl4sphaLUltVhggY5I8zTddWE51kM2rT0NrkfG8Q1W1DBh16F8YpZ7SFHmKKE5Eh2Vbm6jIlckXH"
    "uYAYowSJzciR8xEz00QokSgBEhptor0kqqCKBNTRsSEQnEeLaoj5aDGu6WzJcq4vOpO0mf8RSnoNFEs9+3orXbERwxp83y12"
    "OaMK8GCpvH5bZ0tdzSCXvXFYQ973nDkAACjoRnZld3bvSn+8pWkEL0eVxN8RyIkfd+zcPchhDC0orlXyrExI9QUSkAIciM6o"
    "efgwa5CSSTxQLPEbRo0cnlldQIAdO3d39va31NW0NI2wP5ewZO7q5O8hpwAfgxlKKWNM1649g5zUkKENToXNpckdLJV79vUO"
    "LaiaumGykg5icjCKWxAEwc49PZV+q6auQSpUx0L14hv69u3ZX6w407Khvq4qn0vMlLQVB0cyXnTAgmwWyeiVjdhP6CYHkpon"
    "dG35Cvgk7E242hQVXvQCij0spgfIPF2gfYmJcw4Ehiwq4Xmd3bt+9uQzz6xcs60nu8F3TEPNI9+5IVpGNjEND9IQeUqtfXPl"
    "Rbc/Nrj/+fe7bpjZOlaHY1klKwIA0RjyPLVq5QsPPfHs+p0leTDFnTsKI0fNbxsWUW2MCoVTRGd8mD2h1nTLHXcub9/r0Dl2"
    "7mDeGZ/OWXNmfPUL51flc6KkFl99MgAert/Wec7nvr5wzpQf3HlbONo2Omjeuda+ufK8a74r35DY9lCpzt7+a2/+/raefp69"
    "YaV0lFKB1r7nPbJ0+Q2339PaNvE7N31t1MjhCS0BaxWPLF2+8sUV63eWQgoRwJiGGn4+pqGmo33TbdcvvnjR/HKgPQ/RUV5B"
    "IqOU4tP5yuc/E7IF430wlvjjqzFQLD35zAv8c/z98ke39fTPbxv2g+/8E8mx0dH8W2MMr6hb7riTjzZxwPzoaN/0xJ1/N2vO"
    "3CDQYUAhdfAtVUDMeXfKCtYPgEBsiSSoDu6sS5FYRsCelMF3sCOSFFLRnIGx/A6IiU3usEpRp0hFnkKTJvxqA6QQO7t3XXzt"
    "bR3tm1rbJs5vG3YYxXakCv0DxZ07WtsmTqk84579JAp4V1IaPE/xigSA5MG0DVu/s7Rs5fr1O79/x5ULw0kynhLbVTQ9mYDI"
    "8O1PfIN9un5n6e6f/gIAeDmiLJYIoq7ufh8A6Mi2D8tGiBACNMbMbB17x5ULz7vmu9fdu+w7TeNnto4NgsDzvCAIfN9f3bFl"
    "yQNPFkaO+s5NXwuVV0OXGwexnuetWvkCX5aFc6YAgLzC/HzKyCmTRuYBQEUTOUEETUDZXlpQcIgAuWJ8sFS+9h++tWzlet71"
    "7G/JJ2PbpgmhTpAUTaVU3749dkVFh5dcElNGTvGaxmcAHLLaSVaePmYFS8dotaBiaTWREZK4FRIqdvwbIgD4sgnREX4U7CMx"
    "zkayEQjJBZshgcA4020oHioqWg2V+tmTz3S0b1o4Z8o3r7uG473shWViZh5mQhAAAMAahJVmmMhp8o5MMoRR2QNPPFsYOWrJ"
    "5eee/8nTci5de6BY+tefPH73T39x3b3Lfn3cnKp8Lp1+xTUPgDENNZXOaHXHlmtv/v4zK9d87tyzYveempnHqwS3tnOOpLxw"
    "ao2h8OE1jS+MHJW20ohEjogYaD1rztyvfH773T/9xbU3f//pf72xtr4x0Nr3/c7uXdfe/P3izh23Xb+YLdDzPC6Fu0gm/GTV"
    "ewDwlc9/5tovXZQcJuegFEYpJYjBlqmc0fyF0UwLirBXQ8bz/CefeWHZyvXsmWdMPLJSFmoMpeU9DJGv1Pp1bx/OioJoVD2i"
    "FAxxhtSjMBtyIj4x99eZHUhCvp9EzoLpNBuiXE459Xtb9ZdNH1HIFtWQEGy1DxxEzYKIqa4RcikCYR7GYcMzK9e0tk3k6xUE"
    "AVMi0sLSqDCjAyYDcg6ZZlmpPGVAKeFwJQKA519d3dG+6czTZ1+8aL5SSmvNSIwxxhhTXch/48qLF86Z0tG+ae2bK9nPyJ+3"
    "pB6lcMrIPIdAWuuBYqlYDsqBDqLHzNax/AbW16E0VQWTqtu5nO8ppRQqpTzP8/1wxHJx5w7c2h6VQON2art2PaW01n//5Ys/"
    "fcHZHe2bvvHQU0EQIOBAsXTLHXd2tG/6yuc/Y0dTxV0Q5Fx23NpeGDnqc+eepZRKg+Scvxlj7GQGFry1PZTydGzzGjmoKhKR"
    "53lam5UvrgCAO65cyPsCERkyWhut+T4Q/y9m7cT8z407SwAwtm1aS9OIzN5xY4zWmoworYusxF1WcSHVbUlzUEmUNAdnQIUs"
    "rrj3FyMTDiUP4+5id5Cnrdijo5CHVjcZpYAkISaruC7hhmRASWQAVGdvP29ao0YO1zrE34hMX6+Tke8vmob6uup8zjjOMIE0"
    "h/c4E1NhWCW1gJwqHDennzRutCEisgcTkhI4fhvbNg1Wrg8nwjpIcaRuHYW4YxpqhhaU53nVKYyuXA5suuKanJSADcPRQQCG"
    "9ev+LDYUtFcmgT8z+HnnlZfg1vZljz09rpC/9ksXXXPvw79auX7hnClXX3GBMcZTHmZtB2QMeB5b+8+efOZz555VEWdKzFGo"
    "IFgzrpCPFwZKFB0QcaBv7/qdpda2iaNbp3MkzKsFM9QtMxis/A8OjJ9ZueaMM07JBOrYPRpHEQNjikbMsCDbqIBuMxfGxEyM"
    "x+KhAysn6XsxC9cdqiSL9XHFWkxujPV4HCg3DEVtbiVBeSGnbJXsrLS/LTWF32jTHkSrSk4H9vec/dVbExfu8vMWXLxovtFa"
    "4s4pth9seHPdxW+u41yce38YDpnfNuxf//lWV7c8+djSvo5voUIkpQCTslzgjuamDAgYZOF6/bq3ZeJhTesnq94LM5YxLUSk"
    "0CUsiUdh5Kj1O0v2ajBKYbGKzHAYXD4d3y9DVF3If/O6a9Zfe9t9v3l5S/u6X61c39o28Y6b/t7jPgmXD+maMV163oJlK9ff"
    "/dNfPLNyjf1FiXacNWfG4gs/WVM3LAbf0zSDBCoLyq36hrutNewIPHOMjzLo5fE3KERjaPpxcxbOeXbZyvWfvfo2vlwS4eMU"
    "8dLzFsyaM1drjREqI9o75AuikcoW9gTkAbJLQZ5LzCEMx12giEFF9ogI4EuZLNtHLK1RkG7JQbTs/oExEwohKaSFsWCWVfeu"
    "rC1GhkB5VbUyk16/s9TRvqkSxx/dJSuggrzEQjiVR8veTmg3YkaRO6nSKdYlmyJKVWSxqROFx3zeNd8dJCG548qF1YW8wEIk"
    "mk0WaoKGiQlwQl6cjvaMBS4jcFQKiFQ0/eqOKxdedPtjNumqrW9kpNetm8Zbm1JKa5o1Z+4Td4bCrQlIxuJMm4ulH3ztC0AG"
    "4s4YSk1DSlUwD9H8YRAypo1BRk9PaI283dxx09+PffQ3vKumUZllK9cvb9/773eNnzFxrDFaEvolF8cd7RJHnYQkpe1d309S"
    "o8uRL7DRAaHVJYVwUm/UxyVHFEuBQkEKBTnBWA5oIocTh0KmIBa2kJrk1qFb7MEQGRaTR6jK5+7+zm2cmiilvn3vw3dXMMLE"
    "jSnu3DH59LN/8PXLNA/BlpkhkbZjqO0onQgZJmNAKRtqHk9kDIUDgg3xGF+tyfdQ6imJAh864Xe0I5x5+uxxFQY2nXHGKTNb"
    "xzIwEHOr3ffwxZkyMv+DO28LgsDzfXSZRas7tixb+XWXa+Q4FqlY5HlesRzMmjP3i5/cfvdPf3H5eQsYKWXZ70EEs5QKZyrP"
    "mjPX5cDFh3Htzd/f8Oa6HTt3O9VIsvTjjEGcg+wd7BKHGBOXEyVnNIugY9NghcjjTMIZIUTG1YUcKJbgH761bOX69ev+PLN1"
    "rDNTINQdFO1Xslsyqe+IslMERFRIVh+SuwQSDdiWNhZFsT64dcdYjQ8t8wvdzgAB2EBMY4yEFsVXWZ64lKpEZ4xJS11Na9vE"
    "5e1739q0dWbrWNkKYgwYIpVBbIXDklhLgXie78c0LtvwIh7s317ZvP1ixFzOD2lu1s3m/IFiieOxKdOOCulX6PTdhMLvCnn3"
    "/fal53BRPps0ExX9RZ/hID4ByBjby0IEHiKbukVHiVyBI7ffiRA9VxiURLTncq6SsJDv+6wDoiKLRYrH9s1oHcuVt87efk68"
    "mVZmXMeS2jrdOAaRiEY0DpsyMr9s5frtHWtbmuam9xSne8s6/CQYiGRIk/GUSiB6OgiqC/k5p85btnK92E/RAiex+ps7sEk2"
    "q6CN/UIynmhRxBS2Q8lVG/2WnYNNvqO2hrISEktQU6waJiifEPMC0hU8ItkbKLj0FDcAa61bmkZMPm5ax2NPP/DDe+GqKyeN"
    "HOpV1caX7GCf/Cck9Imy9CjHFfIDxVLig/pgHwB4VbWFnK+USmi1Ajf4Apx24szWtom/euzpcYX85849q6G+Tn5zz77ef3z0"
    "aYaRjhk/2th0okKAvK2nn7dzWZiW3UwuVzgjUZV1QqWUozMr4tUQHU3WXFJZGRGiylrTCRJnxk5QDnTAcUSg039d++bKbT39"
    "rW0T4zKsM7Wm0t7ijstE1FrnfJ8t5Lp7l90BMGXaMYkFEFa3lYrpUykpch0EZW0AoAwZR9uzZxcDsLznWndDUipfkqDRmXHk"
    "uLy4li95wQ5yj7GYtGAkgDOQ1k8OSHBaTEMiW0x6g3ggN8RyBwLDIVf6NEsHXbLZjTH/98KzcWv7spXrl7fflsYbPiSXFJ5Z"
    "uUaCB4kHl6Td/TUknvKOcPl5C264/Z4EAiFpFlxN8ZTiOhU4bGZbIicLfoa4f7Lt0W5UzmjkTCFutjFuRya3ldHCp5Ai7oIb"
    "uX7ocn90ibTWvu//y/2PDnJVGQO7/PLFLU0jbIYZo/sVeOVpdFt5yhhz7llzX9m8/VePPX3R7Y+NaVg2SDU40NpTziAtBlTf"
    "3vzBtTd/f5Cz45100dzjichTmO5mjUcGELnMb3dgl2RiyhK4e27Rf4mctDO+474Q1LYOzpJhyUl2XFI2xNNCRWMZRhqHkJ7u"
    "kdxzlVJkTEvTCE6jB7nNn77gbL5kiSxcXDZgmsuHWmkQqZaxCrLW+uJF86dMO+qBH97rlBCix1c+/xlbXlcKM04tarxMggEY"
    "Z1HgkvcdTNLdW7ym8a1tE8e2TYs2LHBnmTtvSDHALaUE09e/MHIU4/gptQWULMeEpVXaIue3DZtz+bkXLjzDmEjiPNZScIiN"
    "9gZldQyFYF51If+vX/n8SeNGW5ZcReYU/Bcfn77g7G9eeHZtfaM2BsVGinLcYEy9pli0ApLzru3YXDk1MLEsBTPW6vc5hvD/"
    "AVucR7xzfKrrAAAAAElFTkSuQmCC"
)


THEME_TOKENS = {
    # Stitch design-system tokens (dark) ...
    "dark": {
        "bg": "#0B1117", "surface": "#121A22", "surface_alt": "#0F161D",
        "field": "#0B1117", "tile": "#18212B", "elevated": "#1B222F",
        "border": "#243241", "border_strong": "#34475A",
        "text": "#E6EDF3", "muted": "#8B98A5", "faint": "#7A8796",
        "accent": "#22B8CF", "on_accent": "#031418", "violet": "#A78BFA",
        "success": "#3DDC84", "on_success": "#04140B",
        "warning": "#FFC233", "danger": "#FF5C5C",
        "accent_fill": "#0D2A31", "violet_fill": "#221B38",
        "success_fill": "#0F2A1C", "warning_fill": "#2B220C", "danger_fill": "#2E1215",
        "success_hover": "#14402A", "warning_hover": "#3D3010", "danger_hover": "#46181C",
        "selection": "#1A4752", "scrollbar": "#2A3949", "knob": "#E6EDF3",
        "ring": "#2C3B4A",
    },
    # ... and the matching light palette (every text role >= 4.5:1 contrast).
    "light": {
        "bg": "#EDF1F5", "surface": "#FFFFFF", "surface_alt": "#F7F9FB",
        "field": "#F3F6F9", "tile": "#F5F8FA", "elevated": "#E8EDF2",
        "border": "#D5DDE5", "border_strong": "#B8C4D0",
        "text": "#0E1621", "muted": "#526070", "faint": "#66727F",
        "accent": "#057282", "on_accent": "#FFFFFF", "violet": "#6A4BD6",
        "success": "#0D7541", "on_success": "#FFFFFF",
        "warning": "#8A5A00", "danger": "#C42B2B",
        "accent_fill": "#E0F4F7", "violet_fill": "#EEE9FD",
        "success_fill": "#E3F5EB", "warning_fill": "#FFF3D6", "danger_fill": "#FCE8E8",
        "success_hover": "#CDEEDB", "warning_hover": "#FFE7AD", "danger_hover": "#F8D6D6",
        "selection": "#CBE9EE", "scrollbar": "#C3CDD7", "knob": "#FFFFFF",
        "ring": "#CFD8E1",
    },
}

UI_FONT_PREFS = ("Inter", "Segoe UI Variable Text", "Segoe UI", "Noto Sans",
                 "DejaVu Sans", "Arial")
MONO_FONT_PREFS = ("JetBrains Mono", "Cascadia Mono", "Cascadia Code", "Consolas",
                   "DejaVu Sans Mono", "Courier New")


class _Theme:
    """Active palette and font families; custom-painted widgets read it."""

    def __init__(self):
        self.name = "dark"
        self.t = dict(THEME_TOKENS["dark"])
        self.ui_font = "Segoe UI"
        self.mono_font = "Consolas"
        self.icon_dir = None
        self.fonts_resolved = False

    def color(self, key, alpha=None):
        color = QtGui.QColor(self.t.get(key, key))
        if alpha is not None:
            color.setAlpha(int(alpha))
        return color

    def mono(self, pixel_size=11, bold=False):
        font = QtGui.QFont(self.mono_font)
        font.setPixelSize(int(pixel_size))
        font.setBold(bool(bold))
        return font


THEME = _Theme()


def _resolve_fonts():
    """Pick the first installed UI / mono family (Inter + JetBrains Mono when present)."""
    try:
        families = set(QtGui.QFontDatabase.families())
    except Exception:
        families = set()
    for name in UI_FONT_PREFS:
        if name in families:
            THEME.ui_font = name
            break
    for name in MONO_FONT_PREFS:
        if name in families:
            THEME.mono_font = name
            break
    THEME.fonts_resolved = True


# --------------------------------------------------------------------- icons
def _icon_pixmap(name, color, size=16):
    """Small vector icons painted in the theme colour (no image files needed)."""
    dpr = 2.0
    pm = QtGui.QPixmap(int(size * dpr), int(size * dpr))
    pm.setDevicePixelRatio(dpr)
    pm.fill(QtCore.Qt.GlobalColor.transparent)
    p = QtGui.QPainter(pm)
    p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
    p.scale(size / 16.0, size / 16.0)
    col = QtGui.QColor(color)
    pen = QtGui.QPen(col, 1.6)
    pen.setCapStyle(QtCore.Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(QtCore.Qt.PenJoinStyle.RoundJoin)
    p.setPen(pen)
    p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
    P = QtCore.QPointF

    def poly(points, fill=False):
        polygon = QtGui.QPolygonF([P(x, y) for x, y in points])
        if fill:
            p.setBrush(col)
            p.drawPolygon(polygon)
            p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
        else:
            p.drawPolyline(polygon)

    if name == "play":
        poly([(5, 3), (13, 8), (5, 13)], fill=True)
    elif name == "stop":
        p.setBrush(col)
        p.drawRoundedRect(QtCore.QRectF(4, 4, 8, 8), 1.5, 1.5)
    elif name == "plus":
        p.drawLine(P(8, 3), P(8, 13))
        p.drawLine(P(3, 8), P(13, 8))
    elif name == "trash":
        p.drawLine(P(3, 4.5), P(13, 4.5))
        poly([(6.5, 4.5), (6.5, 2.8), (9.5, 2.8), (9.5, 4.5)])
        poly([(4.6, 4.5), (5.4, 13.2), (10.6, 13.2), (11.4, 4.5)])
    elif name == "refresh":
        p.drawArc(QtCore.QRectF(3, 3, 10, 10), 60 * 16, 290 * 16)
        poly([(10.2, 2.2), (12.6, 4.2), (10.0, 5.6)])
    elif name == "chevron_down":
        poly([(4, 6), (8, 10), (12, 6)])
    elif name == "sun":
        p.drawEllipse(P(8, 8), 3, 3)
        for k in range(8):
            a = math.radians(k * 45)
            p.drawLine(P(8 + 5 * math.cos(a), 8 + 5 * math.sin(a)),
                       P(8 + 6.6 * math.cos(a), 8 + 6.6 * math.sin(a)))
    elif name == "moon":
        outer = QtGui.QPainterPath()
        outer.addEllipse(P(8, 8), 5.6, 5.6)
        cut = QtGui.QPainterPath()
        cut.addEllipse(P(11.2, 5.4), 5.0, 5.0)
        p.setPen(QtCore.Qt.PenStyle.NoPen)
        p.setBrush(col)
        p.drawPath(outer.subtracted(cut))
    elif name == "hide":
        p.drawLine(P(3, 2.6), P(13, 2.6))
        p.drawLine(P(8, 13.4), P(8, 5.5))
        poly([(4.8, 8.6), (8, 5.4), (11.2, 8.6)])
    elif name == "shield":
        poly([(8, 2), (13, 4), (13, 8), (8, 14), (3, 8), (3, 4), (8, 2)])
        poly([(5.8, 8), (7.4, 9.6), (10.4, 6.4)])
    elif name == "warning":
        poly([(8, 2.2), (14.2, 13.4), (1.8, 13.4), (8, 2.2)])
        p.drawLine(P(8, 6.4), P(8, 9.4))
        p.drawPoint(P(8, 11.6))
    elif name == "search":
        p.drawEllipse(P(7, 7), 4, 4)
        p.drawLine(P(10, 10), P(13.5, 13.5))
    elif name == "bolt":
        poly([(9.4, 1.8), (3.8, 9.2), (7.8, 9.2), (6.6, 14.2), (12.2, 6.8), (8.2, 6.8), (9.4, 1.8)],
             fill=True)
    elif name == "inputs":
        p.drawLine(P(2.5, 5.5), P(12.5, 5.5))
        poly([(10, 3), (12.8, 5.5), (10, 8)])
        p.drawLine(P(13.5, 10.5), P(3.5, 10.5))
        poly([(6, 8), (3.2, 10.5), (6, 13)])
    elif name == "laptop":
        p.drawRoundedRect(QtCore.QRectF(3.2, 3.5, 9.6, 6.8), 1.2, 1.2)
        p.drawLine(P(1.8, 12.6), P(14.2, 12.6))
    elif name == "routes":
        p.drawEllipse(P(3.8, 4), 1.6, 1.6)
        p.drawEllipse(P(3.8, 12), 1.6, 1.6)
        p.drawEllipse(P(12.2, 8), 1.6, 1.6)
        p.drawLine(P(5.3, 4.6), P(10.7, 7.4))
        p.drawLine(P(5.3, 11.4), P(10.7, 8.6))
    elif name == "radar":
        p.drawEllipse(P(8, 8), 6, 6)
        p.drawEllipse(P(8, 8), 2.8, 2.8)
        p.drawLine(P(8, 8), P(12.4, 3.8))
    elif name == "console":
        p.drawRoundedRect(QtCore.QRectF(2, 3, 12, 10), 1.5, 1.5)
        poly([(4.6, 6.2), (6.8, 8), (4.6, 9.8)])
        p.drawLine(P(8.2, 10), P(11.2, 10))
    elif name == "fleet":
        for cx, cy in ((4, 4), (12, 4), (4, 12), (12, 12)):
            p.drawEllipse(P(cx, cy), 2, 2)
        p.drawLine(P(5.5, 5.5), P(10.5, 10.5))
        p.drawLine(P(10.5, 5.5), P(5.5, 10.5))
    elif name == "folder":
        poly([(2, 4), (6, 4), (7.5, 5.6), (14, 5.6), (14, 12.6), (2, 12.6), (2, 4)])
    elif name == "check":
        pen.setWidthF(2.0)
        p.setPen(pen)
        poly([(3.5, 8.4), (6.6, 11.4), (12.6, 4.6)])
    elif name == "arrow_up":
        poly([(4, 10), (8, 6), (12, 10)], fill=True)
    elif name == "arrow_down":
        poly([(4, 6), (8, 10), (12, 6)], fill=True)
    elif name == "flight":
        poly([(8, 2), (14, 13), (8, 10.4), (2, 13), (8, 2)])
    elif name == "land":
        p.drawLine(P(8, 2.5), P(8, 10))
        poly([(4.8, 7), (8, 10.2), (11.2, 7)])
        p.drawLine(P(3, 13.4), P(13, 13.4))
    p.end()
    return pm


def _icon(name, color, size=16, disabled_color=None):
    icon = QtGui.QIcon(_icon_pixmap(name, color, size))
    icon.addPixmap(_icon_pixmap(name, disabled_color or THEME.t["faint"], size),
                   QtGui.QIcon.Mode.Disabled)
    return icon


def _apply_icon(widget, name, key="muted", size=16):
    """Give a button / label a theme-coloured icon that follows theme changes."""
    widget.setProperty("sgpIcon", name)
    widget.setProperty("sgpIconKey", key)
    widget.setProperty("sgpIconSize", int(size))
    _render_icon(widget)
    return widget


def _render_icon(widget):
    name = widget.property("sgpIcon")
    if not name:
        return
    key = widget.property("sgpIconKey") or "muted"
    size = int(widget.property("sgpIconSize") or 16)
    color = THEME.t.get(key, key)
    if isinstance(widget, QtWidgets.QAbstractButton):
        widget.setIcon(_icon(name, color, size))
        widget.setIconSize(QtCore.QSize(size, size))
    elif isinstance(widget, QtWidgets.QLabel):
        widget.setPixmap(_icon_pixmap(name, color, size))


def _refresh_icons(root):
    for widget in [root] + root.findChildren(QtWidgets.QWidget):
        if widget.property("sgpIcon"):
            _render_icon(widget)


def _write_style_icons():
    """Write the few icons QSS needs as files (combo arrow, spin arrows, check mark)."""
    import atexit
    import shutil
    import tempfile
    if THEME.icon_dir is None:
        THEME.icon_dir = tempfile.mkdtemp(prefix="sgp-gateway-ui-")
        atexit.register(shutil.rmtree, THEME.icon_dir, True)
    paths = {}
    for name, key in (("chevron_down", "muted"), ("arrow_up", "muted"),
                      ("arrow_down", "muted"), ("check", "on_accent")):
        path = os.path.join(THEME.icon_dir, f"{THEME.name}-{name}.png")
        if not os.path.isfile(path):
            _icon_pixmap(name, THEME.t[key], 16).save(path, "PNG")
        paths[name] = path.replace("\\", "/")
    return paths


_LOGO_CACHE = {}


def _logo_pixmap(data, height, dpr=2.0):
    """Decode an embedded logo PNG once and scale it to *height* logical pixels."""
    key = (id(data), int(height), float(dpr))
    pm = _LOGO_CACHE.get(key)
    if pm is None:
        source = QtGui.QPixmap()
        source.loadFromData(base64.b64decode("".join(data)), "PNG")
        pm = source.scaledToHeight(int(round(height * dpr)),
                                   QtCore.Qt.TransformationMode.SmoothTransformation)
        pm.setDevicePixelRatio(dpr)
        _LOGO_CACHE[key] = pm
    return pm


def _app_icon():
    """Window / taskbar icon: the Shift Geophysics drone mark on a white tile."""
    icon = QtGui.QIcon()
    source = QtGui.QPixmap()
    source.loadFromData(base64.b64decode("".join(_LOGO_ICON_PNG)), "PNG")
    for size in (16, 24, 32, 48, 64, 128, 256):
        pm = QtGui.QPixmap(size, size)
        pm.fill(QtCore.Qt.GlobalColor.transparent)
        p = QtGui.QPainter(pm)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        p.setRenderHint(QtGui.QPainter.RenderHint.SmoothPixmapTransform)
        rect = QtCore.QRectF(0.5, 0.5, size - 1.0, size - 1.0)
        p.setPen(QtGui.QPen(QtGui.QColor("#0E2A47"), max(1.0, size / 32.0)))
        p.setBrush(QtGui.QColor("#FFFFFF"))
        p.drawRoundedRect(rect, size * 0.18, size * 0.18)
        inset = max(1.0, size * 0.06)
        p.drawPixmap(rect.adjusted(inset, inset, -inset, -inset), source, QtCore.QRectF(source.rect()))
        p.end()
        icon.addPixmap(pm)
    return icon


# ----------------------------------------------------------------------- QSS
_QSS_TEMPLATE = """
QWidget { color: %(text)s; font-family: "%(ui)s"; font-size: 13px; }
QMainWindow, QWidget#appRoot, QDialog, QMessageBox { background: %(bg)s; }
QWidget#appBody, QWidget#sidebarInner, QWidget#fleetInner, QWidget#page { background: transparent; }
QScrollArea { background: transparent; border: none; }
QScrollArea > QWidget > QWidget { background: transparent; }
QToolTip { color: %(text)s; background: %(elevated)s; border: 1px solid %(border_strong)s;
           padding: 5px 7px; font-size: 12px; }
QMenu { background: %(surface)s; border: 1px solid %(border_strong)s; padding: 4px; }
QMenu::item { padding: 5px 18px; border-radius: 3px; }
QMenu::item:selected { background: %(selection)s; }
QMenu::item:disabled { color: %(faint)s; }
QMenu::separator { height: 1px; background: %(border)s; margin: 4px 6px; }

QFrame#appBar { background: %(surface)s; border-bottom: 1px solid %(border)s; }
QLabel#logoTile { background: #FFFFFF; border: 1px solid %(border)s; border-radius: 6px;
                  padding: 2px 6px; }
QLabel#appTitle { font-size: 15px; font-weight: 700; }
QLabel#appSubtitle { font-family: "%(mono)s"; font-size: 11px; color: %(muted)s; }
QLabel#buildBadge { font-family: "%(mono)s"; font-size: 11px; font-weight: 700; color: %(muted)s;
                    border: 1px solid %(border)s; border-radius: 4px; padding: 3px 8px; }
QPushButton#appBarBtn { background: transparent; border: 1px solid %(border)s; border-radius: 4px;
                        padding: 4px 10px; color: %(muted)s; font-family: "%(mono)s";
                        font-size: 11px; font-weight: 700; min-height: 20px; }
QPushButton#appBarBtn:hover, QPushButton#appBarBtn:focus { color: %(text)s; border-color: %(accent)s; }

QFrame#card { background: %(surface)s; border: 1px solid %(border)s; border-radius: 6px; }
QLabel#cardTitle { font-family: "%(mono)s"; font-size: 11px; font-weight: 700; color: %(muted)s; }
QLabel#fieldLabel { font-family: "%(mono)s"; font-size: 10px; font-weight: 700; color: %(muted)s; }
QLabel#fieldHint { font-family: "%(mono)s"; font-size: 10px; font-weight: 700; color: %(faint)s; }
QLabel#fieldHint[tone="accent"] { color: %(accent)s; }
QLabel#fieldHint[tone="danger"] { color: %(danger)s; }
QLabel#hint { font-size: 12px; color: %(muted)s; }
QLabel#emptyState { font-size: 13px; color: %(muted)s; padding: 18px; }
QFrame#infoBox, QFrame#hintBox, QFrame#switchRow, QFrame#inputRow {
    background: %(field)s; border: 1px solid %(border)s; border-radius: 4px; }
QLabel#infoValue { font-family: "%(mono)s"; font-size: 12px; font-weight: 700; color: %(accent)s; }
QLabel#hintText { font-family: "%(mono)s"; font-size: 11px; }
QLabel#switchLabel { font-size: 12px; }

QLabel#chip { font-family: "%(mono)s"; font-size: 10px; font-weight: 700; padding: 2px 6px;
              border: 1px solid %(border_strong)s; border-radius: 3px; color: %(muted)s;
              background: transparent; }
QLabel#chip[tone="accent"] { color: %(accent)s; border-color: %(accent)s; background: %(accent_fill)s; }
QLabel#chip[tone="violet"] { color: %(violet)s; border-color: %(violet)s; background: %(violet_fill)s; }
QLabel#chip[tone="success"] { color: %(success)s; border-color: %(success)s; background: %(success_fill)s; }
QLabel#chip[tone="warning"] { color: %(warning)s; border-color: %(warning)s; background: %(warning_fill)s; }
QLabel#chip[tone="danger"] { color: %(danger)s; border-color: %(danger)s; background: %(danger_fill)s; }
QLabel#chip[tone="armed"] { color: %(on_success)s; border-color: %(success)s; background: %(success)s; }

QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
    background: %(field)s; border: 1px solid %(border)s; border-radius: 4px;
    padding: 3px 8px; min-height: 22px; font-family: "%(mono)s"; font-size: 12px;
    selection-background-color: %(selection)s; selection-color: %(text)s; }
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: %(accent)s; }
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {
    color: %(faint)s; background: transparent; }
QComboBox QLineEdit, QAbstractSpinBox QLineEdit {
    border: none; padding: 0px; margin: 0px; min-height: 0px; background: transparent; }
QComboBox::drop-down { border: none; width: 22px; }
QComboBox::down-arrow { image: url(%(icon_chevron_down)s); width: 12px; height: 12px; }
QComboBox QAbstractItemView { background: %(surface)s; border: 1px solid %(border_strong)s;
                              selection-background-color: %(selection)s; selection-color: %(text)s;
                              outline: 0; padding: 2px; }
QSpinBox::up-button, QDoubleSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::down-button {
    border: none; background: transparent; width: 16px; }
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow { image: url(%(icon_arrow_up)s); width: 9px; height: 9px; }
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow { image: url(%(icon_arrow_down)s); width: 9px; height: 9px; }
QCheckBox { spacing: 8px; font-size: 12px; }
QCheckBox:disabled { color: %(faint)s; }
QCheckBox::indicator { width: 14px; height: 14px; border: 1px solid %(border_strong)s;
                       border-radius: 3px; background: %(field)s; }
QCheckBox::indicator:checked { background: %(accent)s; border-color: %(accent)s;
                               image: url(%(icon_check)s); }
QCheckBox::indicator:focus { border-color: %(accent)s; }

QPushButton { background: %(tile)s; border: 1px solid %(border_strong)s; border-radius: 4px;
              padding: 5px 12px; min-height: 22px; font-family: "%(mono)s"; font-size: 11px;
              font-weight: 700; color: %(text)s; }
QPushButton:hover, QPushButton:focus { border-color: %(accent)s; }
QPushButton:pressed { background: %(elevated)s; }
QPushButton:disabled { color: %(faint)s; border-color: %(border)s; background: transparent; }
QPushButton#startBtn { color: %(success)s; border-color: %(success)s; background: %(success_fill)s;
                       min-height: 30px; font-size: 12px; }
QPushButton#startBtn:hover { background: %(success_hover)s; }
QPushButton#stopBtn, QPushButton#dangerBtn { color: %(danger)s; border-color: %(danger)s;
                                             background: %(danger_fill)s; }
QPushButton#stopBtn { min-height: 30px; font-size: 12px; }
QPushButton#stopBtn:hover, QPushButton#dangerBtn:hover { background: %(danger_hover)s; }
QPushButton#startBtn:disabled, QPushButton#stopBtn:disabled, QPushButton#dangerBtn:disabled {
    color: %(faint)s; border-color: %(border)s; background: transparent; }
QPushButton#ghostBtn { background: transparent; border: 1px dashed %(border_strong)s; color: %(muted)s; }
QPushButton#ghostBtn:hover, QPushButton#ghostBtn:focus { color: %(accent)s; border-color: %(accent)s; }
QPushButton#ghostBtn:disabled { color: %(faint)s; border-color: %(border)s; }
QPushButton#applyBtn { padding: 2px 10px; min-height: 18px; }
QPushButton#accentBtn, QPushButton#applyBtn[dirty="true"] {
    color: %(accent)s; border-color: %(accent)s; background: %(accent_fill)s; }
QPushButton#accentBtn:disabled { color: %(faint)s; border-color: %(border)s; background: transparent; }
QPushButton#flightBtn { background: %(warning_fill)s; border: 1px solid %(warning)s; border-radius: 6px;
                        padding: 0px; min-height: 46px; }
QPushButton#flightBtn:hover { background: %(warning_hover)s; }
QPushButton#flightBtn:focus { border: 2px solid %(warning)s; }
QPushButton#flightBtn:disabled { background: transparent; border: 1px solid %(border)s; }
QLabel#flightTitle { font-family: "%(mono)s"; font-size: 12px; font-weight: 800; color: %(warning)s; }
QLabel#flightSub { font-family: "%(mono)s"; font-size: 10px; font-weight: 600; color: %(text)s; }
QLabel#flightTitle:disabled, QLabel#flightSub:disabled { color: %(faint)s; }
QPushButton#iconBtn { background: transparent; border: 1px solid transparent; border-radius: 4px;
                      padding: 4px; min-height: 0px; min-width: 0px; }
QPushButton#iconBtn:hover, QPushButton#iconBtn:focus { background: %(tile)s; border-color: %(border_strong)s; }
QPushButton#iconBtn:disabled { background: transparent; border-color: transparent; }
QFrame#segmentBox { background: %(field)s; border: 1px solid %(border)s; border-radius: 5px; }
QPushButton#segment { background: transparent; border: 1px solid transparent; border-radius: 3px;
                      color: %(muted)s; padding: 4px 8px; min-height: 18px; font-size: 10px; }
QPushButton#segment:hover { color: %(text)s; }
QPushButton#segment:focus { border-color: %(border_strong)s; }
QPushButton#segment:checked { color: %(accent)s; background: %(accent_fill)s; border-color: %(accent)s; }
QPushButton#segment:disabled { color: %(faint)s; }
QPushButton#filterChip { background: transparent; border: 1px solid %(border)s; border-radius: 3px;
                         color: %(muted)s; padding: 2px 7px; min-height: 16px; font-size: 10px; }
QPushButton#filterChip:checked { color: %(accent)s; border-color: %(accent)s; background: %(accent_fill)s; }

QLabel#inputText { font-family: "%(mono)s"; font-size: 12px; font-weight: 600; }
QLabel#inputSub { font-family: "%(mono)s"; font-size: 10px; color: %(muted)s; }
QLabel#inputState, QLabel#dot { font-family: "%(mono)s"; font-size: 10px; font-weight: 700; color: %(faint)s; }
QLabel#inputState[tone="success"], QLabel#dot[tone="success"] { color: %(success)s; }
QLabel#inputState[tone="warning"], QLabel#dot[tone="warning"] { color: %(warning)s; }
QLabel#inputState[tone="danger"], QLabel#dot[tone="danger"] { color: %(danger)s; }

QFrame#testingHeader { background: %(surface)s; border: 1px solid %(border)s; border-radius: 6px; }
QFrame#testingHeader[active="true"] { background: %(warning_fill)s; border-color: %(warning)s; }
QLabel#testingTitle { font-weight: 700; font-size: 13px; }
QLabel#testingSub { font-family: "%(mono)s"; font-size: 10px; color: %(muted)s; }
QFrame#testingBody { background: %(surface)s; border: 1px solid %(warning)s; border-radius: 6px; }

QFrame#uavCard { background: %(surface_alt)s; border: 1px solid %(border)s; border-radius: 6px; }
QFrame#uavCard[stale="true"] { border: 1px dashed %(warning)s; }
QFrame#uavCard[selected="true"] { border: 1px solid %(accent)s; }
QLabel#uavTitle { font-size: 18px; font-weight: 800; }
QLabel#uavSub { font-family: "%(mono)s"; font-size: 11px; color: %(muted)s; }
QLabel#uavSub[tone="success"] { color: %(success)s; }
QLabel#uavSub[tone="warning"] { color: %(warning)s; }
QLabel#uavSub[tone="danger"] { color: %(danger)s; }
QFrame#tile { background: %(tile)s; border: 1px solid %(border)s; border-radius: 4px; }
QLabel#tileTitle { font-family: "%(mono)s"; font-size: 9px; font-weight: 700; color: %(muted)s; }
QLabel#tileValue { font-family: "%(mono)s"; font-size: 16px; font-weight: 700; }
QLabel#tileValue[tone="accent"] { color: %(accent)s; }
QLabel#tileValue[tone="violet"] { color: %(violet)s; }
QLabel#tileValue[tone="success"] { color: %(success)s; }
QLabel#tileValue[tone="warning"] { color: %(warning)s; }
QLabel#tileValue[tone="danger"] { color: %(danger)s; }
QLabel#tileSub { font-family: "%(mono)s"; font-size: 10px; color: %(muted)s; }
QFrame#feedBanner { background: %(success_fill)s; border: 1px solid %(success)s; border-radius: 4px; }
QFrame#feedBanner[tone="warning"] { background: %(warning_fill)s; border-color: %(warning)s; }
QFrame#feedBanner[tone="danger"] { background: %(danger_fill)s; border-color: %(danger)s; }
QLabel#feedText { font-family: "%(mono)s"; font-size: 11px; font-weight: 700; color: %(success)s; }
QLabel#feedText[tone="warning"] { color: %(warning)s; }
QLabel#feedText[tone="danger"] { color: %(danger)s; }
QProgressBar#meter { background: %(field)s; border: none; border-radius: 2px; }
QProgressBar#meter::chunk { background: %(success)s; border-radius: 2px; }
QProgressBar#meter[tone="warning"]::chunk { background: %(warning)s; }
QProgressBar#meter[tone="danger"]::chunk { background: %(danger)s; }

QTableWidget { background: %(surface)s; alternate-background-color: %(surface_alt)s;
               border: 1px solid %(border)s; border-radius: 4px; gridline-color: %(border)s;
               font-family: "%(mono)s"; font-size: 12px;
               selection-background-color: %(selection)s; selection-color: %(text)s; }
QTableWidget::item { padding: 0px 6px; border: none; }
QTableWidget QLineEdit { border: 1px solid %(accent)s; border-radius: 2px; padding: 0px 4px;
                         min-height: 0px; }
QHeaderView::section { background: %(surface)s; color: %(muted)s; border: none;
                       border-bottom: 1px solid %(border)s; padding: 6px 8px;
                       font-family: "%(mono)s"; font-size: 10px; font-weight: 700; }
QTableCornerButton::section { background: %(surface)s; border: none; }
QPlainTextEdit#console { background: %(field)s; border: 1px solid %(border)s; border-radius: 4px;
                         font-family: "%(mono)s"; font-size: 12px;
                         selection-background-color: %(selection)s; selection-color: %(text)s; }
QLineEdit#consoleFilter { min-height: 16px; padding: 2px 6px; font-size: 11px; }
QFrame#statusBar { background: %(surface)s; border-top: 1px solid %(border)s; }
QLabel#statusText { font-family: "%(mono)s"; font-size: 11px; color: %(muted)s; }
QWidget#compactBar { background: %(surface)s; border: 1px solid %(border_strong)s;
                     border-top: none; border-bottom: 2px solid %(accent)s; }
QLabel#compactText { font-family: "%(mono)s"; font-size: 13px; }

QScrollBar:vertical { background: transparent; width: 10px; margin: 0px; }
QScrollBar::handle:vertical { background: %(scrollbar)s; border-radius: 4px; min-height: 28px; margin: 2px; }
QScrollBar:horizontal { background: transparent; height: 10px; margin: 0px; }
QScrollBar::handle:horizontal { background: %(scrollbar)s; border-radius: 4px; min-width: 28px; margin: 2px; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0px; height: 0px; }
QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }
QAbstractScrollArea::corner { background: transparent; }
QSplitter::handle { background: transparent; }
QSplitter::handle:hover { background: %(accent_fill)s; }
"""


def _build_qss():
    values = dict(THEME.t)
    values["ui"] = THEME.ui_font
    values["mono"] = THEME.mono_font
    for name, path in _write_style_icons().items():
        values["icon_" + name] = path
    return _QSS_TEMPLATE % values


def _repolish(widget):
    style = widget.style()
    style.unpolish(widget)
    style.polish(widget)


def _set_prop(widget, name, value):
    """Set a QSS-visible dynamic property; repolish only when it changes."""
    if widget.property(name) != value:
        widget.setProperty(name, value)
        _repolish(widget)


def _set_text(label, text):
    text = str(text)
    if label.text() != text:
        label.setText(text)


def _set_tip(widget, text):
    text = str(text)
    if widget.toolTip() != text:
        widget.setToolTip(text)


def _caps(text, object_name="cardTitle", spacing=1.0):
    """Uppercase, letter-spaced mono label (Stitch section-label style)."""
    label = QtWidgets.QLabel(str(text).upper())
    label.setObjectName(object_name)
    font = label.font()
    font.setLetterSpacing(QtGui.QFont.SpacingType.AbsoluteSpacing, spacing)
    label.setFont(font)
    return label


def _chip(text="", tone=None):
    label = QtWidgets.QLabel(str(text))
    label.setObjectName("chip")
    if tone:
        label.setProperty("tone", tone)
    label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
    return label


def _set_chip(label, text, tone):
    _set_text(label, text)
    _set_prop(label, "tone", tone or "")


def _button(text="", object_name=None, icon=None, icon_key="muted", tip="", slot=None,
            icon_size=14):
    """Push button that only takes keyboard focus by Tab (no stuck focus ring)."""
    button = QtWidgets.QPushButton(text)
    if object_name:
        button.setObjectName(object_name)
    button.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
    button.setFocusPolicy(QtCore.Qt.FocusPolicy.TabFocus)
    if icon:
        _apply_icon(button, icon, icon_key, icon_size)
    if tip:
        button.setToolTip(tip)
    if not text:
        button.setAccessibleName(tip.split("\n")[0] if tip else str(icon or "button"))
    if slot is not None:
        button.clicked.connect(slot)
    return button


def _grid(parent=None, h_spacing=8, v_spacing=4):
    grid = QtWidgets.QGridLayout(parent)
    grid.setContentsMargins(0, 0, 0, 0)
    grid.setHorizontalSpacing(h_spacing)
    grid.setVerticalSpacing(v_spacing)
    return grid


_GPS_FIX_NAMES = {0: "NO GPS", 1: "NO FIX", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK FLT", 6: "RTK FIX"}
_CARDINALS = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")


def _role_tone(role):
    role = str(role or "").lower()
    if role.startswith("leader"):
        return "accent"
    if role.startswith("follower"):
        return "violet"
    return ""


def _mode_tone(mode):
    mode = str(mode or "").upper()
    if mode == "FOLLOW":
        return "violet"
    if mode in {"AUTO", "GUIDED", "LOITER", "POSHOLD", "ALT_HOLD"}:
        return "accent"
    if mode in {"LAND", "RTL", "SMART_RTL", "BRAKE", "AUTO_RTL"}:
        return "warning"
    return ""


def _fmt_metres(value):
    value = float(value)
    if abs(value) >= 1000.0:
        return f"{value / 1000.0:.2f} km"
    if abs(value) >= 100.0:
        return f"{value:.0f} m"
    return f"{value:.1f} m" if abs(value) < 10.0 else f"{value:.0f} m"


# ------------------------------------------------------------------- widgets
class ToggleSwitch(QtWidgets.QAbstractButton):
    """Painted on/off switch (QSS cannot draw one)."""

    def __init__(self, parent=None, accessible_name=""):
        super().__init__(parent)
        self.setCheckable(True)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setFixedSize(36, 20)
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.TabFocus)
        if accessible_name:
            self.setAccessibleName(accessible_name)

    def sizeHint(self):
        return QtCore.QSize(36, 20)

    def paintEvent(self, _event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        on = self.isChecked()
        track = THEME.color("accent" if on else "border_strong")
        if not self.isEnabled():
            track.setAlpha(110)
        rect = QtCore.QRectF(0.5, 2.5, self.width() - 1.0, self.height() - 5.0)
        p.setPen(QtCore.Qt.PenStyle.NoPen)
        p.setBrush(track)
        p.drawRoundedRect(rect, rect.height() / 2, rect.height() / 2)
        knob = self.height() - 6.0
        x = self.width() - knob - 3.0 if on else 3.0
        p.setBrush(THEME.color("on_accent" if on else "knob"))
        p.drawEllipse(QtCore.QRectF(x, 3.0, knob, knob))
        if self.hasFocus():
            p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
            p.setPen(QtGui.QPen(THEME.color("text"), 1))
            p.drawRoundedRect(rect.adjusted(-0.5, -0.5, 0.5, 0.5), rect.height() / 2, rect.height() / 2)
        p.end()


class SwitchRow(QtWidgets.QFrame):
    """Label + switch; a click anywhere on the row flips the switch."""

    def __init__(self, text, switch, object_name="switchRow", parent=None):
        super().__init__(parent)
        self.setObjectName(object_name)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.switch = switch
        self.row = QtWidgets.QHBoxLayout(self)
        self.row.setContentsMargins(10, 6, 8, 6)
        self.row.setSpacing(8)
        if text:
            self.label = QtWidgets.QLabel(text)
            self.label.setObjectName("switchLabel")
            self.row.addWidget(self.label, 1)
        self.row.addWidget(switch, 0, QtCore.Qt.AlignmentFlag.AlignVCenter)

    def mouseReleaseEvent(self, event):
        if (event.button() == QtCore.Qt.MouseButton.LeftButton and self.switch.isEnabled()
                and self.rect().contains(event.position().toPoint())):
            self.switch.toggle()
        super().mouseReleaseEvent(event)


class ElidedLabel(QtWidgets.QLabel):
    """Single-line label that elides instead of widening its parent."""

    def __init__(self, text="", object_name=None, parent=None):
        super().__init__(parent)
        if object_name:
            self.setObjectName(object_name)
        self._full = None
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        self.setMinimumWidth(16)
        self.set_full_text(text)

    def full_text(self):
        return self._full or ""

    def set_full_text(self, text, tip=None):
        text = str(text)
        if text != self._full:
            self._full = text
            self._elide()
        _set_tip(self, text if tip is None else tip)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._elide()

    def _elide(self):
        width = max(16, self.width())
        elided = self.fontMetrics().elidedText(self._full or "", QtCore.Qt.TextElideMode.ElideRight, width)
        if elided != self.text():
            super().setText(elided)


class Card(QtWidgets.QFrame):
    """Bordered surface with an uppercase mono title row and a body layout."""

    def __init__(self, title, icon_name=None, parent=None, dense=False):
        super().__init__(parent)
        self.setObjectName("card")
        outer = QtWidgets.QVBoxLayout(self)
        if dense:
            outer.setContentsMargins(10, 8, 10, 10)
            outer.setSpacing(8)
        else:
            outer.setContentsMargins(12, 10, 12, 12)
            outer.setSpacing(10)
        head = QtWidgets.QHBoxLayout()
        head.setSpacing(8)
        self.icon_label = QtWidgets.QLabel()
        self.icon_label.setFixedSize(16, 16)
        if icon_name:
            _apply_icon(self.icon_label, icon_name, "accent", 16)
        else:
            self.icon_label.hide()
        head.addWidget(self.icon_label)
        self.title_label = _caps(title)
        head.addWidget(self.title_label)
        head.addStretch(1)
        self.header_right = QtWidgets.QHBoxLayout()
        self.header_right.setSpacing(6)
        head.addLayout(self.header_right)
        outer.addLayout(head)
        self.body = QtWidgets.QVBoxLayout()
        self.body.setSpacing(8)
        outer.addLayout(self.body, 1)


class MetricTile(QtWidgets.QFrame):
    """Small read-out: caption, mono value, sub-line and an optional meter."""

    def __init__(self, title, meter=False, parent=None):
        super().__init__(parent)
        self.setObjectName("tile")
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(8, 5, 8, 5)
        lay.setSpacing(1)
        self.caption = str(title)
        self.title = _caps(title, "tileTitle", 0.8)
        self.value = ElidedLabel("-", "tileValue")
        self.sub = ElidedLabel("", "tileSub")
        lay.addWidget(self.title)
        lay.addWidget(self.value)
        lay.addWidget(self.sub)
        self.meter = None
        if meter:
            self.meter = QtWidgets.QProgressBar()
            self.meter.setObjectName("meter")
            self.meter.setRange(0, 100)
            self.meter.setTextVisible(False)
            self.meter.setFixedHeight(4)
            lay.addSpacing(2)
            lay.addWidget(self.meter)
        lay.addStretch(1)

    def set(self, value, sub="", tone="", meter=None, meter_tone="", tip=""):
        # Child labels carry no tooltip, so hovering anywhere shows the tile's.
        self.value.set_full_text(value, "")
        self.sub.set_full_text(sub, "")
        _set_prop(self.value, "tone", tone or "")
        if self.meter is not None:
            target = 0 if meter is None else max(0, min(100, int(round(meter))))
            if self.meter.value() != target:
                self.meter.setValue(target)
            _set_prop(self.meter, "tone", meter_tone or "")
        _set_tip(self, tip or (f"{self.caption}: {value}" + (f"  ({sub})" if sub else "")))


class Segmented(QtWidgets.QFrame):
    """Exclusive segmented buttons (UDPPCI | Serial, Leader | Follower ...)."""

    changed = QtCore.Signal(str)

    def __init__(self, options, parent=None):
        super().__init__(parent)
        self.setObjectName("segmentBox")
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(2, 2, 2, 2)
        lay.setSpacing(2)
        self._options = [str(option) for option in options]
        self._buttons = []
        self._current = 0
        self._group = QtWidgets.QButtonGroup(self)
        self._group.setExclusive(True)
        for index, text in enumerate(self._options):
            button = _button(text.upper(), "segment")
            button.setCheckable(True)
            self._group.addButton(button, index)
            self._buttons.append(button)
            lay.addWidget(button, 1)
        self._buttons[0].setChecked(True)
        self._group.idToggled.connect(self._on_toggled)

    def _on_toggled(self, index, checked):
        if checked and index != self._current:
            self._current = index
            self.changed.emit(self._options[index])

    def currentText(self):
        return self._options[self._current]

    def setCurrentText(self, text):
        button = self.button(text)
        if button is None:
            return False
        button.setChecked(True)
        return True

    def button(self, text):
        wanted = str(text).strip().lower()
        for index, option in enumerate(self._options):
            if option.lower() == wanted:
                return self._buttons[index]
        return None


class FlightButton(QtWidgets.QPushButton):
    """Two-line workflow button: what it is, and exactly what it will do."""

    def __init__(self, title, detail, icon_name, tip="", parent=None):
        super().__init__(parent)
        self.setObjectName("flightBtn")
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.TabFocus)
        self.setAccessibleName(f"{title}: {detail}")
        if tip:
            self.setToolTip(tip)
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(12, 6, 12, 6)
        lay.setSpacing(10)
        self.icon_label = QtWidgets.QLabel()
        self.icon_label.setFixedSize(18, 18)
        _apply_icon(self.icon_label, icon_name, "warning", 18)
        lay.addWidget(self.icon_label)
        text = QtWidgets.QVBoxLayout()
        text.setSpacing(1)
        self.title_label = QtWidgets.QLabel(title)
        self.title_label.setObjectName("flightTitle")
        self.detail_label = QtWidgets.QLabel(detail)
        self.detail_label.setObjectName("flightSub")
        text.addWidget(self.title_label)
        text.addWidget(self.detail_label)
        lay.addLayout(text, 1)
        for label in (self.icon_label, self.title_label, self.detail_label):
            label.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)

    def sizeHint(self):
        hint = self.layout().sizeHint()
        return QtCore.QSize(max(hint.width(), 160), max(hint.height(), 48))

    def minimumSizeHint(self):
        return QtCore.QSize(self.layout().minimumSize().width(), 48)

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QtCore.QEvent.Type.EnabledChange:
            self.icon_label.setProperty("sgpIconKey", "warning" if self.isEnabled() else "faint")
            _render_icon(self.icon_label)


class InputRow(QtWidgets.QFrame):
    """One configured telemetry input: status dot, endpoint, state, remove."""

    def __init__(self, inp, kind, text, sub, tone, on_remove, parent=None):
        super().__init__(parent)
        self.setObjectName("inputRow")
        self.inp = inp
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(8, 5, 4, 5)
        lay.setSpacing(8)
        self.dot = QtWidgets.QLabel("\u25CF")
        self.dot.setObjectName("dot")
        lay.addWidget(self.dot)
        column = QtWidgets.QVBoxLayout()
        column.setSpacing(0)
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(6)
        top.addWidget(_chip(kind, tone))
        self.text = ElidedLabel(text, "inputText")
        top.addWidget(self.text, 1)
        column.addLayout(top)
        self.sub = ElidedLabel(sub, "inputSub")
        column.addWidget(self.sub)
        lay.addLayout(column, 1)
        self.state = QtWidgets.QLabel("IDLE")
        self.state.setObjectName("inputState")
        lay.addWidget(self.state)
        self.remove_btn = _button("", "iconBtn", "trash", "muted",
                                  "Remove this input (stop the gateway first)",
                                  lambda: on_remove(self.inp))
        lay.addWidget(self.remove_btn)

    def set_state(self, tone, text, tip):
        _set_prop(self.dot, "tone", tone or "")
        _set_prop(self.state, "tone", tone or "")
        _set_text(self.state, text)
        _set_tip(self, tip)


class InputList(QtWidgets.QWidget):
    """Configured inputs as rows with their live state (replaces a QListWidget)."""

    remove_requested = QtCore.Signal(object)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._rows = []
        self._lay = QtWidgets.QVBoxLayout(self)
        self._lay.setContentsMargins(0, 0, 0, 0)
        self._lay.setSpacing(6)
        self._empty = QtWidgets.QLabel("No telemetry input configured.")
        self._empty.setObjectName("hint")
        self._lay.addWidget(self._empty)

    def add_entry(self, inp, kind, text, sub, tone):
        row = InputRow(inp, kind, text, sub, tone, self.remove_requested.emit)
        self._rows.append(row)
        self._lay.addWidget(row)
        self._empty.setVisible(False)
        return row

    def remove_entry(self, inp):
        for row in list(self._rows):
            if row.inp == inp:
                self._rows.remove(row)
                row.setParent(None)
                row.deleteLater()
        self._empty.setVisible(not self._rows)

    def clear(self):
        for row in list(self._rows):
            self.remove_entry(row.inp)

    def rows(self):
        return list(self._rows)

    def count(self):
        return len(self._rows)

    def set_editable(self, editable):
        for row in self._rows:
            row.remove_btn.setEnabled(bool(editable))


class UavCard(QtWidgets.QFrame):
    """Live read-out for one UAV; click to make it the action target."""

    clicked = QtCore.Signal(int)
    STALE_AFTER_S = 5.0

    def __init__(self, sysid, parent=None):
        super().__init__(parent)
        self.sysid = int(sysid)
        self.setObjectName("uavCard")
        self.setProperty("selected", "false")
        self.setProperty("stale", "false")
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Preferred, QtWidgets.QSizePolicy.Policy.Maximum)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(7)

        head = QtWidgets.QHBoxLayout()
        head.setSpacing(6)
        self.title = QtWidgets.QLabel(f"UAV {self.sysid}")
        self.title.setObjectName("uavTitle")
        head.addWidget(self.title)
        head.addSpacing(4)
        self.role_chip = _chip()
        self.mode_chip = _chip()
        self.arm_chip = _chip()
        for chip in (self.role_chip, self.mode_chip, self.arm_chip):
            head.addWidget(chip)
        # Airframe and input link, elided into the free header space.
        self.via = ElidedLabel("", "uavSub")
        self.via.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        head.addWidget(self.via, 1)
        self.link_chip = _chip()
        head.addWidget(self.link_chip)
        lay.addLayout(head)

        self.feed = QtWidgets.QFrame()
        self.feed.setObjectName("feedBanner")
        feed_lay = QtWidgets.QHBoxLayout(self.feed)
        feed_lay.setContentsMargins(8, 4, 8, 4)
        feed_lay.setSpacing(8)
        self.feed_text = ElidedLabel("", "feedText")
        self.feed_right = QtWidgets.QLabel("")
        self.feed_right.setObjectName("feedText")
        feed_lay.addWidget(self.feed_text, 1)
        feed_lay.addWidget(self.feed_right)
        self.feed.setVisible(False)
        lay.addWidget(self.feed)

        grid = QtWidgets.QGridLayout()
        grid.setSpacing(6)
        self.t_alt = MetricTile("Altitude")
        self.t_gps = MetricTile("GPS")
        self.t_speed = MetricTile("Ground speed")
        self.t_heading = MetricTile("Heading")
        self.t_batt = MetricTile("Battery", meter=True)
        self.t_link = MetricTile("Link RX", meter=True)
        self.t_mission = MetricTile("Mission")
        self.t_ekf = MetricTile("EKF / state")
        tiles = (self.t_alt, self.t_gps, self.t_speed, self.t_heading,
                 self.t_batt, self.t_link, self.t_mission, self.t_ekf)
        for index, tile in enumerate(tiles):
            grid.addWidget(tile, index // 4, index % 4)
        for column in range(4):
            grid.setColumnStretch(column, 1)
        lay.addLayout(grid)

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.MouseButton.LeftButton:
            self.clicked.emit(self.sysid)
        super().mousePressEvent(event)

    def set_selected(self, selected):
        _set_prop(self, "selected", "true" if selected else "false")

    def update_vehicle(self, v, role_state, feed, now, leader=None):
        role = str(v.role or "Unknown")
        role_l = role.lower()
        role_tone = _role_tone(role)
        _set_chip(self.role_chip, "NO ROLE" if role_l in {"", "unknown"} else role.upper(), role_tone)
        mode = str(v.mode or "-").upper()
        _set_chip(self.mode_chip, mode, _mode_tone(mode))
        if v.armed:
            _set_chip(self.arm_chip, "ARMED", "armed")
        else:
            _set_chip(self.arm_chip, "DISARMED", "")

        age = _vehicle_age_s(v, now) if v.last_seen else None
        stale = age is None or age > self.STALE_AFTER_S
        if age is None:
            _set_chip(self.link_chip, "NO DATA", "danger")
        elif age > 30.0:
            _set_chip(self.link_chip, f"LOST {age:.0f}s", "danger")
        elif stale:
            _set_chip(self.link_chip, f"STALE {age:.0f}s", "warning")
        else:
            _set_chip(self.link_chip, "\u25CF LIVE", "success")
        _set_prop(self, "stale", "true" if stale else "false")

        kind = str(v.vehicle_type or "Unknown")
        if kind.startswith("MAV_TYPE_"):
            kind = kind[len("MAV_TYPE_"):]
        peer = ""
        if v.source_addr:
            try:
                peer = f"\npeer {v.source_addr[0]}:{v.source_addr[1]}"
            except (TypeError, IndexError):
                peer = ""
        kind = kind.replace("_", " ")
        via_text = f"{kind} \u00B7 {v.source or '-'}"
        via_tip = f"{kind}\ninput {v.source or '-'}{peer}"

        is_follower = role_l.startswith("follower") or mode == "FOLLOW"
        if is_follower and (feed is not None or v.leader_sysid):
            if feed is not None:
                leader_id, feed_age, rate = feed
                if feed_age <= 3.0:
                    rate_text = f"{rate:.0f} Hz" if rate else "ok"
                    text, tone = f"LEADER FEED  UAV {leader_id}  \u00B7  {rate_text}", ""
                else:
                    text, tone = f"NO LEADER {leader_id} POSITION FOR {feed_age:.0f}s", "danger"
            else:
                text, tone = f"LEADER UAV {v.leader_sysid}  \u00B7  feed starts with FOLLOW", "warning"
            distance = ""
            if (leader is not None and leader.lat is not None and v.lat is not None
                    and not (leader.lat == 0.0 and leader.lon == 0.0)):
                metres = Gateway._ground_distance_m(v.lat, v.lon, leader.lat, leader.lon)
                distance = f"{_fmt_metres(metres)} to leader"
            self.feed_text.set_full_text(text)
            _set_text(self.feed_right, distance)
            _set_prop(self.feed, "tone", tone)
            _set_prop(self.feed_text, "tone", tone)
            _set_prop(self.feed_right, "tone", tone)
            self.feed.setVisible(True)
        elif self.feed.isVisible():
            self.feed.setVisible(False)

        if v.alt is None:
            self.t_alt.set("-", "rel. home")
        else:
            self.t_alt.set(f"{v.alt:.1f} m", "rel. home", role_tone)

        fix = v.gps_fix_type
        if fix is None:
            self.t_gps.set("-", "no GPS report")
        else:
            sats = v.satellites_visible
            if fix >= 3 and (sats is None or sats >= 6):
                gps_tone = "success"
            elif fix >= 2:
                gps_tone = "warning"
            else:
                gps_tone = "danger"
            name = _GPS_FIX_NAMES.get(fix, f"FIX {fix}")
            hdop = "HDOP -" if v.gps_hdop is None else f"HDOP {v.gps_hdop:.2f}"
            self.t_gps.set(name if sats is None else f"{name} \u00B7 {sats}", hdop, gps_tone,
                           tip=f"GPS fix {name}, {'-' if sats is None else sats} satellites, {hdop}")

        speed = v.groundspeed
        self.t_speed.set("-" if speed is None else f"{speed:.1f}", "m/s")
        if v.heading is None:
            self.t_heading.set("-", "")
        else:
            heading = float(v.heading) % 360.0
            self.t_heading.set(f"{heading:03.0f}\u00B0", _CARDINALS[int((heading + 22.5) // 45) % 8])

        pct = v.battery_remaining
        volts, amps = v.battery_voltage, v.battery_current
        details = []
        if volts is not None:
            details.append(f"{volts:.1f} V")
        if amps is not None:
            details.append(f"{amps:.1f} A")
        if pct is not None and pct >= 0:
            batt_tone = "success" if pct >= 50 else ("warning" if pct >= 20 else "danger")
            self.t_batt.set(f"{pct}%", "  ".join(details), batt_tone if pct < 50 else "",
                            meter=pct, meter_tone=batt_tone)
        elif volts is not None:
            self.t_batt.set(f"{volts:.1f} V", f"{amps:.1f} A" if amps is not None else "",
                            meter=None)
        else:
            self.t_batt.set("-", "no SYS_STATUS", meter=None)

        loss = Gateway._loss_percent(v.received, v.sequence_lost)
        link_tone = "success" if loss < 1.0 else ("warning" if loss < 5.0 else "danger")
        self.t_link.set(
            f"{v.received:,}", f"loss {loss:.2f}%",
            "danger" if loss >= 5.0 else "", meter=max(0.0, 100.0 - loss * 10.0),
            meter_tone=link_tone,
            tip=(f"Frames accepted {v.received:,} - sequence gaps {v.sequence_lost:,} - "
                 f"out of order {v.sequence_out_of_order:,} - sent to Mission Planner {v.forwarded:,}"),
        )

        count, current = v.mission_count, v.mission_current
        if count is None:
            self.t_mission.set("-", "not read yet")
        elif count <= 1:
            self.t_mission.set("NONE", "home only")
        else:
            waypoints = count - 1
            value = f"{current}/{waypoints}" if current is not None else f"{waypoints} WP"
            self.t_mission.set(value, "waypoints", "accent" if mode == "AUTO" else "")

        state = str(v.takeoff_state or "unknown").upper()
        if v.ekf_ok is None:
            self.t_ekf.set("-", state)
        else:
            self.t_ekf.set("OK" if v.ekf_ok else "BAD", state, "success" if v.ekf_ok else "danger")

        # Role / automation progress and arming refusals take the header's free
        # space (the airframe + link text moves to the tooltip), so a card
        # never changes height when a status appears.
        notes, note_tone = [], ""
        if role_state:
            notes.append(str(role_state))
            low = str(role_state).lower()
            if low.startswith("failed"):
                note_tone = "danger"
            elif "verified" in low or "confirmed" in low or "ready" in low:
                note_tone = "success"
            else:
                note_tone = "warning"
        if v.prearm_reason and not v.armed:
            notes.append(v.prearm_reason)
            note_tone = "danger"
        if notes:
            note = "  \u00B7  ".join(notes)
            self.via.set_full_text(note, f"{note}\n\n{via_tip}")
            _set_prop(self.via, "tone", note_tone)
        else:
            self.via.set_full_text(via_text, via_tip)
            _set_prop(self.via, "tone", "")


class FleetPanel(Card):
    """All detected UAVs as cards; columns follow the available width."""

    selected = QtCore.Signal(int)
    MIN_CARD_WIDTH = 430

    def __init__(self, parent=None):
        super().__init__("UAV fleet", "fleet", parent, dense=True)
        hint = QtWidgets.QLabel("Click a card to target it")
        hint.setObjectName("hint")
        self.header_right.addWidget(hint)
        self.count_chip = _chip("0 UAVs")
        self.header_right.addWidget(self.count_chip)
        self.empty = QtWidgets.QLabel(
            "Waiting for UAV heartbeats.  Add a telemetry input and START the gateway.")
        self.empty.setObjectName("emptyState")
        self.empty.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.empty.setWordWrap(True)
        self.body.addWidget(self.empty, 1)
        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setObjectName("fleetScroll")
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.inner = QtWidgets.QWidget()
        self.inner.setObjectName("fleetInner")
        self.grid = QtWidgets.QGridLayout(self.inner)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setSpacing(10)
        self.scroll.setWidget(self.inner)
        self.scroll.setVisible(False)
        self.body.addWidget(self.scroll, 1)
        self.cards = {}
        self._order = []
        self._columns = 0
        self._selected = None

    def sync(self, sysids):
        ids = sorted({int(sid) for sid in sysids})
        if ids == self._order:
            return
        # A fresh gateway session can have fewer vehicles than the last one.
        for sid in self.cards.keys() - set(ids):
            card = self.cards.pop(sid)
            self.grid.removeWidget(card)
            card.hide()
            card.deleteLater()
        if self._selected not in self.cards:
            self._selected = None
        for sid in ids:
            if sid not in self.cards:
                card = UavCard(sid)
                card.clicked.connect(self.selected.emit)
                self.cards[sid] = card
        self._order = ids
        self.empty.setVisible(not ids)
        self.scroll.setVisible(bool(ids))
        self._relayout(force=True)
        n = len(self._order)
        _set_chip(self.count_chip, f"{n} UAV{'s' if n != 1 else ''}", "violet" if n else "")

    def set_selected(self, sysid):
        if sysid == self._selected:
            return
        self._selected = sysid
        for sid, card in self.cards.items():
            card.set_selected(sid == sysid)

    def preferred_height(self):
        """Height that shows every card row without scrolling."""
        lay = self.layout()
        margins = lay.contentsMargins()
        head = lay.itemAt(0).sizeHint().height()
        if self._order:
            content = self.grid.sizeHint().height()
        else:
            content = self.empty.sizeHint().height()
        return margins.top() + head + lay.spacing() + content + margins.bottom() + 2 * self.frameWidth() + 4

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._relayout()

    def _relayout(self, force=False):
        if not self._order:
            return
        width = self.scroll.viewport().width() or self.width()
        columns = max(1, min(len(self._order), width // self.MIN_CARD_WIDTH))
        if not force and columns == self._columns:
            return
        for column in range(max(self._columns, columns) + 1):
            self.grid.setColumnStretch(column, 0)
        self._columns = columns
        while self.grid.count():
            self.grid.takeAt(0)
        for index, sid in enumerate(self._order):
            self.grid.addWidget(self.cards[sid], index // columns, index % columns,
                                QtCore.Qt.AlignmentFlag.AlignTop)
        for column in range(columns):
            self.grid.setColumnStretch(column, 1)
        rows = (len(self._order) + columns - 1) // columns
        for row in range(self.grid.rowCount()):
            self.grid.setRowStretch(row, 0)
        self.grid.setRowStretch(rows, 1)


class FormationPlot(QtWidgets.QWidget):
    """North-up relative positions on range rings, centred on the leader.

    Drawn directly with QPainter in widget pixels, so markers and labels keep
    a readable size however far apart the vehicles are.  Repaints only when a
    position, role or state actually changes.
    """

    STALE_AFTER_S = 5.0
    METERS_PER_DEGREE_LAT = 111320.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(200, 120)
        self.setMouseTracking(True)
        self._items_by_id = {}
        self._signature = None
        self._hits = []
        self.reference = ""

    @staticmethod
    def _nice_step(metres):
        if metres <= 0:
            return 1.0
        base = 10 ** math.floor(math.log10(metres))
        for factor in (1, 2, 5, 10):
            if factor * base >= metres:
                return factor * base
        return 10 * base

    def set_vehicles(self, vehicles, now):
        # (0, 0) is what an unfixed GPS reports; it would drag the whole
        # picture towards the Gulf of Guinea.
        valid = [
            v for v in vehicles.values()
            if v.lat is not None and v.lon is not None and not (v.lat == 0.0 and v.lon == 0.0)
        ]
        items, reference = [], ""
        if valid:
            followed = {
                int(v.leader_sysid) for v in valid
                if str(v.role).lower().startswith("follower") and v.leader_sysid
            }
            leaders = [v for v in valid if str(v.role).lower() == "leader" or int(v.sysid) in followed]
            if leaders:
                ref = min(leaders, key=lambda item: item.sysid)
                ref_lat, ref_lon = ref.lat, ref.lon
                reference = f"CENTRE UAV {ref.sysid}"
            else:
                ref_lat = sum(v.lat for v in valid) / len(valid)
                ref_lon = sum(v.lon for v in valid) / len(valid)
                reference = "CENTROID"
            m_lat = self.METERS_PER_DEGREE_LAT
            # Longitude degrees shrink with latitude.
            m_lon = m_lat * max(math.cos(math.radians(ref_lat)), 0.01)
            for v in sorted(valid, key=lambda item: item.sysid):
                role = str(v.role or "").lower()
                if role == "leader" or int(v.sysid) in followed:
                    kind = "leader"
                elif role.startswith("follower"):
                    kind = "follower"
                else:
                    kind = "other"
                age = _vehicle_age_s(v, now) if v.last_seen else None
                items.append({
                    "sid": int(v.sysid), "x": (v.lon - ref_lon) * m_lon, "y": (v.lat - ref_lat) * m_lat,
                    "heading": v.heading, "kind": kind,
                    "stale": age is None or age > self.STALE_AFTER_S,
                    "alt": v.alt, "mode": v.mode or "", "lat": v.lat, "lon": v.lon,
                    "leader": int(v.leader_sysid) if kind == "follower" and v.leader_sysid else None,
                })
        signature = (reference, self.width(), self.height(), tuple(
            (i["sid"], round(i["x"], 1), round(i["y"], 1),
             None if i["heading"] is None else round(i["heading"]),
             i["kind"], i["stale"], None if i["alt"] is None else round(i["alt"]), i["leader"])
            for i in items
        ))
        # Keep exact hover data current even when the relative layout and
        # rounded labels stay unchanged (especially for a single marker).
        self._items_by_id = {item["sid"]: item for item in items}
        if signature != self._signature:
            self._signature = signature
            self.reference = reference
            self.update()
        return reference

    def paintEvent(self, _event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        p.fillRect(self.rect(), THEME.color("field"))
        P = QtCore.QPointF
        cx, cy = w / 2.0, h / 2.0 + 4.0
        radius = max(24.0, min(w, h - 8.0) / 2.0 - 18.0)
        font = THEME.mono(10)
        p.setFont(font)
        fm = QtGui.QFontMetricsF(font)
        items = self._items_by_id.values()
        self._hits = []

        ext = max((math.hypot(i["x"], i["y"]) for i in items), default=40.0)
        ext = max(ext, 4.0)
        step = self._nice_step(ext / 3.0)
        rings = max(1, min(6, int(math.ceil(ext / step - 1e-9))))
        if ext > rings * step * 0.9:
            rings += 1
        px_per_m = radius / (rings * step)

        ring_pen = QtGui.QPen(THEME.color("ring"), 1)
        p.setPen(ring_pen)
        p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
        for k in range(1, rings + 1):
            r = k * step * px_per_m
            p.drawEllipse(P(cx, cy), r, r)
        p.setPen(QtGui.QPen(THEME.color("ring"), 1, QtCore.Qt.PenStyle.DashLine))
        p.drawLine(P(cx - radius, cy), P(cx + radius, cy))
        p.drawLine(P(cx, cy - radius), P(cx, cy + radius))
        p.setPen(THEME.color("faint"))
        for k in range(1, rings + 1):
            r = k * step * px_per_m
            p.drawText(P(cx + 4.0, cy - r + fm.ascent() + 1.0), _fmt_metres(k * step))
        p.setPen(THEME.color("accent"))
        p.setFont(THEME.mono(11, bold=True))
        p.drawText(QtCore.QRectF(cx - 12.0, cy - radius - 17.0, 24.0, 14.0),
                   QtCore.Qt.AlignmentFlag.AlignCenter, "N")
        p.setFont(font)

        if not items:
            p.setPen(THEME.color("muted"))
            p.setFont(THEME.mono(11))
            p.drawText(self.rect(), QtCore.Qt.AlignmentFlag.AlignCenter, "Waiting for GPS positions\u2026")
            p.end()
            return

        pos = {i["sid"]: (cx + i["x"] * px_per_m, cy - i["y"] * px_per_m) for i in items}
        tones = {"leader": "accent", "follower": "violet", "other": "muted"}

        # Follower -> leader links with the ground distance between them.
        placed = []   # label boxes already drawn (UAV labels avoid them too)
        for i in items:
            if i["kind"] != "follower" or i["leader"] not in pos:
                continue
            ax, ay = pos[i["sid"]]
            bx, by = pos[i["leader"]]
            leader = self._items_by_id[i["leader"]]
            p.setPen(QtGui.QPen(THEME.color("violet", 170), 1.4, QtCore.Qt.PenStyle.DashLine))
            p.drawLine(P(ax, ay), P(bx, by))
            dist = math.hypot(i["x"] - leader["x"], i["y"] - leader["y"])
            text = _fmt_metres(dist)
            tw, th = fm.horizontalAdvance(text) + 8.0, fm.height() + 2.0
            mx, my = (ax + bx) / 2.0, (ay + by) / 2.0
            box = QtCore.QRectF(mx - tw / 2.0, my - th / 2.0, tw, th)
            p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.setBrush(THEME.color("field"))
            p.drawRect(box)
            p.setPen(THEME.color("violet"))
            p.drawText(box, QtCore.Qt.AlignmentFlag.AlignCenter, text)
            placed.append(box)

        for i in items:
            x, y = pos[i["sid"]]
            color = THEME.color(tones[i["kind"]])
            fill = QtGui.QColor(color)
            fill.setAlpha(25 if i["stale"] else 70)
            pen = QtGui.QPen(color, 1.8)
            if i["stale"]:
                pen.setStyle(QtCore.Qt.PenStyle.DashLine)
            p.setPen(pen)
            p.setBrush(fill)
            if i["kind"] == "leader":
                p.drawPolygon(QtGui.QPolygonF([P(x, y - 8), P(x + 8, y), P(x, y + 8), P(x - 8, y)]))
            else:
                p.drawEllipse(P(x, y), 6.0, 6.0)
            if i["heading"] is not None:
                rad = math.radians(float(i["heading"]))
                p.setPen(QtGui.QPen(color, 1.8))
                p.drawLine(P(x + 8 * math.sin(rad), y - 8 * math.cos(rad)),
                           P(x + 17 * math.sin(rad), y - 17 * math.cos(rad)))
            self._hits.append((x, y, i["sid"]))

        # Labels go beside their marker on the side facing away from its
        # follow links, else whichever side stays inside the plot and clear
        # of other labels and markers.
        obstacles = [QtCore.QRectF(x - 9, y - 9, 18, 18) for x, y in pos.values()]
        pull = {}
        for i in items:
            if i["kind"] == "follower" and i["leader"] in pos:
                (ax, ay), (bx, by) = pos[i["sid"]], pos[i["leader"]]
                length = math.hypot(bx - ax, by - ay) or 1.0
                ux, uy = (bx - ax) / length, (by - ay) / length
                fx, fy = pull.get(i["sid"], (0.0, 0.0))
                pull[i["sid"]] = (fx + ux, fy + uy)
                lx_, ly_ = pull.get(i["leader"], (0.0, 0.0))
                pull[i["leader"]] = (lx_ - ux, ly_ - uy)
        for i in items:
            x, y = pos[i["sid"]]
            label = f"UAV {i['sid']}"
            if i["alt"] is not None:
                label += f" \u00B7 {i['alt']:.0f} m"
            if i["stale"]:
                label += " \u00B7 NO DATA"
            lw, lh = fm.horizontalAdvance(label) + 10.0, fm.height() + 4.0
            gap = 20.0 if i["heading"] is not None else 12.0
            candidates = [((x + gap, y - lh / 2), (1.0, 0.0)), ((x - gap - lw, y - lh / 2), (-1.0, 0.0)),
                          ((x - lw / 2, y + gap - 4), (0.0, 1.0)), ((x - lw / 2, y - gap - lh + 4), (0.0, -1.0))]
            px_, py_ = pull.get(i["sid"], (0.0, 0.0))
            candidates.sort(key=lambda c: c[1][0] * px_ + c[1][1] * py_)
            best = None
            for (lx, ly), _side in candidates:
                lx = min(max(lx, 2.0), max(2.0, w - lw - 2.0))
                ly = min(max(ly, 2.0), max(2.0, h - lh - 2.0))
                rect = QtCore.QRectF(lx, ly, lw, lh)
                clashes = sum(rect.intersects(r) for r in placed) + sum(rect.intersects(r) for r in obstacles)
                if best is None or clashes < best[0]:
                    best = (clashes, rect)
                if clashes == 0:
                    break
            rect = best[1]
            for _ in range(6):
                if not any(rect.intersects(r) for r in placed):
                    break
                rect.translate(0, lh + 2)
            placed.append(rect)
            color = THEME.color(tones[i["kind"]])
            p.setPen(QtGui.QPen(color, 1))
            p.setBrush(THEME.color("surface"))
            p.drawRoundedRect(rect, 3, 3)
            p.setPen(color)
            p.drawText(rect, QtCore.Qt.AlignmentFlag.AlignCenter, label)

        p.setPen(THEME.color("faint"))
        p.drawText(P(8.0, h - 7.0), f"{self.reference} \u00B7 RING {_fmt_metres(step)}")
        p.end()

    def mouseMoveEvent(self, event):
        point = event.position()
        best = None
        for x, y, sid in self._hits:
            distance = math.hypot(point.x() - x, point.y() - y)
            if distance <= 12.0 and (best is None or distance < best[0]):
                best = (distance, sid)
        item = self._items_by_id.get(best[1]) if best is not None else None
        if item is not None:
            altitude = "n/a" if item["alt"] is None else f"{item['alt']:.1f} m"
            tip = (f"UAV {item['sid']} ({item['kind']})\n{item['lat']:.7f}, {item['lon']:.7f}\n"
                   f"alt {altitude}  mode {item['mode'] or '-'}")
            QtWidgets.QToolTip.showText(event.globalPosition().toPoint(), tip, self)
        else:
            QtWidgets.QToolTip.hideText()
        super().mouseMoveEvent(event)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._signature = None


_LOG_TAGS = ("", "INFO", "CMD", "LINK", "TX", "WARN", "ERR")
_LOG_TONES = {"INFO": "success", "CMD": "accent", "LINK": "violet", "TX": "faint",
              "WARN": "warning", "ERR": "danger"}
_LOG_ERR_WORDS = ("error", "failed", "failure", "rejected", "denied", "refused", "cannot ",
                  "not found", "invalid", "conflict")
_LOG_WARN_WORDS = ("warn", "timed out", "timeout", "stale", "no leader", "unavailable", "busy",
                   "blocked", "not started", "still flying", "no data", "select a", "no uavs",
                   "no follower", "not currently", "every selected uav", "skipped", "skipping",
                   "retrying", "already configured", "reserved")
_LOG_LINK_WORDS = ("mission planner", "udpcl", "input opened", "listener", "network preflight",
                   "firewall", "configured udppci", "configured serial", "removed input",
                   "gateway started", "gateway stopped", "lan ")
_LOG_CMD_WORDS = ("sysid", "arm", "takeoff", "follow", "mission", "land", "role", "swarm",
                  "automation", "verify", "flight check", "param", "mode")


def _log_tag(text):
    """Console category for a gateway log line (display only)."""
    lower = str(text).lower()
    if lower.startswith("tx "):
        return "TX"
    for tag, words in (("ERR", _LOG_ERR_WORDS), ("WARN", _LOG_WARN_WORDS),
                       ("LINK", _LOG_LINK_WORDS), ("CMD", _LOG_CMD_WORDS)):
        if any(word in lower for word in words):
            return tag
    return "INFO"


class ConsoleView(QtWidgets.QPlainTextEdit):
    """Read-only log view with a coloured category bar on each line."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("console")
        self.setReadOnly(True)
        self.setUndoRedoEnabled(False)
        self.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.WidgetWidth)
        self.document().setDocumentMargin(8)
        # Follow the newest line unless the operator has scrolled up to read.
        self._stick = True
        bar = self.verticalScrollBar()
        bar.valueChanged.connect(self._on_scrolled)
        bar.rangeChanged.connect(self._on_range_changed)

    def _on_scrolled(self, value):
        self._stick = value >= self.verticalScrollBar().maximum() - 2

    def _on_range_changed(self, _minimum, maximum):
        if self._stick:
            self.verticalScrollBar().setValue(maximum)

    def scroll_to_end(self):
        self._stick = True
        bar = self.verticalScrollBar()
        bar.setValue(bar.maximum())

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QtGui.QPainter(self.viewport())
        block = self.firstVisibleBlock()
        offset = self.contentOffset()
        bottom = self.viewport().height()
        colors = {}
        while block.isValid():
            geometry = self.blockBoundingGeometry(block).translated(offset)
            if geometry.top() > bottom:
                break
            state = block.userState()
            if 0 < state < len(_LOG_TAGS):
                color = colors.get(state)
                if color is None:
                    color = colors[state] = THEME.color(_LOG_TONES[_LOG_TAGS[state]])
                painter.fillRect(QtCore.QRectF(2.0, geometry.top() + 2.0, 2.0,
                                               max(2.0, geometry.height() - 4.0)), color)
            block = block.next()
        painter.end()


class EventConsole(Card):
    """Gateway log with category filters, text search and batched appends."""

    MAX_ENTRIES = 3000
    FLUSH_MS = 100

    def __init__(self, parent=None):
        super().__init__("Routing console", "console", parent, dense=True)
        self._entries = deque()
        self._pending = deque()
        self._expired_visible = 0
        self._counts = {"ALL": 0, "WARN": 0, "CMD": 0}
        self._filter = "ALL"
        self._query = ""
        self._chips = {}
        group = QtWidgets.QButtonGroup(self)
        group.setExclusive(True)
        for name in ("ALL", "WARN", "CMD"):
            chip = _button(name, "filterChip", tip={
                "ALL": "Show every line",
                "WARN": "Warnings and errors only",
                "CMD": "Commands, automation and TX lines only",
            }[name])
            chip.setCheckable(True)
            chip.clicked.connect(lambda _checked=False, value=name: self._set_filter(value))
            group.addButton(chip)
            self.header_right.addWidget(chip)
            self._chips[name] = chip
        self._chips["ALL"].setChecked(True)
        self.search = QtWidgets.QLineEdit()
        self.search.setObjectName("consoleFilter")
        self.search.setPlaceholderText("Filter (Ctrl+F)")
        self.search.setClearButtonEnabled(True)
        self.search.setMinimumWidth(90)
        self.search.setMaximumWidth(200)
        self._search_action = self.search.addAction(
            _icon("search", THEME.t["muted"], 14), QtWidgets.QLineEdit.ActionPosition.LeadingPosition)
        self.header_right.addWidget(self.search, 1)
        self.view = ConsoleView()
        self.view.setMaximumBlockCount(self.MAX_ENTRIES)
        self.body.addWidget(self.view, 1)
        self._flush_timer = QtCore.QTimer(self)
        self._flush_timer.setSingleShot(True)
        self._flush_timer.timeout.connect(self._flush)
        self._query_timer = QtCore.QTimer(self)
        self._query_timer.setSingleShot(True)
        self._query_timer.setInterval(150)
        self._query_timer.timeout.connect(self._rebuild)
        self.search.textChanged.connect(lambda _text: self._query_timer.start())
        self._update_chips()

    @staticmethod
    def _buckets(tag):
        if tag in {"WARN", "ERR"}:
            return ("ALL", "WARN")
        if tag in {"CMD", "TX"}:
            return ("ALL", "CMD")
        return ("ALL",)

    def append(self, stamp, text):
        tag = _log_tag(text)
        if len(self._entries) >= self.MAX_ENTRIES:
            expired = self._entries.popleft()
            for bucket in self._buckets(expired[1]):
                self._counts[bucket] -= 1
            # Pending entries share the history's tuple objects and order.
            # Qt trims an unfiltered view itself, but filtered rows can expire
            # even when no new matching lines are added.
            if self._pending and self._pending[0] is expired:
                self._pending.popleft()
            elif (self._filter != "ALL" or self._query) and self._matches(expired):
                self._expired_visible += 1
        entry = (stamp, tag, str(text))
        self._entries.append(entry)
        for bucket in self._buckets(tag):
            self._counts[bucket] += 1
        if self._matches(entry):
            self._pending.append(entry)
        if not self._flush_timer.isActive():
            self._flush_timer.start(self.FLUSH_MS)

    def _matches(self, entry):
        if self._filter != "ALL" and self._filter not in self._buckets(entry[1]):
            return False
        return not self._query or self._query in entry[2].lower()

    def _html(self, entry):
        stamp, tag, text = entry
        t = THEME.t
        tone = t[_LOG_TONES.get(tag, "muted")]
        body = t["muted"] if tag == "TX" else t["text"]
        return (f'<span style="color:{t["faint"]}">{stamp}</span>&nbsp;&nbsp;'
                f'<span style="color:{tone};font-weight:700">{tag.ljust(4).replace(" ", "&nbsp;")}</span>'
                f'&nbsp;&nbsp;<span style="color:{body}">{html.escape(text, quote=False)}</span>')

    def _append_entries(self, entries):
        document = self.view.document()
        for entry in entries:
            self.view.appendHtml(self._html(entry))
            document.lastBlock().setUserState(_LOG_TAGS.index(entry[1]))

    def _flush(self):
        pending, self._pending = self._pending, deque()
        if self._expired_visible:
            doc = self.view.document()
            first_kept = doc.findBlockByNumber(self._expired_visible)
            self._expired_visible = 0
            if first_kept.isValid():
                cursor = QtGui.QTextCursor(doc)
                cursor.setPosition(first_kept.position(), QtGui.QTextCursor.MoveMode.KeepAnchor)
                cursor.removeSelectedText()
            else:
                self.view.clear()
        if pending:
            self._append_entries(pending)
        self._update_chips()

    def _rebuild(self):
        self._query = self.search.text().strip().lower()
        self._pending.clear()
        self._expired_visible = 0
        self.view.setUpdatesEnabled(False)
        try:
            self.view.clear()
            self._append_entries([entry for entry in self._entries if self._matches(entry)])
        finally:
            self.view.setUpdatesEnabled(True)
        self.view.scroll_to_end()
        self._update_chips()

    def _set_filter(self, name):
        if name != self._filter:
            self._filter = name
            self._rebuild()

    def _update_chips(self):
        for name, chip in self._chips.items():
            _set_text(chip, f"{name} {self._counts[name]}")

    def focus_filter(self):
        self.search.setFocus(QtCore.Qt.FocusReason.ShortcutFocusReason)
        self.search.selectAll()

    def refresh_theme(self):
        self._search_action.setIcon(_icon("search", THEME.t["muted"], 14))
        self._rebuild()

    def text(self):
        return "\n".join(f"[{stamp}] {text}" for stamp, _tag, text in self._entries)


class StatusFooter(QtWidgets.QFrame):
    """Bottom strip: traffic counters on the left, per-link state on the right."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("statusBar")
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(14, 5, 14, 5)
        lay.setSpacing(18)
        self.stats = QtWidgets.QLabel("")
        self.stats.setObjectName("statusText")
        self.stats.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.stats.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        self.links = QtWidgets.QLabel("")
        self.links.setObjectName("statusText")
        self.links.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.links.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        lay.addWidget(self.stats, 1)
        lay.addWidget(self.links, 0)

    def set_content(self, stats_html, links_html, tip):
        _set_text(self.stats, stats_html)
        _set_text(self.links, links_html)
        _set_tip(self.stats, tip)


class CompactBar(QtWidgets.QWidget):
    """Slim always-on-top strip pinned to the top of the screen.

    Shown while the main window is hidden ("Hide to top"). It lists SYSID, RX,
    Lost, Loss % and Route for every detected UAV; a click anywhere on it
    brings the full program back.
    """

    def __init__(self, on_restore):
        super().__init__(
            None,
            QtCore.Qt.WindowType.Tool
            | QtCore.Qt.WindowType.FramelessWindowHint
            | QtCore.Qt.WindowType.WindowStaysOnTopHint,
        )
        self._on_restore = on_restore
        self._min_width = 0
        self._last = None
        self.setObjectName("compactBar")
        self.setAttribute(QtCore.Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setToolTip("Click to show the full program")
        self.setWindowIcon(_app_icon())
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(16, 6, 16, 6)
        self.label = QtWidgets.QLabel("")
        self.label.setObjectName("compactText")
        self.label.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.label.setWordWrap(True)  # wraps per UAV on narrow screens
        self.label.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        lay.addWidget(self.label)

    @staticmethod
    def _loss_colour(text):
        try:
            value = float(text)
        except (TypeError, ValueError):
            return THEME.t["text"]
        if value < 1.0:
            return THEME.t["success"]
        if value < 5.0:
            return THEME.t["warning"]
        return THEME.t["danger"]

    def set_data(self, running, rows):
        t = THEME.t
        key = (THEME.name, bool(running), tuple(tuple(sorted(r.items())) for r in rows))
        if key == self._last:
            return
        self._last = key
        if running:
            state = f'<b style="color:{t["success"]}">&#9679; RUNNING</b>'
        else:
            state = f'<b style="color:{t["danger"]}">&#9679; STOPPED</b>'
        parts = []
        muted = t["muted"]
        for r in rows:
            if r["route_on"]:
                route = "<b>%s</b>" % html.escape("%s:%s" % (r["host"], r["port"]))
            else:
                route = f'<b style="color:{muted}">OFF</b>'
            parts.append(
                '<span style="white-space:nowrap">'
                f'<b style="color:{t["accent"]}">SYS {html.escape(r["sysid"])}</b>&nbsp; '
                f'<span style="color:{muted}">RX</span> <b>{html.escape(r["rx"])}</b>&nbsp; '
                f'<span style="color:{muted}">Lost</span> <b>{html.escape(r["lost"])}</b>&nbsp; '
                f'<span style="color:{muted}">Loss</span> '
                f'<b style="color:{self._loss_colour(r["loss"])}">{html.escape(r["loss"])}%</b>&nbsp; '
                f'<span style="color:{muted}">Route</span> {route}</span>'
            )
        if not parts:
            parts.append(f'<span style="color:{muted}">No UAVs detected</span>')
        sep = f'&nbsp;&nbsp;<span style="color:{t["border_strong"]}">|</span>&nbsp; '
        hint = f'<span style="white-space:nowrap;color:{muted}">&#9660; click to open</span>'
        self.label.setText(
            '<span style="white-space:nowrap">%s</span>' % state + sep + sep.join(parts) + sep + hint)
        self.reposition()

    def reset_width(self):
        self._min_width = 0
        self._last = None

    def reposition(self):
        """Centre on the top edge of the screen; only ever grows (no jitter)."""
        screen = None
        try:
            screen = QtGui.QGuiApplication.screenAt(self.geometry().center())
        except Exception:
            screen = None
        if screen is None:
            screen = QtGui.QGuiApplication.primaryScreen()
        if screen is None:
            return
        avail = screen.availableGeometry()
        # Width of everything on one line; wrap onto more lines only if the
        # screen is narrower than that.
        doc = QtGui.QTextDocument()
        doc.setDefaultFont(self.label.font())
        doc.setHtml(self.label.text())
        margins = self.layout().contentsMargins()
        single = int(doc.idealWidth()) + margins.left() + margins.right() + 8
        width = min(max(self._min_width, single), avail.width() - 20)
        self._min_width = width
        height = self.layout().totalHeightForWidth(width)
        self.setFixedSize(width, max(height, 32))
        self.move(avail.center().x() - width // 2, avail.top())

    def mousePressEvent(self, event):
        self._on_restore()
        event.accept()


class Main(QtWidgets.QMainWindow):
    """Operator console for the MAVLink gateway backend above."""

    REFRESH_MS = 500
    LAYOUT_KEY = "ui/layout-v17"
    GCS_INTERFACE_KEY = "ui/gcsInterface"

    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME}  -  Build {BUILD_VERSION}")
        self.setWindowIcon(_app_icon())
        # Small enough for a 1366x768 laptop; the sidebar scrolls instead of clipping.
        self.setMinimumSize(1000, 600)
        self.gateway = Gateway()
        # The console polls locked snapshots twice a second, so per-packet
        # vehicle events would only cross threads to be ignored.
        self.gateway.emit_vehicle_events = False
        self.gateway.event.connect(self._on_gateway_event)
        self._event_log_path = os.environ.get("MAVLINK_ROUTER_EVENT_LOG", "").strip()
        self._event_log = None
        self._role_states = {}
        self._running = False
        self._started_mono = None
        self._table_updating = False
        self._selected_sysid = None
        self._known_ids = None
        self._route_sids = []          # SYSIDs in table order (sorted)
        self._route_switches = {}
        self._route_errors = {}
        self._gcs_interfaces = []      # GCS host interface list rows (see _local_ipv4_addresses)
        self._auto_mp_host = "127.0.0.1"   # route host the access toggle last handed out
        self._mp_host_overrides = {}   # custom primary hosts, suspended when LAN access is off
        self._applied_gcs_interface = None
        self._cell_cache = {}
        self._fwd_samples = {}
        self._fwd_rates = {}
        self._last_roles = {}
        self._workspace_user_sized = False

        # Built first so construction-time lines reach the event log (the
        # launcher waits for "Configured UDPPCI Client : ...").
        self.console = EventConsole()
        self.log = self.console.view

        root = QtWidgets.QWidget()
        root.setObjectName("appRoot")
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self._build_app_bar())

        body = QtWidgets.QWidget()
        body.setObjectName("appBody")
        body_layout = QtWidgets.QVBoxLayout(body)
        body_layout.setContentsMargins(12, 8, 12, 8)
        self.main_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.main_splitter.setChildrenCollapsible(False)
        self.main_splitter.setHandleWidth(10)
        self.main_splitter.addWidget(self._build_sidebar())
        self.main_splitter.addWidget(self._build_workspace())
        self.main_splitter.setStretchFactor(0, 0)
        self.main_splitter.setStretchFactor(1, 1)
        body_layout.addWidget(self.main_splitter)
        outer.addWidget(body, 1)
        self.footer = StatusFooter()
        outer.addWidget(self.footer)

        self.compact_bar = CompactBar(self._leave_compact_mode)
        # v1.8: the ALL-UAVs route (every vehicle on one UDPCl link, commands
        # sent by target_system) is listed first.  MAVLINK_ROUTER_ALL_UAV_PORT
        # moves it; 0 removes it.
        try:
            all_port = int(os.environ.get("MAVLINK_ROUTER_ALL_UAV_PORT", str(MP_ROUTE_BASE_PORT)))
        except ValueError:
            all_port = MP_ROUTE_BASE_PORT
        if 1 <= all_port <= 65535:
            self._ensure_route_row(ALL_UAVS_SYSID, all_port)
        self._install_shortcuts()
        self._set_running_ui(False)
        self._fit_to_screen()
        self._restore_layout()
        self._update_theme_button()

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(self.REFRESH_MS)
        self.timer.timeout.connect(self.refresh_ui)
        # Full launchers can request deterministic startup after the GUI has
        # finished constructing. Network preflight still runs first, so a busy
        # local UDPPCI port or Windows security denial is reported to the user.
        auto_start = os.environ.get("MAVLINK_ROUTER_AUTOSTART", "").strip().lower()
        if auto_start in {"1", "true", "yes", "on"}:
            QtCore.QTimer.singleShot(0, self.start_gateway)
        self.timer.start()
        QtCore.QTimer.singleShot(0, self.refresh_ui)

    # ------------------------------------------------------------ app bar
    def _build_app_bar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName("appBar")
        lay = QtWidgets.QHBoxLayout(bar)
        lay.setContentsMargins(14, 5, 14, 5)
        lay.setSpacing(10)
        # Company mark on a white tile, so its navy / teal artwork reads the
        # same in the dark and the light theme.  Click it for About.
        logo = QtWidgets.QLabel()
        logo.setObjectName("logoTile")
        logo.setPixmap(_logo_pixmap(_LOGO_MARK_PNG, 32))
        logo.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        logo.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        logo.setToolTip(f"{APP_ORGANIZATION}\nBuild {BUILD_VERSION} - click for About")
        logo.setAccessibleName(f"{APP_ORGANIZATION} logo")
        logo.mousePressEvent = lambda _event: self._show_about()
        self.logo_label = logo
        lay.addWidget(logo)
        titles = QtWidgets.QVBoxLayout()
        titles.setSpacing(0)
        title = QtWidgets.QLabel(APP_NAME)
        title.setObjectName("appTitle")
        subtitle = QtWidgets.QLabel(
            "Multi-UAV telemetry routing  \u00B7  Starlink / RFD900  \u00B7  Mission Planner UDPCl")
        subtitle.setObjectName("appSubtitle")
        subtitle.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        titles.addWidget(title)
        titles.addWidget(subtitle)
        lay.addLayout(titles, 1)

        self.state_chip = _chip("\u25CF STOPPED", "danger")
        self.state_chip.setToolTip("Gateway state")
        self.build_label = QtWidgets.QLabel(f"BUILD {BUILD_VERSION}")
        self.build_label.setObjectName("buildBadge")
        self.build_label.setToolTip(f"{APP_NAME}\nBuild {BUILD_VERSION}")
        self.build_label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        self.fleet_chip = _chip("\u25CF 0 UAVs")
        self.fleet_chip.setToolTip("UAVs detected since start")
        self.theme_btn = _button("", "iconBtn", "sun", "muted", "Switch theme (Ctrl+Shift+T)",
                                 self._toggle_theme, 16)
        self.compact_btn = _button(
            "HIDE TO TOP", "appBarBtn", "hide", "muted",
            "Hide the program and keep a slim bar at the top of the screen showing "
            "SYSID, RX, Lost, Loss % and Route.\nClick the bar to show the program again.  (Ctrl+H)",
            self._enter_compact_mode)
        for widget in (self.state_chip, self.build_label, self.fleet_chip, self.theme_btn,
                       self.compact_btn):
            lay.addWidget(widget, 0, QtCore.Qt.AlignmentFlag.AlignVCenter)
        return bar

    def _show_about(self):
        box = QtWidgets.QMessageBox(self)
        box.setWindowTitle(f"About {APP_NAME}")
        box.setIconPixmap(_logo_pixmap(_LOGO_FULL_PNG, 120))
        box.setText(f"<b>{html.escape(APP_NAME)}</b><br>Build {html.escape(BUILD_VERSION)}")
        box.setInformativeText(
            "Multi-UAV MAVLink telemetry routing over Starlink (UDPPCI) and RFD900 radios, "
            "with a Mission Planner UDPCl port per UAV plus an ALL-UAVs port; several "
            "Mission Planners (this PC and other laptops) can share each port.")
        box.setStandardButtons(QtWidgets.QMessageBox.StandardButton.Ok)
        box.exec()

    # ------------------------------------------------------------ sidebar
    def _build_sidebar(self):
        inner = QtWidgets.QWidget()
        inner.setObjectName("sidebarInner")
        lay = QtWidgets.QVBoxLayout(inner)
        lay.setContentsMargins(0, 0, 8, 0)
        lay.setSpacing(10)
        lay.addWidget(self._build_core_card())
        lay.addWidget(self._build_inputs_card())
        lay.addWidget(self._build_access_card())
        lay.addWidget(self._build_testing_section())
        lay.addStretch(1)
        self.sidebar_scroll = QtWidgets.QScrollArea()
        self.sidebar_scroll.setObjectName("sidebarScroll")
        self.sidebar_scroll.setWidgetResizable(True)
        self.sidebar_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.sidebar_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.sidebar_scroll.setMinimumWidth(320)
        self.sidebar_scroll.setWidget(inner)
        return self.sidebar_scroll

    def _build_core_card(self):
        card = Card("Gateway core", "bolt")
        self.core_chip = _chip("\u25CF OFFLINE", "danger")
        card.header_right.addWidget(self.core_chip)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.start_btn = _button(
            "START", "startBtn", "play", "success",
            "Start routing.\nEvery UDPPCI input and Mission Planner route port is checked first.",
            self.start_gateway)
        self.stop_btn = _button("STOP", "stopBtn", "stop", "danger",
                                "Stop routing and close every socket.", self.stop_gateway)
        row.addWidget(self.start_btn, 1)
        row.addWidget(self.stop_btn, 1)
        card.body.addLayout(row)
        info = QtWidgets.QFrame()
        info.setObjectName("infoBox")
        info_lay = QtWidgets.QHBoxLayout(info)
        info_lay.setContentsMargins(10, 6, 10, 6)
        info_lay.addWidget(_caps("Uptime", "fieldLabel"))
        info_lay.addStretch(1)
        self.uptime_label = QtWidgets.QLabel("--:--:--")
        self.uptime_label.setObjectName("infoValue")
        info_lay.addWidget(self.uptime_label)
        card.body.addWidget(info)
        return card

    def _build_inputs_card(self):
        card = Card("Telemetry inputs", "inputs")
        self.inputs_chip = _chip("0 CONFIGURED")
        card.header_right.addWidget(self.inputs_chip)
        self.input_kind = Segmented(["UDPPCI", "Serial RFD900"])
        self.input_kind.changed.connect(self._on_input_kind_changed)
        card.body.addWidget(self.input_kind)

        # UDPPCI is the router-side fixed-peer client transport (Mission
        # Planner calls the same pattern UDPCl).  Plain UDP/TCP listeners are
        # not offered; IP telemetry always uses UDPPCI.
        default_host, default_port = "127.0.0.1", 14620
        startup_host = os.environ.get("MAVLINK_ROUTER_HOST", default_host).strip() or default_host
        try:
            startup_port = int(os.environ.get("MAVLINK_ROUTER_PORT", str(default_port)))
        except ValueError:
            startup_port = default_port
        try:
            bind_port = int(os.environ.get("MAVLINK_ROUTER_UDPPCI_BIND_PORT", "14600") or 0)
        except ValueError:
            bind_port = 0
        if not 0 <= bind_port <= 65535:
            bind_port = 0

        self.net_page = QtWidgets.QWidget()
        self.net_page.setObjectName("page")
        grid = _grid(self.net_page)
        self.net_host = QtWidgets.QLineEdit(startup_host)
        self.net_host.setPlaceholderText("UAV / relay IP or hostname")
        self.net_host.setToolTip("Remote UDPPCI peer: the UAV, Starlink relay or Tailscale address.")
        self.net_host_hint = _caps("", "fieldHint")
        self.net_host_hint.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        self.net_host.textChanged.connect(self._update_host_hint)
        self.net_port = QtWidgets.QSpinBox()
        self.net_port.setRange(1, 65535)
        self.net_port.setValue(startup_port if 1 <= startup_port <= 65535 else default_port)
        self.net_port.setToolTip("Remote UDPPCI peer port.")
        self.net_local_port = QtWidgets.QSpinBox()
        self.net_local_port.setRange(0, 65535)
        self.net_local_port.setSpecialValueText("AUTO")
        self.net_local_port.setValue(bind_port)
        self.net_local_port.setToolTip(
            "Local UDP port owned by this UDPPCI client. Use 14600 for the bundled "
            "Starlink simulation, or AUTO when the peer learns the source port.")
        self.add_network_btn = _button("ADD ENDPOINT", "ghostBtn", "plus", "muted",
                                       "Add this UDPPCI peer as a telemetry input.", self.add_network_input)
        grid.addWidget(_caps("Peer host", "fieldLabel"), 0, 0)
        grid.addWidget(self.net_host_hint, 0, 1)
        grid.addWidget(self.net_host, 1, 0, 1, 2)
        grid.addWidget(_caps("Peer port", "fieldLabel"), 2, 0)
        grid.addWidget(_caps("Local port", "fieldLabel"), 2, 1)
        grid.addWidget(self.net_port, 3, 0)
        grid.addWidget(self.net_local_port, 3, 1)
        grid.addItem(QtWidgets.QSpacerItem(0, 4), 4, 0)
        grid.addWidget(self.add_network_btn, 5, 0, 1, 2)

        self.serial_page = QtWidgets.QWidget()
        self.serial_page.setObjectName("page")
        grid = _grid(self.serial_page)
        self.serial_dev = QtWidgets.QLineEdit()
        self.serial_dev.setPlaceholderText("COM5 or /dev/ttyUSB0")
        self.serial_dev.setToolTip("RFD900 (or other telemetry radio) serial device.")
        self.serial_baud = QtWidgets.QComboBox()
        self.serial_baud.setEditable(True)
        self.serial_baud.addItems(["57600", "115200", "230400", "460800", "921600"])
        self.serial_baud.setCurrentText("57600")
        self.add_serial_btn = _button("ADD SERIAL RADIO", "ghostBtn", "plus", "muted",
                                      "Add this serial radio as a telemetry input.", self.add_serial_input)
        grid.addWidget(_caps("Device", "fieldLabel"), 0, 0)
        grid.addWidget(_caps("Baud", "fieldLabel"), 0, 1)
        grid.addWidget(self.serial_dev, 1, 0)
        grid.addWidget(self.serial_baud, 1, 1)
        grid.addItem(QtWidgets.QSpacerItem(0, 4), 2, 0)
        grid.addWidget(self.add_serial_btn, 3, 0, 1, 2)
        grid.setColumnStretch(0, 3)
        grid.setColumnStretch(1, 2)
        self.serial_page.setVisible(False)
        card.body.addWidget(self.net_page)
        card.body.addWidget(self.serial_page)

        self.input_list = InputList()
        self.input_list.remove_requested.connect(self.remove_input)
        card.body.addWidget(self.input_list)
        self._update_host_hint()
        self.add_network_input()
        return card

    def _build_access_card(self):
        card = Card("Mission Planner access", "laptop")
        self.lan_chip = _chip("LOCAL ONLY")
        card.header_right.addWidget(self.lan_chip)
        card.body.addWidget(_caps("GCS host interface", "fieldLabel"))
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        self.local_gcs_ip = QtWidgets.QComboBox()
        # Allow the combo to shrink so the row fits a narrow sidebar.
        self.local_gcs_ip.setMinimumContentsLength(14)
        self.local_gcs_ip.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.local_gcs_ip.setToolTip(
            "This PC's address that a Mission Planner on another computer connects to.\n"
            "'Allow second laptop' opens access to this interface's network only.")
        self.local_gcs_ip.currentIndexChanged.connect(self._on_gcs_interface_changed)
        self.refresh_local_ip_btn = _button(
            "", "iconBtn", "refresh", "muted",
            "Refresh this computer's IPv4 addresses (F5)\nafter changing Wi-Fi, hotspot or LAN.",
            self._refresh_local_gcs_ips, 16)
        row.addWidget(self.local_gcs_ip, 1)
        row.addWidget(self.refresh_local_ip_btn)
        card.body.addLayout(row)

        self.lan_gcs_check = ToggleSwitch(accessible_name="Allow second laptop")
        lan_tip = (
            "Off: Mission Planner routes accept this PC only (127.0.0.1).\n"
            "On: automatic routes allow this PC and the selected interface's network. "
            "Custom MP hosts override that network and resume when access is enabled.\n"
            "Several Mission Planners can use the same route port at the same time "
            "(this PC and other laptops)."
        )
        self.lan_gcs_check.setToolTip(lan_tip)
        self.lan_gcs_check.setChecked(
            str(os.environ.get("MAVLINK_ROUTER_LAN_GCS", "")).strip().lower() in {"1", "true", "yes", "on"})
        lan_row = SwitchRow("Allow second laptop", self.lan_gcs_check)
        lan_row.setToolTip(lan_tip)
        card.body.addWidget(lan_row)
        self.lan_gcs_check.toggled.connect(self._on_lan_gcs_toggled)
        self.lan_firewall_btn = _button(
            "ALLOW IN WINDOWS FIREWALL", "accentBtn", "shield", "accent",
            "Add Windows Firewall inbound UDP allow rules for the Mission Planner route ports "
            "so another computer can reach this router.", self._allow_lan_gcs_firewall)
        card.body.addWidget(self.lan_firewall_btn)

        hint_box = QtWidgets.QFrame()
        hint_box.setObjectName("hintBox")
        hint_lay = QtWidgets.QVBoxLayout(hint_box)
        hint_lay.setContentsMargins(10, 8, 10, 8)
        hint_lay.setSpacing(4)
        hint_lay.addWidget(_caps("Router forward hints", "fieldLabel"))
        self.local_gcs_hint = QtWidgets.QLabel()
        self.local_gcs_hint.setObjectName("hintText")
        self.local_gcs_hint.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.local_gcs_hint.setWordWrap(True)
        self.local_gcs_hint.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        hint_lay.addWidget(self.local_gcs_hint)
        card.body.addWidget(hint_box)
        self._set_lan_chip(self.lan_gcs_check.isChecked())
        self._refresh_local_gcs_ips()
        return card

    def _build_testing_section(self):
        wrap = QtWidgets.QWidget()
        wrap.setObjectName("page")
        lay = QtWidgets.QVBoxLayout(wrap)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        # "Testing & Experiment" hides every control that can move an aircraft
        # (flight workflows, role writes, automation).  Off by default.
        self.testing_check = ToggleSwitch(accessible_name="Testing & Experiment")
        tip = ("Show flight actions, leader / follower role control and automation tools.\n"
               "Hidden by default for the operator view.")
        self.testing_check.setToolTip(tip)
        self.testing_header = SwitchRow("", self.testing_check, "testingHeader")
        self.testing_header.setProperty("active", "false")
        self.testing_header.setToolTip(tip)
        self.testing_header.row.setContentsMargins(10, 8, 10, 8)
        icon = QtWidgets.QLabel()
        icon.setFixedSize(18, 18)
        _apply_icon(icon, "warning", "warning", 18)
        text = QtWidgets.QVBoxLayout()
        text.setSpacing(1)
        title = ElidedLabel("Testing & Experiment", "testingTitle")
        sub = ElidedLabel("Flight \u00B7 roles \u00B7 automation", "testingSub")
        text.addWidget(title)
        text.addWidget(sub)
        self.testing_header.row.insertWidget(0, icon)
        self.testing_header.row.insertLayout(1, text, 1)
        lay.addWidget(self.testing_header)

        self.testing_body = QtWidgets.QFrame()
        self.testing_body.setObjectName("testingBody")
        body = QtWidgets.QVBoxLayout(self.testing_body)
        body.setContentsMargins(10, 10, 10, 10)
        body.setSpacing(10)
        self.testing_tabs = Segmented(["Flight", "Roles", "Tools"])
        self.testing_tabs.changed.connect(self._on_testing_page)
        body.addWidget(self.testing_tabs)
        self._testing_pages = {
            "Flight": self._build_flight_page(),
            "Roles": self._build_roles_page(),
            "Tools": self._build_tools_page(),
        }
        for name, page in self._testing_pages.items():
            body.addWidget(page)
            page.setVisible(name == "Flight")
        self.testing_body.setVisible(False)
        lay.addWidget(self.testing_body)
        self.testing_check.toggled.connect(self._on_testing_toggled)
        return wrap

    def _build_flight_page(self):
        page = QtWidgets.QWidget()
        page.setObjectName("page")
        grid = _grid(page)
        self.action_target = QtWidgets.QComboBox()
        self.action_target.setEditable(True)
        self.action_target.setMaxVisibleItems(30)
        self.action_target.addItem("ALL")
        self.action_target.setToolTip("UAVs the flight buttons act on.\n"
                                      "ALL = every detected UAV; clicking a UAV card selects one.")
        self.action_target.currentTextChanged.connect(self._on_action_target_changed)
        self.action_altitude = QtWidgets.QDoubleSpinBox()
        self.action_altitude.setRange(0.5, 1000.0)
        self.action_altitude.setDecimals(1)
        self.action_altitude.setValue(25.0)
        self.action_altitude.setSuffix(" m")
        self.action_altitude.setToolTip("Takeoff altitude for NO-MISSION UAVs and AUTO TAKEOFF.")
        self.flight_leader = QtWidgets.QComboBox()
        self.flight_leader.setMaxVisibleItems(30)
        self.flight_leader.addItem("AUTO")
        self.flight_leader.setToolTip(
            "UAV that the NO-MISSION UAVs will follow.\n"
            "AUTO picks the leader role, else the UAV flying its mission, else one that holds a "
            "mission, else the lowest SYSID.\nThe leader itself is never armed, moved or modified.")
        self.flight_leader.currentIndexChanged.connect(lambda _index: self._update_leader_hint())
        self.leader_hint = QtWidgets.QLabel("")
        self.leader_hint.setObjectName("hint")
        self.leader_hint.setWordWrap(True)
        self.mission_uavs_btn = FlightButton(
            "MISSION UAVs", "AUTO + ARM + START MISSION", "play",
            "Detect UAVs that hold a flying mission, then arm each, enter AUTO and start the mission.")
        self.mission_uavs_btn.clicked.connect(self._on_mission_uavs_clicked)
        self.follow_missionless_btn = FlightButton(
            "NO-MISSION UAVs", "ARM + TAKEOFF + FOLLOW", "flight",
            "Detect UAVs without a flying mission, arm and take them off automatically, then FOLLOW "
            "the leader selected above. The leader is left untouched.")
        self.follow_missionless_btn.clicked.connect(self._on_follow_missionless_clicked)
        self.arm_btn = _button("AUTO ARM", tip="Arm the target UAV(s) through the safe GUIDED pre-arm path.",
                               slot=self._on_arm_clicked)
        self.takeoff_btn = _button(
            "AUTO TAKEOFF", tip="Arm, read each stored mission, then take off (mission altitude when known).",
            slot=self._on_takeoff_clicked)
        self.land_btn = _button("AUTO LAND ALL", "dangerBtn", "land", "danger",
                                "Land every detected UAV vertically at its current position.",
                                self.action_land)
        grid.addWidget(_caps("Target", "fieldLabel"), 0, 0)
        grid.addWidget(_caps("Takeoff alt.", "fieldLabel"), 0, 1)
        grid.addWidget(self.action_target, 1, 0)
        grid.addWidget(self.action_altitude, 1, 1)
        grid.addWidget(_caps("Follow leader", "fieldLabel"), 2, 0, 1, 2)
        grid.addWidget(self.flight_leader, 3, 0, 1, 2)
        grid.addWidget(self.leader_hint, 4, 0, 1, 2)
        grid.addItem(QtWidgets.QSpacerItem(0, 6), 5, 0)
        grid.addWidget(self.mission_uavs_btn, 6, 0, 1, 2)
        grid.addItem(QtWidgets.QSpacerItem(0, 2), 7, 0)
        grid.addWidget(self.follow_missionless_btn, 8, 0, 1, 2)
        grid.addItem(QtWidgets.QSpacerItem(0, 6), 9, 0)
        grid.addWidget(_caps("Manual", "fieldLabel"), 10, 0, 1, 2)
        grid.addWidget(self.arm_btn, 11, 0)
        grid.addWidget(self.takeoff_btn, 11, 1)
        grid.addWidget(self.land_btn, 12, 0, 1, 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        return page

    def _build_roles_page(self):
        page = QtWidgets.QWidget()
        page.setObjectName("page")
        grid = _grid(page)
        self.target_sysid = QtWidgets.QComboBox()
        self.target_sysid.setMaxVisibleItems(30)
        self.target_sysid.setToolTip("UAV whose AP_Follow role is written and verified.")
        self.leader_sysid = QtWidgets.QComboBox()
        self.leader_sysid.setEditable(True)
        self.leader_sysid.setMaxVisibleItems(30)
        self.leader_sysid.addItem("1")
        self.leader_sysid.setValidator(QtGui.QIntValidator(1, 255, self))
        self.leader_sysid.setToolTip("Leader for FOLLOWER roles, START / STOP FOLLOW and swarm tools.\n"
                                     "Leave blank to auto-select a detected leader.")
        self.role = Segmented(["Leader", "Follower", "Standalone"])
        self.role.changed.connect(self._on_role_changed)
        offsets = QtWidgets.QHBoxLayout()
        offsets.setSpacing(6)
        for name, tip in (("ofs_x", "Follow offset north (FOLL_OFS_X)"),
                          ("ofs_y", "Follow offset east (FOLL_OFS_Y)"),
                          ("ofs_z", "Follow offset down (FOLL_OFS_Z)")):
            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(-1000.0, 1000.0)   # AP_Follow caps FOLL_DIST_MAX at 1000 m
            spin.setDecimals(1)
            spin.setSuffix(" m")
            # Three fields share the sidebar width; let them shrink below the
            # width of "-1000.0 m" (typical offsets are short).
            spin.setMinimumWidth(64)
            spin.setToolTip(tip)
            setattr(self, name, spin)
            offsets.addWidget(spin, 1)
        self.ofs_y.setValue(10.0)
        self.apply_role_btn = _button(
            "APPLY + VERIFY ROLE", "accentBtn", "check", "accent",
            "Write the FOLL_* parameters one at a time and read each one back.", self.apply_role)
        self.auto_arm_check = QtWidgets.QCheckBox("Arm first")
        self.auto_arm_check.setChecked(True)
        self.auto_arm_check.setToolTip("START FOLLOW arms the fleet (GUIDED) before followers enter FOLLOW.")
        self.auto_start_check = QtWidgets.QCheckBox("Start leader mission")
        self.auto_start_check.setChecked(False)
        self.auto_start_check.setToolTip("START FOLLOW also starts the leader's mission.")
        self.start_follow_btn = _button(
            "START FOLLOW", None, "play", "accent",
            "Put the target UAVs (except the leader) in FOLLOW behind the Leader SYSID.\n"
            "Uses the Tools mission file when one is set.", self._on_start_follow_clicked)
        self.stop_follow_btn = _button(
            "STOP FOLLOW", None, "stop", "warning",
            "Leave FOLLOW, clear follower parameters and hold the followers in LOITER.",
            self._on_stop_follow_clicked)
        grid.addWidget(_caps("Target SYSID", "fieldLabel"), 0, 0)
        grid.addWidget(_caps("Leader SYSID", "fieldLabel"), 0, 1)
        grid.addWidget(self.target_sysid, 1, 0)
        grid.addWidget(self.leader_sysid, 1, 1)
        grid.addWidget(_caps("Role", "fieldLabel"), 2, 0, 1, 2)
        grid.addWidget(self.role, 3, 0, 1, 2)
        grid.addWidget(_caps("Follow offset  N \u00B7 E \u00B7 D", "fieldLabel"), 4, 0, 1, 2)
        grid.addLayout(offsets, 5, 0, 1, 2)
        grid.addItem(QtWidgets.QSpacerItem(0, 4), 6, 0)
        grid.addWidget(self.apply_role_btn, 7, 0, 1, 2)
        grid.addItem(QtWidgets.QSpacerItem(0, 6), 8, 0)
        grid.addWidget(_caps("Follow", "fieldLabel"), 9, 0, 1, 2)
        grid.addWidget(self.auto_arm_check, 10, 0)
        grid.addWidget(self.auto_start_check, 10, 1)
        grid.addWidget(self.start_follow_btn, 11, 0)
        grid.addWidget(self.stop_follow_btn, 11, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        self._on_role_changed(self.role.currentText())
        return page

    def _build_tools_page(self):
        page = QtWidgets.QWidget()
        page.setObjectName("page")
        grid = _grid(page)
        self.mission_path = QtWidgets.QLineEdit()
        self.mission_path.setPlaceholderText(".waypoints / .json mission")
        self.mission_path.setToolTip("Mission file for LOAD MISSION (and START FOLLOW when set).")
        browse = _button("", "iconBtn", "folder", "muted", "Browse for a mission file", self._browse_mission, 16)
        path_row = QtWidgets.QHBoxLayout()
        path_row.setSpacing(6)
        path_row.addWidget(self.mission_path, 1)
        path_row.addWidget(browse)
        self.load_mission_btn = _button("LOAD MISSION", tip="Upload the mission file to the target UAV(s).",
                                        slot=self.action_load_mission)
        self.flight_check_btn = _button(
            "CHECK FLIGHT", tip="Read-only flight / arming check of the target UAV(s); results go to the console.",
            slot=self.action_flight_check)
        self.arm_follow_btn = _button(
            "ARM ALL + FOLLOW", tip="Arm every detected UAV in GUIDED, verify, then put all non-leader UAVs "
                                    "in FOLLOW behind the Leader SYSID (Roles).",
            slot=self._on_arm_all_follow_clicked)
        self.plan_swarm_btn = _button(
            "PLAN SWARM", tip="Build per-UAV formation missions from the leader plan (nothing is sent).",
            slot=self._on_plan_swarm_clicked)
        self.run_swarm_btn = _button(
            "RUN SWARM", tip="Arm, upload the swarm plans and fly the leader mission with a FOLLOW formation.",
            slot=self._on_run_swarm_clicked)
        self.resume_own_btn = _button(
            "STANDALONE + OWN PLAN", tip="Disable FOLLOW and run each target UAV's own stored mission.",
            slot=self._on_resume_own_clicked)
        note = QtWidgets.QLabel("Uses Target (Flight) and Leader SYSID (Roles).")
        note.setObjectName("hint")
        note.setWordWrap(True)
        grid.addWidget(_caps("Mission file", "fieldLabel"), 0, 0, 1, 2)
        grid.addLayout(path_row, 1, 0, 1, 2)
        grid.addWidget(self.load_mission_btn, 2, 0)
        grid.addWidget(self.flight_check_btn, 2, 1)
        grid.addItem(QtWidgets.QSpacerItem(0, 6), 3, 0)
        grid.addWidget(_caps("Swarm", "fieldLabel"), 4, 0, 1, 2)
        grid.addWidget(self.arm_follow_btn, 5, 0, 1, 2)
        grid.addWidget(self.plan_swarm_btn, 6, 0)
        grid.addWidget(self.run_swarm_btn, 6, 1)
        grid.addWidget(self.resume_own_btn, 7, 0, 1, 2)
        grid.addWidget(note, 8, 0, 1, 2)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        return page

    # ---------------------------------------------------------- workspace
    def _build_workspace(self):
        self.fleet = FleetPanel()
        self.fleet.selected.connect(self._select_uav)
        routes = self._build_routes_card()
        self.plot_card = Card("Formation plot", "radar", dense=True)
        self.plot_ref_chip = _chip("NO FIX")
        self.plot_ref_chip.setToolTip("Plot centre: the leader when one is known, else the fleet centroid.")
        self.plot_card.header_right.addWidget(self.plot_ref_chip)
        self.plot_card.header_right.addWidget(_chip("NORTH-UP", "accent"))
        self.plot = FormationPlot()
        self.plot_card.body.addWidget(self.plot, 1)
        self.lower_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.lower_splitter.setChildrenCollapsible(False)
        self.lower_splitter.setHandleWidth(10)
        self.lower_splitter.addWidget(self.plot_card)
        self.lower_splitter.addWidget(self.console)
        self.lower_splitter.setStretchFactor(0, 2)
        self.lower_splitter.setStretchFactor(1, 3)
        self.workspace_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        self.workspace_splitter.setChildrenCollapsible(False)
        self.workspace_splitter.setHandleWidth(10)
        self.workspace_splitter.addWidget(self.fleet)
        self.workspace_splitter.addWidget(routes)
        self.workspace_splitter.addWidget(self.lower_splitter)
        self.workspace_splitter.setStretchFactor(0, 0)
        self.workspace_splitter.setStretchFactor(1, 0)
        self.workspace_splitter.setStretchFactor(2, 1)
        # Panes follow their content (cards, route rows) until the operator
        # drags a divider; from then on the operator's sizes are kept.
        self.workspace_splitter.splitterMoved.connect(self._on_workspace_dragged)
        return self.workspace_splitter

    def _on_workspace_dragged(self, *_args):
        self._workspace_user_sized = True

    def _routes_preferred_height(self):
        card, table = self.routes_card, self.routes_table
        lay = card.layout()
        margins = lay.contentsMargins()
        head = lay.itemAt(0).sizeHint().height()
        header = max(table.horizontalHeader().height(), table.horizontalHeader().sizeHint().height())
        rows = max(1, table.rowCount())
        body = header + rows * table.verticalHeader().defaultSectionSize() + 2 * table.frameWidth() + 2
        return margins.top() + head + lay.spacing() + body + margins.bottom() + 2 * card.frameWidth()

    def _auto_size_workspace(self):
        """Fleet and routes get the height their content needs; the plot and console the rest."""
        if self._workspace_user_sized:
            return
        sizes = self.workspace_splitter.sizes()
        total = sum(sizes)
        if total <= 0:
            return
        min_lower = max(150, self.lower_splitter.minimumSizeHint().height())
        fleet = min(self.fleet.preferred_height(), int(total * 0.58))
        routes = min(self._routes_preferred_height(), int(total * 0.30))
        deficit = min_lower - (total - fleet - routes)
        if deficit > 0:
            take = min(deficit, max(0, fleet - 160))
            fleet -= take
            deficit -= take
            routes -= min(deficit, max(0, routes - 100))
        target = [fleet, routes, total - fleet - routes]
        if target != sizes:
            self.workspace_splitter.setSizes(target)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        QtCore.QTimer.singleShot(0, self._auto_size_workspace)

    def _build_routes_card(self):
        card = self.routes_card = Card("Mission Planner UDPCl routes", "routes", dense=True)
        self.routes_chip = _chip("0 ROUTES")
        self.apply_routes_btn = _button(
            "APPLY", "applyBtn", "check", "accent",
            "Apply edited Mission Planner hosts / ports.\n"
            "Double-click a host or port to edit it; the ENABLED switch applies at once.",
            self.apply_routes)
        self.apply_routes_btn.setProperty("dirty", "false")
        card.header_right.addWidget(self.routes_chip)
        card.header_right.addWidget(self.apply_routes_btn)
        table = self.routes_table = QtWidgets.QTableWidget(0, 7)
        table.setHorizontalHeaderLabels([
            "SYSID", "UAV", "MP UDPCl HOST", "ROUTER PORT", "ENABLED", "CLIENT STATUS", "TO MP"])
        tips = {
            2: "Mission Planner hosts allowed to connect.\n127.0.0.1 = this PC, 192.168.1.0/24 = one "
               "network, a specific IP = one computer, 0.0.0.0 = any network.\n'Allow second laptop' "
               "sets this PC + the selected interface's network.\nDouble-click to edit, then APPLY.",
            3: "Router UDP port Mission Planner connects to with UDPCl.\nDouble-click to edit, then APPLY.",
            4: "Route on / off (applies at once).",
            5: "Mission Planner client learned on this route.",
            6: "Telemetry frames per second sent to Mission Planner.",
        }
        for column, tip in tips.items():
            table.horizontalHeaderItem(column).setToolTip(tip)
        table.verticalHeader().setVisible(False)
        table.verticalHeader().setDefaultSectionSize(30)
        table.setAlternatingRowColors(True)
        table.setShowGrid(False)
        table.setWordWrap(False)
        table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        table.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.SingleSelection)
        table.setHorizontalScrollMode(QtWidgets.QAbstractItemView.ScrollMode.ScrollPerPixel)
        table.setVerticalScrollMode(QtWidgets.QAbstractItemView.ScrollMode.ScrollPerPixel)
        table.itemChanged.connect(self._on_route_item_changed)
        header = table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setHighlightSections(False)
        header.setDefaultAlignment(QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter)
        for column in (0, 1, 3, 6):
            header.setSectionResizeMode(column, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeMode.Interactive)
        table.setColumnWidth(2, 140)
        header.setSectionResizeMode(4, QtWidgets.QHeaderView.ResizeMode.Fixed)
        table.setColumnWidth(4, 78)
        header.setSectionResizeMode(5, QtWidgets.QHeaderView.ResizeMode.Stretch)
        card.body.addWidget(table, 1)
        return card

    # ------------------------------------------------------ window layout
    def _fit_to_screen(self):
        """Never larger than the usable screen area; panes sized for the screen."""
        screen = QtGui.QGuiApplication.primaryScreen()
        if screen is None:
            self.resize(1600, 940)
            self.main_splitter.setSizes([340, 1260])
            return
        avail = screen.availableGeometry()
        self.setMinimumSize(min(1000, avail.width()), min(600, avail.height()))
        want_w = min(1880, max(self.minimumWidth(), int(avail.width() * 0.97)))
        want_h = min(1040, max(self.minimumHeight(), int(avail.height() * 0.95)))
        self.resize(want_w, want_h)
        frame = self.frameGeometry()
        frame.moveCenter(avail.center())
        self.move(frame.topLeft())
        sidebar_w = 360 if want_w >= 1600 else 330
        self.main_splitter.setSizes([sidebar_w, max(want_w - sidebar_w, 400)])
        lower_w = max(400, want_w - sidebar_w - 40)
        self.lower_splitter.setSizes([int(lower_w * 0.42), int(lower_w * 0.58)])

    def _splitters(self):
        return {"main": self.main_splitter, "workspace": self.workspace_splitter,
                "lower": self.lower_splitter}

    def _save_layout(self):
        try:
            settings = QtCore.QSettings()
            settings.setValue(self.LAYOUT_KEY + "/geometry", self.saveGeometry())
            for name, splitter in self._splitters().items():
                key = f"{self.LAYOUT_KEY}/{name}"
                if name == "workspace" and not self._workspace_user_sized:
                    settings.remove(key)   # keep following the content next time
                else:
                    settings.setValue(key, splitter.saveState())
        except Exception:
            pass

    def _restore_layout(self):
        """Last window size and pane sizes (Qt keeps the window on a visible screen)."""
        try:
            settings = QtCore.QSettings()
            geometry = settings.value(self.LAYOUT_KEY + "/geometry")
            if geometry is None or not self.restoreGeometry(geometry):
                return
            for name, splitter in self._splitters().items():
                state = settings.value(f"{self.LAYOUT_KEY}/{name}")
                if state is not None and splitter.restoreState(state) and name == "workspace":
                    self._workspace_user_sized = True
        except Exception:
            pass

    def _install_shortcuts(self):
        for keys, slot in (("Ctrl+Shift+T", self._toggle_theme), ("Ctrl+H", self._enter_compact_mode),
                           ("Ctrl+F", self.console.focus_filter), ("F5", self._manual_refresh)):
            shortcut = QtGui.QShortcut(QtGui.QKeySequence(keys), self)
            shortcut.activated.connect(slot)

    def _manual_refresh(self):
        self._refresh_local_gcs_ips()
        self.refresh_ui()

    # -------------------------------------------------------------- theme
    def _toggle_theme(self):
        self._set_theme("light" if THEME.name == "dark" else "dark")

    def _set_theme(self, theme):
        app = QtWidgets.QApplication.instance()
        if app is None:
            return
        _apply_theme(app, theme)
        try:
            QtCore.QSettings().setValue("ui/theme", THEME.name)
        except Exception:
            pass
        self.refresh_theme()

    def refresh_theme(self):
        """Re-colour everything QSS cannot reach (icons, painted widgets, rich text)."""
        _refresh_icons(self)
        _refresh_icons(self.compact_bar)
        self._update_theme_button()
        self._cell_cache.clear()
        self.console.refresh_theme()
        self.plot.update()
        self.compact_bar.reset_width()
        self._update_local_gcs_hint()
        self.refresh_ui()

    def _update_theme_button(self):
        target = "light" if THEME.name == "dark" else "dark"
        self.theme_btn.setProperty("sgpIcon", "sun" if target == "light" else "moon")
        _render_icon(self.theme_btn)
        tip = f"Switch to the {target} theme (Ctrl+Shift+T)"
        self.theme_btn.setToolTip(tip)
        self.theme_btn.setAccessibleName(tip)

    # ------------------------------------------------------- compact mode
    def _compact_rows(self, vehicles=None):
        vehicles = self.gateway.detected_uavs(include_params=False) if vehicles is None else vehicles
        with self.gateway._route_lock:
            routes = {int(sid): list(values) for sid, values in self.gateway.routes.items()}
        rows = []
        for sid, v in sorted(vehicles.items()):
            primary = (routes.get(int(sid)) or [None])[0]
            rows.append({
                "sysid": str(sid),
                "rx": str(v.received),
                "lost": str(v.sequence_lost),
                "loss": f"{Gateway._loss_percent(v.received, v.sequence_lost):.2f}",
                "host": str(primary.host) if primary is not None else "",
                "port": str(primary.port) if primary is not None else "",
                "route_on": bool(primary is not None and primary.enabled),
            })
        return rows

    def _enter_compact_mode(self):
        """Hide the full program; leave a slim live-readings bar at the top."""
        self.compact_bar.reset_width()
        self.compact_bar.set_data(self._running, self._compact_rows())
        self.compact_bar.show()
        self.compact_bar.reposition()
        self.compact_bar.raise_()
        self.hide()

    def _leave_compact_mode(self):
        """Click on the bar: hide it and show the full program again."""
        self.compact_bar.hide()
        if self.isMinimized():
            self.showNormal()
        else:
            self.show()
        self.raise_()
        self.activateWindow()
        self.refresh_ui()

    # ------------------------------------------------------------ sidebar
    def _on_input_kind_changed(self, text):
        serial = str(text).lower().startswith("serial")
        self.net_page.setVisible(not serial)
        self.serial_page.setVisible(serial)

    def _update_host_hint(self, *_args):
        text = self.net_host.text().strip()
        try:
            address = ipaddress.ip_address(text)
        except ValueError:
            address = None
        if address is not None:
            if address.is_unspecified:
                label, tone = "LISTENER ADDRESS", "danger"
            else:
                label, tone = f"IPV{address.version}", "accent"
        elif not text:
            label, tone = "REQUIRED", "danger"
        elif re.fullmatch(r"[A-Za-z0-9](?:[A-Za-z0-9.-]*[A-Za-z0-9])?", text):
            label, tone = "HOSTNAME", ""
        else:
            label, tone = "INVALID", "danger"
        _set_text(self.net_host_hint, label)
        _set_prop(self.net_host_hint, "tone", tone)

    def _on_testing_toggled(self, checked):
        checked = bool(checked)
        self.testing_body.setVisible(checked)
        _set_prop(self.testing_header, "active", "true" if checked else "false")
        if checked:
            self._update_leader_hint()
            QtCore.QTimer.singleShot(0, self._scroll_to_testing)

    def _scroll_to_testing(self):
        inner = self.sidebar_scroll.widget()
        top = self.testing_header.mapTo(inner, QtCore.QPoint(0, 0)).y()
        bar = self.sidebar_scroll.verticalScrollBar()
        bar.setValue(min(bar.maximum(), max(0, top - 6)))

    def _on_testing_page(self, name):
        for page_name, page in self._testing_pages.items():
            page.setVisible(page_name == name)

    def _on_role_changed(self, text):
        # Leader SYSID and offsets are only meaningful for a follower.
        follower = str(text).lower() == "follower"
        for widget in (self.leader_sysid, self.ofs_x, self.ofs_y, self.ofs_z):
            widget.setEnabled(follower)

    def _set_lan_chip(self, checked):
        _set_chip(self.lan_chip, "LAN OPEN" if checked else "LOCAL ONLY", "accent" if checked else "")

    def _browse_mission(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Select MAVLink mission", "", "Mission files (*.waypoints *.txt *.json);;All files (*)"
        )
        if path:
            self.mission_path.setText(path)

    # -------------------------------------------------- fleet / targeting
    def _select_uav(self, sid):
        """Card click: make that UAV the action / role target (click again: ALL)."""
        sid = int(sid)
        if self._selected_sysid == sid:
            self._selected_sysid = None
            self.action_target.setCurrentText("ALL")
        else:
            self._selected_sysid = sid
            text = str(sid)
            if self.target_sysid.findText(text) >= 0:
                self.target_sysid.setCurrentText(text)
            if self.action_target.findText(text) >= 0:
                self.action_target.setCurrentText(text)
        self.fleet.set_selected(self._selected_sysid)

    def _on_action_target_changed(self, text):
        try:
            sid = int(str(text).strip())
        except ValueError:
            sid = None
        self._selected_sysid = sid if sid in self.fleet.cards else None
        self.fleet.set_selected(self._selected_sysid)

    @staticmethod
    def _sync_combo(combo, items):
        current = combo.currentText()
        if [combo.itemText(i) for i in range(combo.count())] == items:
            return
        combo.blockSignals(True)
        try:
            combo.clear()
            combo.addItems(items)
            if current in items:
                combo.setCurrentText(current)
            elif combo.isEditable() and current:
                combo.setEditText(current)
        finally:
            combo.blockSignals(False)

    def _sync_id_combos(self, ids):
        texts = [str(sid) for sid in ids]
        self._sync_combo(self.target_sysid, texts)
        # Keep leader editable; detected IDs are always the complete dropdown list.
        if texts:
            self._sync_combo(self.leader_sysid, texts)
        self._sync_combo(self.action_target, ["ALL"] + texts)
        self._sync_combo(self.flight_leader, ["AUTO"] + texts)

    @staticmethod
    def _auto_leader(vehicles):
        """Best leader for NO-MISSION followers, with the reason it was chosen."""
        if not vehicles:
            return None, "no UAV detected yet"
        leaders = sorted(sid for sid, v in vehicles.items() if str(v.role).lower() == "leader")
        if leaders:
            return leaders[0], "leader role"
        followed = sorted({
            int(v.leader_sysid) for v in vehicles.values()
            if str(v.role).lower().startswith("follower") and v.leader_sysid in vehicles
        })
        if followed:
            return followed[0], "followed by a follower"
        flying = sorted(sid for sid, v in vehicles.items() if v.armed and str(v.mode).upper() == "AUTO")
        if flying:
            return flying[0], "flying its mission"
        with_mission = sorted(sid for sid, v in vehicles.items() if (v.mission_count or 0) > 1)
        if with_mission:
            return with_mission[0], "holds a mission"
        return min(vehicles), "lowest SYSID"

    def _resolve_flight_leader(self, vehicles=None):
        text = self.flight_leader.currentText().strip()
        if text and text.upper() != "AUTO":
            try:
                return int(text), "selected"
            except ValueError:
                return None, "invalid"
        return self._auto_leader(self.gateway.detected_uavs() if vehicles is None else vehicles)

    def _update_leader_hint(self, vehicles=None):
        if not self.testing_body.isVisible():
            return
        if self.flight_leader.currentText().strip().upper() == "AUTO":
            leader, reason = self._resolve_flight_leader(vehicles)
            text = (f"AUTO \u2192 UAV {leader} ({reason})" if leader is not None
                    else f"AUTO: {reason}")
        else:
            text = f"UAV {self.flight_leader.currentText()} is followed; it is never armed or moved."
        _set_text(self.leader_hint, text)

    # ------------------------------------------------------------ actions
    def _confirm(self, title, text):
        box = QtWidgets.QMessageBox
        answer = box.question(
            self, title, text,
            box.StandardButton.Yes | box.StandardButton.No,
            box.StandardButton.No,
        )
        return answer == box.StandardButton.Yes

    def _vehicle_actions(self):
        return (self.arm_btn, self.takeoff_btn, self.land_btn, self.load_mission_btn,
                self.apply_role_btn, self.start_follow_btn, self.stop_follow_btn,
                self.arm_follow_btn, self.plan_swarm_btn, self.run_swarm_btn,
                self.flight_check_btn, self.resume_own_btn,
                self.mission_uavs_btn, self.follow_missionless_btn)

    def _action_ids(self):
        text = self.action_target.currentText().strip()
        if not text or text.upper() in {"ALL", "*"}:
            return sorted(self.gateway.detected_uavs())
        try:
            return [int(text)]
        except ValueError:
            self._append_log(f"Invalid action target: {text}")
            return []

    def _follow_plan(self, context="Follow leader"):
        """Return ``(leader, followers)`` or ``None`` after logging why not."""
        try:
            leader = int(self.leader_sysid.currentText())
        except ValueError:
            self._append_log(f"{context}: select a valid leader SYSID first")
            return None
        followers = [sid for sid in self._action_ids() if sid != leader]
        if not followers:
            self._append_log(f"{context}: no follower UAVs selected or detected")
            return None
        return leader, followers

    def _on_mission_uavs_clicked(self):
        ids = self._action_ids()
        if not ids:
            self._append_log("Mission UAVs: no UAVs selected or detected")
            return
        targets = ", ".join(str(i) for i in ids)
        text = (
            f"Detect which of SYSID {targets} hold a flying mission, then for each one:\n"
            "  1. AUTO mode (entered right after arming; ArduCopter refuses ARM in AUTO)\n"
            "  2. ARM\n"
            "  3. START MISSION\n\n"
            "UAVs without a mission are not touched. Motors will spin up."
        )
        if self._confirm("Start missions", text):
            self.gateway.start_mission_uavs(ids)

    def _on_follow_missionless_clicked(self):
        vehicles = self.gateway.detected_uavs()
        leader, reason = self._resolve_flight_leader(vehicles)
        if leader is None:
            self._append_log("Follow no-mission UAVs: no leader detected yet; select a Leader SYSID first")
            return
        ids = [sid for sid in self._action_ids() if sid != leader]
        if not ids:
            self._append_log("Follow no-mission UAVs: no UAVs other than the leader are selected")
            return
        altitude = self.action_altitude.value()
        targets = ", ".join(str(i) for i in ids)
        why = "" if reason == "selected" else f"  (AUTO: {reason})"
        text = (
            f"Detect which of SYSID {targets} have NO flying mission, then for each one:\n"
            "  1. ARM\n"
            f"  2. automatic TAKEOFF to {altitude:.1f} m\n"
            f"  3. change to FOLLOW mode, following leader SYSID {leader}{why}\n\n"
            f"Leader {leader} is not armed, moved or modified. Motors will spin up."
        )
        if self._confirm("Follow with no-mission UAVs", text):
            self.gateway.follow_missionless_uavs(leader, altitude, ids)

    # Button handlers: arming / takeoff / follow-start can move real aircraft,
    # so they ask first.  The action_* methods stay prompt-free for scripts.
    def _on_arm_clicked(self):
        ids = self._action_ids()
        if not ids:
            self._append_log("Auto arm: no UAVs detected yet")
            return
        targets = ", ".join(str(i) for i in ids)
        if self._confirm("Arm vehicles", f"Arm SYSID {targets}?\n\nMotors will spin up."):
            self.action_arm()

    def _on_takeoff_clicked(self):
        ids = self._action_ids()
        if not ids:
            self._append_log("Auto takeoff: no UAVs detected yet")
            return
        targets = ", ".join(str(i) for i in ids)
        altitude = self.action_altitude.value()
        text = (
            f"Auto-arm SYSID {targets}, read each stored mission, then take off?\n\n"
            f"Mission present: take off (mission TAKEOFF altitude when known; otherwise {altitude:.1f} m) "
            "and start/resume the mission after becoming airborne.\n"
            "No mission: take off to 25 m in GUIDED and hold for a mission or command."
        )
        if self._confirm("Auto takeoff", text):
            self.gateway.auto_takeoff(ids, altitude)

    def _on_start_follow_clicked(self):
        """Prompt for and start the explicit Mission Planner follow action."""
        plan = self._follow_plan()
        if plan is None:
            return
        leader, followers = plan
        steps = []
        if self.auto_arm_check.isChecked():
            steps.append("arm the fleet")
        if self.auto_start_check.isChecked():
            steps.append("start the leader mission")
        suffix = "\n\nThis will also " + " and ".join(steps) + "." if steps else ""
        targets = ", ".join(str(i) for i in followers)
        if self._confirm("Start follow", f"Set SYSID {targets} to follow leader {leader}?{suffix}"):
            self.action_follow()

    def _on_stop_follow_clicked(self):
        """Prompt for and stop FOLLOW on the selected follower targets."""
        plan = self._follow_plan("Stop follow")
        if plan is None:
            return
        leader, followers = plan
        targets = ", ".join(str(i) for i in followers)
        if self._confirm(
            "Stop follow",
            f"Stop FOLLOW for SYSID {targets} and hold them in LOITER?\nLeader SYSID {leader} is unchanged.",
        ):
            self.action_stop_follow()

    def _on_arm_all_follow_clicked(self):
        try:
            leader = int(self.leader_sysid.currentText())
        except ValueError:
            self._append_log("Arm all + follow: select a valid leader SYSID first")
            return
        detected = sorted(self.gateway.detected_uavs())
        if leader not in detected:
            self._append_log(f"Arm all + follow: leader SYSID {leader} is not currently detected")
            return
        followers = [sid for sid in detected if sid != leader]
        if not followers:
            self._append_log("Arm all + follow: no other detected UAVs are available as followers")
            return
        if self._confirm(
            "Arm all and follow",
            f"Leader: {leader}\nFollowers: {followers}\n\n"
            "All detected UAVs will enter GUIDED, arm/rearm and be verified. "
            "Only after every UAV is armed will all non-leader UAVs enter FOLLOW.",
        ):
            self.gateway.arm_all_then_follow(leader, followers)

    def _on_plan_swarm_clicked(self):
        plan = self._follow_plan("Swarm plan")
        if plan is None:
            return
        leader, followers = plan
        try:
            result = self.gateway.plan_swarm_mission(
                leader, followers, altitude=self.action_altitude.value(),
            )
        except Exception as exc:
            self._append_log(f"Swarm plan failed: {exc}")
            return
        self._append_log(
            f"Swarm plan ready: leader {leader}, followers {followers}, "
            f"{len(result['missions'][leader])} items per drone; "
            f"follower offsets={result['offsets']}"
        )

    def _on_run_swarm_clicked(self):
        plan = self._follow_plan("Swarm")
        if plan is None:
            return
        if not getattr(self.gateway, "swarm_plan", None):
            self._on_plan_swarm_clicked()
        if not getattr(self.gateway, "swarm_plan", None):
            return
        leader, followers = plan
        if self._confirm("Run swarm mission",
                         f"Arm {leader} + {followers}, upload their plans, and fly the leader "
                         "mission with FOLLOW formation?"):
            self.gateway.start_swarm_mission(auto_arm=True)

    def _on_resume_own_clicked(self):
        ids = self._action_ids()
        if not ids:
            self._append_log("Standalone mission: no UAVs selected or detected")
            return
        if self._confirm("Standalone own plan", f"Disable FOLLOW and run each stored own plan for SYSID {ids}?"):
            self.gateway.resume_own_missions(ids)

    def action_flight_check(self):
        # The gateway emits one "flight_check" event per UAV; the event
        # handler logs it (v1.6 logged every result twice).
        return self.gateway.flight_check(self._action_ids())

    def action_arm(self):
        ids = self._action_ids()
        if ids:
            self.gateway.auto_arm(ids)

    def action_land(self):
        ids = sorted(self.gateway.detected_uavs())
        if not ids:
            self._append_log("Auto land all: no UAVs detected")
            return
        if self._confirm(
            "Auto land all",
            f"Land all detected UAVs {ids} vertically at their current positions?",
        ):
            self.gateway.auto_land(ids)

    def action_load_mission(self):
        path = self.mission_path.text().strip()
        if not path:
            self._browse_mission()
            path = self.mission_path.text().strip()
        if not path:
            return
        if not os.path.isfile(path):
            self._append_log(f"Mission file not found: {path}")
            return
        ids = self._action_ids()
        if not ids:
            self._append_log("Load mission: no UAVs detected yet")
            return
        # A malformed mission file is validated here, with the reason shown.
        try:
            items = self.gateway._mission_items(path)
        except (OSError, ValueError) as exc:
            self._append_log(f"Load mission: {path} rejected: {exc}")
            QtWidgets.QMessageBox.critical(self, "Load mission", f"Cannot load {path}:\n\n{exc}")
            return
        self._append_log(f"Load mission: {len(items)} items from {os.path.basename(path)} -> SYSID {ids}")
        self.gateway.load_mission(ids, path)

    def action_follow(self):
        plan = self._follow_plan()
        if plan is None:
            return
        leader, followers = plan
        mission_path = self.mission_path.text().strip() or None
        options = {
            "auto_arm": self.auto_arm_check.isChecked(),
            "start_mission": self.auto_start_check.isChecked(),
        }
        if mission_path is not None:
            options["mission_path"] = mission_path
        self.gateway.follow_leader(leader, followers, **options)

    def action_stop_follow(self):
        plan = self._follow_plan("Stop follow")
        if plan is None:
            return
        _leader, followers = plan
        self.gateway.stop_follow(followers, mode="LOITER")

    def apply_role(self):
        if not self.target_sysid.currentText():
            QtWidgets.QMessageBox.warning(self, "Role", "No vehicle has been detected yet.")
            return
        sid = int(self.target_sysid.currentText())
        role = self.role.currentText().lower()
        leader_text = self.leader_sysid.currentText().strip()
        leader = 0
        if leader_text:
            try:
                leader = int(leader_text)
            except ValueError:
                leader = -1
        if role == "follower":
            # Blank means "auto-select a leader"; anything else must be usable.
            if leader_text and not 1 <= leader <= 255:
                QtWidgets.QMessageBox.warning(self, "Role", f"Invalid leader SYSID: {leader_text!r}")
                return
            if leader == sid:
                QtWidgets.QMessageBox.warning(self, "Role", "A vehicle cannot follow itself.")
                return
        elif leader < 0:
            leader = 0
        # The gateway reports refusals itself through log / role_failed events.
        ok = self.gateway.apply_role(
            sid, role, leader,
            self.ofs_x.value(), self.ofs_y.value(), self.ofs_z.value()
        )
        if ok:
            self._role_states[sid] = "Applying / verifying..."
            self.refresh_ui()

    # ------------------------------------------------------------- inputs
    def add_network_input(self):
        """Add the GUI network endpoint as a UDPPCI client input."""
        host = self.net_host.text().strip() or "127.0.0.1"
        port = int(self.net_port.value())
        if host in {"0.0.0.0", "::"}:
            QtWidgets.QMessageBox.warning(
                self, "UDPPCI",
                "UDPPCI needs a remote peer address. Enter the UAV, Starlink relay, "
                "Tailscale peer, or other remote IP/hostname; 0.0.0.0 is only a listener address."
            )
            return
        bind_port = int(self.net_local_port.value())
        inp = ("udp_pci", host, port, bind_port)
        if inp in self.gateway.inputs:
            self._append_log(f"UDPPCI input {host}:{port} is already configured")
            return
        self.gateway.add_udppci(host, port, bind_port)
        local = f"local UDP :{bind_port}" if bind_port else "local UDP automatic"
        display = f"UDPPCI Client : {host}:{port} [{local}]"
        self.input_list.add_entry(inp, "UDPPCI", f"{host}:{port}",
                                  f"local UDP {bind_port}" if bind_port else "local UDP automatic", "accent")
        self._append_log(f"Configured {display}")
        self._update_inputs_status({}, time.time())

    def add_serial_input(self):
        dev = self.serial_dev.text().strip()
        if not dev:
            QtWidgets.QMessageBox.warning(self, "Serial input", "Enter an RFD900 serial device, e.g. COM5.")
            return
        try:
            baud = int(self.serial_baud.currentText().strip())
        except ValueError:
            QtWidgets.QMessageBox.warning(self, "Serial input", "Baud rate must be an integer.")
            return
        inp = ("serial", dev, baud)
        if inp in self.gateway.inputs:
            self._append_log(f"Serial input {dev}@{baud} is already configured")
            return
        self.gateway.add_serial(dev, baud)
        self.input_list.add_entry(inp, "RFD900", dev, f"{baud} baud", "violet")
        self._append_log(f"Configured serial input {dev}@{baud}")
        self._update_inputs_status({}, time.time())

    def remove_input(self, inp):
        """Remove one configured input (only while the gateway is stopped)."""
        if self._running:
            QtWidgets.QMessageBox.information(self, "Remove input", "Stop the gateway before removing an input.")
            return
        if isinstance(inp, list):
            inp = tuple(inp)
        if inp in self.gateway.inputs:
            self.gateway.inputs.remove(inp)
        self.input_list.remove_entry(inp)
        self._append_log(f"Removed input: {Gateway.label_for_input(inp)}")
        self._update_inputs_status({}, time.time())

    def _update_inputs_status(self, vehicles, now):
        """Per-input state for the input rows and the footer; returns footer items."""
        errors = dict(getattr(self.gateway, "_startup_errors", {}) or {})
        live = {v.source for v in vehicles.values() if v.last_seen and _vehicle_age_s(v, now) <= 5.0}
        seen = {v.source for v in vehicles.values()}
        try:
            links = self.gateway.link_status() if self._running else {}
        except Exception:
            links = {}
        footer, active = [], 0
        for row in self.input_list.rows():
            label = Gateway.label_for_input(row.inp)
            link = links.get(label)
            history = ""
            if link and link["outages"]:
                history = (f"\n{link['outages']} link outage(s) since start, "
                           f"longest {link['longest_outage_s']:.1f} s")
            if not self._running:
                tone, state, tip = "", "IDLE", "Gateway stopped"
            elif errors.get(label):
                tone, state, tip = "danger", "ERROR", str(errors[label])
            elif link is not None and not link["up"] and link["down_since_age"] is not None:
                tone, state = "danger", "LOST"
                tip = (f"No data from {link['peer']} for {link['down_since_age']:.0f} s; "
                       f"heartbeats continue and the link resumes by itself{history}")
            elif label in live:
                tone, state, tip = "success", "LIVE", f"Receiving MAVLink on {label}{history}"
                active += 1
            elif label in seen:
                tone, state, tip = "warning", "STALE", f"No MAVLink on {label} for over 5 s"
            else:
                tone, state, tip = "warning", "WAIT", "Open; waiting for the first MAVLink frame"
            row.set_state(tone, state, tip)
            footer.append((label, state, tone))
        count = self.input_list.count()
        if self._running:
            _set_chip(self.inputs_chip, f"{active} ACTIVE", "success" if active else "warning")
        else:
            _set_chip(self.inputs_chip, f"{count} CONFIGURED", "")
        return footer

    # ------------------------------------------------- Mission Planner LAN
    def _gcs_interface(self):
        """``(ip, alias, preferred, network)`` of the selected GCS host interface, or None."""
        index = self.local_gcs_ip.currentIndex()
        if 0 <= index < len(self._gcs_interfaces):
            return self._gcs_interfaces[index]
        return None

    def _default_mp_host(self):
        """Host given to new Mission Planner routes.

        Loopback only; with 'Allow second laptop' on, this PC plus the network
        of the selected GCS host interface - never every interface.
        """
        interface = self._gcs_interface()
        if self.lan_gcs_check.isChecked() and interface is not None:
            return f"127.0.0.1, {interface[3]}"
        return "127.0.0.1"

    def _applied_routes(self):
        with self.gateway._route_lock:
            return {sid: list(values) for sid, values in self.gateway.routes.items()}

    def _commit_routes(self, routes):
        try:
            self.gateway.set_routes(routes)
        except (OSError, RuntimeError, ValueError) as exc:
            QtWidgets.QMessageBox.critical(self, "Routes", str(exc))
            self._append_log(f"Mission Planner route update rejected: {exc}")
            return False
        return True

    def _lan_routes(self):
        """Only applied, enabled, non-loopback endpoints need LAN firewall rules."""
        return [
            (sid, route)
            for sid, routes in sorted(self._applied_routes().items())
            for route in routes
            if route.enabled and Gateway._gcs_bind_host(route.host) != "127.0.0.1"
        ]

    def _sync_mp_hosts(self):
        """Update applied hosts first. Leave unrelated host/port drafts pending."""
        new_host = self._default_mp_host()
        old_host = self._auto_mp_host
        if new_host == old_host:
            return True
        routes = self._applied_routes()
        for sid in self._route_sids:
            if not routes.get(sid):
                continue
            route = routes[sid][0]
            host = new_host if new_host == "127.0.0.1" else self._mp_host_overrides.get(sid, new_host)
            routes[sid][0] = FanoutRoute(host, route.port, route.enabled, route.rate_hz)
        if routes and not self._commit_routes(routes):
            return False

        self._auto_mp_host = new_host
        self._table_updating = True
        try:
            for row, sid in enumerate(self._route_sids):
                item = self.routes_table.item(row, 2)
                if sid not in self._mp_host_overrides and item.text().strip() == old_host:
                    item.setText(new_host)
        finally:
            self._table_updating = False
        return True

    def _on_lan_gcs_toggled(self, checked):
        if not self._sync_mp_hosts():
            with QtCore.QSignalBlocker(self.lan_gcs_check):
                self.lan_gcs_check.setChecked(not checked)
            self._update_local_gcs_hint()
            return
        self._update_local_gcs_hint()
        if not checked:
            self._append_log("Second laptop access OFF. Custom table hosts are suspended.")
            return
        interface = self._gcs_interface()
        if interface is None:
            self._append_log("Second laptop access pending. No network interface detected. Refresh with F5.")
            return
        ip, alias, _preferred, network = interface
        self._append_log(
            f"Second laptop access ON. Automatic routes use {alias} ({ip}, {network}). "
            "Custom routes use their listed MP hosts."
        )
        if os.name == "nt" and self._lan_routes():
            answer = QtWidgets.QMessageBox.question(
                self, "Windows Firewall",
                "Add Windows Firewall allow rules for the applied LAN route ports now?\n\n"
                "These rules apply to Public, Private and Domain network profiles.",
            )
            if answer == QtWidgets.QMessageBox.StandardButton.Yes:
                self._allow_lan_gcs_firewall()

    def _allow_lan_gcs_firewall(self):
        ports = sorted({route.port for _, route in self._lan_routes()})
        if not ports:
            QtWidgets.QMessageBox.information(
                self, "Windows Firewall", "No enabled LAN route ports. No firewall changes were requested."
            )
            return
        self._append_log("Requesting Windows Firewall rules (UAC) for UDP " + ", ".join(map(str, ports)))
        ok, message = _add_windows_firewall_lan_gcs_rules(ports)
        self._append_log(message)
        if ok:
            QtWidgets.QMessageBox.information(self, "Firewall rule added", message)
        else:
            QtWidgets.QMessageBox.critical(self, "Firewall rule failed", message)

    def _refresh_local_gcs_ips(self):
        """Refresh local addresses shown for a Mission Planner on another PC.

        The selected medium is kept (same IP, else the same adapter after a new
        DHCP address); at start the last selected interface is restored.
        """
        current = self._gcs_interface()
        if current is not None:
            wanted_ip, wanted_alias = current[0], current[1]
        else:
            try:
                settings = QtCore.QSettings()
                wanted_ip = str(settings.value(self.GCS_INTERFACE_KEY + "/ip", "") or "")
                wanted_alias = str(settings.value(self.GCS_INTERFACE_KEY + "/alias", "") or "")
            except (OSError, RuntimeError, TypeError, ValueError):
                wanted_ip = wanted_alias = ""
        previous = self._gcs_interfaces
        self._populate_gcs_interfaces(_local_ipv4_addresses(), wanted_ip, wanted_alias)
        if not self._apply_gcs_interface():
            old_ip, old_alias = current[:2] if current else ("", "")
            self._populate_gcs_interfaces(previous, old_ip, old_alias)
            self._update_local_gcs_hint()

    def _populate_gcs_interfaces(self, interfaces, wanted_ip, wanted_alias):
        self._gcs_interfaces = interfaces
        with QtCore.QSignalBlocker(self.local_gcs_ip):
            self.local_gcs_ip.clear()
            for ip, alias, preferred, _network in self._gcs_interfaces:
                suffix = "" if preferred else " [virtual/VPN]"
                self.local_gcs_ip.addItem(f"{ip}  -  {alias}{suffix}", ip)
            if not self._gcs_interfaces:
                self.local_gcs_ip.addItem("No usable local IPv4 detected", "")
            else:
                ips = [item[0] for item in self._gcs_interfaces]
                aliases = [item[1] for item in self._gcs_interfaces]
                if wanted_ip in ips:
                    self.local_gcs_ip.setCurrentIndex(ips.index(wanted_ip))
                elif wanted_alias in aliases:
                    self.local_gcs_ip.setCurrentIndex(aliases.index(wanted_alias))

    def _on_gcs_interface_changed(self, *_args):
        """Persist the choice only after the gateway accepts its routes."""
        if not self._apply_gcs_interface():
            with QtCore.QSignalBlocker(self.local_gcs_ip):
                index = (self._gcs_interfaces.index(self._applied_gcs_interface)
                         if self._applied_gcs_interface in self._gcs_interfaces else -1)
                self.local_gcs_ip.setCurrentIndex(index)
            self._update_local_gcs_hint()
            return
        interface = self._gcs_interface()
        if interface is not None:
            try:
                settings = QtCore.QSettings()
                settings.setValue(self.GCS_INTERFACE_KEY + "/ip", interface[0])
                settings.setValue(self.GCS_INTERFACE_KEY + "/alias", interface[1])
            except (OSError, RuntimeError, TypeError, ValueError) as exc:
                self._append_log(f"Could not save the selected GCS interface: {exc}")

    def _apply_gcs_interface(self):
        old_host = self._auto_mp_host
        if not self._sync_mp_hosts():
            return False
        interface = self._applied_gcs_interface = self._gcs_interface()
        if old_host != self._auto_mp_host and self._route_sids:
            if interface is not None:
                self._append_log(
                    f"Automatic routes now use the {interface[1]} network {interface[3]}.")
            else:
                self._append_log(
                    "Second laptop access: no network interface detected; routes accept this PC "
                    "only until one is available (F5).")
        self._update_local_gcs_hint()
        return True

    def _update_local_gcs_hint(self, *_args):
        """Show only the endpoints accepted by the gateway, never pending edits."""
        if not hasattr(self, "local_gcs_hint"):
            return
        t = THEME.t
        routes = self._lan_routes()
        custom = any(route.host != self._auto_mp_host for _, route in routes)
        if custom:
            _set_chip(self.lan_chip, "CUSTOM LAN", "warning")
        else:
            self._set_lan_chip(bool(routes))
        self.lan_firewall_btn.setEnabled(bool(routes))
        self.local_gcs_hint.setToolTip(
            "Use UDPCl on the other computer with this PC's IP and the listed port. "
            "Automatic routes use the selected interface's network. A custom MP host "
            "overrides that network. Changes take effect after APPLY.\n"
            f"Up to {self.gateway.gcs_max_clients} Mission Planners share each port."
        )
        interface = self._gcs_interface()
        if not routes:
            if not self.lan_gcs_check.isChecked():
                text = "Only this PC can connect. Custom MP hosts are paused."
            elif interface is None:
                text = "No interface detected. Join the network and refresh with F5."
            else:
                text = "No LAN routes enabled. Enable a route or apply your host changes."
            _set_text(self.local_gcs_hint, text)
            return
        if interface is None:
            _set_text(self.local_gcs_hint, "LAN routes remain active. Refresh interfaces with F5.")
            return
        ip, alias, _preferred, network = interface
        if custom:
            note = "Custom routes use their listed MP hosts, which can include other networks."
        else:
            note = f"Open to this PC and {network} ({alias}) only."
        rows = []
        for sid, route in routes:
            tone = _role_tone(self._last_roles.get(sid, ""))
            color = t[tone] if tone else t["accent"]
            rows.append(
                f'<tr><td style="color:{color};font-weight:700;padding-right:14px">'
                f'{html.escape(Gateway.route_label(sid))}</td>'
                f'<td align="right">{html.escape(ip)}:{route.port}</td></tr>')
        body = (f'<span style="color:{t["muted"]}">{html.escape(note)}</span><br>'
                '<table width="100%" cellspacing="0" cellpadding="1">' + "".join(rows) + "</table>")
        _set_text(self.local_gcs_hint, body)

    # ------------------------------------------------------------- routes
    def _route_row(self, sid):
        try:
            return self._route_sids.index(int(sid))
        except ValueError:
            return -1

    def _ensure_route_row(self, sid, port=None):
        """Add a routes-table row for a newly detected UAV and open its default route.

        SYSID 0 is the ALL-UAVs row (created at startup, see ``__init__``).
        """
        sid = int(sid)
        if sid in self._route_switches:
            return self._route_row(sid)
        index = bisect.bisect_left(self._route_sids, sid)
        default_host = self._default_mp_host()
        route_port = int(port) if port else MP_ROUTE_BASE_PORT + sid
        name = Gateway.route_label(sid)
        self._table_updating = True
        try:
            self.routes_table.insertRow(index)
            self._route_sids.insert(index, sid)

            def readonly(text=""):
                item = QtWidgets.QTableWidgetItem(text)
                item.setFlags(item.flags() & ~QtCore.Qt.ItemFlag.ItemIsEditable)
                return item

            is_all = sid == ALL_UAVS_SYSID
            self.routes_table.setItem(index, 0, readonly("ALL" if is_all else str(sid)))
            self.routes_table.setItem(index, 1, readonly("All UAVs" if is_all else f"UAV {sid}"))
            host_item = QtWidgets.QTableWidgetItem(default_host)
            host_item.setToolTip(
                "Double-click to edit, then APPLY.\n"
                "Several hosts or networks may be listed: 127.0.0.1, 192.168.1.0/24")
            port_item = QtWidgets.QTableWidgetItem(str(route_port))
            port_item.setToolTip("Double-click to edit, then APPLY")
            self.routes_table.setItem(index, 2, host_item)
            self.routes_table.setItem(index, 3, port_item)
            for column in (4, 5, 6):
                self.routes_table.setItem(index, column, readonly())
            switch = ToggleSwitch(accessible_name=f"Route {name} enabled")
            switch.setChecked(True)
            switch.setToolTip("Route on / off (applies at once)")
            switch.toggled.connect(lambda _checked, s=sid: self._on_route_switch(s))
            holder = QtWidgets.QWidget()
            holder.setObjectName("page")
            holder_lay = QtWidgets.QHBoxLayout(holder)
            holder_lay.setContentsMargins(0, 0, 0, 0)
            holder_lay.addWidget(switch, 0, QtCore.Qt.AlignmentFlag.AlignCenter)
            self.routes_table.setCellWidget(index, 4, holder)
            self._route_switches[sid] = switch
        finally:
            self._table_updating = False

        # Activate the default route immediately so Mission Planner can
        # connect without pressing APPLY first.
        current_routes = self._applied_routes()
        current_routes[sid] = (default_host, route_port, True)
        try:
            self.gateway.set_routes(current_routes)
        except (OSError, RuntimeError, ValueError) as exc:
            with QtCore.QSignalBlocker(switch):
                switch.setChecked(False)
            self._route_errors[sid] = f"MP route error: {exc}"
            self._append_log(
                f"Auto MP UDPCl route unavailable for {name} on "
                f"{default_host}:{route_port}: {exc}"
            )
        else:
            self._append_log(
                f"Auto MP UDPCl service active: {name} on {default_host}:{route_port}"
            )
        self._update_local_gcs_hint()
        return index

    def _set_cell(self, sid, column, text, tone="", tip=""):
        key = (sid, column)
        state = (text, tone, tip)
        if self._cell_cache.get(key) == state:
            return
        row = self._route_row(sid)
        if row < 0:
            return
        self._cell_cache[key] = state
        item = self.routes_table.item(row, column)
        self._table_updating = True
        try:
            if item is None:
                item = QtWidgets.QTableWidgetItem()
                item.setFlags(item.flags() & ~QtCore.Qt.ItemFlag.ItemIsEditable)
                self.routes_table.setItem(row, column, item)
            item.setText(text)
            item.setForeground(QtGui.QBrush(THEME.color(tone or "text")))
            item.setToolTip(tip)
        finally:
            self._table_updating = False

    def _on_route_item_changed(self, item):
        if self._table_updating or item.column() not in (2, 3):
            return
        # Host / port edits only take effect when applied; make that visible.
        self._set_routes_dirty(True)

    def _on_route_switch(self, sid):
        """Toggling a route must not apply other, possibly incomplete edits."""
        routes = self._applied_routes()
        switch = self._route_switches[sid]
        previous = (routes.get(sid) or [None])[0]
        if previous is None:
            # An initial bind error left this row without an applied endpoint.
            if self._apply_route_edits(sid):
                return
        else:
            routes[sid][0] = FanoutRoute(
                previous.host, previous.port, switch.isChecked(), previous.rate_hz
            )
            if self._commit_routes(routes):
                self._route_errors.pop(sid, None)
                self._update_local_gcs_hint()
                state = "ON" if switch.isChecked() else "OFF"
                self._append_log(f"Mission Planner route {Gateway.route_label(sid)} {state}")
                return
        with QtCore.QSignalBlocker(switch):
            switch.setChecked(bool(previous and previous.enabled))

    def _set_routes_dirty(self, dirty):
        _set_text(self.apply_routes_btn, "APPLY *" if dirty else "APPLY")
        _set_prop(self.apply_routes_btn, "dirty", "true" if dirty else "false")
        if dirty:
            self.apply_routes_btn.setToolTip("Unapplied Mission Planner route edits - click to activate.")
        else:
            self.apply_routes_btn.setToolTip(
                "Apply edited Mission Planner hosts / ports.\n"
                "Double-click a host or port to edit it; the ENABLED switch applies at once.")

    def apply_routes(self):
        if not self._apply_route_edits():
            return False
        self._set_routes_dirty(False)
        return True

    def _apply_route_edits(self, only_sid=None):
        routes = self._applied_routes()
        overrides = self._mp_host_overrides.copy()
        errors = []
        for row, sid in enumerate(self._route_sids):
            if only_sid is not None and sid != only_sid:
                continue
            try:
                host = self.routes_table.item(row, 2).text().strip()
                port = int(self.routes_table.item(row, 3).text().strip())
                enabled = self._route_switches[sid].isChecked()
                if not host or not 1 <= port <= 65535:
                    raise ValueError
            except (AttributeError, TypeError, ValueError):
                errors.append(f"SYSID {sid}")
                continue
            # A custom loopback-only route must remain local even after
            # editing an unrelated row while LAN access is switched off.
            if host != overrides.get(sid):
                if host == self._auto_mp_host:
                    overrides.pop(sid, None)
                else:
                    overrides[sid] = host
            if self._auto_mp_host == "127.0.0.1":
                host = self._auto_mp_host
            # Preserve the rate and any extra endpoints set up headlessly.
            old = routes.get(sid, [])
            rate = old[0].rate_hz if old else 0.0
            routes[sid] = [FanoutRoute(host, port, enabled, rate)] + old[1:]
        if errors:
            QtWidgets.QMessageBox.warning(self, "Routes", "Invalid host or port for " + ", ".join(errors))
            return False
        if not self._commit_routes(routes):
            return False
        self._mp_host_overrides = overrides
        updated = self._route_sids if only_sid is None else [only_sid]
        for sid in updated:
            self._route_errors.pop(sid, None)
        self._update_local_gcs_hint()
        self._append_log("Mission Planner UDPCl routes applied: " + ", ".join(
            f"{Gateway.route_label(sid)}->{r.host}:{r.port}{' ON' if r.enabled else ' OFF'}"
            for sid in updated for r in routes[sid]
        ))
        return True

    # -------------------------------------------------------- gateway run
    def _set_running_ui(self, running):
        """Single place that decides which controls are usable in each state."""
        running = bool(running)
        self._running = running
        self.start_btn.setEnabled(not running)
        self.stop_btn.setEnabled(running)
        for widget in (self.add_network_btn, self.add_serial_btn):
            widget.setEnabled(not running)
        self.input_list.set_editable(not running)
        # Nothing can be sent to a vehicle while the gateway is stopped.
        for widget in self._vehicle_actions():
            widget.setEnabled(running)
        _set_chip(self.state_chip, "\u25CF RUNNING" if running else "\u25CF STOPPED",
                  "success" if running else "danger")
        _set_chip(self.core_chip, "\u25CF ONLINE" if running else "\u25CF OFFLINE",
                  "success" if running else "danger")
        self._started_mono = time.monotonic() if running else None
        self._update_core(time.monotonic())
        self._update_inputs_status({}, time.time())

    def _update_core(self, mono):
        if self._running and self._started_mono is not None:
            seconds = int(max(0.0, mono - self._started_mono))
            text = f"{seconds // 3600:02d}:{seconds % 3600 // 60:02d}:{seconds % 60:02d}"
        else:
            text = "--:--:--"
        _set_text(self.uptime_label, text)

    @staticmethod
    def _format_port_owners(owners):
        if not owners:
            return "Windows could not identify the owning process."
        lines = []
        for owner in owners:
            pid = owner.get("pid", 0)
            name = owner.get("name") or "Unknown"
            path = owner.get("path") or ""
            address = owner.get("address") or ""
            port = owner.get("port") or ""
            state = owner.get("state") or ""
            detail = f"{name}.exe (PID {pid})"
            if address or port:
                detail += f" - {address}:{port}"
            if state:
                detail += f" [{state}]"
            if path:
                detail += f"\n    {path}"
            lines.append(detail)
        return "\n".join(lines)

    def _ask_firewall_allow(self, inp, report):
        products = report.get("security_products") or []
        product_text = ", ".join(products) if products else "No antivirus product list was available."
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.Icon.Warning)
        box.setWindowTitle("Network access denied")
        box.setText(report.get("message") or "Windows denied network access.")
        box.setInformativeText(
            "Registered security products: " + product_text + "\n\n"
            "Windows cannot reliably identify which antivirus product caused a socket denial. "
            "I can add a port-scoped allow rule to Windows Defender Firewall for this Python "
            "router. Third-party antivirus/firewall software may still require manual approval."
        )
        allow_btn = box.addButton("Allow in Windows Firewall", QtWidgets.QMessageBox.ButtonRole.AcceptRole)
        box.addButton(QtWidgets.QMessageBox.StandardButton.Cancel)
        box.exec()
        if box.clickedButton() is not allow_btn:
            return False
        self._append_log("User approved Windows Firewall rule creation; requesting UAC elevation...")
        ok, message = _add_windows_firewall_rules(inp)
        self._append_log(message)
        if not ok:
            QtWidgets.QMessageBox.critical(self, "Firewall rule failed", message)
            return False
        QtWidgets.QMessageBox.information(
            self, "Firewall rule added",
            message + "\n\nThe endpoint will be checked again before the gateway starts."
        )
        retry = _preflight_network_input(inp)
        if retry.get("ok"):
            return True
        QtWidgets.QMessageBox.critical(
            self, "Network access still blocked",
            retry.get("message") or "The endpoint still cannot be opened."
        )
        return False

    def _preflight_network_inputs(self):
        """Validate UDPPCI inputs and every Mission Planner route before start."""
        claimed = []

        def claim(label, protocol, host, port):
            if not port:
                return True
            for old_label, old_protocol, old_host, old_port in claimed:
                if (
                    protocol == old_protocol
                    and Gateway._endpoints_overlap(host, port, old_host, old_port)
                ):
                    message = (
                        f"Configured endpoints conflict on local {protocol.upper()} port {port}:\n"
                        f"  {old_label}\n  {label}\n\n"
                        "Choose a different local/router port before starting."
                    )
                    self._append_log(
                        "Network preflight configured conflict: "
                        + message.replace("\n", " | ")
                    )
                    QtWidgets.QMessageBox.critical(
                        self, "Configured port conflict", message
                    )
                    return False
            claimed.append((label, protocol, host, int(port)))
            return True

        def check(inp, label):
            report = _preflight_network_input(inp)
            if report.get("ok"):
                self._append_log(f"Network preflight OK: {label}")
                return True
            category = report.get("category")
            message = report.get("message") or "Network endpoint check failed."
            self._append_log(f"Network preflight {category}: {label}: {message}")
            if category == "busy":
                owner_text = self._format_port_owners(report.get("owners") or [])
                QtWidgets.QMessageBox.critical(
                    self, "Port already in use",
                    message + "\n\nUsing process(es):\n" + owner_text +
                    "\n\nClose the listed program/process or choose a different port, then press Start again."
                )
                return False
            if category == "reserved":
                QtWidgets.QMessageBox.critical(
                    self, "Windows reserved port",
                    message + "\n\nA firewall allow rule cannot fix a Windows excluded port range. "
                    "Change the router/local bind port."
                )
                return False
            if category == "denied":
                if inp[0] == "udp" and Gateway._network_input_parts(inp)[0] == "127.0.0.1":
                    QtWidgets.QMessageBox.critical(self, "Local route access denied", message)
                    return False
                return self._ask_firewall_allow(inp, report)
            QtWidgets.QMessageBox.critical(self, "Network endpoint error", message)
            return False

        for inp in list(self.gateway.inputs):
            if not inp or inp[0] != "udp_pci":
                continue
            label = Gateway.label_for_input(inp)
            local = _network_input_local_endpoint(inp)
            if local is not None:
                protocol, host, port = local
                if not claim(label, protocol, host, int(port)):
                    return False
            if not check(inp, label):
                return False

        with self.gateway._route_lock:
            routes = [
                (int(sid), route)
                for sid, values in self.gateway.routes.items()
                for route in values if route.enabled
            ]
        for sid, route in routes:
            bind_host = Gateway._gcs_bind_host(route.host)
            label = f"Mission Planner {Gateway.route_label(sid)} ({route.host}:{route.port})"
            if not claim(label, "udp", bind_host, int(route.port)):
                return False
            if Gateway._gcs_allowed_hosts(route.host, route.port) == set():
                QtWidgets.QMessageBox.critical(
                    self, "Mission Planner peer error",
                    f"Cannot resolve Mission Planner peer {route.host}:{route.port}."
                )
                return False
            route_probe = ("udp", bind_host, int(route.port))
            if not check(route_probe, label):
                return False
        return True

    def _startup_security_denial(self, startup_errors):
        """Offer firewall recovery when a worker's real socket operation is denied."""
        if os.name != "nt":
            return False
        for inp in list(self.gateway.inputs):
            if not inp or inp[0] != "udp_pci":
                continue
            label = Gateway.label_for_input(inp)
            error_text = str(startup_errors.get(label, "") or "")
            lower = error_text.lower()
            denied = (
                "10013" in lower or "wsaeacces" in lower or
                "permission denied" in lower or "access is denied" in lower or
                "access denied" in lower
            )
            if not denied:
                continue
            report = {
                "category": "denied",
                "message": f"{label} was denied by Windows while opening/sending: {error_text}",
                "security_products": _windows_security_products(),
            }
            return self._ask_firewall_allow(inp, report)
        return False

    def start_gateway(self):
        if self._running:
            return
        if not self.gateway.inputs:
            QtWidgets.QMessageBox.warning(
                self, "No telemetry input",
                "Add at least one UDPPCI or serial input before starting the gateway."
            )
            return
        if not self._preflight_network_inputs():
            return
        for attempt in range(2):
            try:
                self.gateway.start()
                break
            except Exception as exc:  # bind failure, missing COM port, security denial...
                startup_errors = dict(getattr(self.gateway, "_startup_errors", {}) or {})
                # Release whatever did bind so a retry is not blocked by our own sockets.
                self.gateway.stop()
                self._append_log(f"Gateway failed to start: {exc}")
                if attempt == 0 and self._startup_security_denial(startup_errors):
                    self._append_log("Retrying gateway after approved firewall change...")
                    continue
                QtWidgets.QMessageBox.critical(self, "Gateway failed to start", str(exc))
                return
        else:
            return
        # The gateway resets its vehicles and counters on a successful start.
        # Do not reuse old status text or average new rates with the last run.
        self._role_states.clear()
        self._last_roles.clear()
        self._fwd_samples.clear()
        self._fwd_rates.clear()
        self._known_ids = None
        self._set_running_ui(True)
        self._append_log("Gateway started")

    def stop_gateway(self):
        if not self._running:
            return
        self.gateway.stop()
        self._set_running_ui(False)
        # Workers close their sockets on their next poll tick; restarting on
        # the same ports instantly can fail with "address in use".
        self.start_btn.setEnabled(False)
        QtCore.QTimer.singleShot(1200, lambda: self.start_btn.setEnabled(not self._running))
        self._append_log("Gateway stopped")

    # ------------------------------------------------------------ refresh
    def refresh_ui(self):
        # Parameter downloads can contain thousands of entries per vehicle.
        # The display uses only the derived telemetry fields.
        vehicles = self.gateway.detected_uavs(include_params=False)
        now = time.time()
        mono = time.monotonic()
        for sid in sorted(vehicles):
            if sid not in self._route_switches:
                self._ensure_route_row(sid)   # new UAVs get routes even while hidden
        if self.compact_bar.isVisible():
            self.compact_bar.set_data(self._running, self._compact_rows(vehicles))
        if not self.isVisible() or self.isMinimized():
            return
        ids = tuple(sorted(vehicles))
        if ids != self._known_ids:
            self._known_ids = ids
            self._sync_id_combos(ids)
        try:
            feeds = self.gateway.follow_feed_status()
        except Exception:
            feeds = {}

        self.fleet.sync(ids)
        for sid, v in vehicles.items():
            leader = vehicles.get(v.leader_sysid) if v.leader_sysid else None
            feed = feeds.get(int(sid))
            if leader is None and feed is not None:
                leader = vehicles.get(feed[0])
            self.fleet.cards[sid].update_vehicle(v, self._role_states.get(sid, ""), feed, now, leader)
        self.fleet.set_selected(self._selected_sysid)
        n = len(vehicles)
        _set_chip(self.fleet_chip, f"\u25CF {n} UAV{'s' if n != 1 else ''}", "violet" if n else "")

        self._update_routes(vehicles, mono)
        reference = self.plot.set_vehicles(vehicles, now)
        _set_chip(self.plot_ref_chip, reference or "NO FIX", "accent" if reference else "")
        self._update_leader_hint(vehicles)
        self._update_core(mono)
        links = self._update_inputs_status(vehicles, now)
        self._update_footer(feeds, links)
        self._auto_size_workspace()

    def _update_routes(self, vehicles, mono):
        with self.gateway._route_lock:
            routes = {int(sid): list(values) for sid, values in self.gateway.routes.items()}
        try:
            clients = self.gateway.gcs_client_list()
        except Exception:
            clients = {}
        enabled = 0
        roles_changed = False
        try:
            route_counts = self.gateway.route_forwarded_counts()
        except Exception:
            route_counts = {}
        forwarded_by_sid = {}
        for key, count in route_counts.items():
            sid = key[0]
            forwarded_by_sid[sid] = forwarded_by_sid.get(sid, 0) + count
        max_clients = int(getattr(self.gateway, "gcs_max_clients", 1))
        for sid in self._route_sids:
            is_all = sid == ALL_UAVS_SYSID
            v = None if is_all else vehicles.get(sid)
            role = str(v.role) if v is not None and v.role else ""
            if self._last_roles.get(sid) != role:
                self._last_roles[sid] = role
                roles_changed = True
            tone = _role_tone(role)
            if is_all:
                self._set_cell(sid, 0, "ALL", "accent")
                count = len(vehicles)
                self._set_cell(sid, 1, f"All UAVs ({count})" if count else "All UAVs", "",
                               "Every UAV on one Mission Planner UDPCl link; commands go to the "
                               "UAV selected in Mission Planner (target_system).")
            else:
                self._set_cell(sid, 0, str(sid), tone)
                show_role = role and role.lower() != "unknown"
                self._set_cell(sid, 1, f"UAV {sid}" + (f"  \u00B7  {role}" if show_role else ""), "")
            primary = (routes.get(sid) or [None])[0]
            if primary is None or not primary.enabled:
                if sid in self._route_errors:
                    status, status_tone, tip = "\u25CF " + self._route_errors[sid], "danger", self._route_errors[sid]
                else:
                    status, status_tone = "\u25CF Disabled", "faint"
                    tip = ("Route off: Mission Planner receives nothing on this port."
                           if is_all else "Route off: Mission Planner receives nothing for this SYSID.")
            else:
                enabled += 1
                key = (sid, str(primary.host), int(primary.port))
                if key in clients:
                    peers = clients[key]
                    if peers:
                        names = ", ".join(f"{peer[0]}:{peer[1]}" for peer, _age in peers)
                        if len(peers) == 1:
                            status = f"\u25CF Connected  {names}"
                        else:
                            status = f"\u25CF {len(peers)} clients  {names}"
                        status_tone = "success"
                        tip = "\n".join(
                            f"Mission Planner UDPCl client {peer[0]}:{peer[1]}, last heard {age:.1f} s ago"
                            for peer, age in peers
                        ) + (f"\n{len(peers)} of {max_clients} Mission Planners on this port "
                             "(MAVLINK_GCS_MAX_CLIENTS).")
                    else:
                        bind = Gateway._gcs_bind_host(primary.host)
                        status, status_tone = f"\u25CF Waiting for client  ({bind}:{primary.port})", "warning"
                        tip = (f"Listening. In Mission Planner choose UDPCl and connect to this PC, "
                               f"port {primary.port}. Up to {max_clients} Mission Planners can share it.")
                elif self._running:
                    status, status_tone = "\u25CF Waiting for telemetry", "warning"
                    tip = ("The route listener opens with the first frame from any UAV."
                           if is_all else "The route listener opens with the first frame from this UAV.")
                else:
                    status, status_tone, tip = "\u25CF Gateway stopped", "faint", "START the gateway to open this route."
            self._set_cell(sid, 5, status, status_tone, tip)

            # Frames actually sent on this row's routes (each client counts).
            forwarded = forwarded_by_sid.get(sid, 0)
            sample = self._fwd_samples.get(sid)
            rate = self._fwd_rates.get(sid)
            if sample is not None and mono - sample[1] > 0.2:
                instant = max(0.0, (forwarded - sample[0]) / (mono - sample[1]))
                rate = instant if rate is None else 0.5 * rate + 0.5 * instant
                self._fwd_rates[sid] = rate
            if sample is None or mono - sample[1] > 0.2:
                self._fwd_samples[sid] = (forwarded, mono)
            live = primary is not None and primary.enabled and self._running and rate is not None
            self._set_cell(sid, 6, f"{rate:.1f}/s" if live else "-", "",
                           f"{forwarded:,} frames sent to Mission Planner")
        _set_chip(self.routes_chip, f"{enabled} ROUTE{'S' if enabled != 1 else ''}", "accent" if enabled else "")
        if roles_changed:
            self._update_local_gcs_hint()

    def _update_footer(self, feeds, links):
        t = THEME.t
        rs = dict(self.gateway.receive_stats)
        fs = dict(self.gateway.forward_stats)
        received = int(rs.get("received", 0))
        lost = int(rs.get("sequence_lost", 0))
        loss = Gateway._loss_percent(received, lost)
        loss_tone = "" if not received else ("success" if loss < 1.0 else ("warning" if loss < 5.0 else "danger"))
        dropped = sum(int(fs.get(key, 0)) for key in ("source_dropped", "loop_dropped", "rate_limited"))
        live = [feed for feed in feeds.values() if feed[1] <= 3.0]
        if any(feed[1] > 3.0 for feed in feeds.values()):
            feed_text, feed_tone = "STALLED", "danger"
        elif live:
            rates = [feed[2] for feed in live if feed[2]]
            feed_text, feed_tone = (f"{min(rates):.0f} Hz" if rates else "OK"), "success"
        else:
            feed_text, feed_tone = "-", ""

        def item(label, value, tone=""):
            return f'{label} <b style="color:{t[tone] if tone else t["text"]}">{value}</b>'

        sep = "&nbsp;&nbsp;\u00B7&nbsp;&nbsp;"
        stats = sep.join((
            item("RX", f"{received:,}"),
            item("Lost", f"{lost:,} ({loss:.2f}%)", loss_tone),
            item("Forwarded", f"{int(fs.get('forwarded', 0)):,}"),
            item("Follow feed", feed_text, feed_tone),
            item("Duplicates", f"{int(fs.get('duplicate_dropped', 0)):,}"),
            item("Dropped", f"{dropped:,}"),
        ))
        link_html = "&nbsp;&nbsp;&nbsp;".join(
            f'<span style="color:{t[tone] if tone else t["faint"]}">\u25CF</span> {html.escape(label)} '
            f'<b style="color:{t[tone] if tone else t["muted"]}">{state}</b>'
            for label, state, tone in links
        )
        state = "RUNNING" if self._running else "STOPPED"
        tip = (
            f"{state}\nreceived={rs.get('received', 0)}  sequence-lost={rs.get('sequence_lost', 0)}  "
            f"out-of-order={rs.get('sequence_out_of_order', 0)}\n"
            f"forwarded={fs.get('forwarded', 0)}  follow-pos={fs.get('follow_forwarded', 0)}  "
            f"follow-coalesced={fs.get('follow_coalesced', 0)}\n"
            f"duplicates={fs.get('duplicate_dropped', 0)}  source-dropped={fs.get('source_dropped', 0)}  "
            f"loop-dropped={fs.get('loop_dropped', 0)}  rate-limited={fs.get('rate_limited', 0)}\n"
            f"from Mission Planner: dropped={fs.get('gcs_dropped', 0)}  "
            f"backlog-dropped={fs.get('gcs_backlog_dropped', 0)}  "
            f"to Mission Planner send-errors={fs.get('gcs_send_errors', 0)}"
        )
        self.footer.set_content(stats, link_html, tip)

    # ----------------------------------------------------------- logging
    def _append_log(self, text):
        stamp = time.strftime("%H:%M:%S")
        text = str(text)
        self.console.append(stamp, text)
        self._write_event_log(f"[{stamp}] {text}")

    def _write_event_log(self, line):
        """MAVLINK_ROUTER_EVENT_LOG: one line-buffered handle (launchers read it live)."""
        if not self._event_log_path:
            return
        if self._event_log is None:
            try:
                self._event_log = open(self._event_log_path, "a", encoding="utf-8", buffering=1)
            except OSError:
                return
        try:
            self._event_log.write(line + "\n")
        except (OSError, ValueError):
            self._close_event_log()

    def _close_event_log(self):
        handle, self._event_log = self._event_log, None
        if handle is not None:
            try:
                handle.close()
            except OSError:
                pass

    @QtCore.Slot(dict)
    def _on_gateway_event(self, ev):
        kind = ev.get("kind")
        sid = ev.get("sysid")
        if kind in {"role_status", "role_verified", "role_failed"} and sid is None:
            self._append_log(str(ev))
            return
        if kind == "log":
            self._append_log(ev.get("text", ""))
        elif kind == "role_status":
            self._role_states[int(sid)] = ev.get("text", ev.get("state", ""))
            self._append_log(f"SYSID {sid}: {self._role_states[int(sid)]}")
        elif kind == "role_verified":
            role = str(ev.get("role", "")).upper()
            leader = ev.get("leader_sysid", 0)
            suffix = f" -> leader {leader}" if role == "FOLLOWER" else ""
            self._role_states[int(sid)] = f"VERIFIED {role}{suffix}"
            self._append_log(
                f"SYSID {sid}: VERIFIED {role}{suffix} in {float(ev.get('elapsed', 0.0)):.1f}s"
            )
        elif kind == "role_failed":
            self._role_states[int(sid)] = "FAILED: " + str(ev.get("reason", "unknown"))
            self._append_log(f"SYSID {sid}: {self._role_states[int(sid)]}")
        elif kind == "swarm_status":
            # Reflect the follow action state on the UAV card so the operator
            # can see progress after START FOLLOW / NO-MISSION UAVs.
            state = str(ev.get("state", "")).strip()
            if sid is not None and state in {
                "follow_commanded", "armed", "follow_ready", "follow_confirmed",
                "climbing", "takeoff_complete",
            }:
                labels = {
                    "follow_commanded": "FOLLOW commanded; waiting for heartbeat",
                    "armed": "ARMED; waiting for FOLLOW",
                    "follow_ready": "FOLLOW ready",
                    "follow_confirmed": "FOLLOW confirmed",
                    "climbing": "Taking off; FOLLOW after the climb",
                    "takeoff_complete": "Takeoff complete; preparing FOLLOW",
                }
                self._role_states[int(sid)] = labels.get(state, state)
            if sid is None and state == "all_armed":
                self._append_log(
                    f"SWARM: all armed and airborne (leader {ev.get('leader')}, "
                    f"followers {ev.get('followers')}); verifying FOLLOW readiness"
                )
            elif sid is not None and state in {"climbing", "takeoff_complete"}:
                alt = ev.get("altitude")
                alt_text = "" if alt is None else f" at {float(alt):.1f} m"
                self._append_log(
                    f"SYSID {sid}: {state}{alt_text} "
                    f"(target {float(ev.get('target_altitude', 0.0)):g} m)"
                )
            else:
                self._append_log(
                    f"SYSID {sid}: {state}" if sid is not None else str(ev)
                )
        elif kind in {"automation", "arm_failed", "takeoff_failed", "mission_start_failed",
                      "mission_upload", "role_loaded", "command_failed", "swarm_plan",
                      "swarm_started", "swarm_ready", "swarm_failed", "follow_profile",
                      "follow_profile_failed", "follow_telemetry", "follow_stopped",
                      "follow_stop_requested", "follow_stop_failed", "flight_check",
                      "mission_failed", "land_pending", "startup_role"}:
            if kind == "flight_check" and sid is not None:
                status = ev.get("status", {}) or {}
                alt = status.get("alt")
                alt_text = "n/a" if alt is None else f"{float(alt):.1f} m"
                reasons = "; ".join(status.get("reasons", []) or []) or "ok"
                self._append_log(
                    f"Flight check SYSID {sid}: mode={status.get('mode')} "
                    f"armed={status.get('armed')} alt={alt_text} -> {reasons}"
                )
            elif kind == "land_pending":
                self._append_log(
                    f"AUTO LAND: SYSID {ev.get('sysids')} - {ev.get('reason', 'still flying')}; "
                    "check them in Mission Planner"
                )
            elif kind == "swarm_ready":
                self._append_log(
                    f"SWARM READY: followers {ev.get('followers')} confirmed in FOLLOW "
                    f"behind leader {ev.get('leader')}"
                )
            elif sid is None:
                if kind == "swarm_failed":
                    self._append_log("SWARM FAILED: " + str(ev.get("reason", ev)))
                else:
                    self._append_log(str(ev))
            elif kind == "startup_role":
                self._append_log(
                    f"SYSID {sid}: startup role {str(ev.get('role', '')).upper()} "
                    f"{'accepted' if ev.get('accepted') else 'NOT started'}"
                )
            elif kind.endswith("failed"):
                details = ev.get("reason") or "; ".join(ev.get("diagnostics", {}).get("reasons", []))
                self._append_log(f"SYSID {sid}: {kind} - {details or 'see diagnostics'}")
            else:
                self._append_log(f"SYSID {sid}: {kind} {ev.get('state', '')}".strip())

    def closeEvent(self, event):
        self._save_layout()
        self.timer.stop()
        try:
            self.compact_bar.close()
        except Exception:
            pass
        try:
            self.gateway.stop()
        finally:
            self._close_event_log()
            event.accept()


def _saved_theme():
    """Theme for this launch: saved GUI choice, else MAVLINK_ROUTER_THEME, else dark."""
    candidates = []
    try:
        candidates.append(str(QtCore.QSettings().value("ui/theme", "") or ""))
    except Exception:
        pass
    candidates.append(os.environ.get("MAVLINK_ROUTER_THEME", ""))
    for value in candidates:
        value = value.strip().lower()
        if value in {"dark", "light"}:
            return value
    return "dark"


def _theme_palette():
    """QPalette from the active tokens, for native parts QSS does not cover."""
    t = THEME.t
    P = QtGui.QPalette
    R = P.ColorRole
    palette = P()
    colors = {
        R.Window: t["bg"], R.WindowText: t["text"], R.Base: t["field"],
        R.AlternateBase: t["surface_alt"], R.Text: t["text"], R.PlaceholderText: t["faint"],
        R.Button: t["tile"], R.ButtonText: t["text"], R.ToolTipBase: t["elevated"],
        R.ToolTipText: t["text"], R.Highlight: t["accent"], R.HighlightedText: t["on_accent"],
        R.BrightText: t["text"], R.Link: t["accent"], R.Light: t["border_strong"],
        R.Midlight: t["border"], R.Mid: t["muted"], R.Dark: t["bg"], R.Shadow: "#000000",
    }
    for role, value in colors.items():
        palette.setColor(role, QtGui.QColor(value))
    disabled = P.ColorGroup.Disabled
    for role in (R.WindowText, R.Text, R.ButtonText):
        palette.setColor(disabled, role, QtGui.QColor(t["faint"]))
    return palette


def _apply_theme(app, theme=None):
    """Dark or light console theme (Fusion + palette + stylesheet); safe at runtime."""
    theme = (theme or _saved_theme()).strip().lower()
    if theme not in THEME_TOKENS:
        theme = "dark"
    if not THEME.fonts_resolved:
        _resolve_fonts()
    THEME.name = theme
    THEME.t = dict(THEME_TOKENS[theme])
    app.setStyle("Fusion")
    app.setPalette(_theme_palette())
    font = QtGui.QFont(THEME.ui_font)
    font.setPixelSize(13)
    app.setFont(font)
    app.setStyleSheet(_build_qss())


def main():
    if not QT_AVAILABLE:
        raise SystemExit(
            "PySide6 is required for the GUI; install it with "
            "'py -m pip install PySide6'. For headless use, import Gateway from MAVLink_Router."
        )
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationVersion(BUILD_VERSION)
    app.setOrganizationName(APP_ORGANIZATION)
    _apply_theme(app)
    app.setWindowIcon(_app_icon())
    win = Main()
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
