#!/usr/bin/env python3
# tv-pair - pair the robot with a Samsung TV so it can auto-wake and cast to it.
#
# One command: scans the network for a Samsung TV, connects to it, triggers the
# "Allow" prompt ON THE TV (you approve it), captures the token, and saves it so
# the caster (rcast.py) can wake the TV from standby and cast to it.
#
# Python 3.5 compatible, standard library only (runs on the Yanshee / Raspbian Stretch).
#
# Usage:
#   tv-pair.py                 # scan, pick the TV, pair, save
#   tv-pair.py --tv 192.168.1.6
#   tv-pair.py --name YansheeRobot --wait 60
#   tv-pair.py --test          # after pairing, verify the saved token wakes the TV
import sys, os, re, ssl, json, base64, struct, socket, threading, time, ipaddress, urllib.request, argparse, html

DEFAULT_NAME = "YansheeRobot"   # MUST match WAKE_NAME in rcast.py so the token is reused for waking
TOKEN_FILE = os.path.expanduser("~/.tv-token")
INFO_FILE = os.path.expanduser("~/.tv-cast.json")
SKIP_IFACES = ("docker", "br-", "veth", "virbr", "tailscale", "lo")

# ---------------------------------------------------------------- discovery

def interfaces():
    out = os.popen("ip -o -4 addr show scope global 2>/dev/null").read()
    res = []
    for line in out.splitlines():
        m = re.search(r"\d+:\s+(\S+)\s+inet\s+([0-9.]+)/(\d+)", line)
        if m and not m.group(1).startswith(SKIP_IFACES):
            res.append((m.group(1), m.group(2), int(m.group(3))))
    return res

def tcp_open(ip, port, timeout=0.6):
    s = socket.socket(); s.settimeout(timeout)
    try:
        return s.connect_ex((ip, port)) == 0
    except Exception:
        return False
    finally:
        s.close()

def http_get(url, timeout=3):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.read().decode("utf-8", "ignore")
    except Exception:
        return None

def samsung_info(ip):
    body = http_get("http://%s:8001/api/v2/" % ip)
    if not body:
        return None
    try:
        d = json.loads(body).get("device", {})
    except Exception:
        return None
    if not (d.get("modelName") or "samsung" in (d.get("type", "") + d.get("name", "")).lower()):
        return None
    return {"ip": ip, "model": html.unescape(d.get("modelName") or ""),
            "name": html.unescape(d.get("name") or ""),
            "mac": (d.get("wifiMac") or "").upper(), "power": d.get("PowerState") or ""}

def ssdp_renderers(local_ip, timeout=4):
    hits = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except Exception:
            pass
        s.bind(("", 1900))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                     struct.pack("4s4s", socket.inet_aton("239.255.255.250"), socket.inet_aton(local_ip)))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(local_ip))
        s.settimeout(1)
        for _ in range(2):
            s.sendto(('M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\n'
                      'MAN: "ssdp:discover"\r\nMX: 2\r\n'
                      'ST: urn:schemas-upnp-org:device:MediaRenderer:1\r\n\r\n').encode(),
                     ("239.255.255.250", 1900))
        end = time.time() + timeout
        while time.time() < end:
            try:
                d, a = s.recvfrom(4096)
                if d.startswith(b"HTTP/1.1 200"):
                    hits.add(a[0])
            except socket.timeout:
                continue
        s.close()
    except Exception:
        pass
    return hits

def scan_tvs():
    print("Scanning the network for Samsung TVs ...", flush=True)
    candidates = set()
    for _, ip, pfx in interfaces():
        candidates |= ssdp_renderers(ip)
    targets = []
    for _, ip, pfx in interfaces():
        try:
            net = ipaddress.ip_network("%s/%d" % (ip, pfx), strict=False)
            if net.num_addresses <= 1024:
                targets += [str(h) for h in net.hosts()]
        except Exception:
            pass
    # bounded worker pool (the Pi cannot spawn hundreds of threads at once)
    lock = threading.Lock()
    idx = [0]
    def worker():
        while True:
            with lock:
                i = idx[0]; idx[0] += 1
            if i >= len(targets):
                return
            ip = targets[i]
            if tcp_open(ip, 8001):
                with lock:
                    candidates.add(ip)
    workers = [threading.Thread(target=worker) for _ in range(40)]
    for w in workers:
        w.start()
    for w in workers:
        w.join()
    tvs = []
    for ip in sorted(candidates, key=lambda s: tuple(int(p) for p in s.split("."))):
        info = samsung_info(ip)
        if info:
            tvs.append(info)
    return tvs

# ---------------------------------------------------------------- websocket (proven)

def ws_frame(payload, opcode=0x1):
    hdr = bytearray([0x80 | opcode])
    n = len(payload)
    mask = os.urandom(4)
    if n < 126:
        hdr.append(0x80 | n)
    elif n < 65536:
        hdr.append(0x80 | 126); hdr += struct.pack(">H", n)
    else:
        hdr.append(0x80 | 127); hdr += struct.pack(">Q", n)
    hdr += mask
    return bytes(hdr) + bytes(payload[i] ^ mask[i % 4] for i in range(n))

def ws_open(ip, name, token, timeout=8):
    raw = socket.create_connection((ip, 8002), timeout=timeout)
    ctx = ssl.SSLContext(ssl.PROTOCOL_SSLv23)
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE
    sock = ctx.wrap_socket(raw, server_hostname=ip)
    path = "/api/v2/channels/samsung.remote.control?name=%s" % base64.b64encode(name.encode()).decode()
    if token:
        path += "&token=%s" % token
    key = base64.b64encode(os.urandom(16)).decode()
    sock.sendall((("GET %s HTTP/1.1\r\nHost: %s:8002\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                   "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n") % (path, ip, key)).encode())
    sock.settimeout(timeout)
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(1024)
        if not chunk:
            raise IOError("no handshake response")
        data += chunk
    if b"101" not in data.split(b"\r\n", 1)[0]:
        raise IOError("upgrade refused")
    return sock, data.split(b"\r\n\r\n", 1)[1]

def ws_next_frame(sock, buf, deadline):
    """Return (opcode, payload, buf) for the next complete frame, or (None, None, buf) on timeout."""
    def pull(need):
        nonlocal buf
        while len(buf) < need:
            if time.time() >= deadline:
                raise socket.timeout()
            sock.settimeout(max(0.5, deadline - time.time()))
            d = sock.recv(2048)
            if not d:
                raise IOError("closed")
            buf += d
    try:
        pull(2)
        op = buf[0] & 0x0f
        ln = buf[1] & 0x7f
        hl = 2
        if ln == 126:
            pull(4); ln = struct.unpack(">H", buf[2:4])[0]; hl = 4
        elif ln == 127:
            pull(10); ln = struct.unpack(">Q", buf[2:10])[0]; hl = 10
        pull(hl + ln)
        payload = buf[hl:hl + ln]
        buf = buf[hl + ln:]
        return op, payload, buf
    except (socket.timeout, IOError):
        return None, None, buf

def pair(ip, name, wait):
    """Connect as `name` (no token); the TV prompts, you approve, and it returns a token."""
    sock, buf = ws_open(ip, name, "", timeout=10)
    deadline = time.time() + wait
    try:
        while time.time() < deadline:
            op, payload, buf = ws_next_frame(sock, buf, deadline)
            if op is None:
                continue
            if op == 0x9:                      # ping -> pong (keep the session alive while you approve)
                sock.sendall(ws_frame(payload, 0xA))
                continue
            if op == 0x8:                      # close
                break
            if op != 0x1:
                continue
            try:
                msg = json.loads(payload.decode("utf-8", "ignore"))
            except Exception:
                continue
            ev = msg.get("event")
            if ev == "ms.channel.unauthorized":
                raise IOError("you pressed Deny (or the TV denied the connection)")
            if ev == "ms.channel.connect":
                token = (msg.get("data") or {}).get("token")
                if token:
                    return str(token)
                # connected but no token (already-trusted client): keep waiting briefly for one
    finally:
        try:
            sock.close()
        except Exception:
            pass
    return ""

def wake(ip, name, token, hold=12):
    """Send KEY_POWER with the saved token; returns True if a key was sent."""
    try:
        sock, buf = ws_open(ip, name, token, timeout=8)
    except Exception:
        return False
    KEY = (b'{"method":"ms.remote.control","params":{"Cmd":"Click",'
           b'"DataOfCmd":"KEY_POWER","Option":"false","TypeOfRemote":"SendRemoteKey"}}')
    sent = False
    deadline = time.time() + hold
    try:
        while time.time() < deadline:
            op, payload, buf = ws_next_frame(sock, buf, deadline)
            if op == 0x9:
                sock.sendall(ws_frame(payload, 0xA))
            elif op == 0x1 and not sent:
                sock.sendall(ws_frame(KEY)); sent = True
            elif op is None and not sent:
                sock.sendall(ws_frame(KEY)); sent = True
            if tcp_open(ip, 9197):
                break
        sock.close()
    except Exception:
        try:
            sock.close()
        except Exception:
            pass
    return sent

# ---------------------------------------------------------------- main

def choose_tv(tvs):
    if len(tvs) == 1:
        return tvs[0]
    print("\nMultiple TVs found:")
    for i, t in enumerate(tvs, 1):
        print("  %d) %s  %s  (%s)" % (i, t["ip"], t["name"] or "?", t["model"] or "?"))
    while True:
        try:
            sel = input("Pick a TV number: ").strip()
        except EOFError:
            return tvs[0]
        if sel.isdigit() and 1 <= int(sel) <= len(tvs):
            return tvs[int(sel) - 1]

def save_info(tv, name, token_file, info_file):
    try:
        with open(token_file, "w") as f:
            f.write(tv.get("token", ""))
        os.chmod(token_file, 0o600)
    except Exception as e:
        print("warning: could not write %s (%s)" % (token_file, e))
    try:
        rec = {"ip": tv["ip"], "mac": tv.get("mac", ""), "name": tv.get("name", ""),
               "model": tv.get("model", ""), "client": name, "paired_at": int(time.time())}
        with open(info_file, "w") as f:
            json.dump(rec, f)
    except Exception:
        pass

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tv", default="", help="TV IP (skip scanning)")
    ap.add_argument("--name", default=DEFAULT_NAME, help="client name shown on the TV prompt")
    ap.add_argument("--wait", type=int, default=60, help="seconds to wait for you to approve")
    ap.add_argument("--token-file", default=TOKEN_FILE, help="where to save the token (default ~/.tv-token)")
    ap.add_argument("--info-file", default=INFO_FILE, help="where to save the TV info (default ~/.tv-cast.json)")
    ap.add_argument("--test", action="store_true", help="after pairing, verify the token can wake the TV")
    a = ap.parse_args()

    if a.tv:
        info = samsung_info(a.tv)
        if not info:
            sys.exit("No Samsung TV answered at %s (is it on and on this network?)." % a.tv)
        tv = info
    else:
        tvs = scan_tvs()
        if not tvs:
            sys.exit("No Samsung TV found. Check the TV is on and on the same network, then try again.")
        tv = choose_tv(tvs)

    print("\nTV: %s  (%s, %s)  power=%s" % (tv["ip"], tv.get("name") or "?", tv.get("model") or "?", tv.get("power") or "?"))
    # The pairing prompt shows on the TV screen, so the TV must be ON (not in standby).
    if not tcp_open(tv["ip"], 9197):
        print("The TV is in standby. Turn it ON (screen on) so it can show the 'Allow' prompt.")
        print("Waiting up to 90s for the TV to come on ...", flush=True)
        t0 = time.time()
        while time.time() - t0 < 90:
            if tcp_open(tv["ip"], 9197):
                break
            time.sleep(2)
        if not tcp_open(tv["ip"], 9197):
            sys.exit("TV is still off. Turn it on and run this again.")
        print("TV is on.", flush=True)
    print("Pairing as '%s'." % a.name)
    print(">>> APPROVE the 'Allow %s' prompt that appears ON THE TV (within %ds). <<<" % (a.name, a.wait), flush=True)
    try:
        token = pair(tv["ip"], a.name, a.wait)
    except Exception as e:
        sys.exit("Pairing failed: %s" % e)
    if not token:
        sys.exit("Pairing failed: no token received (prompt not approved in time, or already paired).")
    tv["token"] = token
    save_info(tv, a.name, a.token_file, a.info_file)
    print("\nPAIRED. Token saved to %s" % a.token_file)
    print("TV info saved to %s" % a.info_file)
    print("The robot can now wake this TV from standby and cast to it:")
    print("  sudo systemctl start rcast-slideshow      (or: python3 ~/rcast.py <video> --tv auto)")

    if a.test:
        print("\n--test: checking the token can talk to the TV ...", flush=True)
        if tcp_open(tv["ip"], 9197):
            print("TV is already on; the token/wake path is ready (not toggling an on TV).")
        else:
            ok = wake(tv["ip"], a.name, token)
            time.sleep(6)
            on = tcp_open(tv["ip"], 9197)
            print("wake sent=%s, TV turned on=%s" % (ok, on))

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\ncancelled")
