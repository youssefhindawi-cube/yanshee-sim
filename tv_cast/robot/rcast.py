#!/usr/bin/env python3
# rcast - minimal DLNA video caster, Python 3.5 compatible (for the Yanshee / Raspbian Stretch).
# Serves one video file over HTTP and tells the TV to play it; --loop repeats it.
#
# Finds the TV by itself: with --tv auto (the default) it discovers the Samsung TV on the
# network, so a changed DHCP address does not matter. With --wake-mac it first sends a
# Wake-on-LAN packet and waits for the TV to come up (needs the TV's network-standby /
# "Power On with Mobile" setting enabled).
import sys, os, re, socket, threading, time, html, argparse, urllib.request, ipaddress, struct, json
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

AVT = "urn:schemas-upnp-org:service:AVTransport:1"
FILE = None

class TServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

def local_ip(host):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9197)); return s.getsockname()[0]
    except Exception:
        return "0.0.0.0"
    finally:
        s.close()

# ---------- TV discovery / wake ----------

def tcp_open(ip, port, timeout=0.6):
    s = socket.socket(); s.settimeout(timeout)
    try:
        return s.connect_ex((ip, port)) == 0
    except Exception:
        return False
    finally:
        s.close()

def is_samsung_tv(ip):
    try:
        with urllib.request.urlopen("http://%s:8001/api/v2/" % ip, timeout=3) as r:
            body = r.read().decode("utf-8", "ignore")
        import json
        d = json.loads(body).get("device", {})
        return bool(d.get("modelName") or "samsung" in (d.get("type", "") + d.get("name", "")).lower())
    except Exception:
        return False

def iface_subnets():
    out = os.popen("ip -o -4 addr show scope global 2>/dev/null").read()
    nets = []
    for line in out.splitlines():
        m = re.search(r"\d+:\s+(\S+)\s+inet\s+([0-9.]+)/(\d+)", line)
        if not m:
            continue
        iface, ip, pfx = m.group(1), m.group(2), int(m.group(3))
        if iface.startswith(("docker", "br-", "veth", "virbr", "tailscale", "lo")):
            continue
        nets.append((ip, int(pfx)))
    return nets

def discover_tv(timeout=6):
    """Return the current IP of a Samsung TV on the network, or None."""
    # 1) SSDP M-SEARCH for media renderers, then confirm via port 8001.
    hits = set()
    for ip, pfx in iface_subnets():
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except Exception:
                pass
            s.bind(("", 1900))
            import struct
            s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                         struct.pack("4s4s", socket.inet_aton("239.255.255.250"), socket.inet_aton(ip)))
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ip))
            s.settimeout(1)
            for _ in range(2):
                s.sendto(('M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\n'
                          'MAN: "ssdp:discover"\r\nMX: 2\r\n'
                          'ST: urn:schemas-upnp-org:device:MediaRenderer:1\r\n\r\n').encode(),
                         ("239.255.255.250", 1900))
            end = time.time() + min(3, timeout)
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
    for ip in sorted(hits):
        if is_samsung_tv(ip):
            return ip
    # 2) Fallback: probe port 8001 across the local subnet(s).
    targets = []
    for ip, pfx in iface_subnets():
        try:
            net = ipaddress.ip_network("%s/%d" % (ip, pfx), strict=False)
            if net.num_addresses <= 1024:
                targets += [str(h) for h in net.hosts()]
        except Exception:
            pass
    found = []
    lock = threading.Lock()
    idx = [0]
    def worker():
        while True:
            with lock:
                i = idx[0]; idx[0] += 1
            if i >= len(targets):
                return
            if tcp_open(targets[i], 8001):
                with lock:
                    found.append(targets[i])
    workers = [threading.Thread(target=worker) for _ in range(40)]
    for w in workers:
        w.start()
    for w in workers:
        w.join()
    for ip in sorted(found):
        if is_samsung_tv(ip):
            return ip
    return None

def send_wol(mac):
    """Send a Wake-on-LAN magic packet to the MAC (broadcast). Samsung TVs often ignore it."""
    mac = re.sub(r"[^0-9a-fA-F]", "", mac)
    if len(mac) != 12:
        return
    packet = b"\xff" * 6 + bytes.fromhex(mac) * 16
    for dest in ("255.255.255.255", "<broadcast>"):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.sendto(packet, (dest, 9))
            s.sendto(packet, (dest, 7))
            s.close()
        except Exception:
            pass

WAKE_NAME = "YansheeRobot"   # the robot's own client name for the Samsung remote API

def _ws_frame(payload):
    """A masked client text frame (WebSocket, RFC 6455)."""
    hdr = bytearray([0x81])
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

def _ws_connect(ip, token, name, timeout=8):
    """Open the Samsung remote-control WebSocket. Returns the TLS socket after the HTTP 101."""
    import ssl as _ssl, base64 as _b64
    raw = socket.create_connection((ip, 8002), timeout=timeout)
    ctx = _ssl.SSLContext(_ssl.PROTOCOL_SSLv23)
    ctx.check_hostname = False
    ctx.verify_mode = _ssl.CERT_NONE
    sock = ctx.wrap_socket(raw, server_hostname=ip)
    path = "/api/v2/channels/samsung.remote.control?name=%s" % _b64.b64encode(name.encode()).decode()
    if token:
        path += "&token=%s" % token
    key = _b64.b64encode(os.urandom(16)).decode()
    sock.sendall((("GET %s HTTP/1.1\r\nHost: %s:8002\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n") % (path, ip, key)).encode())
    sock.settimeout(timeout)
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(1024)
        if not chunk:
            raise IOError("ws: no handshake response")
        data += chunk
    if b"101" not in data.split(b"\r\n", 1)[0]:
        raise IOError("ws: upgrade refused")
    sock._ws_buf = data.split(b"\r\n\r\n", 1)[1]  # any bytes already after the headers
    return sock

def _ws_recv_text(sock, overall_timeout=10):
    """Read one server text frame (unmasked) and return its payload bytes, or None on timeout."""
    end = time.time() + overall_timeout
    buf = getattr(sock, "_ws_buf", b"")
    def pull(need):
        nonlocal buf
        while len(buf) < need:
            if time.time() >= end:
                raise socket.timeout()
            sock.settimeout(max(0.5, end - time.time()))
            d = sock.recv(2048)
            if not d:
                raise IOError("closed")
            buf += d
    try:
        pull(2)
        b1, b2 = buf[0], buf[1]
        ln = b2 & 0x7f
        hlen = 2
        if ln == 126:
            pull(4); ln = struct.unpack(">H", buf[2:4])[0]; hlen = 4
        elif ln == 127:
            pull(10); ln = struct.unpack(">Q", buf[2:10])[0]; hlen = 10
        pull(hlen + ln)
        payload = buf[hlen:hlen + ln]
        sock._ws_buf = buf[hlen + ln:]
        return payload
    except (socket.timeout, IOError):
        return None

def _ws_wait_connect(sock, timeout=12):
    """Wait for the ms.channel.connect event; return a token if the TV hands one back, else ''."""
    end = time.time() + timeout
    while time.time() < end:
        p = _ws_recv_text(sock, overall_timeout=max(1, end - time.time()))
        if p is None:
            break
        try:
            msg = json.loads(p.decode("utf-8", "ignore"))
        except Exception:
            continue
        if msg.get("event") == "ms.channel.connect":
            return (msg.get("data") or {}).get("token") or ""
        if msg.get("event") == "ms.channel.unauthorized":
            raise IOError("unauthorized")
    raise IOError("no connect event")

def _ws_ctrl(opcode, payload=b""):
    """A masked client control/text frame."""
    hdr = bytearray([0x80 | opcode])
    n = len(payload)
    mask = os.urandom(4)
    if n < 126:
        hdr.append(0x80 | n)
    else:
        hdr.append(0x80 | 126); hdr += struct.pack(">H", n)
    hdr += mask
    return bytes(hdr) + bytes(payload[i] ^ mask[i % 4] for i in range(n))

def samsung_power_key(ip, token, name=WAKE_NAME, hold=12):
    """Send KEY_POWER over the Samsung WebSocket and hold the session (answering the TV's
    keepalive pings) so the command is processed. Pure stdlib. Returns True if a key was sent."""
    KEY = (b'{"method":"ms.remote.control","params":{"Cmd":"Click",'
           b'"DataOfCmd":"KEY_POWER","Option":"false","TypeOfRemote":"SendRemoteKey"}}')
    try:
        sock = _ws_connect(ip, token, name, timeout=8)
    except Exception:
        return False
    sent = False
    buf = getattr(sock, "_ws_buf", b"")
    end = time.time() + hold
    try:
        while time.time() < end:
            sock.settimeout(1.5)
            try:
                buf += sock.recv(2048)
            except socket.timeout:
                pass
            # parse whole frames out of buf
            while len(buf) >= 2:
                op = buf[0] & 0x0f
                ln = buf[1] & 0x7f
                hl = 2
                if ln == 126:
                    if len(buf) < 4:
                        break
                    ln = struct.unpack(">H", buf[2:4])[0]; hl = 4
                elif ln == 127:
                    if len(buf) < 10:
                        break
                    ln = struct.unpack(">Q", buf[2:10])[0]; hl = 10
                if len(buf) < hl + ln:
                    break
                payload = buf[hl:hl + ln]; buf = buf[hl + ln:]
                if op == 0x9:              # ping -> pong (keeps the session alive)
                    sock.sendall(_ws_ctrl(0xA, payload))
                elif op == 0x1 and not sent:   # session text -> send the power key
                    sock.sendall(_ws_frame(KEY)); sent = True
            if not sent and time.time() > end - hold + 3:
                sock.sendall(_ws_frame(KEY)); sent = True  # fall back: send anyway after 3s
            if tcp_open(ip, 9197):         # TV finished turning on
                break
        sock.close()
        return sent
    except Exception:
        try:
            sock.close()
        except Exception:
            pass
        return sent

def samsung_pair(ip, name=WAKE_NAME, timeout=60):
    """Pair this client with the TV (TV must be ON; user approves the on-screen prompt).
    Returns the token the TV issues, or ''."""
    try:
        sock = _ws_connect(ip, "", name, timeout=10)
        token = _ws_wait_connect(sock, timeout=timeout)
        sock.close()
        return token
    except Exception as e:
        return ""

def read_token(args):
    if args.wake_token:
        return args.wake_token
    for p in (args.wake_token_file, os.path.expanduser("~/.tv-token")):
        try:
            if p and os.path.isfile(p):
                return open(p).read().strip()
        except Exception:
            pass
    return ""

def wake_tv(ip, args, deadline):
    """If the TV (at ip) is only in standby, wake it and wait for its video player (9197) to come up."""
    if tcp_open(ip, 9197):
        return True  # already fully on
    token = read_token(args)
    print("TV %s is in standby; waking it ..." % ip, flush=True)
    while time.time() < deadline:
        if token:
            samsung_power_key(ip, token)   # the method that actually works on Samsung Tizen
        if args.wake_mac:
            send_wol(args.wake_mac)        # harmless fallback
        for _ in range(5):
            if tcp_open(ip, 9197):
                print("TV is on.", flush=True)
                return True
            time.sleep(2)
    return tcp_open(ip, 9197)

def resolve_target(args):
    """Work out the TV's IP, waking it if it is in standby. Returns an IP string or exits."""
    deadline = time.time() + max(10, args.wait)
    # locate the TV (discovery finds it even in standby, via the port-8001 probe)
    ip = None
    if args.tv != "auto" and (tcp_open(args.tv, 8001) or tcp_open(args.tv, 9197)):
        ip = args.tv
    while ip is None:
        ip = discover_tv()
        if ip is None:
            # nothing answered yet: try a blind wake (WoL) in case it is in deep standby, then retry
            if args.wake_mac:
                send_wol(args.wake_mac)
            if time.time() >= deadline:
                if args.tv != "auto":
                    print("TV not found; using the address given: %s" % args.tv, flush=True)
                    return args.tv
                sys.exit("No Samsung TV found on the network (is it on?).")
            time.sleep(4)
    wake_tv(ip, args, deadline)
    return ip

# ---------- HTTP serving + DLNA control ----------

class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass
    def do_HEAD(self):
        self._serve(True)
    def do_GET(self):
        self._serve(False)
    def _serve(self, head):
        p = FILE
        if not p or not os.path.isfile(p):
            self.send_response(404); self.end_headers(); return
        sz = os.path.getsize(p)
        rng = self.headers.get("Range"); a = 0; b = sz - 1
        if rng:
            m = re.match(r"bytes=(\d+)-(\d*)", rng)
            if m:
                a = int(m.group(1)); b = int(m.group(2)) if m.group(2) else sz - 1
        self.send_response(206 if rng else 200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("contentFeatures.dlna.org",
                         "DLNA.ORG_OP=01;DLNA.ORG_CI=0;DLNA.ORG_FLAGS=01700000000000000000000000000000")
        self.send_header("transferMode.dlna.org", "Streaming")
        self.send_header("Accept-Ranges", "bytes")
        if rng:
            self.send_header("Content-Range", "bytes {}-{}/{}".format(a, b, sz))
        self.send_header("Content-Length", str(b - a + 1))
        self.end_headers()
        if head:
            return
        with open(p, "rb") as f:
            f.seek(a); left = b - a + 1
            while left > 0:
                chunk = f.read(min(262144, left))
                if not chunk:
                    break
                try:
                    self.wfile.write(chunk)
                except Exception:
                    return
                left -= len(chunk)

def soap(tv, action, body):
    env = ('<?xml version="1.0"?><s:Envelope xmlns:s="http://schemas.xmlsoap.org/soap/envelope/" '
           's:encodingStyle="http://schemas.xmlsoap.org/soap/encoding/">'
           '<s:Body><u:{a} xmlns:u="{n}">{b}</u:{a}></s:Body></s:Envelope>').format(a=action, n=AVT, b=body).encode()
    req = urllib.request.Request("http://{}/upnp/control/AVTransport1".format(tv), data=env,
          headers={"Content-Type": 'text/xml; charset="utf-8"', "SOAPACTION": '"{}#{}"'.format(AVT, action)})
    try:
        return urllib.request.urlopen(req, timeout=8).read().decode("utf-8", "ignore")
    except Exception as e:
        return "<err>{}</err>".format(e)

def push(tv, url, title):
    feat = "DLNA.ORG_OP=01;DLNA.ORG_CI=0;DLNA.ORG_FLAGS=01700000000000000000000000000000"
    meta = html.escape(
        '<DIDL-Lite xmlns="urn:schemas-upnp-org:metadata-1-0/DIDL-Lite/" '
        'xmlns:dc="http://purl.org/dc/elements/1.1/" xmlns:upnp="urn:schemas-upnp-org:metadata-1-0/upnp/">'
        '<item id="0" parentID="-1" restricted="1"><dc:title>{t}</dc:title>'
        '<upnp:class>object.item.videoItem</upnp:class>'
        '<res protocolInfo="http-get:*:video/mp4:{f}">{u}</res></item></DIDL-Lite>'.format(
            t=html.escape(title), f=feat, u=html.escape(url)))
    soap(tv, "SetAVTransportURI",
         "<InstanceID>0</InstanceID><CurrentURI>{}</CurrentURI><CurrentURIMetaData>{}</CurrentURIMetaData>".format(
             html.escape(url), meta))
    soap(tv, "Play", "<InstanceID>0</InstanceID><Speed>1</Speed>")

def state(tv):
    m = re.search(r"<CurrentTransportState>([^<]*)", soap(tv, "GetTransportInfo", "<InstanceID>0</InstanceID>"))
    return m.group(1) if m else "?"

def daemonize(logpath):
    if os.fork() > 0:
        os._exit(0)
    os.setsid()
    if os.fork() > 0:
        os._exit(0)
    sys.stdout.flush(); sys.stderr.flush()
    dn = open(os.devnull, "r")
    lf = open(logpath, "a")
    os.dup2(dn.fileno(), 0)
    os.dup2(lf.fileno(), 1)
    os.dup2(lf.fileno(), 2)

def do_pair(args):
    ip = args.tv if args.tv != "auto" and tcp_open(args.tv, 8002) else discover_tv()
    if not ip:
        sys.exit("No TV found to pair with (is it on?).")
    print("Pairing with the TV at %s as '%s'." % (ip, WAKE_NAME), flush=True)
    print("APPROVE the 'Allow' prompt that appears ON THE TV within 60 seconds ...", flush=True)
    token = samsung_pair(ip)
    if not token:
        sys.exit("Pairing failed (prompt not approved, or the TV did not issue a token).")
    path = args.wake_token_file or os.path.expanduser("~/.tv-token")
    with open(path, "w") as f:
        f.write(token)
    try:
        os.chmod(path, 0o600)
    except Exception:
        pass
    print("Paired. Token saved to %s" % path, flush=True)

def main():
    global FILE
    ap = argparse.ArgumentParser()
    ap.add_argument("file", nargs="?")
    ap.add_argument("--tv", default="auto", help='TV IP, or "auto" to discover it (default)')
    ap.add_argument("--wake-mac", default="", help="Wake-on-LAN MAC (fallback; Samsung often ignores it)")
    ap.add_argument("--wake-token", default="", help="Samsung remote-API token, to wake the TV via KEY_POWER")
    ap.add_argument("--wake-token-file", default="", help="file holding the token (default ~/.tv-token)")
    ap.add_argument("--wait", type=int, default=60, help="seconds to wait for the TV to wake/appear (default 60)")
    ap.add_argument("--port", type=int, default=8808)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--daemon", action="store_true")
    ap.add_argument("--pair", action="store_true", help="pair with the TV (TV on; approve the prompt) and save a token")
    ap.add_argument("--log", default=os.path.expanduser("~/rcast.log"))
    a = ap.parse_args()
    if a.pair:
        do_pair(a)
        return
    if not a.file:
        ap.error("a video file is required (or use --pair)")
    FILE = os.path.abspath(a.file)
    if not os.path.isfile(FILE):
        sys.exit("no such file: " + FILE)
    if a.daemon:
        daemonize(a.log)

    tv_ip = resolve_target(a)
    tv = tv_ip + ":9197"
    ip = local_ip(tv_ip)
    srv = TServer(("0.0.0.0", a.port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = "http://{}:{}/{}".format(ip, a.port, urllib.request.quote(os.path.basename(FILE)))
    print("serving {} as {} to TV {}".format(FILE, url, tv), flush=True)
    push(tv, url, os.path.basename(FILE))
    print("pushed to TV; state now: {}".format(state(tv)), flush=True)
    if a.loop:
        time.sleep(8)
        while True:
            if state(tv) in ("STOPPED", "NO_MEDIA_PRESENT", "PAUSED_PLAYBACK"):
                push(tv, url, os.path.basename(FILE))
            time.sleep(5)
    else:
        began = False
        t0 = time.time()
        while time.time() - t0 < 25:
            if state(tv) in ("PLAYING", "TRANSITIONING", "PAUSED_PLAYBACK"):
                began = True
                break
            time.sleep(2)
        if began:
            while True:
                if state(tv) in ("STOPPED", "NO_MEDIA_PRESENT"):
                    break
                time.sleep(3)
        print("playback finished; exiting (played once)", flush=True)
        time.sleep(1)

if __name__ == "__main__":
    main()
