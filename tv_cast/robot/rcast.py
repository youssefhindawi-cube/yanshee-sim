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
    def probe(ip):
        if tcp_open(ip, 8001):
            with lock:
                found.append(ip)
    th = []
    for t in targets:
        x = threading.Thread(target=probe, args=(t,)); x.start(); th.append(x)
        if len(th) >= 200:
            for y in th:
                y.join()
            th = []
    for y in th:
        y.join()
    for ip in sorted(found):
        if is_samsung_tv(ip):
            return ip
    return None

def send_wol(mac):
    """Send a Wake-on-LAN magic packet to the MAC (broadcast)."""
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

def resolve_target(args):
    """Work out the TV's IP, waking it first if asked. Returns an IP string or exits."""
    deadline = time.time() + max(0, args.wait)
    # optional wake
    if args.wake_mac:
        print("waking TV %s ..." % args.wake_mac, flush=True)
        send_wol(args.wake_mac)
    # a concrete IP was given and it answers -> use it
    if args.tv != "auto":
        if tcp_open(args.tv, 8001) or tcp_open(args.tv, 9197):
            return args.tv
        # given IP is not up (yet); fall through to discovery/wait
    # discover, retrying until the wait deadline (covers a TV still booting)
    while True:
        if args.wake_mac:
            send_wol(args.wake_mac)
        ip = discover_tv()
        if ip:
            return ip
        if time.time() >= deadline:
            if args.tv != "auto":
                print("TV not found; using the address given: %s" % args.tv, flush=True)
                return args.tv
            sys.exit("No Samsung TV found on the network (is it on?).")
        time.sleep(4)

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

def main():
    global FILE
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--tv", default="auto", help='TV IP, or "auto" to discover it (default)')
    ap.add_argument("--wake-mac", default="", help="send Wake-on-LAN to this MAC first and wait for the TV")
    ap.add_argument("--wait", type=int, default=60, help="seconds to wait for the TV to appear (default 60)")
    ap.add_argument("--port", type=int, default=8808)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--daemon", action="store_true")
    ap.add_argument("--log", default=os.path.expanduser("~/rcast.log"))
    a = ap.parse_args()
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
