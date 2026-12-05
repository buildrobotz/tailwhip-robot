"""Serve the tuning page from web_ui.ino with a fake robot behind it, to work on the page without the hardware.

    python3 mock_server.py [port]      # then open http://localhost:8765

The page is read out of web_ui.ino on every request, so edit, reload. The fake robot only wobbles a sine wave and
remembers the commands it is sent; it is not the simulator (that is ../../sim.py).
"""
import json, math, os, re, sys, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
T0 = time.time()
S = dict(ctl=0, enabled=0, orient=0, omsg='Chip x points up, y back, z right', battchk=1, dz=0.10, trim=0.0, wnl=21.0, dir=1, edit=0,
         g=[[1.62, 0.37, 0.0, 2.4202, 0.1372, 0.0], [1.791, 0.304, 0.0, 2.086, 0.539, 0.0]])
NAMES = ['kp', 'kd', 'ki', 'kv', 'kx', 'tc']
LOG = []


def sample(n):
    t = n / 50.0
    amp = 1.5 if S['enabled'] else 0.2
    p = S['trim'] + amp * math.sin(2 * math.pi * 0.8 * t) + 0.3 * math.sin(2 * math.pi * 3.1 * t)
    u = 0.25 * math.sin(2 * math.pi * 0.8 * t + 0.6) if S['enabled'] else 0.0
    return [int(t * 1000), round(p, 2), round(amp * 5 * math.cos(2 * math.pi * 0.8 * t), 1), round(u, 3), round(u * 0.5, 3), 0.01, round(u * 0.8 + 0.03, 3)]


def command(c):
    LOG.append(c)
    k, _, a = c.partition(' ')
    try:
        v = float(a)
    except ValueError:
        v = 0.0
    if k in NAMES: S['g'][S['edit']][NAMES.index(k)] = v
    elif k == 'edit': S['edit'] = 1 if a == 'ir' else 0
    elif k in ('dz', 'trim', 'wnl'): S[k] = v
    elif k == 'dir': S['dir'] = -1 if v < 0 else 1
    elif k == 'drive': S['trim'] = S['trim']  # accepted, nothing to show
    elif k == 'ctl': S['ctl'] = int(a == 'rl')
    elif k == 'stop': S['enabled'] = 0
    elif k == 'go': S['enabled'] = 1
    elif k == 'orient':
        if a == 'up': S['orient'], S['omsg'] = 1, 'Upright recorded'
        elif a == 'fwd' and S['orient'] == 1: S['orient'], S['omsg'] = 2, 'Chip x points down, y forward, z left'
        elif a == 'fwd': S['orient'], S['omsg'] = 3, 'Do the upright pose first'
        else: S['orient'] = 0
    elif k == 'battchk': S['battchk'] = int(v != 0)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def out(self, code, ctype, body):
        b = body.encode()
        self.send_response(code); self.send_header('Content-Type', ctype); self.send_header('Content-Length', str(len(b)))
        self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        u = urlparse(self.path); q = parse_qs(u.query)
        if u.path == '/':
            src = open(os.path.join(HERE, 'web_ui.ino')).read()
            self.out(200, 'text/html', re.search(r'R"HTML\((.*)\)HTML"', src, re.S).group(1))
        elif u.path == '/cmd':
            command(q.get('c', [''])[0]); self.out(200, 'text/plain', 'ok')
        elif u.path == '/log':
            self.out(200, 'application/json', json.dumps(LOG))
        elif u.path == '/state':
            seq = int((time.time() - T0) * 50); since = int(q.get('since', ['0'])[0])
            if since > seq or seq - since > 150: since = max(0, seq - 150)
            s = [sample(n) for n in range(since, seq)]
            self.out(200, 'application/json', json.dumps(dict(
                seq=seq, armed=S['enabled'], enabled=S['enabled'], imu=1, ctl=S['ctl'], pol=1, pus=420, low=0, battchk=S['battchk'], bench=0, vbat=7.9,
                pitch=s[-1][1] if s else 0.0, orient=S['orient'], omsg=S['omsg'], inuse=0, ir=0, dz=S['dz'], trim=S['trim'], wnl=S['wnl'],
                dir=S['dir'], g=S['g'], s=s)))
        else:
            self.out(404, 'text/plain', 'not found')


if __name__ == '__main__':
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    print(f'http://localhost:{port}')
    ThreadingHTTPServer(('127.0.0.1', port), H).serve_forever()
