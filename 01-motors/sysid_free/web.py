#!/usr/bin/env python3
"""Local-only SysID console. Run from this directory using .venv/bin/python web.py."""
import argparse
import errno
import http.client
import json
import mimetypes
import os
import re
import signal
import threading
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ['OPENBLAS_NUM_THREADS'] = '1'
import numpy as np
from experiment import ROOT, design, motor_spec
from run import simulate
from workbench import (API_REV, BASE, Bench, DEFAULT_RATE, RATES, TARGET, catalog,
                       experiment_matrix, point_data, ports, preview, scan_bench_motors)

STATIC = {'/':'index.html', '/app.js':'app.js', '/style.css':'style.css'}
REPORT = re.compile(r'/records/[0-9]{8}-[0-9]{6}-[0-9A-F]{2}-[0-9a-f]{6}/[A-Za-z0-9_-]+/'
                    r'(report\.html|motor_fit\.json|validation\.csv|frequency\.csv|'
                    r'frequency\.png|delay_profile\.png|trial_[0-9]+\.png)')


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


@lru_cache(maxsize=24)
def example(motor,group,kind):
    spec = motor_spec(motor)
    trial = design(spec, group, kind, DEFAULT_RATE)
    return dict(plan=preview(spec,trial), points=point_data(
        simulate(spec,trial,np.random.default_rng(20261217)),1400))


def history():
    rows = []
    for path in sorted(BASE.glob('*/*/report.html'), key=lambda p:p.stat().st_mtime,
                       reverse=True):
        url = '/records/'+path.relative_to(BASE).as_posix()
        if REPORT.fullmatch(url):
            result = path.parent.name.startswith('result-')
            source = path.parent/('motor_fit.json' if result else 'metadata.json')
            if source.is_file():
                info = json.loads(source.read_text())
                summary = ''
                if result and 'effective_J_total' in info:
                    summary = (f"J={info['effective_J_total']:.4g} · "
                               f"b={info['effective_b']:.4g} · "
                               f"delay={info['delay_ms']} ms")
                rows.append(dict(
                    url=url, session=path.parents[1].name, source=info['source'],
                    motor=info['motor'], summary=summary, is_fit=result,
                    title=(('拟合报告 · '+str(len(info.get('solutions',[])))+' 候选'
                            +(' · '+info['backend'].upper() if 'backend' in info else ''))
                           if result else info['group']+' / '+info['kind']),
                ))
    return rows


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_request(self, *args):
        pass

    def send(self, data, status=200, mime='application/json', report=False):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        if mime != 'image/png':
            self.send_header('Cross-Origin-Resource-Policy','same-origin')
        self.send_header('Content-Security-Policy', "frame-ancestors 'none'; base-uri 'none'; "
            "object-src 'none'; default-src 'self'; style-src 'self' 'unsafe-inline'; "+
            ("sandbox allow-scripts; script-src 'unsafe-inline'; connect-src 'none'; img-src http://"+self.server.host if report else "script-src 'self'"))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get('Host') != self.server.host:
            return self.send({},403)
        if self.path == '/health':
            return self.send(dict(service='pikachu-sysid', api_rev=API_REV,
                                  allow_motion=self.server.bench.allow_motion))
        report = REPORT.fullmatch(self.path)
        if self.path in STATIC:
            file = ROOT/'web'/STATIC[self.path]
        elif report:
            file = BASE/self.path.removeprefix('/records/')
            if not file.resolve().is_relative_to(BASE.resolve()) or not file.is_file():
                return self.send({},404)
        else:
            return self.send({},404)
        self.send(file.read_bytes(),mime=mimetypes.guess_type(file)[0],report=bool(report))

    def do_POST(self):
        if (self.path != '/api' or self.headers.get('Host') != self.server.host
                or self.headers.get('Origin') != 'http://'+self.server.host
                or self.headers.get('X-SysID') != 'bench'
                or self.headers.get_content_type() != 'application/json'):
            return self.send({},403)
        bench = self.server.bench
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 16384:
                raise ValueError('请求大小异常')
            body = json.loads(self.rfile.read(size))
            op = body['op']
            if op == 'init':
                motors = catalog()
                data = dict(api_rev=API_REV, catalog=motors, state=bench.snapshot(), ports=ports(),
                            rates=RATES, default_rate=DEFAULT_RATE,
                            matrices={m:experiment_matrix(m) for m in {j['actuator'] for j in motors}})
            elif op == 'ports':
                data = ports()
            elif op == 'scan':
                if bench.state['busy']:
                    raise ValueError('当前任务进行中，暂无法扫描总线')
                data = scan_bench_motors(body['port'], bool(body.get('all')))
            elif op == 'history':
                data = history()
            elif op == 'predictions':
                spec = motor_spec(body['motor'])
                trial = design(spec,body['group'],body['kind'],body['rate'])
                data = simulate(spec,trial,np.random.default_rng(20261217),compare_priors=True)
            elif op == 'example':
                data = example(body['motor'],body['group'],body['kind'])
            elif op == 'status':
                data = bench.snapshot(body.get('owner'))
            else:
                bench.action(body)
                data = bench.snapshot()
            self.send(data)
        except (ValueError, OSError, TypeError, KeyError, RuntimeError) as exc:
            self.send(dict(message=str(exc)),400)


def mode_text(allow_motion, strict_readonly=False):
    if strict_readonly or not allow_motion:
        return '只读模式'
    return '开发标定模式（可直接测试）'


def occupied(port, allow_motion):
    # Probe only our local health endpoint. Never terminate an unknown listener.
    url = f'http://127.0.0.1:{port}'
    conn = http.client.HTTPConnection('127.0.0.1',port,timeout=1)
    try:
        conn.request('GET','/health')
        response = conn.getresponse()
        info = json.loads(response.read(512))
        if response.status == 200 and isinstance(info,dict) and info.get('service')=='pikachu-sysid':
            if info.get('api_rev') != API_REV:
                print(f'端口 {port} 仍在运行旧版辨识台，请先在旧终端按 Ctrl+C 关闭后重新启动！')
                return 1
            current = info.get('allow_motion')
            print(f'辨识台已运行，请直接打开 {url} （{mode_text(current)}）。')
            if current is allow_motion:
                return 0
            print('启动模式不同，请先在原终端按 Ctrl+C 关闭后再重启。')
            return 1
    except (OSError, http.client.HTTPException, ValueError):
        pass
    finally:
        conn.close()
    print(f'端口 {port} 已被占用。可用 .venv/bin/python web.py --port {port+1 if port<65535 else 8765} 更换端口。')
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--allow-motion',action='store_true',help='（默认已开启，保留兼容）允许实机测试')
    parser.add_argument('--readonly',action='store_true',help='仅允许只读检查，禁止电机运动')
    args = parser.parse_args()
    allow_motion = not args.readonly
    bench = Bench(allow_motion=allow_motion, strict_readonly=args.readonly)
    if not 0 <= args.port <= 65535:
        parser.error('端口范围为 0–65535')
    try:
        server = ReusableThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    except OSError as exc:
        if exc.errno == errno.EADDRINUSE:
            return occupied(args.port, allow_motion)
        raise
    with server:
        server.bench = bench
        server.host = f'127.0.0.1:{server.server_port}'
        print('http://'+server.host, mode_text(allow_motion, args.readonly), flush=True)
        def shutdown(*_):
            threading.Thread(target=server.shutdown).start()
        signal.signal(signal.SIGTERM,shutdown)
        signal.signal(signal.SIGINT,shutdown)
        try:
            server.serve_forever()
        finally:
            bench.action({'op':'stop'})
            if bench.worker:
                bench.worker.join()


if __name__ == '__main__':
    raise SystemExit(main())
