#!/usr/bin/env python3
# «Несправжній ESP32» — щоб перевірити ROS без робота.
# Запуск:  python3 fake_esp.py        потім міст:  python3 robot_bridge.py localhost:8080
# Друкує команди, які прийшли б на робота, і відповідає напругою 7.80 В.
import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        q = {k: v[0] for k, v in parse_qs(urlparse(self.path).query).items()}
        vx, vy, w = (float(q.get(k, 0)) for k in ('vx', 'vy', 'w'))
        if vx or vy or w:
            print(f'робот отримав: вперед {vx:+.2f}  вліво {vy:+.2f}  поворот {w:+.2f}')
        body = json.dumps({'vb': 7.80}).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):   # не засмічувати термінал
        pass


print('Несправжній ESP32 слухає на localhost:8080 (Ctrl+C — вихід)')
HTTPServer(('0.0.0.0', 8080), Handler).serve_forever()
