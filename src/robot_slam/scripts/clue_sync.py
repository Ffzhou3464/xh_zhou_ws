#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""线索答案跨车协同 (2026-10-31)

两车分工跑线索点: 2号车跑线索1/2, 1号车跑线索3/4。
1号车识别完把自己的答案推给 2号车; 2号车汇总四条答案后跑任务点。

设计要点:
  - 不共享 rosmaster(两车主机名同为 abot-robot, ROS_HOSTNAME=localhost),
    改用轻量 HTTP POST, 只走局域网, 不依赖 ROS 环境。
  - 1号车是"发送方", 失败不阻塞比赛(重试几次后放弃, 本地仍继续)。
  - 2号车是"接收方", 起一个 HTTP 服务等待 1号车的答案。

用法:
  1号车(发送):  ClueSync(role='sender', peer_ip='192.168.1.117')
  2号车(接收):  ClueSync(role='receiver', listen_port=8765)
"""
import json
import threading
import time
import urllib2

try:
    from BaseHTTPServer import HTTPServer, BaseHTTPRequestHandler
except ImportError:      # py3 兼容(不会在车上跑, 仅便于本地测试)
    from http.server import HTTPServer, BaseHTTPRequestHandler


DEFAULT_PORT = 8765
DEFAULT_PEER = '192.168.1.117'   # 2号车


class _ReceiverHandler(BaseHTTPRequestHandler):
    """接收 1号车推送的答案。"""

    store = None      # 由 ClueSync 注入: dict

    def do_POST(self):
        try:
            n = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(n).decode('utf-8')
            data = json.loads(body)
        except Exception as e:
            self.send_response(400)
            self.end_headers()
            self.wfile.write(b'{"ok":false,"err":"bad json"}')
            print('[ClueSync] bad request: %s' % e)
            return

        # 2026-10-31: 支持"开始信号"——2号车听到"开始"后通知1号车一起出发
        if data.get('action') == 'start':
            with _ReceiverHandler.lock:
                _ReceiverHandler.started = True
            print('[ClueSync] RECV START signal -> follower 可以出发')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(b'{"ok":true}')
            return

        idx = data.get('clue_index')       # 1~4
        answer = data.get('answer')        # 字符串, 如 "42"
        try:
            idx = int(idx)
        except (TypeError, ValueError):
            self.send_response(400)
            self.end_headers()
            self.wfile.write(b'{"ok":false,"err":"bad index"}')
            return

        with _ReceiverHandler.lock:
            _ReceiverHandler.store[idx] = answer
        print('[ClueSync] RECV clue %d answer = %s  (now have %d/4)'
              % (idx, answer, len(_ReceiverHandler.store)))

        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(json.dumps({'ok': True}).encode('utf-8'))

    def log_message(self, fmt, *args):
        pass      # 静默, 避免刷屏


_ReceiverHandler.lock = threading.Lock()
_ReceiverHandler.started = False


class ClueSync(object):
    """两车间传线索答案。

    role='sender'   : 1号车, 用 report(idx, answer) 推给 2号车
    role='receiver' : 2号车, wait_for(idx, timeout) 等 1号车推过来
    """

    def __init__(self, role, peer_ip=DEFAULT_PEER, listen_port=DEFAULT_PORT,
                 retries=5, retry_interval=2.0):
        self.role = role
        self.peer_ip = peer_ip
        self.port = listen_port
        self.retries = retries
        self.retry_interval = retry_interval
        self._server = None
        self._thread = None
        # 2026-10-31: 两种角色都起服务。
        # 原因: "线索答案"是 follower->leader, 但"开始信号"是 leader->follower, 方向相反。
        # 只有双向都能收发, 才能同时支持这两条链路。
        self._start_server()

    # ---------- receiver ----------
    def _start_server(self):
        _ReceiverHandler.store = {}
        _ReceiverHandler.started = False
        try:
            self._server = HTTPServer(('0.0.0.0', self.port), _ReceiverHandler)
            self._thread = threading.Thread(target=self._server.serve_forever)
            self._thread.daemon = True
            self._thread.start()
            print('[ClueSync] listening on 0.0.0.0:%d' % self.port)
        except Exception as e:
            print('[ClueSync] server start failed on port %d: %s' % (self.port, e))
            self._server = None

    def received(self):
        """已收到的答案 {索引: 答案}"""
        return dict(_ReceiverHandler.store or {})

    def received_count(self):
        return len(_ReceiverHandler.store or {})

    def wait_for(self, idx, timeout=120.0, poll=0.5):
        """等某条线索的答案, 返回答案字符串或 None(超时)。"""
        t0 = time.time()
        while time.time() - t0 < timeout:
            with _ReceiverHandler.lock:
                if idx in (_ReceiverHandler.store or {}):
                    return _ReceiverHandler.store[idx]
            time.sleep(poll)
        return None

    def wait_count(self, n, timeout=180.0, poll=0.5):
        """等收到 n 条答案。返回是否达成。"""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.received_count() >= n:
                return True
            time.sleep(poll)
        return False

    def stop(self):
        if self._server is not None:
            try:
                self._server.shutdown()
            except Exception:
                pass

    # ---------- sender ----------
    def send_start(self):
        """2号车(或任一方)通知对端"比赛开始, 一起出发"。"""
        url = 'http://%s:%d/' % (self.peer_ip, self.port)
        payload = json.dumps({'action': 'start'}).encode('utf-8')
        for attempt in range(1, self.retries + 1):
            try:
                req = urllib2.Request(url, data=payload,
                                      headers={'Content-Type': 'application/json'})
                resp = urllib2.urlopen(req, timeout=3.0)
                body = resp.read().decode('utf-8')
                if '"ok":true' in body.replace(' ', ''):
                    print('[ClueSync] START sent (attempt %d)' % attempt)
                    return True
            except Exception as e:
                print('[ClueSync] start send failed (%d/%d): %s'
                      % (attempt, self.retries, e))
            time.sleep(self.retry_interval)
        print('[ClueSync] GIVE UP sending START')
        return False

    def wait_start(self, timeout=300.0, poll=0.3):
        """1号车等 2号车的开始信号。返回 True=收到, False=超时。"""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if _ReceiverHandler.started:
                return True
            time.sleep(poll)
        return False

    def report(self, idx, answer):
        """1号车: 把第 idx 条线索的答案推给 2号车。失败只告警, 不影响本车流程。"""
        url = 'http://%s:%d/' % (self.peer_ip, self.port)
        payload = json.dumps({'clue_index': idx, 'answer': str(answer)}).encode('utf-8')
        for attempt in range(1, self.retries + 1):
            try:
                req = urllib2.Request(url, data=payload,
                                      headers={'Content-Type': 'application/json'})
                resp = urllib2.urlopen(req, timeout=3.0)
                body = resp.read().decode('utf-8')
                if '"ok":true' in body.replace(' ', ''):
                    print('[ClueSync] SENT clue %d answer %s (attempt %d)'
                          % (idx, answer, attempt))
                    return True
                print('[ClueSync] unexpected reply: %s' % body[:80])
            except Exception as e:
                print('[ClueSync] send failed (attempt %d/%d): %s'
                      % (attempt, self.retries, e))
            time.sleep(self.retry_interval)
        print('[ClueSync] GIVE UP sending clue %d (peer offline?)' % idx)
        return False
