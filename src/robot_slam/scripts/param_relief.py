#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# param_relief.py — 参数临时松绑模块 (窄口自适应)
#
# 背景: 车在窄口前被保守参数(TEB inflation_dist=0.10 / weight_inflation=5)
# 挡死, TEB 原地磨蹭直到导航超时。本模块在 move_base 导航期间监测车的实际运动:
#   时间窗内 净位移+净朝向变化 都很小 (卡住特征) → 临时调低参数 (dynamic_reconfigure 热生效)
#   导航结束(到达/失败) → 自动恢复原值 (must-restore, 任何路径都恢复)
#
# targets 结构: [(kind, namespace, param_name, relief_value), ...]
#   kind='dyn'   → dynamic_reconfigure 参数
#   kind='param' → rosparam 参数 (全局规划器每次规划都重读)
#
# 依赖 rospy 缺失时优雅降级 (本地单元测试可无 ROS 导入)

import math
import threading
import time

try:
    import rospy
except Exception:      # 本地无 ROS 环境 (单元测试)
    rospy = None


def _norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def windowed_stuck(hist, now, window_sec, move_thresh, yaw_thresh, path_ratio=2.5):
    """判断时间窗 [now-window_sec, now] 内车是否"卡住"。返回 (bool, stats)。

    卡住有两种表现, 任一命中即判定:
      a) 静止: 净位移 < move_thresh 且 净朝向变化 < yaw_thresh
      b) 原地震荡: 累计路径长 > max(0.20m, 净位移 × path_ratio)
         —— TEB 在窄口前反复进退的典型表现(路径很长但没走出去)。
         正常行驶 path≈net(比值~1), 转弯时比值通常 <2, 不会误触发。
    stats: dict(net, path, yaw_net, samples) 供日志/调试。
    """
    stats = {'net': 0.0, 'path': 0.0, 'yaw_net': 0.0, 'samples': 0}
    if not hist:
        return False, stats
    t0 = now - window_sec
    win = [h for h in hist if h[0] >= t0]
    stats['samples'] = len(win)
    if len(win) < 3:
        return False, stats
    # 窗口覆盖不足(刚开始导航/数据太少)不判定
    if win[0][0] > now - window_sec * 0.95:
        return False, stats
    dx = win[-1][1] - win[0][1]
    dy = win[-1][2] - win[0][2]
    net = math.hypot(dx, dy)
    yaw_net = abs(_norm_angle(win[-1][3] - win[0][3]))
    path_len = 0.0
    for i in range(1, len(win)):
        path_len += math.hypot(win[i][1] - win[i - 1][1], win[i][2] - win[i - 1][2])
    stats.update(net=net, path=path_len, yaw_net=yaw_net)
    still = net < move_thresh and yaw_net < yaw_thresh
    oscillating = path_len > max(0.20, net * path_ratio)
    return (still or oscillating), stats


class ParamRelief(object):
    """监测卡住 → 临时松绑参数 → 导航结束自动恢复。线程安全, 可重复 start/stop。"""

    def __init__(self, pose_getter, targets, enabled=True,
                 stuck_sec=3.0, move_thresh=0.05, yaw_thresh_deg=5.0,
                 path_ratio=2.0, check_interval=0.5):
        self.pose_getter = pose_getter
        self.targets = list(targets)
        self.enabled = bool(enabled) and rospy is not None
        self.stuck_sec = float(stuck_sec)
        self.move_thresh = float(move_thresh)
        self.yaw_thresh = math.radians(float(yaw_thresh_deg))
        self.path_ratio = float(path_ratio)
        self.check_interval = float(check_interval)
        self._clients = {}
        self._dyn_warned = set()
        self._thread = None
        self._stop_evt = threading.Event()
        self._relieved = False
        self._orig = {}          # (kind, ns, name) -> 原值

    # ================= 外部接口 =================
    def start(self):
        if not self.enabled:
            return
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._relieved = False
        self._orig = {}
        self._thread = threading.Thread(target=self._monitor, name='param_relief')
        self._thread.daemon = True
        self._thread.start()

    def stop(self):
        """停监测并恢复参数。任何导航结束路径都必须调用。"""
        self._stop_evt.set()
        t = self._thread
        if t is not None:
            t.join(timeout=self.check_interval * 3 + 1.0)
        self._thread = None
        self._restore()

    @property
    def relieved(self):
        return self._relieved

    # ================= 监测线程 =================
    def _monitor(self):
        hist = []
        n_none = 0
        log_info('[ParamRelief] 监测启动: 窗口%.1fs 位移阈值%.2fm 目标%d个',
                 self.stuck_sec, self.move_thresh, len(self.targets))
        while not self._stop_evt.is_set() and not (rospy is not None and rospy.is_shutdown()):
            pose = None
            try:
                pose = self.pose_getter()
            except Exception as e:
                if n_none < 3:
                    log_warn('[ParamRelief] 取位姿异常: %s', str(e))
                pose = None
            now = time.time()
            if pose is not None:
                hist.append((now, pose[0], pose[1], pose[2]))
                n_none = 0
            else:
                n_none += 1
                if n_none in (5, 50):   # 偶发/持续拿不到位姿都要留痕
                    log_warn('[ParamRelief] 拿不到位姿(%d次), 卡住判定暂不可用', n_none)
            t0 = now - self.stuck_sec - 2.0
            while hist and hist[0][0] < t0:
                hist.pop(0)
            if not self._relieved:
                stuck, st = windowed_stuck(
                    hist, now, self.stuck_sec, self.move_thresh, self.yaw_thresh,
                    path_ratio=self.path_ratio)
                if stuck:
                    log_warn('[ParamRelief] 判定卡住: 3秒内净位移%.2fm 路径%.2fm 转速%.1f° (采样%d)',
                             st['net'], st['path'], math.degrees(st['yaw_net']), st['samples'])
                    self._relieve()
            self._stop_evt.wait(self.check_interval)
        log_info('[ParamRelief] 监测停止 (共采样%d个点)', len(hist))

    # ================= 松绑 =================
    def _relieve(self):
        self._relieved = True
        applied, failed = [], []
        for kind, ns, name, relief in self.targets:
            try:
                if kind == 'dyn':
                    cur = self._dyn_get(ns, name)
                    if cur is None:
                        failed.append('%s/%s(不可读)' % (ns, name))
                        continue
                    curf, relf = float(cur), float(relief)
                    if abs(curf - relf) < 1e-6 or curf < relf:
                        continue    # 已经是目标值或更低
                    self._orig[('dyn', ns, name)] = curf
                    self._dyn_set(ns, {name: relf})
                    applied.append('%s/%s %.3f→%.3f' % (ns.rstrip('/').split('/')[-1], name, curf, relf))
                elif kind == 'param':
                    key = ns + '/' + name
                    cur = rospy.get_param(key, None)
                    if cur is None:
                        failed.append('%s(不存在)' % key)
                        continue
                    if abs(float(cur) - float(relief)) < 1e-6 or float(cur) < float(relief):
                        continue
                    self._orig[('param', ns, name)] = cur
                    rospy.set_param(key, float(relief))
                    applied.append('%s %s→%s' % (name, cur, relief))
            except Exception as e:
                failed.append('%s/%s(%s)' % (ns, name, str(e)))
        if applied:
            log_warn('[ParamRelief] 卡住%.1fs → 临时松绑: %s', self.stuck_sec, ', '.join(applied))
        if failed:
            log_warn('[ParamRelief] 未能松绑: %s', ', '.join(failed))

    # ================= 恢复 =================
    def _restore(self):
        if not self._relieved or not self._orig:
            self._relieved = False
            return
        done, failed = [], []
        for (kind, ns, name), orig in list(self._orig.items()):
            try:
                if kind == 'dyn':
                    self._dyn_set(ns, {name: float(orig)})
                elif kind == 'param':
                    rospy.set_param(ns + '/' + name, orig)
                done.append(name)
            except Exception as e:
                failed.append('%s/%s(%s)' % (ns, name, str(e)))
        self._orig = {}
        self._relieved = False
        if done:
            log_info('[ParamRelief] 导航结束, 已恢复: %s', ', '.join(done))
        if failed:
            log_err('[ParamRelief] 恢复失败(请检查参数!!): %s', ', '.join(failed))

    # ================= dynamic_reconfigure =================
    def _dyn_client(self, ns):
        if ns in self._clients:
            return self._clients[ns]
        client = _DynClient(ns)
        self._clients[ns] = client
        return client

    def _dyn_get(self, ns, name):
        try:
            cfg = self._dyn_client(ns).get_configuration(timeout=2.0)
            return cfg.get(name)
        except Exception as e:
            if ns not in self._dyn_warned:
                self._dyn_warned.add(ns)
                log_warn('[ParamRelief] %s 动态参数不可用(%s), 相关目标跳过', ns, str(e))
            return None

    def _dyn_set(self, ns, values):
        self._dyn_client(ns).update_configuration(values)


def log_warn(fmt, *args):
    if rospy is not None:
        rospy.logwarn(fmt, *args)


def log_info(fmt, *args):
    if rospy is not None:
        rospy.loginfo(fmt, *args)


def log_err(fmt, *args):
    if rospy is not None:
        rospy.logerr(fmt, *args)


# 惰性导入 dynamic_reconfigure 客户端(缺失时优雅降级)
try:
    from dynamic_reconfigure.client import Client as _DynClient
except Exception:
    class _DynClient(object):
        def __init__(self, *a, **kw):
            raise RuntimeError('dynamic_reconfigure 客户端不可用')
