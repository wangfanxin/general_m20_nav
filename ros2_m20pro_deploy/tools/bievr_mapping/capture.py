"""GOS capture container. Does not start the planner, gait controller or Super-LIO."""
import json
import queue
import struct
import threading
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

HERE = Path('/job')



def relay():
    # Fast DDS is required for /IMU. Forward raw CDR through an inherited private pipe.
    fd = int(sys.argv[2])
    def forward(data):
        os.write(fd, struct.pack('<I', len(data)) + data)
    rclpy.init(args=[])
    node = rclpy.create_node('m20_capture_relay')
    qos = QoSProfile(depth=300, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Imu, '/IMU', forward, qos, raw=True)
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()


class LiveFeed:
    """Bounded, best effort. The writer never waits for mapping or a network client."""
    def __init__(self):
        self.frames = queue.Queue(maxsize=2500)
        self.done = threading.Event()
        self.error = ''
        self.proc = None
        self.lidar = 0
        self.sent = 0
        try:
            env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
            env['LD_LIBRARY_PATH'] = ('/eval/dep/usr/lib/aarch64-linux-gnu:'
                                      '/eval/dep/usr/lib/aarch64-linux-gnu/atlas:'
                                      + env.get('LD_LIBRARY_PATH', ''))
            with (HERE/'live.log').open('wb') as log:
                self.proc = subprocess.Popen(
                    ['nice', '-n', '4', './mapper_live', '-', '/job/live', '1', '3'],
                    cwd='/eval', stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, env=env)
            self.sender = threading.Thread(target=self.pump, daemon=True)
            self.sender.start()
        except OSError:
            self.error = '实时建图组件未启动，录包仍在继续。'

    def submit(self, k, data):
        if self.error:
            return
        try:
            if k == 0:
                if self.lidar - self.sent >= 90:
                    raise queue.Full
                self.lidar += 1
            self.frames.put_nowait((k, data))
        except queue.Full:
            self.error = '实时建图积压，已保留原始录包，结束后自动重算。'
            self.done.set()

    def pump(self):
        try:
            with self.proc.stdin as stream:
                while not self.done.is_set() or not self.frames.empty():
                    try:
                        k, raw = self.frames.get(timeout=.1)
                    except queue.Empty:
                        continue
                    stream.write(struct.pack('<I', len(raw) | (k << 31)))
                    stream.write(raw)
                    if k == 0:
                        stream.flush()
                        self.sent += 1
        except (OSError, ValueError):
            self.error = '实时建图已中断，原始录包继续，结束后自动重算。'

    def finish(self, count):
        if self.proc is None:
            return
        self.done.set()
        try:
            rc = self.proc.wait(timeout=25)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
            rc = -1
        self.sender.join(timeout=2)
        if not rc and not self.error and self.sent == count[0]:
            (HERE/'live.complete').write_text(json.dumps(dict(lidar=count[0], imu=count[1])))


def capture():
    import rosbag2_py as bag
    rclpy.init(args=[])
    node = rclpy.create_node('m20_raw_capture')
    rx, tx = os.pipe()
    proc = subprocess.Popen([sys.executable, __file__, '--relay', str(tx)], pass_fds=(tx,),
                            env=dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp'))
    os.close(tx)
    writer = bag.SequentialWriter()
    live = LiveFeed()
    stop = [False]
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    start = time.monotonic()
    # Use the wall clock only for the initial bag epoch. Leave sensor stamps untouched.
    epoch_ns = time.time_ns() - time.monotonic_ns()
    count = [0, 0]
    last = [start, start]
    total = 0
    inbox = queue.Queue(maxsize=1700)
    closed = threading.Event()
    overflow = threading.Event()

    def push(k, raw):
        try:
            inbox.put_nowait((k, raw, time.monotonic_ns()))
        except queue.Full:
            overflow.set()

    def imu_loop():
        with os.fdopen(rx, 'rb') as pipe:
            while not closed.is_set():
                header = pipe.read(4)
                if not header:
                    break
                n, = struct.unpack('<I', header)
                raw = pipe.read(n)
                if len(raw) != n:
                    break
                push(1, raw)

    def laser_loop():
        while rclpy.ok() and not closed.is_set():
            rclpy.spin_once(node, timeout_sec=.1)

    topics = ('/LIDAR/POINTS', '/m20/imu')
    threads = [threading.Thread(target=f, daemon=True) for f in (imu_loop, laser_loop)]
    try:
        opts = bag.StorageOptions(uri='/bags/' + os.environ['BAG_NAME'], storage_id='sqlite3')
        opts.max_cache_size = 48 * 1024**2
        writer.open(opts, bag.ConverterOptions('', ''))

        for topic, cls in zip(topics, (PointCloud2, Imu)):
            writer.create_topic(bag.TopicMetadata(name=topic, type='sensor_msgs/msg/' + cls.__name__,
                                                  serialization_format='cdr'))
        qos = QoSProfile(depth=24, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(PointCloud2, topics[0], lambda data: push(0,data), qos, raw=True)
        for thread in threads:
            thread.start()
        previous, tick = [0, 0], start
        ready = False
        while rclpy.ok() and not stop[0]:
            try:
                k, data, ns = inbox.get(timeout=.1)
                writer.write(topics[k], data, epoch_ns + ns)
                live.submit(k, data)
                total += len(data)
                count[k] += 1
                last[k] = ns * 1e-9
            except queue.Empty:
                pass
            if overflow.is_set():
                raise RuntimeError('raw input overflow; closing bag')
            now = time.monotonic()
            if now - tick < 1.:
                continue
            rate = [round((n - m) / (now - tick), 1) for n, m in zip(count, previous)]
            ready = (count[0] >= 25 and count[1] >= 400 and now - min(last) < 1.
                     and rate[0] >= 5 and rate[1] >= 100 and not live.error
                     and (HERE/'live'/'preview.json').is_file())
            free = shutil.disk_usage('/bags').free
            sample = dict(lidar=count[0], imu=count[1], lidar_hz=rate[0], imu_hz=rate[1],
                          elapsed=int(now-start), bytes=total, ready=ready,
                          live_error=live.error, queued=max(0, live.lidar-live.sent),
                          low_disk=free < 3*1024**3)
            temp = HERE / 'sensors.tmp'
            temp.write_text(json.dumps(sample))
            temp.replace(HERE / 'sensors.json')
            tick, previous = now, count.copy()
            if (HERE / 'stop').exists() or sample['low_disk']:
                break
            if proc.poll() is not None or now - min(last) > 25:
                raise RuntimeError('missing IMU or LiDAR for 25 seconds')
    finally:
        # Humble finalizes the SQLite WAL, cache and metadata on destruction.
        closed.set()
        proc.terminate()
        try:
            proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        for thread in threads:
            if thread.ident is not None:
                thread.join(timeout=2)
        while not inbox.empty():
            k, data, ns = inbox.get_nowait()
            writer.write(topics[k], data, epoch_ns + ns)
            live.submit(k, data)
            count[k] += 1
        writer = None
        node.destroy_node()
        live.finish(count)
        if rclpy.ok():
            rclpy.shutdown()
    if count[0] < 30 or count[1] < 450:
        raise RuntimeError('insufficient raw data')


if __name__ == '__main__':
    if sys.argv[1:2] == ['--relay']:
        relay()
    else:
        capture()
