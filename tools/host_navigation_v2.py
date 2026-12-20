"""USB v2 integration reference, transport and navigation-map independent.

Call reconnect() on serial reconnect, feed() with received bytes, and poll() at
>=20 Hz. Supply planner speed via set_speed(), a pose target via request_pose(),
and call arrived_home() after reaching the configured supply goal. Navigation
decides whether to move during a pose transition; this module adds no transition
speed override. task_generation changes only on a task change or status recovery.
"""
import math
import struct

PROTOCOL_VERSION = 2


def crc16(data, poly=0xA001):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (poly if crc & 1 else 0)
    return crc


def frame(kind, payload):
    data = bytes((0xA5, kind)) + payload
    return data + struct.pack('<H', crc16(data))


def speed_frame(vx=0.0, vy=0.0, wz=0.0):
    if not all(math.isfinite(x) for x in (vx, vy, wz)):
        raise ValueError('Speed must contain three finite floats')
    return frame(2, struct.pack('<fff', vx, vy, wz))


def pose_frame(target):
    if target not in (0, 1):
        raise ValueError('Pose target must be 0 or 1')
    return frame(0x15, bytes((target,)))


class Stream:
    """Demultiplex vehicle-to-host A5 01/12 and RM 01/02 vision frames."""
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        output = []
        lengths = {b'\xa5\x01': 48, b'\xa5\x12': 6}
        rm_lengths = {1: 47, 2: 58}
        while len(self.buffer) >= 2:
            header = bytes(self.buffer[:2])
            if header == b'RM':
                if len(self.buffer) < 3:
                    break
                size = rm_lengths.get(self.buffer[2])
                poly = 0x8408
            else:
                size = lengths.get(header)
                poly = 0xA001
            if size is None:
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            packet = bytes(self.buffer[:size])
            if crc16(packet[:-2], poly) != struct.unpack('<H', packet[-2:])[0]:
                del self.buffer[0]
                continue
            del self.buffer[:size]
            if header == b'\xa5\x12' and (packet[2] > 2 or packet[3] > 3):
                continue
            output.append(packet)
        return output


class NavigationSession:
    def __init__(self, *, status_timeout_ms=200, pose_completion_timeout_ms=10000):
        self.status_timeout_ms = status_timeout_ms
        self.pose_completion_timeout_ms = pose_completion_timeout_ms
        self.task_generation = 0
        self.reconnect()

    def reconnect(self):
        self.stream = Stream()
        self.last_status_ms = None
        self.pose_state = 1
        self.task_state = 0
        self.target_pose = None
        self.pose_since_ms = None
        self.last_pose_tx_ms = None
        self.speed = (0.0, 0.0, 0.0)
        self.at_home = False
        self.pose_error = False
        self.expired = True
        self.zero_pending = True

    def feed(self, data, now_ms):
        packets = self.stream.feed(data)
        for packet in packets:
            if packet[:2] != b'\xa5\x12':
                continue
            # A receive can arrive before poll() observes the timeout.
            recovered = self.expired or self.last_status_ms is None or now_ms-self.last_status_ms >= self.status_timeout_ms
            pose, task = packet[2:4]
            if recovered or task != self.task_state:
                self.task_generation += 1
                self.speed = (0.0, 0.0, 0.0)
                self.at_home = False
            if recovered:
                self.target_pose = None
                self.pose_since_ms = self.last_pose_tx_ms = None
                self.zero_pending = True
            self.pose_state, self.task_state = pose, task
            self.last_status_ms, self.expired = now_ms, False
        return packets

    def set_speed(self, vx, vy, wz):
        speed_frame(vx, vy, wz)  # Validate IEEE binary32 encoding as well as finiteness.
        self.speed = (vx, vy, wz)

    def request_pose(self, target, now_ms):
        pose_frame(target)
        if self.expired:
            raise RuntimeError('Wait for the first valid status after reconnect')
        if target != self.target_pose:
            self.target_pose = target
            self.pose_since_ms = now_ms
            self.last_pose_tx_ms = None
            self.pose_error = False

    def arrived_home(self):
        if self.task_state == 2:
            self.at_home = True
            self.speed = (0.0, 0.0, 0.0)

    def poll(self, now_ms):
        if self.last_status_ms is None or now_ms-self.last_status_ms >= self.status_timeout_ms:
            self.expired = True
            self.task_state = 0
            self.target_pose = None
            self.pose_since_ms = self.last_pose_tx_ms = None
            self.speed = (0.0, 0.0, 0.0)
            self.at_home = False
        confirmed = self.target_pose is not None and self.pose_state == (2 if self.target_pose else 0)
        if self.target_pose is not None and not confirmed and now_ms-self.pose_since_ms >= self.pose_completion_timeout_ms:
            self.pose_error = True
        can_move = not (self.expired or self.pose_error or self.zero_pending or self.at_home) and self.task_state in (1, 2)
        output = [speed_frame(*(self.speed if can_move else (0.0, 0.0, 0.0)))]
        # Startup/recovery always submits zero speed before a fresh target.
        if not self.zero_pending and not self.expired and not self.pose_error and self.target_pose is not None and not confirmed:
            if self.last_pose_tx_ms is None or now_ms-self.last_pose_tx_ms >= 50:
                output.append(pose_frame(self.target_pose))
                self.last_pose_tx_ms = now_ms
        self.zero_pending = False
        return output
