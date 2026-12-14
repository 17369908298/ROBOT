"""Known synthetic plants for offline MATLAB 3-stage regression; not captured motor data."""
import csv
import importlib.util
import math
from pathlib import Path
import struct
import zlib

root = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('capture', root / 'tools/decode_yaw.py')
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)

out_dir = root / 'build/host_tests'
out_dir.mkdir(parents=True, exist_ok=True)


def physical_values_legacy(t):
    speed = math.sin(2 * math.pi * 0.3 * t) + 0.2 * math.sin(2 * math.pi * 2 * t)
    accel = 2 * math.pi * 0.3 * math.cos(2 * math.pi * 0.3 * t) + 0.4 * math.pi * 2 * math.cos(2 * math.pi * 2 * t)
    torque = 0.012 * accel + 0.02 * speed + 0.06 * math.tanh(speed / 0.1)
    return speed, torque


def write_frame(writer, values):
    body = struct.pack('<' + str(len(values)) + 'f', *values)
    writer.writerow(struct.unpack('<' + str(len(values) + 1) + 'f',
                                  body + struct.pack('<f', zlib.crc32(body) & 0xffffff)))


def write_legacy_fixtures():
    path = out_dir / 'synthetic.csv'
    legacy_path = out_dir / 'synthetic_schema3.csv'
    schema4_path = out_dir / 'synthetic_schema4.csv'
    with path.open('w', newline='', encoding='utf-8') as stream, \
         legacy_path.open('w', newline='', encoding='utf-8') as legacy, \
         schema4_path.open('w', newline='', encoding='utf-8') as old_compact:
        writer = csv.writer(stream); writer.writerow(capture.COLUMNS_V5)
        legacy_writer = csv.writer(legacy); legacy_writer.writerow(capture.COLUMNS_V3)
        schema4_writer = csv.writer(old_compact); schema4_writer.writerow(capture.COLUMNS_V4)
        theta = 0.0
        for index in range(10000):
            t = index * 0.005
            speed, torque = physical_values_legacy(t)
            theta += speed * 0.005
            write_frame(schema4_writer, [t, torque, theta, speed, 1, 0, index, 2, 4])
            values = [t, torque, theta, speed, 0, torque, 1, 0, 0, 2, index, index, index, 0, 0, 0, 0, 1, 0.3, 0, 25, 0, 3]
            write_frame(legacy_writer, values)
            imu_time = t - 0.002 - 0.0005 * math.sin(2 * math.pi * 0.7 * t)
            imu_speed, imu_torque = physical_values_legacy(imu_time)
            imu_theta = theta - speed * (t - imu_time)
            values = [t, imu_torque, imu_theta, imu_speed, 1, 0, index * 2, imu_time, 5]
            write_frame(writer, values)
            if index > 0 and index % 100 == 0:
                values[0] += 0.001
                values[6] += 1
                write_frame(writer, values)


def make_inverse_repeat_prbs(seed, half_clocks=127, cycles=2, ramp_clocks=10, amp=0.70):
    lfsr = seed & 0x7F
    if lfsr == 0:
        lfsr = 0x7F
    seq = []
    total = half_clocks * 2 * cycles
    clk = 0
    for run_clk in range(total):
        scale = 1.0
        if run_clk < ramp_clocks:
            scale = run_clk / ramp_clocks
        elif run_clk + ramp_clocks >= total:
            scale = (total - 1 - run_clk) / ramp_clocks
        s = 1.0 if (lfsr & 0x40) else -1.0
        sign = s if clk < half_clocks else -s
        seq.append(amp * scale * sign)
        fb = ((lfsr >> 6) ^ (lfsr >> 5)) & 1
        lfsr = ((lfsr << 1) | fb) & 0x7F
        clk += 1
        if clk >= half_clocks * 2:
            clk = 0
            lfsr = seed & 0x7F
        elif clk == half_clocks:
            lfsr = seed & 0x7F
    return seq


def write_schema6_prbs(filename, seed, J=0.015, B=0.035, Fc=0.00, K=0.0, tau0=0.015,
                       gyro_scale=1.0, pitch_rad=0.0, amp=0.70):
    path = out_dir / filename
    dt = 0.001
    win_ms = 40
    prbs = make_inverse_repeat_prbs(seed, amp=amp)
    theta = 0.0
    omega = 0.0
    kp = 2.0
    kd = 0.25
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(capture.COLUMNS_V6)
        seq = 1
        for clk, r_nm in enumerate(prbs):
            for ms in range(win_ms):
                t = (clk * win_ms + ms) * dt
                tau_base = -kp * theta - kd * omega
                tau_cmd = max(-2.2, min(2.2, tau_base + r_nm))
                # RK2 step on true rigid-body + optional stiffness K + bias tau0
                def deriv(th, om):
                    fric = Fc * math.tanh(om / 0.10)
                    acc = (tau_cmd - B * om - fric - K * th - tau0) / J
                    return om, acc
                dth1, dom1 = deriv(theta, omega)
                dth2, dom2 = deriv(theta + 0.5 * dt * dth1, omega + 0.5 * dt * dom1)
                omega_imu = gyro_scale * omega
                values = [
                    t, tau_cmd, r_nm,
                    theta, omega_imu,
                    theta, omega,
                    pitch_rad, 0.0,
                    t - 0.0005,
                    0.0,
                    300.0,  # mode=3 (InverseRepeatPrbs), stage=0
                    0.0,
                    float(seq),
                    6.0,
                ]
                write_frame(w, values)
                theta += dt * dth2
                omega += dt * dom2
                seq += 1


def write_schema6_speed_scan(filename, J=0.015, B=0.035, Fc=0.06, K=0.0, tau0=0.015):
    path = out_dir / filename
    dt = 0.001
    speeds = [0.3, -0.3, 0.8, -0.8, 1.5, -1.5, 2.5, -2.5]
    theta = 0.0
    omega = 0.0
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(capture.COLUMNS_V6)
        seq = 1
        t = 0.0
        for st, v_ref in enumerate(speeds):
            for _ in range(1200):
                # Smooth velocity tracking into constant speed
                tau_cmd = max(-2.2, min(2.2, 1.2 * (v_ref - omega) + B * v_ref + Fc * math.tanh(v_ref / 0.10) + tau0))
                fric = Fc * math.tanh(omega / 0.10)
                acc = (tau_cmd - B * omega - fric - K * theta - tau0) / J
                values = [
                    t, tau_cmd, 0.0,
                    theta, omega,
                    theta, omega,
                    0.0, 0.0,
                    t - 0.0005,
                    0.0,
                    float(600 + st),  # mode=6 (ConstSpeedScan)
                    0.0,
                    float(seq),
                    6.0,
                ]
                write_frame(w, values)
                theta += omega * dt
                omega += acc * dt
                t += dt
                seq += 1


if __name__ == '__main__':
    write_legacy_fixtures()
    write_schema6_prbs('synthetic_schema6_prbs1.csv', seed=0x7F, J=0.015, B=0.035, Fc=0.00)
    write_schema6_prbs('synthetic_schema6_prbs2.csv', seed=0x55, J=0.015, B=0.035, Fc=0.00)
    write_schema6_prbs('synthetic_schema6_val.csv', seed=0x3A, J=0.015, B=0.035, Fc=0.00)
    write_schema6_speed_scan('synthetic_schema6_speed.csv', J=0.015, B=0.035, Fc=0.06)
    write_schema6_prbs('synthetic_schema6_stiff_tilt.csv', seed=0x7F, J=0.015, B=0.035, Fc=0.05,
                       K=0.90, gyro_scale=0.88, pitch_rad=0.49)
    print(out_dir)
