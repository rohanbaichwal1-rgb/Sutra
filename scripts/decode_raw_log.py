#!/usr/bin/env python3
"""Extract the Sutra raw sensor log (P/I/B/D lines) from a BLE capture.

Input : the BLE_HR_*.txt capture (tab-separated, 'telemetry_text' column) or any
        plain text file that contains the raw lines.
Output: <prefix>_ppg.csv, <prefix>_imu.csv, <prefix>_beats.csv (+ a summary).

  P,us,green,idx,cnt            -> ppg.csv   (t_s relative to first record)
  I,us,ax_mg,...,flags,motion,lmsFast -> imu.csv (g and deg/s converted)
  B,us,code,raw_ms,used_ms,amp,conf,hr,ref_ms -> beats.csv
  D,us,dropped_total            -> reported in the summary

Usage: python3 decode_raw_log.py BLE_HR_xxx.txt [out_prefix]
"""
import csv, sys, os

def lines(path):
    with open(path, newline='') as f:
        first = f.readline()
        f.seek(0)
        if '\t' in first and 'telemetry_text' in first:
            rd = csv.reader(f, delimiter='\t')
            hdr = next(rd)
            ti = hdr.index('telemetry_text')
            for r in rd:
                if len(r) > ti and r[ti]:
                    yield r[ti].strip()
        else:
            for l in f:
                yield l.strip()

def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    prefix = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0]
    ppg, imu, beats, drops = [], [], [], 0
    for l in lines(src):
        p = l.split(',')
        try:
            if p[0] == 'P' and len(p) == 5:
                ppg.append((int(p[1]), int(p[2]), int(p[3]), int(p[4])))
            elif p[0] == 'I' and len(p) == 11:
                imu.append((int(p[1]),) + tuple(int(x) for x in p[2:]))
            elif p[0] == 'B' and len(p) == 9:
                beats.append((int(p[1]), p[2]) + tuple(float(x) for x in p[3:]))
            elif p[0] == 'D' and len(p) == 3:
                drops = max(drops, int(p[2]))
        except ValueError:
            continue  # line split across BLE notifications / corrupted
    allus = [r[0] for r in ppg[:1] + imu[:1] + beats[:1]]
    t0 = min(allus) if allus else 0
    t = lambda us: round(((us - t0) & 0xFFFFFFFF) / 1e6, 4)  # handles micros() wrap
    with open(prefix + '_ppg.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['t_s', 'us', 'green', 'batch_idx', 'batch_cnt'])
        for us, g, i, c in ppg: w.writerow([t(us), us, g, i, c])
    with open(prefix + '_imu.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'us', 'ax_g', 'ay_g', 'az_g', 'gx_dps', 'gy_dps', 'gz_dps',
                    'acc_ok', 'gyro_ok', 'motion_state', 'lms_fast_motion'])
        for r in imu:
            us, ax, ay, az, gx, gy, gz, fl, ms, fm = r
            w.writerow([t(us), us, ax/1000, ay/1000, az/1000, gx/10, gy/10, gz/10,
                        fl & 1, (fl >> 1) & 1, ('LOW', 'MODERATE', 'HIGH')[ms] if ms < 3 else ms, fm])
    with open(prefix + '_beats.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'us', 'code', 'raw_ms', 'used_ms', 'amp', 'conf', 'hr', 'ref_ms'])
        for r in beats: w.writerow([t(r[0]), r[0], r[1]] + list(r[2:]))
    print(f'PPG {len(ppg)}  IMU {len(imu)}  beat events {len(beats)}  dropped(total reported) {drops}')
    for n, path in (('ppg', '_ppg'), ('imu', '_imu'), ('beats', '_beats')):
        print('  ->', prefix + path + '.csv')

if __name__ == '__main__':
    main()
