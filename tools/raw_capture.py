#!/usr/bin/env python3
# raw_capture.py - record the Sutra raw sensor stream (USB serial) to a text file.
#   Setup (once): pip install pyserial
#   Run:          python tools/raw_capture.py --port COM5 --subject Alice      (saves on the Desktop)
#                 python3 tools/raw_capture.py --port /dev/ttyACM0 --subject Alice --outdir raw_logs
#   Output:       <outdir>/<Subject>_<YYYYMMDD_HHMMSS>_raw.txt, each line = <PC time ISO+ms+tz><TAB><device line>
#                 Everything is saved; the console shows the normal monitor lines live (P/I raw lines hidden).
#   Markers:      type text + Enter (rest, arm swings, jog, stop) -> "#MARK,<text>" in the file (not sent to the device)
#   Status:       every 5 s: P lines/s, I lines/s, last #RAWSTAT drops, warning if a sequence number was skipped
#   Stop:         Ctrl+C (file is flushed and closed). The board is NOT reset: DTR/RTS stay low.
#   Note:         close the PlatformIO serial monitor first - only one program can open the port.
#   Note:         PC time is for lining up with Polar/WHOOP; device us/ms fields are the precise sample times.
import argparse
import datetime
import os
import re
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing - install it with: pip install pyserial")

STATUS_PERIOD_S = 5.0
FLUSH_PERIOD_S = 1.0
RETRY_PERIOD_S = 1.0
MAX_LINE_BYTES = 4096          # safety cap if a newline never arrives


def desktop_dir():
    """The user's real Desktop folder (follows OneDrive redirection on Windows)."""
    if os.name == "nt":
        try:
            import ctypes
            buf = ctypes.create_unicode_buffer(260)
            if ctypes.windll.shell32.SHGetFolderPathW(None, 0x0010, None, 0, buf) == 0:  # CSIDL_DESKTOPDIRECTORY
                return buf.value
        except Exception:
            pass
    return os.path.join(os.path.expanduser("~"), "Desktop")


def now_iso():
    return datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")


class Recorder:
    """Thread-safe line writer (serial reader + keyboard marker thread)."""

    def __init__(self, path):
        self.path = path
        self._f = open(path, "a", encoding="utf-8", newline="\n")
        self._lock = threading.Lock()

    def write(self, text):
        with self._lock:
            self._f.write(f"{now_iso()}\t{text}\n")

    def flush(self):
        with self._lock:
            self._f.flush()

    def close(self):
        with self._lock:
            self._f.flush()
            self._f.close()


class Stats:
    """Counts P/I lines, checks their sequence numbers, remembers the last drop count."""

    def __init__(self):
        self.count = {"P": 0, "I": 0}
        self.last_seq = {"P": None, "I": None}
        self.skipped = {"P": 0, "I": 0}       # lines missing according to sequence gaps
        self.new_skips = {"P": 0, "I": 0}     # since the last status print
        self.restarts = 0
        self.drops = None

    def feed(self, line):
        if line.startswith(("P,", "I,")):
            kind = line[0]
            try:
                seq = int(line.split(",", 2)[1])
            except (IndexError, ValueError):
                return
            self.count[kind] += 1
            last = self.last_seq[kind]
            if last is not None and seq != ((last + 1) & 0xFFFFFFFF):
                if seq < last:
                    self.restarts += 1            # device rebooted: sequence starts again at 0
                else:
                    missing = seq - last - 1
                    self.skipped[kind] += missing
                    self.new_skips[kind] += missing
            self.last_seq[kind] = seq
        elif line.startswith("#RAWSTAT"):
            m = re.search(r"drops=(\d+)", line)
            if m:
                self.drops = int(m.group(1))


def open_port(port):
    ser = serial.Serial()          # created unopened so DTR/RTS are set before open()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def keyboard_markers(rec):
    while True:
        try:
            text = input()
        except (EOFError, OSError):
            return
        text = text.strip().replace("\t", " ")
        if text:
            rec.write(f"#MARK,{text}")
            print(f"  marker saved: {text}", flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Record the Sutra raw USB serial stream.")
    ap.add_argument("--port", required=True, help="serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--subject", required=True, help="subject name (used in the file name)")
    ap.add_argument("--outdir", default=desktop_dir(), help="output folder (default: your Desktop)")
    args = ap.parse_args(argv)

    subject = re.sub(r"[^A-Za-z0-9_-]+", "_", args.subject).strip("_") or "subject"
    os.makedirs(args.outdir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(args.outdir, f"{subject}_{stamp}_raw.txt")
    rec = Recorder(path)
    stats = Stats()
    print(f"Recording to {path}")
    print("Type a marker + Enter at any time (e.g. rest, jog, stop). Ctrl+C to finish.", flush=True)
    threading.Thread(target=keyboard_markers, args=(rec,), daemon=True).start()

    ser = None
    opened_before = False
    waiting_reported = False
    buf = bytearray()
    t_flush = t_status = time.monotonic()
    prev_count = dict(stats.count)

    try:
        while True:
            now = time.monotonic()
            if now - t_flush >= FLUSH_PERIOD_S:
                rec.flush()
                t_flush = now
            if now - t_status >= STATUS_PERIOD_S:
                dt = now - t_status
                p_rate = (stats.count["P"] - prev_count["P"]) / dt
                i_rate = (stats.count["I"] - prev_count["I"]) / dt
                drops = "--" if stats.drops is None else str(stats.drops)
                print(f"[{datetime.datetime.now():%H:%M:%S}] P {p_rate:6.1f}/s | I {i_rate:6.1f}/s | "
                      f"drops {drops} | skipped P {stats.skipped['P']} I {stats.skipped['I']}", flush=True)
                for kind in ("P", "I"):
                    if stats.new_skips[kind]:
                        print(f"  WARNING: {kind} sequence skipped {stats.new_skips[kind]} line(s) "
                              f"in the last {dt:.0f} s", flush=True)
                        stats.new_skips[kind] = 0
                prev_count = dict(stats.count)
                t_status = now

            if ser is None:
                try:
                    ser = open_port(args.port)
                except (serial.SerialException, OSError) as e:
                    if not waiting_reported:
                        print(f"Waiting for {args.port} ({e}) - retrying every {RETRY_PERIOD_S:.0f} s",
                              flush=True)
                        waiting_reported = True
                    time.sleep(RETRY_PERIOD_S)
                    continue
                if opened_before:
                    rec.write("#RECONNECT")
                    print(f"Reconnected to {args.port}", flush=True)
                else:
                    print(f"Connected to {args.port}", flush=True)
                opened_before = True
                waiting_reported = False
                buf.clear()

            try:
                chunk = ser.read(ser.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                print(f"Port lost ({e}) - retrying every {RETRY_PERIOD_S:.0f} s", flush=True)
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                waiting_reported = True
                continue
            if not chunk:
                continue
            buf += chunk
            while True:
                nl = buf.find(b"\n")
                if nl < 0:
                    if len(buf) > MAX_LINE_BYTES:      # garbage without newline: keep it, don't grow forever
                        nl = len(buf)
                    else:
                        break
                line = bytes(buf[:nl]).decode("utf-8", "replace").rstrip("\r")
                del buf[:nl + 1]
                if not line:
                    continue                        # blank separator lines carry no data
                rec.write(line)
                stats.feed(line)
                if not line.startswith(("P,", "I,")):
                    print(line, flush=True)         # live view like the serial monitor
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        rec.close()
        drops = "--" if stats.drops is None else str(stats.drops)
        print(f"Saved {path}: P {stats.count['P']} lines, I {stats.count['I']} lines, "
              f"skipped P {stats.skipped['P']} I {stats.skipped['I']}, last drops {drops}"
              + (f", device restarts {stats.restarts}" if stats.restarts else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
