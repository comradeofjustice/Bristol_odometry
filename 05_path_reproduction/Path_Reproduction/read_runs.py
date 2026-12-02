#!/usr/bin/env python3
"""Read the path runs stored in the robot's flash (Path_Reproduction, wired version).
Python standard library only, no pyserial.

After a run (green LED): plug the USB cable in, close the Arduino Serial Monitor, run
    python3 read_runs.py                download every stored path run into logs/
    python3 read_runs.py --erase        download, check, then clear the path runs from the flash
    python3 read_runs.py --list         only list what is stored
    python3 read_runs.py --erase-other  remove files of other experiments (gyro_*, sq_*) to free space

The script first sends a key, so a pending 10 s countdown is cancelled - the robot never
drives while it is connected. Each run is saved as logs/path_t<trial>.csv next to this
script (an existing file with different content is kept; the new one gets a date suffix).
--erase only clears the flash after every file arrived complete.

Options: --port /dev/cu.usbserial-XXXX (default: the first one found).
"""
import argparse
import glob
import os
import re
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def find_port():
    for pattern in ("/dev/cu.usbserial-*", "/dev/cu.wchusbserial*", "/dev/cu.usbmodem*",
                    "/dev/ttyUSB*", "/dev/ttyACM*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def open_serial(port, baud=termios.B115200):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = termios.tcgetattr(fd)
    cflag = (cflag & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL)) \
        | termios.CS8 | termios.CREAD | termios.CLOCAL
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, [0, 0, cflag, 0, baud, baud, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


class Link:
    def __init__(self, fd):
        self.fd = fd
        self.buf = b""

    def send(self, text):
        os.write(self.fd, text.encode())

    def _fill(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                chunk = b""
            if chunk:
                self.buf += chunk
                return True
            time.sleep(0.01)
        return False

    def line(self, timeout=5.0):
        end = time.time() + timeout
        while b"\n" not in self.buf:
            if not self._fill(max(0.0, end - time.time())):
                return None
        i = self.buf.index(b"\n")
        out, self.buf = self.buf[:i + 1], self.buf[i + 1:]
        return out.decode(errors="replace").rstrip("\r\n")

    def exact(self, n, timeout=30.0):
        end = time.time() + timeout
        while len(self.buf) < n:
            if not self._fill(max(0.0, end - time.time())):
                return None
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def wait_for(self, prefix, timeout):
        end = time.time() + timeout
        while time.time() < end:
            ln = self.line(timeout=max(0.05, end - time.time()))
            if ln is None:
                continue
            if ln.startswith(prefix):
                return ln
        return None


def get_attention(link):
    """Stop a countdown / wake the robot; returns once it answers a command."""
    end = time.time() + 60
    while time.time() < end:
        link.send("l")
        ln = link.wait_for("# LIST", 1.0)
        if ln:
            return ln
    return None


def save_file(name, data, logs):
    os.makedirs(logs, exist_ok=True)
    path = os.path.join(logs, name)
    if os.path.exists(path):
        with open(path, "rb") as f:
            if f.read() == data:
                return path, "already saved"
        stem, ext = os.path.splitext(name)
        path = os.path.join(logs, f"{stem}_{time.strftime('%Y%m%d_%H%M%S')}{ext}")
    with open(path, "wb") as f:
        f.write(data)
    return path, "saved"


def summary(data):
    text = data.decode(errors="replace")
    m = re.search(r"# STOP .*", text)
    if not m:
        return "(no STOP line)"
    kv = dict(re.findall(r"(\w+)=(\S+)", m.group(0)))
    rows = sum(1 for ln in text.splitlines() if ln[:1].isdigit())
    return (f"{rows} rows, reason={kv.get('reason')}, odometry end x={kv.get('odom_x_mm')} mm "
            f"y={kv.get('odom_y_mm')} mm, heading change {kv.get('odom_dtheta_wrapped_deg')} deg")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--erase", action="store_true", help="clear the robot's flash after a complete download")
    ap.add_argument("--list", action="store_true", help="only list the stored runs")
    ap.add_argument("--erase-other", action="store_true",
                    help="remove files of other experiments from the flash (frees space)")
    ap.add_argument("--logs", default=os.path.join(HERE, "logs"))
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        sys.exit("No USB serial port found - is the cable plugged in?")
    print(f"Port {port} - waiting for the robot ...")
    link = Link(open_serial(port))

    first = get_attention(link)
    if not first:
        sys.exit("The robot did not answer within 60 s (Serial Monitor still open? wrong port?)")
    print(first)
    while True:                                   # print the rest of the list
        ln = link.line(timeout=0.5)
        if ln is None:
            break
        if ln.startswith("#   "):
            print(ln)
    m = re.search(r"flash free (\d+) of", first)
    if m and int(m.group(1)) < 200000:
        print("WARNING: less than 200 kB free in the flash - a new run may not fit. "
              "Use --erase (after downloading) or --erase-other.")
    if args.erase_other:
        link.send("x")
        link.wait_for("# send y", 5)
        link.send("y")
        print(link.wait_for("# ERASED", 30) or "No confirmation of the erase")
        return
    if args.list:
        return

    link.send("d")
    head = link.wait_for("# DUMP ", 10)
    if not head:
        sys.exit("No answer to the download command")
    complete, n_ok = True, 0
    while True:
        ln = link.line(timeout=10)
        if ln is None:
            print("Timed out during the download")
            complete = False
            break
        if ln.startswith("# DUMP_END"):
            break
        m = re.match(r"# FILE (\S+) (\d+)", ln)
        if not m:
            continue
        name, size = m.group(1), int(m.group(2))
        data = link.exact(size)
        eof = link.wait_for("# EOF", 5)
        if data is None or eof is None:
            print(f"  {name}: INCOMPLETE - not saved")
            complete = False
            continue
        path, what = save_file(name, data, args.logs)
        n_ok += 1
        print(f"  {os.path.relpath(path, HERE)}  ({what})  {summary(data)}")
    print(f"{n_ok} runs downloaded into {os.path.relpath(args.logs, HERE)}/")

    if args.erase:
        if not complete:
            print("Not erasing - the download was not complete. Run the script again.")
            return
        link.send("e")
        link.wait_for("# send y", 5)
        link.send("y")
        ln = link.wait_for("# ERASED", 30)
        print(ln or "No confirmation of the erase - run with --list to check")


if __name__ == "__main__":
    main()
