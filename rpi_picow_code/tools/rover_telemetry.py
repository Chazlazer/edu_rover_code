"""
Live wheel telemetry from the EduRover (Pico W) over Wi-Fi.

1. Join this computer to the rover's Wi-Fi:  EduRover  (password: edurover)
   (the Ally can stay connected and keep driving at the same time)
2. Run one of:
     python rover_telemetry.py                 live numbers in the terminal
     python rover_telemetry.py --log run.csv   ...and save every sample to a CSV
     python rover_telemetry.py --plot          live graph of target vs measured
                                               wheel speed (needs: pip install matplotlib)

The script sends "SUB" to the rover once a second; the rover streams data back
while it keeps hearing from us and stops ~3 s after the script is closed.
Column names come from the rover itself (header lines starting with '#').
"""
import argparse
import collections
import csv
import os
import socket
import sys
import time

ROVER_IP = "192.168.8.1"   # WIFI_AP_IP in include/software_configs.h
TELEMETRY_PORT = 5006      # TELEMETRY_PORT in include/software_configs.h
WHEELS = ["LF", "RF", "LB", "RB"]
MODES = {0: "SPIN", 1: "ACKERMAN", 2: "DOUBLE_ACKERMAN", 3: "SIDE", 4: "STANDBY", 5: "PENDULUM"}

SUB_INTERVAL_S = 1.0       # keep-alive; rover times out after 3 s
STALE_S = 1.0              # show "no data" if nothing arrives for this long
BATTERY_LOW_V = 7.0        # BATTERY_LOW_V in include/software_configs.h


def battery_text(s):
    """'7.62 V (68%)' plus a warning when low; '' if the rover doesn't report it."""
    if "bat_v" not in s:
        return ""
    text = f"{s['bat_v']:.2f} V ({s.get('bat_pct', 0):.0f}%)"
    if s["bat_v"] < BATTERY_LOW_V:
        text += "  LOW - charge soon!"
    return text


class Telemetry:
    """Subscribes to the rover and parses its CSV stream into dicts."""

    def __init__(self, ip, port, log_path=None):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.columns = None
        self.latest = None
        self.last_rx = 0.0
        self.last_sub = 0.0
        self.count = 0
        self.log_file = open(log_path, "w", newline="") if log_path else None
        self.log_writer = None

    def poll(self):
        """Send keep-alive if due, then read every waiting packet.
        Returns the list of new samples (dicts)."""
        now = time.time()
        if now - self.last_sub >= SUB_INTERVAL_S:
            try:
                self.sock.sendto(b"SUB", self.addr)
            except OSError:
                pass  # not on the rover's Wi-Fi (yet); keep trying
            self.last_sub = now

        samples = []
        while True:
            try:
                data, _ = self.sock.recvfrom(2048)
            except (BlockingIOError, ConnectionResetError, OSError):
                break
            line = data.decode("ascii", errors="replace").strip()
            if line.startswith("#"):
                self.columns = line[1:].split(",")
                continue
            if not self.columns:
                continue  # wait for the header so we know the column names
            values = line.split(",")
            if len(values) != len(self.columns):
                continue
            try:
                sample = {k: float(v) for k, v in zip(self.columns, values)}
            except ValueError:
                continue
            self.latest = sample
            self.last_rx = now
            self.count += 1
            samples.append(sample)
            self._log(sample)
        return samples

    def _log(self, sample):
        if not self.log_file:
            return
        if self.log_writer is None:
            self.log_writer = csv.DictWriter(self.log_file, fieldnames=self.columns)
            self.log_writer.writeheader()
        self.log_writer.writerow(sample)

    def connected(self):
        return self.latest is not None and time.time() - self.last_rx < STALE_S

    def close(self):
        self.sock.close()
        if self.log_file:
            self.log_file.close()


def format_view(tel):
    """Text block showing the latest sample."""
    if not tel.connected():
        return (f"Waiting for rover at {tel.addr[0]}:{tel.addr[1]} ...\n"
                "Is this computer joined to the EduRover Wi-Fi?")
    s = tel.latest
    mode = MODES.get(int(s["mode"]), str(int(s["mode"])))
    link = "OK" if s["link"] else "LOST (failsafe)"
    lines = [
        f"EduRover telemetry   t={s['t_ms'] / 1000:8.2f} s   samples={tel.count}",
        f"Mode: {mode:<16} Controller: {link}",
        f"Battery: {battery_text(s) or 'not reported'}",
        f"Speed cmd: {s['speed_cmd']:+.3f}   Steer cmd: {s['steer_cmd']:+6.2f} deg   "
        f"Control: {s['loop_us'] / 1000:.2f} ms busy",
        "",
        f"{'Wheel':<6}{'Target':>10}{'Measured':>10}{'Error':>9}{'PWM':>8}{'Steer':>9}",
        f"{'':<6}{'rad/s':>10}{'rad/s':>10}{'rad/s':>9}{'':>8}{'deg':>9}",
    ]
    for w in WHEELS:
        target, vel = s[f"{w}_target"], s[f"{w}_vel"]
        lines.append(f"{w:<6}{target:>+10.2f}{vel:>+10.2f}{target - vel:>+9.2f}"
                     f"{s[f'{w}_pwm']:>+8.0f}{s[f'{w}_steer']:>+9.2f}")
    lines.append("")
    lines.append("Ctrl-C to quit")
    return "\n".join(lines)


def run_text(tel):
    if os.name == "nt":
        os.system("")  # enable ANSI escape codes in the Windows terminal
    while True:
        tel.poll()
        sys.stdout.write("\033[H\033[J" + format_view(tel) + "\n")
        sys.stdout.flush()
        time.sleep(0.2)


def run_plot(tel, window_s):
    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError:
        print("--plot needs matplotlib:  pip install matplotlib")
        sys.exit(1)

    maxlen = int(window_s * 25)  # a bit more than 20 Hz worth of samples
    t = collections.deque(maxlen=maxlen)
    target = {w: collections.deque(maxlen=maxlen) for w in WHEELS}
    meas = {w: collections.deque(maxlen=maxlen) for w in WHEELS}

    fig, axes = plt.subplots(2, 2, sharex=True, figsize=(10, 6))
    lines = {}
    for ax, w in zip(axes.flat, WHEELS):
        ax.set_title(w)
        ax.set_ylabel("rad/s")
        ax.grid(True, alpha=0.3)
        (lt,) = ax.plot([], [], label="target")
        (lm,) = ax.plot([], [], label="measured")
        lines[w] = (lt, lm)
        ax.legend(loc="upper left", fontsize=8)
    for ax in axes[1]:
        ax.set_xlabel("time (s)")
    status = fig.suptitle("Waiting for rover...")

    def update(_frame):
        for s in tel.poll():
            t.append(s["t_ms"] / 1000)
            for w in WHEELS:
                target[w].append(s[f"{w}_target"])
                meas[w].append(s[f"{w}_vel"])
        if not t:
            return
        for ax, w in zip(axes.flat, WHEELS):
            lines[w][0].set_data(t, target[w])
            lines[w][1].set_data(t, meas[w])
            ax.set_xlim(max(t[0], t[-1] - window_s), t[-1] + 0.01)
            ax.relim()
            ax.autoscale_view(scalex=False)
        if tel.connected():
            s = tel.latest
            mode = MODES.get(int(s["mode"]), str(int(s["mode"])))
            status.set_text(f"Mode: {mode}   Speed cmd: {s['speed_cmd']:+.2f}   "
                            f"Steer: {s['steer_cmd']:+.1f} deg   "
                            f"Controller: {'OK' if s['link'] else 'LOST'}"
                            + (f"   Battery: {battery_text(s)}" if battery_text(s) else ""))
        else:
            status.set_text("No data - is this computer on the EduRover Wi-Fi?")

    _anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def main():
    p = argparse.ArgumentParser(description="EduRover wireless telemetry viewer")
    p.add_argument("--ip", default=ROVER_IP, help=f"rover address (default {ROVER_IP})")
    p.add_argument("--port", type=int, default=TELEMETRY_PORT,
                   help=f"telemetry port (default {TELEMETRY_PORT})")
    p.add_argument("--log", metavar="FILE", help="also save every sample to this CSV file")
    p.add_argument("--plot", action="store_true",
                   help="live graph of target vs measured wheel speed (needs matplotlib)")
    p.add_argument("--window", type=float, default=10.0,
                   help="seconds of history shown in the graph (default 10)")
    args = p.parse_args()

    tel = Telemetry(args.ip, args.port, args.log)
    try:
        if args.plot:
            run_plot(tel, args.window)
        else:
            run_text(tel)
    except KeyboardInterrupt:
        pass
    finally:
        tel.close()
        if args.log:
            print(f"Saved {tel.count} samples to {args.log}")


if __name__ == "__main__":
    main()
