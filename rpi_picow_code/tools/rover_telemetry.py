"""
Live wheel telemetry from the EduRover (Pico W) over Wi-Fi.

1. Join this computer to the rover's Wi-Fi:  EduRover  (password: edurover)
   (the Ally can stay connected and keep driving at the same time)
2. Run one of:
     python rover_telemetry.py                 live numbers in the terminal
     python rover_telemetry.py --log run.csv   ...and save every sample to a CSV
     python rover_telemetry.py --plot          live graph of target vs measured
                                               wheel speed (needs: pip install matplotlib)
     python rover_telemetry.py --map           live top-down map of the odometry:
                                               rover, wheel angles and driven path

The script sends "SUB" to the rover once a second; the rover streams data back
while it keeps hearing from us and stops ~3 s after the script is closed.
Column names come from the rover itself (header lines starting with '#').
"""
import argparse
import collections
import csv
import math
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
    if "x" in s:   # odometry / IMU columns (newer firmware)
        imu = {0: "not found", 1: "calibrating - keep still", 2: "OK"}.get(int(s["imu"]), "?")
        lines += [
            "",
            f"Pose (odom): x {s['x']:+7.2f} m   y {s['y']:+7.2f} m   yaw {math.degrees(s['yaw']):+7.1f} deg",
            f"Velocity:    vx {s['vx']:+6.2f} m/s  vy {s['vy']:+6.2f} m/s  wz {math.degrees(s['wz']):+7.1f} deg/s",
            f"IMU: {imu:<26} roll {math.degrees(s['roll']):+6.1f}  pitch {math.degrees(s['pitch']):+6.1f} deg"
            + ("   TIPPED - motors off" if s["tipped"] else ""),
        ]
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


WHEEL_BASE = 0.17   # m, front to back axle (hardware_configs.h)
TRACK_WIDTH = 0.12  # m, left to right wheel
TIRE_RADIUS = 0.04  # m
# Wheel positions in the rover frame (x forward, y left)
WHEEL_POS = {"LF": (WHEEL_BASE / 2, TRACK_WIDTH / 2), "RF": (WHEEL_BASE / 2, -TRACK_WIDTH / 2),
             "LB": (-WHEEL_BASE / 2, TRACK_WIDTH / 2), "RB": (-WHEEL_BASE / 2, -TRACK_WIDTH / 2)}


def run_map(tel):
    """Top-down 2D view of the odometry: the rover, its wheels and the path."""
    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError:
        print("--map needs matplotlib:  pip install matplotlib")
        sys.exit(1)

    trail_x, trail_y = [], []
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)  - forward at reset")
    ax.set_ylabel("y (m)  - left at reset")
    ax.plot([0], [0], "k+", markersize=12)                 # odometry origin
    (trail,) = ax.plot([], [], "-", color="tab:blue", lw=1.5, alpha=0.7)
    (body,) = ax.plot([], [], "-", color="black", lw=2)
    (heading,) = ax.plot([], [], "-", color="tab:red", lw=2)
    wheels = {w: ax.plot([], [], "-", color="tab:gray", lw=5, solid_capstyle="butt")[0] for w in WHEELS}
    info = ax.text(0.01, 0.99, "Waiting for rover...", transform=ax.transAxes, va="top",
                   family="monospace", fontsize=9,
                   bbox=dict(facecolor="white", alpha=0.8, edgecolor="none"))
    fig.suptitle("EduRover odometry   (controller Y = reset,  key C = clear path)")

    def to_world(px, py, x, y, c, s):
        return x + px * c - py * s, y + px * s + py * c

    def on_key(event):
        if event.key in ("c", "C"):
            trail_x.clear()
            trail_y.clear()
    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_frame):
        for s in tel.poll():
            if "x" not in s:
                continue
            x, y = s["x"], s["y"]
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            # Odometry was reset on the rover (Y button): start a new path
            if trail_x and abs(x) < 1e-3 and abs(y) < 1e-3 and math.hypot(trail_x[-1], trail_y[-1]) > 0.02:
                trail_x.clear()
                trail_y.clear()
            if not trail_x or math.hypot(x - trail_x[-1], y - trail_y[-1]) > 0.005:
                trail_x.append(x)
                trail_y.append(y)
        if not tel.connected():
            info.set_text("No data - is this computer on the EduRover Wi-Fi?")
            return
        s = tel.latest
        if "x" not in s:
            info.set_text("Rover firmware has no odometry columns - flash the latest firmware")
            return

        x, y, yaw = s["x"], s["y"], s["yaw"]
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            info.set_text(f"Rover sent a bad pose (x={x} y={y} yaw={yaw}) - press Y to reset")
            return
        c, sn = math.cos(yaw), math.sin(yaw)
        trail.set_data(trail_x, trail_y)

        # Body outline (a bit bigger than the wheel rectangle)
        hl, hw = WHEEL_BASE / 2 + 0.03, TRACK_WIDTH / 2 + 0.01
        corners = [(hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw), (hl, hw)]
        pts = [to_world(px, py, x, y, c, sn) for px, py in corners]
        body.set_data([p[0] for p in pts], [p[1] for p in pts])
        tip = to_world(hl + 0.06, 0, x, y, c, sn)
        heading.set_data([x, tip[0]], [y, tip[1]])

        # Wheels at their steering angles
        for w in WHEELS:
            wx, wy = WHEEL_POS[w]
            d = math.radians(s[f"{w}_steer"])
            dx, dy = TIRE_RADIUS * math.cos(d), TIRE_RADIUS * math.sin(d)
            a = to_world(wx - dx, wy - dy, x, y, c, sn)
            b = to_world(wx + dx, wy + dy, x, y, c, sn)
            wheels[w].set_data([a[0], b[0]], [a[1], b[1]])

        # Keep the path and the rover in view, at least +/-0.5 m
        xs = trail_x + [x]
        ys = trail_y + [y]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        half = max(0.5, (max(xs) - min(xs)) / 2 + 0.3, (max(ys) - min(ys)) / 2 + 0.3)
        ax.set_xlim(cx - half, cx + half)
        ax.set_ylim(cy - half, cy + half)

        imu = {0: "not found", 1: "CALIBRATING - keep still", 2: "OK"}.get(int(s["imu"]), "?")
        mode = MODES.get(int(s["mode"]), str(int(s["mode"])))
        dist = sum(math.hypot(trail_x[i] - trail_x[i - 1], trail_y[i] - trail_y[i - 1])
                   for i in range(1, len(trail_x)))
        info.set_text(f"x {x:+6.2f} m   y {y:+6.2f} m   yaw {math.degrees(yaw):+6.1f} deg\n"
                      f"vx {s['vx']:+5.2f}  vy {s['vy']:+5.2f} m/s   wz {math.degrees(s['wz']):+6.1f} deg/s\n"
                      f"path {dist:5.2f} m   from start {math.hypot(x, y):5.2f} m\n"
                      f"mode {mode}   IMU {imu}"
                      + ("\nTIPPED - motors off" if s["tipped"] else ""))

    _anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    plt.show()


def main():
    p = argparse.ArgumentParser(description="EduRover wireless telemetry viewer")
    p.add_argument("--ip", default=ROVER_IP, help=f"rover address (default {ROVER_IP})")
    p.add_argument("--port", type=int, default=TELEMETRY_PORT,
                   help=f"telemetry port (default {TELEMETRY_PORT})")
    p.add_argument("--log", metavar="FILE", help="also save every sample to this CSV file")
    p.add_argument("--plot", action="store_true",
                   help="live graph of target vs measured wheel speed (needs matplotlib)")
    p.add_argument("--map", action="store_true",
                   help="live top-down 2D map of the odometry: rover + path (needs matplotlib)")
    p.add_argument("--window", type=float, default=10.0,
                   help="seconds of history shown in the graph (default 10)")
    args = p.parse_args()

    tel = Telemetry(args.ip, args.port, args.log)
    try:
        if args.map:
            run_map(tel)
        elif args.plot:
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
