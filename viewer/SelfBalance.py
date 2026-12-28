"""Live 3D view of the self-balancing robot.

1. Switch the robot on and connect this computer to its Wi-Fi network
   (name and password are in SelfBalancingRobot/Config.h).
2. python SelfBalance.py

Only real data from the robot is shown. Until it is connected, the model
does not move.
"""

import argparse
import math
import socket
import time

from vpython import (arrow, box, button, canvas, compound, cylinder,
                     rate, vector, wtext)


MAX_PWM = 200
FPS = 50
SMOOTHING = 0.35        # 0..1, higher = faster response

# Robot axes in the scene: +X = its left, +Y = up, +Z = its front
WHEEL_RADIUS = 0.34
WHEEL_X = 0.86

ORANGE = vector(1.0, 0.36, 0.06)
YELLOW = vector(1.0, 0.76, 0.08)
DARK = vector(0.09, 0.09, 0.10)
SILVER = vector(0.75, 0.77, 0.80)

# Same numbers as enum Mode in SelfBalancingRobot.ino: title, hint, colour
MODES = {
    0: ("WAITING", "Lean the robot over, then hold it upright", "#f5b83d"),
    1: ("HAND CHECK", "Keep the wheels in the air", "#5aa9ff"),
    2: ("STARTING", "Hold the robot upright", "#5aa9ff"),
    3: ("BALANCING", "The robot is standing by itself", "#3ddc84"),
}
OFFLINE = "#ff6b5e"

# The picture fills the window and the panel stays on the right. All sizes follow
# the window. GlowScript takes the picture's proportions from its size on the page, so
# stretching the canvas with CSS does not distort the robot. It would distort label()
# text, which is why all text is HTML.
STYLE = """<style>
html,body{height:100%;margin:0;overflow:hidden}
body{background:#121419;color:#dfe4ea;font-family:Segoe UI,Arial,sans-serif}
#glowscript{--panel:clamp(145px,14vw,330px);position:relative;box-sizing:border-box;height:100vh;padding:clamp(6px,1.2vmin,16px);display:grid;
  grid-template-columns:minmax(0,1fr) var(--panel);grid-template-rows:auto minmax(0,1fr);
  gap:0 clamp(6px,1vw,16px)}
#glowscript>div{white-space:normal!important;grid-column:1/-1;grid-row:1}
#glowscript>.glowscript-canvas-wrapper{grid-column:1;grid-row:2;width:100%!important;
  height:100%!important;float:none!important;overflow:hidden;border-radius:10px}
.glowscript-canvas-wrapper canvas{position:absolute!important;left:0;top:0;width:100%!important;
  height:100%!important}
#glowscript>.glowscript-canvas-wrapper+div{grid-column:2;grid-row:2;align-self:start;max-height:100%;
  overflow-y:auto;box-sizing:border-box;display:flex;flex-direction:column;gap:clamp(4px,.9vh,9px);
  background:#1a1f26;border:1px solid #2b333e;border-radius:10px;padding:clamp(6px,.8vw,12px)}
#glowscript span:empty{display:none}
.title{font-size:clamp(16px,2.6vmin,26px);font-weight:bold;padding-bottom:clamp(4px,.8vmin,10px)}
button{flex:none;background:#2a313b!important;color:#eef!important;border:1px solid #475160;
  border-radius:7px;height:clamp(27px,4.8vh,60px);width:100%;margin:0;padding:0;
  font:clamp(12px,2.1vmin,21px) Segoe UI,Arial,sans-serif!important;cursor:pointer}
button:hover{background:#3a4452!important}
.title span{font-size:.65em;font-weight:normal;color:#5fb8ee;margin-left:.8em}
.tilt{position:absolute;left:0;right:var(--panel);top:10vh;text-align:center;pointer-events:none;
  font-size:clamp(20px,4.5vmin,54px);font-weight:600;color:#fff}
.status{min-height:4.6em;font-size:clamp(12px,1.9vmin,20px);color:#aab4c0}
.status b{display:block;font-size:1.25em}
.values div{display:flex;justify-content:space-between;align-items:baseline;gap:6px;
  padding:clamp(2px,.5vh,6px) 0;border-top:1px solid #2b333e;
  font-size:clamp(12px,1.9vmin,20px);color:#8d98a6}
.values b{color:#eef;font-size:1.1em;white-space:nowrap;font-variant-numeric:tabular-nums}
</style>""".replace("\n", " ")


# ---------------- Data from the robot ----------------

class RobotLink:
    """Asks the robot for data and reads its newest packet."""

    def __init__(self, ip, port):
        self.address = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.setblocking(False)
        self.last_hello = 0.0

    def read(self):
        now = time.monotonic()
        if now - self.last_hello > 1.0:
            self.last_hello = now
            try:
                self.sock.sendto(b"hello", self.address)
            except OSError:
                pass            # not connected to the robot's network yet

        latest = None
        while True:
            try:
                data, sender = self.sock.recvfrom(1024)
            except BlockingIOError:
                return latest
            except ConnectionResetError:
                continue        # Windows reports an earlier unreachable packet here
            except OSError:
                return latest
            if sender[0] == self.address[0]:
                latest = parse_packet(data) or latest


def parse_packet(data):
    """b"X:1.0,Y:2.0,..." -> dict, or None if it is damaged."""
    try:
        fields = dict(part.split(":") for part in data.decode("ascii").strip().split(","))
        packet = {
            "roll": float(fields["X"]), "tilt": float(fields["Y"]), "yaw": float(fields["Z"]),
            "out": float(fields["OUT"]), "mode": int(fields["MODE"]),
        }
    except (KeyError, ValueError, UnicodeDecodeError):
        return None
    return packet if all(math.isfinite(v) for v in packet.values()) else None


# ---------------- 3D model ----------------

def build_body():
    """Everything that leans, built around the wheel axle at the origin."""
    parts = []

    def add_box(x, y, z, w, h, d, c):
        parts.append(box(pos=vector(x, y, z), size=vector(w, h, d), color=c))

    def add_cylinder(x, y, z, axis, r, c):
        parts.append(cylinder(pos=vector(x, y, z), axis=axis, radius=r, color=c))

    # Three decks, pillars and screws
    add_box(0, 0.00, 0, 1.34, 0.05, 0.62, ORANGE)
    add_box(0, 0.52, 0, 1.42, 0.05, 0.64, ORANGE)
    add_box(0, 1.02, 0, 1.60, 0.05, 0.68, ORANGE)
    for x in (-0.60, 0.60):
        for z in (-0.25, 0.25):
            add_cylinder(x, 0.02, z, vector(0, 0.50, 0), 0.05, ORANGE)
            add_cylinder(x, 0.54, z, vector(0, 0.48, 0), 0.05, ORANGE)
            add_cylinder(x, 1.045, z, vector(0, 0.025, 0), 0.045, SILVER)

    # Gear motors
    for side in (-1, 1):
        add_box(side * 0.56, 0.10, 0, 0.17, 0.42, 0.20, YELLOW)
        add_cylinder(side * 0.56, 0.31, 0, vector(0, 0.15, 0), 0.085, SILVER)
        add_cylinder(side * 0.62, 0, 0, vector(side * 0.14, 0, 0), 0.03, SILVER)

    # Breadboard with the ESP32 and the motor driver
    add_box(0, 0.06, 0, 0.84, 0.07, 0.42, vector(0.93, 0.93, 0.90))
    add_box(0.12, 0.12, 0, 0.50, 0.04, 0.26, DARK)
    add_box(0.02, 0.15, 0, 0.17, 0.03, 0.17, SILVER)
    add_box(-0.27, 0.12, 0, 0.20, 0.04, 0.24, vector(0.78, 0.09, 0.13))

    # Battery holder with two 18650 cells
    add_box(0, 0.585, 0, 0.86, 0.08, 0.40, DARK)
    for z in (-0.095, 0.095):
        add_cylinder(-0.37, 0.67, z, vector(0.60, 0, 0), 0.085, vector(0.92, 0.94, 0.92))
        add_cylinder(0.23, 0.67, z, vector(0.14, 0, 0), 0.086, vector(0.10, 0.55, 0.32))

    # MPU6050 on the top deck
    add_box(0, 1.055, 0, 0.22, 0.03, 0.17, vector(0.10, 0.28, 0.78))
    add_box(0, 1.075, 0, 0.06, 0.02, 0.06, DARK)

    return compound(parts, origin=vector(0, 0, 0))


def build_wheel(side):
    """The treads and spokes make the rotation visible."""
    x = side * WHEEL_X
    half = 0.11
    parts = [
        cylinder(pos=vector(x - half, 0, 0), axis=vector(2 * half, 0, 0),
                 radius=WHEEL_RADIUS - 0.02, color=DARK),
        cylinder(pos=vector(x - half - 0.005, 0, 0), axis=vector(2 * half + 0.01, 0, 0),
                 radius=0.21, color=YELLOW),
        cylinder(pos=vector(x - half - 0.015, 0, 0), axis=vector(2 * half + 0.03, 0, 0),
                 radius=0.05, color=SILVER),
    ]
    for i in range(18):
        a = 2 * math.pi * i / 18
        tread = box(pos=vector(x, (WHEEL_RADIUS - 0.02) * math.cos(a), (WHEEL_RADIUS - 0.02) * math.sin(a)),
                    size=vector(2 * half, 0.035, 0.06), color=vector(0.20, 0.20, 0.22))
        tread.rotate(angle=a, axis=vector(1, 0, 0))
        parts.append(tread)
    for i in range(3):
        spoke = box(pos=vector(x, 0, 0), size=vector(2 * half + 0.02, 0.38, 0.045), color=vector(0.55, 0.40, 0.03))
        spoke.rotate(angle=math.pi * i / 3, axis=vector(1, 0, 0))
        parts.append(spoke)
    return compound(parts, origin=vector(0, 0, 0))


def build_floor():
    y = -WHEEL_RADIUS
    box(pos=vector(0, y - 0.03, 0), size=vector(7, 0.05, 7), color=vector(0.16, 0.18, 0.21))
    for i in range(-7, 8):
        shade = vector(0.30, 0.34, 0.40)
        box(pos=vector(i * 0.5, y, 0), size=vector(0.012, 0.008, 7), color=shade)
        box(pos=vector(0, y, i * 0.5), size=vector(7, 0.008, 0.012), color=shade)


def orient(obj, yaw, roll, pitch):
    """Point a compound using angles in radians: pitch, then roll, then yaw."""
    left = vector(1, 0, 0)
    up = vector(0, math.cos(pitch), math.sin(pitch))
    for angle, axis in ((roll, vector(0, 0, 1)), (yaw, vector(0, 1, 0))):
        left = left.rotate(angle=angle, axis=axis)
        up = up.rotate(angle=angle, axis=axis)
    obj.axis = left
    obj.up = up


# ---------------- Window ----------------

class Viewer:
    VIEWS = {
        "3D": vector(-0.75, -0.42, -1.0),
        "Side": vector(-1, -0.05, 0),
        "Front": vector(0, -0.08, -1),
        "Top": vector(0, -1, -0.01),
    }

    def __init__(self, link):
        self.link = link
        self.data = None
        self.last_packet = 0.0
        self.shown = {"tilt": 0.0, "roll": 0.0, "yaw": 0.0}
        self.yaw_zero = None
        self.spin = 0.0
        self.balance_start = None

        self.scene = canvas(width=1920, height=1000, background=vector(0.07, 0.08, 0.10),
                            center=vector(0, 0.38, 0), range=1.5, fov=0.6, resizable=False)
        self.scene.title = STYLE + "<div class='title'>Self-Balancing Robot</div>"

        build_floor()
        self.body = build_body()
        self.wheels = [build_wheel(1), build_wheel(-1)]
        self.front = arrow(pos=vector(0, -WHEEL_RADIUS + 0.02, 0.55), axis=vector(0, 0, 0.55),
                           shaftwidth=0.05, color=vector(0.25, 0.75, 1.0))
        self.set_view("3D")

        self.build_panel()

    def build_panel(self):
        self.status = wtext(text="")
        self.values = wtext(text="")
        for name in self.VIEWS:
            button(text=name, bind=lambda b, n=name: self.set_view(n))
        button(text="Reset heading", bind=self.reset_heading)

    def set_view(self, name):
        self.scene.up = vector(0, 1, 0)
        self.scene.center = vector(0, 0.38, 0)
        self.scene.forward = self.VIEWS[name]
        self.scene.range = 1.5

    def reset_heading(self, _):
        self.yaw_zero = None

    def take_packet(self, packet):
        now = time.monotonic()
        self.data = packet
        self.last_packet = now
        if self.yaw_zero is None:
            self.yaw_zero = packet["yaw"]

        if packet["mode"] == 3:
            if self.balance_start is None:
                self.balance_start = now
        else:
            self.balance_start = None

    def connected(self):
        return self.data is not None and time.monotonic() - self.last_packet < 1.0

    def move_robot(self):
        if self.data is None:
            return
        target = {"tilt": self.data["tilt"], "roll": self.data["roll"],
                  "yaw": self.data["yaw"] - (self.yaw_zero or 0.0)}
        for key, value in target.items():
            self.shown[key] += SMOOTHING * (value - self.shown[key])
        tilt, roll, yaw = (math.radians(self.shown[k]) for k in ("tilt", "roll", "yaw"))

        # The motors have no encoders: the wheels turn according to the motor command
        if self.connected():
            self.spin += self.data["out"] / MAX_PWM * 12 / FPS

        orient(self.body, yaw, roll, tilt)
        for wheel in self.wheels:
            orient(wheel, yaw, 0, self.spin)
        heading = vector(math.sin(yaw), 0, math.cos(yaw))
        ground = vector(0, -WHEEL_RADIUS + 0.02, 0)
        self.front.pos = ground + 0.55 * heading
        self.front.axis = 0.55 * heading

    def show_status(self, big, title, hint, shade):
        self.status.text = (f"<div class='status'><b style='color:{shade}'>&#9679; {title}</b>{hint}</div>"
                            f"<div class='tilt'>{big}</div>")

    def update_text(self):
        if self.connected():
            d = self.data
            self.show_status(f"{d['tilt']:+.1f}°", *MODES.get(d["mode"], ("UNKNOWN", "Robot and viewer versions differ", OFFLINE)))
            standing = time.monotonic() - self.balance_start if self.balance_start else 0.0
            values = (f"{self.shown['yaw']:+.0f}°", f"{standing:.0f} s")
        else:
            if self.data:
                self.show_status("", "NO SIGNAL", "Is the robot still on?", OFFLINE)
            else:
                self.show_status("", "NOT CONNECTED",
                                 "Switch the robot on and join its Wi&#8209;Fi network", OFFLINE)
            self.balance_start = None
            values = ("-", "-")
        names = ("Heading", "Balancing")
        self.values.text = "<div class='values'>" + "".join(
            f"<div>{n}<b>{v}</b></div>" for n, v in zip(names, values)) + "</div>"

    def run(self):
        frame = 0
        while True:
            rate(FPS)
            packet = self.link.read()
            if packet:
                self.take_packet(packet)
            self.move_robot()
            if frame % 10 == 0:
                self.update_text()
            frame += 1


def main():
    parser = argparse.ArgumentParser(description="Live 3D view of the self-balancing robot")
    parser.add_argument("--ip", default="192.168.4.1", help="robot address")
    parser.add_argument("--port", type=int, default=4210)
    args = parser.parse_args()
    Viewer(RobotLink(args.ip, args.port)).run()


if __name__ == "__main__":
    main()
