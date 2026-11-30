#!/usr/bin/env python3
"""Xbox controller teleop for the Motion Lab (EM8000, EM1500, robot, winch) over the ROS2 bridge.

Input: /joy from joy/game_controller_node (SDL GameController layout, the same for every Xbox pad):
  axes   0 LS left(+)/right(-)   1 LS up(+)/down(-)   2 RS left(+)/right(-)   3 RS up(+)/down(-)
         4 LT  0 released .. -1 pressed               5 RT  0 released .. -1 pressed
  buttons 0 A  1 B  2 X  3 Y  4 View(Back)  5 Xbox  6 Menu(Start)  7 LS click  8 RS click  9 LB  10 RB
          11 D-pad up  12 D-pad down  13 D-pad left  14 D-pad right

Button layout (see the documentation, page "Xbox teleoperation"):
  LT + RT fully pressed      dead man: only then the selected device moves
  D-pad up/right/down/left   select EM8000 / EM1500 / robot / winch (only with the dead man released)
  Y                          speed 10 % -> 30 % -> 100 % -> 10 %
  X                          stick set: Stewart translation <-> rotation, robot A1-A3 <-> A4-A6
  B (hold)                   remote stop (all devices; acts only on a device controlled over ROS2)
  View + Menu (hold)         remote emergency stop (all devices) - NOT a safe emergency stop
  Stewart  translation: LS up/down = x (surge), LS left/right = y (sway), RS up/down = z (heave), RS left/right = yaw
           rotation:    LS left/right = roll, LS up/down = pitch, RS up/down = z, RS left/right = yaw
  Robot    set 1: LS left/right = A1, LS up/down = A2, RS up/down = A3
           set 2: LS left/right = A4, LS up/down = A5, RS left/right = A6
  Winch    RS up/down = velocity (up = up)

Rules:
  * A device is "engaged" when the machine runs, the device is active and its source is REMOTE_ROS2 (13)
    (from /motionlab/status). Not engaged: target = actual and a release is sent (bridge holds actual, no fault).
  * Engaged: the target is sent every cycle (100 Hz). With dead man and selected: the stick velocity (speed level,
    acceleration limit) is integrated onto the target, clamped to the software limits of the PLC. Without: target holds.
  * /joy missing for joy_timeout (controller unplugged, node dead): nothing is published any more. For an engaged
    device the bridge then stops its watchdog and the PLC treats the ROS2 way as lost (fault, emergency stop).
"""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, Float64

A, B, X, Y, VIEW, XBOX, MENU, LSB, RSB, LB, RB, DUP, DDOWN, DLEFT, DRIGHT = range(15)
LSX, LSY, RSX, RSY, LT, RT = range(6)
DEVICES = ["em8000", "em1500", "robot", "winch"]
DPAD_DEVICE = {DUP: "em8000", DRIGHT: "em1500", DDOWN: "robot", DLEFT: "winch"}
SOURCE_ROS2 = 13
SPEEDS = [0.1, 0.3, 1.0]
# copy of the start values of the PLC software limits (GVL_Limits.stEm8000, stEm1500, stRobot); change here when they change in the HMI
D10, D15 = math.radians(10), math.radians(15)
LIMITS = {
    "em8000": ([-0.2, -0.2, -0.8, -D10, -D10, -D10], [0.2, 0.2, 0.8, D10, D10, D15]),
    "em1500": ([-0.15, -0.15, -0.3, -D10, -D10, -D10], [0.15, 0.15, 0.3, D10, D10, D10]),
    "robot": ([math.radians(v) for v in (-150, -30, -200, -280, -100, -90)],
              [math.radians(v) for v in (55, 90, -80, 280, 110, 280)]),
}


class XboxTeleop(Node):
    def __init__(self):
        super().__init__("xbox_teleop")
        p = self.declare_parameter
        self.rate = p("rate_hz", 100.0).value
        self.joy_timeout = p("joy_timeout", 0.5).value
        self.status_timeout = p("status_timeout", 0.5).value
        self.trigger_pressed = p("trigger_pressed", -0.8).value     # LT/RT value below this = pressed
        self.deadman_axes = list(p("deadman_axes", [LT, RT]).value)  # LT + RT (-1 = not used)
        self.deadman_buttons = list(p("deadman_buttons", [-1]).value)
        self.limit_margin = p("limit_margin", 0.95).value           # fraction of the PLC range usable by the teleop
        self.vmax = {"lin": p("stewart_vel_lin", 0.10).value, "ang": p("stewart_vel_ang", 0.10).value,
                     "robot": p("robot_vel", 0.30).value, "winch": p("winch_vel", 0.20).value}
        self.amax = {"lin": p("stewart_acc_lin", 0.20).value, "ang": p("stewart_acc_ang", 0.20).value,
                     "robot": p("robot_acc", 0.50).value, "winch": p("winch_acc", 0.30).value}
        self.stop_factor = p("stop_decel_factor", 3.0).value       # braking after letting go: this times faster

        self.joy = None
        self.t_joy = 0.0
        self.prev_buttons = []
        self.selected = "em8000"
        self.speed_idx = 0
        self.set2 = False                  # Stewart rotation / robot A4-A6
        self.actual = {d: None for d in DEVICES}
        self.target = {d: None for d in DEVICES}
        self.vel = {d: [0.0] * 6 for d in DEVICES}
        self.engaged = {d: False for d in DEVICES}
        self.t_status = 0.0
        self.stop_until = 0.0
        self.em_until = 0.0
        self.joy_ok = False
        self.t_diag = 0.0

        self.create_subscription(Joy, "/joy", self.on_joy, qos_profile_sensor_data)  # matches reliable and best effort
        self.create_subscription(DiagnosticArray, "/motionlab/status", self.on_status, 10)
        for d, topic in (("em8000", "em8000/state"), ("em1500", "em1500/state"), ("robot", "robot/joint_states"),
                         ("winch", "winch/state")):
            # the bridge publishes the states best effort (sensor data QoS)
            self.create_subscription(JointState, f"/motionlab/{topic}", lambda m, d=d: self.on_state(d, m),
                                     qos_profile_sensor_data)
        self.pub_cmd = {d: self.create_publisher(JointState, f"/motionlab/{d}/cmd", 10) for d in ("em8000", "em1500", "robot")}
        self.pub_winch = self.create_publisher(Float64, "/motionlab/winch/cmd", 10)
        self.pub_stop = {d: self.create_publisher(Bool, f"/motionlab/{d}/stop_req", 10) for d in DEVICES}
        self.pub_em = {d: self.create_publisher(Bool, f"/motionlab/{d}/em_stop_req", 10) for d in DEVICES}
        self.pub_diag = self.create_publisher(DiagnosticArray, "/motionlab/teleop/status", 10)
        self.create_timer(1.0 / self.rate, self.cycle)
        self.get_logger().info("Xbox teleop ready: dead man LT + RT, D-pad selects the device, selected: EM8000, speed 10 %")

    # ---------------- inputs ----------------
    def on_joy(self, msg):
        self.joy, self.t_joy = msg, time.monotonic()

    def on_state(self, dev, msg):
        self.actual[dev] = list(msg.position)

    def on_status(self, msg):
        vals = {s.name.split("/")[-1]: {k.key: k.value for k in s.values} for s in msg.status}
        running = vals.get("machine", {}).get("bRunning") == "1"
        for d in DEVICES:
            v = vals.get(d, {})
            self.engaged[d] = running and v.get("bActive") == "1" and v.get("eSource") == str(SOURCE_ROS2)
        self.t_status = time.monotonic()

    def button(self, i):
        return self.joy is not None and i < len(self.joy.buttons) and self.joy.buttons[i] == 1

    def pressed(self, i):  # rising edge
        was = i < len(self.prev_buttons) and self.prev_buttons[i] == 1
        return self.button(i) and not was

    def axis(self, i):
        return self.joy.axes[i] if self.joy is not None and i < len(self.joy.axes) else 0.0

    def deadman(self):
        if self.joy is None:
            return False
        axes = [i for i in self.deadman_axes if i >= 0]      # -1 = not used
        btns = [i for i in self.deadman_buttons if i >= 0]
        if not axes and not btns:
            return False                                       # no dead man configured: never move
        return all(self.axis(i) < self.trigger_pressed for i in axes) and all(self.button(i) for i in btns)

    # ---------------- cycle ----------------
    def cycle(self):
        now = time.monotonic()
        joy_ok = self.joy is not None and now - self.t_joy < self.joy_timeout
        if joy_ok != self.joy_ok:
            if joy_ok:
                self.get_logger().info("controller connected")
            else:
                self.get_logger().error("controller lost: no commands sent any more")
            self.joy_ok = joy_ok
        if not joy_ok:
            for d in DEVICES:
                self.vel[d] = [0.0] * 6
            self.publish_diag(now, False)
            return  # nothing published: engaged devices -> bridge watchdog stops -> PLC: way lost
        if now - self.t_status > self.status_timeout:
            self.engaged = {d: False for d in DEVICES}

        dm = self.deadman()
        self.buttons_edges(dm)
        dt = 1.0 / self.rate

        for d in DEVICES:
            if self.actual[d] is None:
                continue
            if not self.engaged[d]:
                self.target[d] = list(self.actual[d]) if d != "winch" else None
                self.vel[d] = [0.0] * 6
                self.release(d)
                continue
            if self.target[d] is None and d != "winch":
                self.target[d] = list(self.actual[d])
            want = self.stick_vel(d) if (dm and d == self.selected) else [0.0] * 6
            self.integrate(d, want, dt, braking=not (dm and d == self.selected))
            self.send(d)

        stop = now < self.stop_until or self.button(B)
        em = now < self.em_until or (self.button(VIEW) and self.button(MENU))
        for d in DEVICES:
            self.pub_stop[d].publish(Bool(data=stop))
            self.pub_em[d].publish(Bool(data=em))
        self.prev_buttons = list(self.joy.buttons)
        self.publish_diag(now, dm)

    def buttons_edges(self, dm):
        if self.pressed(B):
            self.stop_until = time.monotonic() + 0.5
            self.get_logger().warn("remote stop requested (B)")
        if self.button(VIEW) and self.button(MENU) and (self.pressed(VIEW) or self.pressed(MENU)):
            self.em_until = time.monotonic() + 1.0
            self.get_logger().error("remote EMERGENCY STOP requested (View + Menu)")
        if self.pressed(Y):
            self.speed_idx = (self.speed_idx + 1) % len(SPEEDS)
            self.get_logger().info(f"speed {int(SPEEDS[self.speed_idx] * 100)} %")
        if self.pressed(X):
            self.set2 = not self.set2
            self.get_logger().info("stick set: " + ("Stewart rotation / robot A4-A6" if self.set2 else
                                                     "Stewart translation / robot A1-A3"))
        if dm:
            return  # no device change while moving
        for b, d in DPAD_DEVICE.items():
            if self.pressed(b) and d != self.selected:
                self.selected = d
                self.get_logger().info(f"selected device: {d}")

    def stick_vel(self, d):
        s = SPEEDS[self.speed_idx]
        lx, ly, rx, ry = self.axis(LSX), self.axis(LSY), self.axis(RSX), self.axis(RSY)
        v = [0.0] * 6
        if d in ("em8000", "em1500"):
            vl, va = self.vmax["lin"] * s, self.vmax["ang"] * s
            if self.set2:
                v[3], v[4] = -lx * va, ly * va          # roll: stick right = +roll, pitch: stick up = +pitch
            else:
                v[0], v[1] = ly * vl, lx * vl          # x forward, y left
            v[2], v[5] = ry * vl, rx * va              # z up, yaw left (+)
        elif d == "robot":
            vr = self.vmax["robot"] * s
            if self.set2:
                v[3], v[4], v[5] = -lx * vr, ly * vr, -rx * vr   # stick right / up = joint +
            else:
                v[0], v[1], v[2] = -lx * vr, ly * vr, ry * vr    # stick right / up = joint +
        elif d == "winch":
            v[0] = ry * self.vmax["winch"] * s
        return v

    def integrate(self, d, want, dt, braking):
        kind = ["lin", "lin", "lin", "ang", "ang", "ang"] if d in ("em8000", "em1500") else (
            ["robot"] * 6 if d == "robot" else ["winch"] * 6)
        for i in range(6):
            a = self.amax[kind[i]] * (self.stop_factor if braking else 1.0) * dt
            self.vel[d][i] += max(-a, min(a, want[i] - self.vel[d][i]))
        if d == "winch":
            return
        lo, hi = LIMITS[d]
        band = (1.0 - self.limit_margin) / 2.0
        for i in range(6):
            span = hi[i] - lo[i]
            lo_i, hi_i = lo[i] + band * span, hi[i] - band * span   # e.g. 95 %: 2.5 % kept free at each end
            nxt = self.target[d][i] + self.vel[d][i] * dt
            # only block motion further outwards; never pull the target onto the limit (no jump)
            if (nxt > hi_i and self.vel[d][i] > 0) or (nxt < lo_i and self.vel[d][i] < 0):
                self.vel[d][i] = 0.0
                continue
            self.target[d][i] = nxt

    # ---------------- outputs ----------------
    def send(self, d):
        if d == "winch":
            self.pub_winch.publish(Float64(data=float(self.vel[d][0])))
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.position = [float(v) for v in self.target[d]]
        m.velocity = [float(v) for v in self.vel[d]]
        self.pub_cmd[d].publish(m)

    def release(self, d):
        if d == "winch":
            self.pub_winch.publish(Float64(data=float("nan")))
        else:
            m = JointState()
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub_cmd[d].publish(m)  # empty = release

    def publish_diag(self, now, dm):
        if now - self.t_diag < 0.1:
            return
        self.t_diag = now
        s = DiagnosticStatus(name="motionlab/teleop", hardware_id="xbox")
        s.level = DiagnosticStatus.OK if self.joy_ok else DiagnosticStatus.WARN
        s.message = "ok" if self.joy_ok else "no controller"
        s.values = [KeyValue(key="selected", value=self.selected),
                    KeyValue(key="speed_percent", value=str(int(SPEEDS[self.speed_idx] * 100))),
                    KeyValue(key="stick_set", value="2" if self.set2 else "1"),
                    KeyValue(key="deadman", value=str(int(dm)))]
        s.values += [KeyValue(key=f"{d}_engaged", value=str(int(self.engaged[d]))) for d in DEVICES]
        a = DiagnosticArray(status=[s])
        a.header.stamp = self.get_clock().now().to_msg()
        self.pub_diag.publish(a)


def main():
    rclpy.init()
    node = XboxTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
