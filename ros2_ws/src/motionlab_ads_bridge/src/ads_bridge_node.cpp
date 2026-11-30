// ROS2 <-> Main_PLC bridge for the Motion Lab remote way ROS2 (E_RemoteLink 4, source REMOTE_ROS2 = 13).
// Built like the MAS418 example (github.com/kristianmk/ros2-examples-ads): Beckhoff AdsLib, AdsDevice + AdsVariable<T>.
//
// PLC side (nothing to change there):
//   GVL_Remote.stOut    : ST_RemoteOut (736 B)  -> read every cycle, published as ROS topics
//   GVL_Remote.stInRos2 : ST_RemoteIn  (274 B)  <- written every cycle from the command topics (only if write_enabled)
// The PLC counts the way as connected while stHeader.nWatchdog keeps changing (500 ms) and nSize = 274 (FB_RemoteLink).
// A device only takes these set values if ROS2 is its selected source in the HMI.
//
// Safety rules:
//   * Before a device has received a command, its set values are its actual values (hold, velocity 0).
//   * Commands received and then missing for longer than cmd_timeout: the watchdog stops, the PLC sees the way as lost
//     (fault of the controlling device, emergency stop as for every lost link). After cmd_forget the device goes back to
//     "hold actual" and the watchdog runs again.
//   * Release: an empty JointState (winch: NaN) puts a device back to "hold actual" without a watchdog fault.
//   * Remote stop / emergency stop requests are NOT a safe emergency stop (TwinSAFE stays the safe one).

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "AdsDevice.h"
#include "AdsLib.h"
#include "AdsVariable.h"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "motionlab_ads_bridge/remote_structs.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using sensor_msgs::msg::JointState;

namespace motionlab {

// ---------------- ADS (as in the course example) ----------------
struct AdsVariables {
  AdsVariables() = delete;
  AdsVariables(const AdsDevice& route, const std::string& symOut, const std::string& symIn)
      : out{route, symOut}, in{route, symIn} {}
  AdsVariable<RemoteOut> out;  // GVL_Remote.stOut
  AdsVariable<RemoteIn> in;    // GVL_Remote.stInRos2
};

class AdsHandler {
 public:
  AdsHandler(const std::string& ip, const AmsNetId& netId, uint16_t port, const std::string& symOut,
             const std::string& symIn, uint32_t timeoutMs)
      : route_{ip, netId, port}, ads_{(route_.SetTimeout(timeoutMs), route_), symOut, symIn} {}

  AdsDeviceState state() const { return route_.GetState(); }
  RemoteOut readOut() const { return ads_.out; }
  void writeIn(const RemoteIn& v) const { ads_.in = v; }

 private:
  AdsDevice route_;
  AdsVariables ads_;
};

// ---------------- node ----------------
static const std::vector<std::string> kPose{"x", "y", "z", "roll", "pitch", "yaw"};
static const std::vector<std::string> kJoints{"a1", "a2", "a3", "a4", "a5", "a6"};

struct DeviceCmd {
  std::optional<rclcpp::Time> tLast;  // empty = no command / forgotten -> hold actual
  std::array<double, 6> pos{};
  std::array<double, 6> vel{};
  bool stop = false;
  bool em = false;
};

class BridgeNode : public rclcpp::Node {
 public:
  BridgeNode() : Node("motionlab_bridge") {
    plcIp_ = declare_parameter("plc_ip", std::string("192.168.90.150"));
    plcNetId_ = declare_parameter("plc_netid", std::string("192.168.0.235.1.1"));
    plcPort_ = declare_parameter("plc_port", 851);
    localNetId_ = declare_parameter("local_netid", std::string("192.168.90.102.1.1"));
    symOut_ = declare_parameter("symbol_out", std::string("GVL_Remote.stOut"));
    symIn_ = declare_parameter("symbol_in", std::string("GVL_Remote.stInRos2"));
    const double rate = declare_parameter("rate_hz", 100.0);
    statusPeriod_ = 1.0 / declare_parameter("status_rate_hz", 10.0);
    cmdTimeout_ = declare_parameter("cmd_timeout", 0.2);
    cmdForget_ = declare_parameter("cmd_forget", 5.0);
    writeEnabled_ = declare_parameter("write_enabled", false);
    adsTimeoutMs_ = declare_parameter("ads_timeout_ms", 500);

    // the standalone AmsRouter of AdsLib needs the own NetId before the first AdsDevice
    bhf::ads::SetLocalAddress(make_AmsNetId(localNetId_));

    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    pubRaw_ = create_publisher<std_msgs::msg::UInt8MultiArray>("out/raw", qos);
    pubStatus_ = create_publisher<DiagnosticArray>("status", 10);
    pubBridge_ = create_publisher<DiagnosticArray>("bridge/status", 10);
    pubJoy_ = create_publisher<sensor_msgs::msg::Joy>("joystick", qos);
    for (const char* t : {"em8000/state", "em8000/setpoint", "em1500/state", "em1500/setpoint", "robot/joint_states",
                          "robot/setpoint", "winch/state", "mru1/state", "mru2/state"}) {
      pubJs_[t] = create_publisher<JointState>(t, qos);
    }

    for (const char* dev : {"em8000", "em1500", "robot"}) {
      std::string d = dev;
      subs_.push_back(create_subscription<JointState>(
          d + "/cmd", 10, [this, d](JointState::ConstSharedPtr m) { onJointCmd(d, *m); }));
    }
    subs_.push_back(create_subscription<std_msgs::msg::Float64>(
        "winch/cmd", 10, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
          auto& c = cmd_["winch"];
          if (std::isnan(m->data)) {  // release: back to velocity 0 without a watchdog fault
            c.tLast.reset();
            return;
          }
          c.vel[0] = m->data;
          c.tLast = now();
        }));
    for (const char* dev : {"em8000", "em1500", "robot", "winch"}) {
      std::string d = dev;
      subs_.push_back(create_subscription<std_msgs::msg::Bool>(
          d + "/stop_req", 10, [this, d](std_msgs::msg::Bool::ConstSharedPtr m) { cmd_[d].stop = m->data; }));
      subs_.push_back(create_subscription<std_msgs::msg::Bool>(
          d + "/em_stop_req", 10, [this, d](std_msgs::msg::Bool::ConstSharedPtr m) { cmd_[d].em = m->data; }));
    }

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { cycle(); });
    RCLCPP_INFO(get_logger(), "PLC %s (%s:%ld), local %s, %.0f Hz, write %s", plcIp_.c_str(), plcNetId_.c_str(),
                plcPort_, localNetId_.c_str(), rate, writeEnabled_ ? "on" : "OFF");
  }

 private:
  void onJointCmd(const std::string& dev, const JointState& m) {
    if (m.position.empty()) {  // release: back to "hold actual" without a watchdog fault (e.g. teleop lets go)
      cmd_[dev].tLast.reset();
      return;
    }
    if (m.position.size() != 6) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s/cmd: 6 positions expected, got %zu", dev.c_str(),
                           m.position.size());
      return;
    }
    auto& c = cmd_[dev];
    std::copy(m.position.begin(), m.position.end(), c.pos.begin());
    if (m.velocity.size() == 6) {
      std::copy(m.velocity.begin(), m.velocity.end(), c.vel.begin());
    } else {
      c.vel.fill(0.0);
    }
    c.tLast = now();
  }

  bool connect() {
    try {
      auto h = std::make_unique<AdsHandler>(plcIp_, make_AmsNetId(plcNetId_), static_cast<uint16_t>(plcPort_), symOut_,
                                            symIn_, static_cast<uint32_t>(adsTimeoutMs_));
      const auto st = h->state();
      if (st.ads != ADSSTATE_RUN) {
        RCLCPP_ERROR(get_logger(), "PLC not in RUN (ads state %d)", static_cast<int>(st.ads));
        return false;
      }
      const RemoteOut out = h->readOut();
      if (out.stHeader.nSize != sizeof(RemoteOut)) {
        RCLCPP_ERROR(get_logger(), "layout mismatch: PLC nSize %u, remote_structs.hpp %zu", out.stHeader.nSize,
                     sizeof(RemoteOut));
        return false;
      }
      ads_ = std::move(h);
      RCLCPP_INFO(get_logger(), "connected to the PLC");
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "connect: %s", e.what());
      return false;
    }
  }

  void cycle() {
    const auto t = now();
    if (!ads_) {
      if (tRetry_ && t < *tRetry_) return;
      if (!connect()) {
        tRetry_ = t + rclcpp::Duration(5s);
        return;
      }
    }
    RemoteOut out;
    try {
      out = ads_->readOut();
      if (writeEnabled_) writeIn(out, t);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "ADS: %s", e.what());
      ads_.reset();
      tRetry_ = t + rclcpp::Duration(5s);
      return;
    }
    publish(out, t);
  }

  void writeIn(const RemoteOut& out, const rclcpp::Time& t) {
    bool streamsOk = true;
    for (auto& [dev, c] : cmd_) {
      if (!c.tLast) continue;
      const double age = (t - *c.tLast).seconds();
      if (age > cmdForget_) {
        RCLCPP_WARN(get_logger(), "%s: no command for %.1f s, back to hold actual", dev.c_str(), cmdForget_);
        c.tLast.reset();
      } else if (age > cmdTimeout_) {
        streamsOk = false;
      }
    }
    if (!streamsOk && !linkFrozen_) {
      RCLCPP_ERROR(get_logger(), "command stream stale: watchdog stopped, the PLC will see the ROS2 way as lost");
    }
    linkFrozen_ = !streamsOk;
    if (streamsOk) ++watchdog_;

    RemoteIn in{};
    in.stHeader.nSize = sizeof(RemoteIn);
    in.stHeader.nWatchdog = watchdog_;
    auto stewart = [&](const std::string& dev, const RemoteOutStewart& act, RemoteInStewart& dst) {
      const auto& c = cmd_[dev];
      for (int i = 0; i < 6; ++i) {
        dst.aPos[i] = c.tLast ? c.pos[i] : static_cast<double>(act.aEta[i]);  // hold actual
        dst.aVel[i] = c.tLast ? c.vel[i] : 0.0;
      }
      dst.bStopReq = c.stop;
      dst.bEmStopReq = c.em;
    };
    stewart("em8000", out.stEm8000, in.stEm8000);
    stewart("em1500", out.stEm1500, in.stEm1500);
    const auto& r = cmd_["robot"];
    for (int i = 0; i < 6; ++i) in.stRobot.aQSet[i] = r.tLast ? r.pos[i] : static_cast<double>(out.stRobot.aQ[i]);
    in.stRobot.bStopReq = r.stop;
    in.stRobot.bEmStopReq = r.em;
    const auto& w = cmd_["winch"];
    in.stWinch.eCmdType = 0;
    in.stWinch.fVel = w.tLast ? w.vel[0] : 0.0;
    in.stWinch.bStopReq = w.stop;
    in.stWinch.bEmStopReq = w.em;
    ads_->writeIn(in);
  }

  // fields of packed structs are copied element by element (no references to packed members)
  void js(const std::string& topic, const std::vector<std::string>& names, std::vector<double> pos,
          std::vector<double> vel, const rclcpp::Time& t) {
    JointState m;
    m.header.stamp = t;
    m.name = names;
    m.position = std::move(pos);
    m.velocity = std::move(vel);
    pubJs_[topic]->publish(m);
  }

  static KeyValue kv(const std::string& k, double v) {
    KeyValue x;
    x.key = k;
    char buf[32];
    if (std::nearbyint(v) == v && std::fabs(v) < 1e15) {
      std::snprintf(buf, sizeof(buf), "%.0f", v);  // integers, BOOL, enums without decimals
    } else {
      std::snprintf(buf, sizeof(buf), "%.6g", v);
    }
    x.value = buf;
    return x;
  }

  void publish(const RemoteOut& o, const rclcpp::Time& t) {
    std_msgs::msg::UInt8MultiArray raw;
    raw.data.resize(sizeof(RemoteOut));
    std::memcpy(raw.data.data(), &o, sizeof(RemoteOut));
    pubRaw_->publish(raw);

#define V6(a) std::vector<double>{a[0], a[1], a[2], a[3], a[4], a[5]}
    js("em8000/state", kPose, V6(o.stEm8000.aEta), V6(o.stEm8000.aEta_t), t);
    js("em8000/setpoint", kPose, V6(o.stEm8000.aSp), V6(o.stEm8000.aSp_t), t);
    js("em1500/state", kPose, V6(o.stEm1500.aEta), V6(o.stEm1500.aEta_t), t);
    js("em1500/setpoint", kPose, V6(o.stEm1500.aSp), V6(o.stEm1500.aSp_t), t);
    js("robot/joint_states", kJoints, V6(o.stRobot.aQ), V6(o.stRobot.aQ_t), t);
    js("robot/setpoint", kJoints, V6(o.stRobot.aQSet), {}, t);
    js("winch/state", {"winch"}, {o.stWinch.fPos}, {o.stWinch.fVel}, t);
    js("mru1/state", kPose, V6(o.stMru1.aEta), V6(o.stMru1.aV), t);
    js("mru2/state", kPose, V6(o.stMruStandalone.aEta), V6(o.stMruStandalone.aV), t);
#undef V6

    sensor_msgs::msg::Joy joy;
    joy.header.stamp = t;
    const auto& j = o.stJoystick;
    joy.axes = {j.fX, j.fY, j.fSlider};
    joy.buttons = {j.bButton1, j.bButton2, j.bButton3, j.bButtonRear, j.bHand};
    pubJoy_->publish(joy);

    if (tStatus_ && (t - *tStatus_).seconds() < statusPeriod_) return;
    tStatus_ = t;
    DiagnosticArray arr;
    arr.header.stamp = t;
    auto status = [&](const std::string& name, std::vector<KeyValue> v, bool warn = false) {
      DiagnosticStatus s;
      s.name = "motionlab/" + name;
      s.hardware_id = "Main_PLC";
      s.level = warn ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
      s.values = std::move(v);
      arr.status.push_back(s);
    };
    const auto& m = o.stMachine;
    status("plc", {kv("nCycle", o.stHeader.nCycle), kv("nTimeMs", o.stHeader.nTimeMs)});
    status("machine", {kv("eState", m.eState), kv("eRunMode", m.eRunMode), kv("eSelectedMode", m.eSelectedMode),
                       kv("eStopReason", m.eStopReason), kv("nStopSub", m.nStopSub), kv("eStopDevice", m.eStopDevice),
                       kv("eStopLink", m.eStopLink), kv("bRunning", m.bRunning), kv("bStartPossible", m.bStartPossible),
                       kv("bEmStopOk", m.bEmStopOk), kv("bPlatformOk", m.bPlatformOk),
                       kv("bRobotStopOk", m.bRobotStopOk), kv("bRobotOk", m.bRobotOk), kv("bWinchMode", m.bWinchMode),
                       kv("bResetRequired", m.bResetRequired)});
    const char* links[4] = {"link_ads", "link_ecat", "link_udp", "link_ros2"};
    for (int i = 0; i < 4; ++i) {
      const auto& l = o.aLink[i];
      status(links[i], {kv("bEnabled", l.bEnabled), kv("bConnected", l.bConnected), kv("bInUse", l.bInUse),
                        kv("bLayoutOk", l.bLayoutOk), kv("nRxWatchdog", l.nRxWatchdog)});
    }
    auto stw = [&](const std::string& n, const RemoteOutStewart& s) {
      status(n, {kv("bConnected", s.bConnected), kv("bActive", s.bActive), kv("bWarning", s.bWarning),
                 kv("bSourceOk", s.bSourceOk), kv("eSubState", s.eSubState), kv("eMode", s.eMode),
                 kv("eMotionState", s.eMotionState), kv("eStatus", s.eStatus), kv("eOpMode", s.eOpMode),
                 kv("eError", s.eError), kv("eSource", s.eSource), kv("nDetail", s.nDetail)},
             s.bActive && !s.bConnected);
    };
    stw("em8000", o.stEm8000);
    stw("em1500", o.stEm1500);
    const auto& r = o.stRobot;
    status("robot", {kv("bConnected", r.bConnected), kv("bActive", r.bActive), kv("bLimitsValid", r.bLimitsValid),
                     kv("bAtHome", r.bAtHome), kv("bHomeValid", r.bHomeValid), kv("bSourceOk", r.bSourceOk),
                     kv("eSubState", r.eSubState), kv("eSource", r.eSource)},
           r.bActive && !r.bConnected);
    const auto& w = o.stWinch;
    status("winch", {kv("bConnected", w.bConnected), kv("bActive", w.bActive), kv("bSourceOk", w.bSourceOk),
                     kv("eSubState", w.eSubState), kv("eSource", w.eSource), kv("fSetVel", w.fSetVel)},
           w.bActive && !w.bConnected);
    auto mru = [&](const std::string& n, const RemoteOutMru& x) {
      status(n, {kv("bConnected", x.bConnected), kv("bActive", x.bActive), kv("bInitOk", x.bInitOk),
                 kv("bWarning", x.bWarning), kv("eSubState", x.eSubState), kv("nMaxGapMs", x.nMaxGapMs)},
             x.bActive && !x.bConnected);
    };
    mru("mru1", o.stMru1);
    mru("mru2", o.stMruStandalone);
    pubStatus_->publish(arr);

    DiagnosticArray b;
    b.header.stamp = t;
    DiagnosticStatus s;
    s.name = "motionlab/bridge";
    s.hardware_id = "motionlabserver";
    s.level = linkFrozen_ ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
    s.message = linkFrozen_ ? "command stream stale, watchdog stopped" : "ok";
    s.values = {kv("watchdog", watchdog_), kv("write_enabled", writeEnabled_)};
    for (const char* d : {"em8000", "em1500", "robot", "winch"}) {
      KeyValue x;
      x.key = std::string(d) + "_mode";
      x.value = cmd_[d].tLast ? "ros_cmd" : "hold_actual";
      s.values.push_back(x);
    }
    b.status.push_back(s);
    pubBridge_->publish(b);
  }

  std::string plcIp_, plcNetId_, localNetId_, symOut_, symIn_;
  int64_t plcPort_, adsTimeoutMs_;
  double statusPeriod_, cmdTimeout_, cmdForget_;
  bool writeEnabled_;

  std::unique_ptr<AdsHandler> ads_;
  std::map<std::string, DeviceCmd> cmd_{{"em8000", {}}, {"em1500", {}}, {"robot", {}}, {"winch", {}}};
  uint32_t watchdog_ = 0;
  bool linkFrozen_ = false;
  std::optional<rclcpp::Time> tRetry_, tStatus_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr pubRaw_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr pubStatus_, pubBridge_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pubJoy_;
  std::map<std::string, rclcpp::Publisher<JointState>::SharedPtr> pubJs_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
};

}  // namespace motionlab

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<motionlab::BridgeNode>());
  rclcpp::shutdown();
  return 0;
}
