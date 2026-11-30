// C++ copy of the DUTs of the TwinCAT library ML_Remote of the Main PLC, pack_mode 1.
// TwinCAT types: BOOL = uint8_t (bool is 1 byte on x86-64 Linux as well, uint8_t is used to be explicit), INT = int16_t,
// UDINT = uint32_t, ULINT = uint64_t, REAL = float, LREAL = double, BYTE = uint8_t. Little endian on both sides.
// After every change of ST_Remote* in the PLC: adapt this file; the static_asserts check the sizes.
#pragma once
#include <cstddef>
#include <cstdint>

namespace motionlab {

#pragma pack(push, 1)

// ---------------- input (client -> PLC): GVL_Remote.stInRos2 : ST_RemoteIn ----------------
struct RemoteHeaderIn {
  uint32_t nSize;      // must be sizeof(RemoteIn) = 274
  uint32_t nWatchdog;  // +1 per cycle of the remote computer
};
struct RemoteInStewart {
  double aPos[6];      // set position [m, rad]
  double aVel[6];      // set velocity [m/s, rad/s]
  uint8_t bStopReq;
  uint8_t bEmStopReq;
};
struct RemoteInRobot {
  double aQSet[6];     // set joint angles [rad]
  uint8_t bStopReq;
  uint8_t bEmStopReq;
};
struct RemoteInWinch {
  int16_t eCmdType;    // 0 velocity (position is not used yet)
  double fVel;         // [m/s], positive = UP
  double fPos;         // not used yet
  uint8_t bStopReq;
  uint8_t bEmStopReq;
};
struct RemoteIn {
  RemoteHeaderIn stHeader;
  RemoteInStewart stEm8000;
  RemoteInStewart stEm1500;
  RemoteInRobot stRobot;
  RemoteInWinch stWinch;
};

// ---------------- output (PLC -> client): GVL_Remote.stOut : ST_RemoteOut ----------------
struct RemoteHeaderOut {
  uint32_t nSize;      // sizeof(RemoteOut) = 736
  uint32_t nCycle;     // +1 per PLC cycle
  uint32_t nTimeMs;    // PLC time since start [ms]
};
struct RemoteOutMachine {
  int16_t eState, eRunMode, eSelectedMode, eStopReason, nStopSub, eStopDevice, eStopLink;
  uint8_t bRunning, bStartPossible, bEmStopOk, bPlatformOk, bRobotStopOk, bRobotOk, bWinchMode, bResetRequired;
};
struct RemoteOutLink {
  uint8_t bEnabled, bConnected, bInUse, bLayoutOk;
  uint32_t nRxWatchdog;
};
struct RemoteOutJoystick {
  uint8_t bConnected, bValid, bHand, bButton1, bButton2, bButton3, bButtonRear;
  int16_t eTarget;
  float fX, fY, fSlider;
};
struct RemoteOutStewart {
  uint8_t bConnected, bActive, bWarning, bSourceOk;
  int16_t eSubState, eMode, eMotionState, eStatus, eOpMode, eError, eSource;
  uint8_t nDetail;
  float aEta[6], aEta_t[6], aEta_tt[6], aSp[6], aSp_t[6];
};
struct RemoteOutRobot {
  uint8_t bConnected, bActive, bLimitsValid, bAtHome, bHomeValid, bSourceOk;
  int16_t eSubState, eSource;
  float aQ[6], aQ_t[6], aQSet[6];
};
struct RemoteOutWinch {
  uint8_t bConnected, bActive, bSourceOk;
  int16_t eSubState, eSource;
  float fPos, fVel, fSetVel;
};
struct RemoteOutMru {
  uint8_t bConnected, bActive, bInitOk, bWarning;
  int16_t eSubState;
  uint32_t nMaxGapMs;
  float aEta[6], aV[6];
};
struct RemoteOutQtmBody {
  uint8_t bValid;
  float aPos[3];       // [m]
  float aQuat[4];      // w, x, y, z
};
struct RemoteOutQtm {
  uint8_t bConnected, bActive, bInitOk, bWarning;
  int16_t eSubState;
  uint32_t nMaxGapMs, nFrame;
  uint8_t nBodies;
  RemoteOutQtmBody aBody[3];
};
struct RemoteOutLeica {
  uint8_t bConnected, bActive, bBoxOk, bWarning;
  int16_t eSubState;
  uint32_t nMaxGapMs;
  uint8_t bPosValid, bOriValid;
  uint32_t nStatus;
  uint64_t nTimeStamp;
  float fAngleHz, fAngleVt, fDistance;
  float aQuat[4];
};
struct RemoteOut {
  RemoteHeaderOut stHeader;
  RemoteOutMachine stMachine;
  RemoteOutLink aLink[4];      // [0] ADS, [1] EtherCAT, [2] UDP, [3] ROS2 (PLC index 1..4)
  RemoteOutJoystick stJoystick;
  RemoteOutStewart stEm8000;
  RemoteOutStewart stEm1500;
  RemoteOutRobot stRobot;
  RemoteOutWinch stWinch;
  RemoteOutMru stMru1;
  RemoteOutMru stMruStandalone;
  RemoteOutQtm stQtm;
  RemoteOutLeica stLeica;
};

#pragma pack(pop)

static_assert(sizeof(RemoteIn) == 274, "ST_RemoteIn must be 274 bytes");
static_assert(sizeof(RemoteInStewart) == 98 && sizeof(RemoteInRobot) == 50 && sizeof(RemoteInWinch) == 20, "ST_RemoteIn*");
static_assert(sizeof(RemoteOutStewart) == 139 && sizeof(RemoteOutRobot) == 82 && sizeof(RemoteOutWinch) == 19, "ST_RemoteOut*");
static_assert(sizeof(RemoteOutMru) == 58 && sizeof(RemoteOutQtm) == 102 && sizeof(RemoteOutLeica) == 52, "ST_RemoteOut*");
static_assert(sizeof(RemoteOut) == 736, "ST_RemoteOut must be 736 bytes");
// offsets as in the layout file of the Grafana collector
static_assert(offsetof(RemoteOut, stJoystick) == 66 && offsetof(RemoteOut, stEm8000) == 87, "offsets");
static_assert(offsetof(RemoteOut, stRobot) == 365 && offsetof(RemoteOut, stMruStandalone) == 524, "offsets");
static_assert(offsetof(RemoteOut, stQtm) == 582 && offsetof(RemoteOut, stLeica) == 684, "offsets");

}  // namespace motionlab
