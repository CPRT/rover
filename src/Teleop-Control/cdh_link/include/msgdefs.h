#ifndef MSGDEFS_H
#define MSGDEFS_H

#include <stdint.h>

#include "interfaces/msg/system_telemetry.hpp"

enum NavStatus : int8_t { NO_FIX = -1, FIX = 0 };
enum ArmMode : uint8_t { OFF, IDLE, IK, JOG };

struct MotorStatus {
  float bus_voltage;
  float current;
  double position;
  double velocity;
  uint32_t errors;
};

struct DriveStatusMsg {
  MotorStatus motors[8];
};

struct NavInfoMsg {
  double latitude;
  double longitude;
  double altitude;
  double heading;
  double variances[3];
  NavStatus status;
};

struct SysInfoMsg {
  uint8_t cpu_usage;
  uint8_t mem_usage;
  uint8_t gpu_usage;
  uint8_t core_temp;
};

struct ArmStatusMsg {
  float x;
  float y;
  float z;
  float roll;
  float pitch;
  float yaw;
  float eef;
  MotorStatus joints[7];
  ArmMode mode;
};

#define APID_DRIVESTATUSMSG 1
#define APID_NAVINFOMSG 2
#define APID_SYSINFOMSG 3
#define APID_FLDRSTATUSMSG 4
#define APID_FRDRSTATUSMSG 5
#define APID_RLDRSTATUSMSG 6
#define APID_RRDRSTATUSMSG 7
#define APID_FLSWSTATUSMSG 8
#define APID_FRSWSTATUSMSG 9
#define APID_RLSWSTATUSMSG 10
#define APID_RRSWSTATUSMSG 11

struct HeartbeatCmd {
  uint8_t spare;
};

struct DriveCtrlCmd {
  int16_t x;
  int16_t y;
  int16_t yaw;
};

struct DriveThrottleCmd {
  int16_t throttle;
};

struct ArmJogCmd {
  int16_t joint1;
  int16_t joint2;
  int16_t joint3;
  int16_t joint4;
  int16_t joint5;
  int16_t joint6;
  int16_t eef;
  int16_t throttle;
};

struct ArmSetModeCmd {
  ArmMode mode;
};

#define APID_HEARTBEAT 0
#define APID_DRIVECTRLCMD 1
#define APID_DRIVETHROTTLECMD 2
#define APID_ARMJOGCMD 3
#define APID_ARMSETMODECMD 4

#endif // MSGDEFS_H
