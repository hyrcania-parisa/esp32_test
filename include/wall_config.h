#pragma once
#include "wall_control.h"

namespace wall {
constexpr Region roi{-700, 700, 0, 1000, 15, 75};
// Measured pose relative to the center of the front table edge.
constexpr Pose radarPose{0, -190, 0, -1};
constexpr float virtualYmm = 300;
constexpr float virtualSpeedStep = 50;
constexpr float minVirtualSpeed = 50, maxVirtualSpeed = 1000;
constexpr Tracking tracking{220, 0.14f, 300, 650, 2, 2};
constexpr Tracking liveTracking{220, 0.095f, 450, 580, 2, 2};
constexpr unsigned liveRampMs = 350;
constexpr float liveGoalDeadbandDeg = 0.8f;
constexpr Response responses[] = {
  {"fast",   0.045f, 2.0f, 2.30f},
  {"medium", 0.080f, 1.5f, 1.55f},
  {"soft",   0.140f, 1.0f, 1.00f},
};
struct SpeedTrial { float speed, acceleration; };
constexpr SpeedTrial liveMotion{48, 120};
constexpr SpeedTrial trials[] = {{180, 800}, {240, 1150}, {360, 1800}};
constexpr int trialLowUs = 1000, trialHighUs = 2000;
inline Module trialLimits(Module module, unsigned trial) {
  module.maxSpeed = trials[trial].speed;
  module.acceleration = trials[trial].acceleration;
  return module;
}
inline float trialMin(Module module) {
  const float a = angleForPulse(module, trialLowUs), b = angleForPulse(module, trialHighUs);
  return a < b ? a : b;
}
inline float trialMax(Module module) {
  const float a = angleForPulse(module, trialLowUs), b = angleForPulse(module, trialHighUs);
  return a > b ? a : b;
}
inline float trialGoal(Module module, float spatialGoal) {
  const float lo = trialMin(module), hi = trialMax(module);
  return lo + opening(module, spatialGoal) * (hi - lo);
}
constexpr unsigned defaultResponse = 1;
constexpr uint32_t tickUs = 20000;
constexpr float tickSeconds = tickUs * 0.000001f;

inline Tracking trackingFor(Response response) {
  Tracking selected = tracking;
  selected.timeConstant = response.filterSeconds;
  return selected;
}
// Logical angles based on existing tested pulse travel, pending physical angle calibration.
// Right stays first for the legacy single-servo manual commands.
constexpr Module modules[] = {
  {"R", 15, {270, -190}, 400, 20, 250, 1000, 0, 180, 1, 36, 105, 500, 2500},
  {"L", 18, {-270, -190}, 400, 20, 250, 1000, 0, 180, 1, 36, 105, 500, 2500},
};
constexpr std::size_t moduleCount = sizeof(modules) / sizeof(modules[0]);
}
