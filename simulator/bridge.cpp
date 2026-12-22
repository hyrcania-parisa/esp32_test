#include "wall_config.h"

using namespace wall;
static Control<moduleCount> model;
static Pose pose = radarPose;
static unsigned response = defaultResponse;

extern "C" {
void set_response(unsigned index) { if (index < sizeof(responses)/sizeof(responses[0])) response = index; }
int default_response() { return defaultResponse; }
void reset() {
  model = {};
  for (std::size_t i = 0; i < moduleCount; ++i) model.motors[i].reset(modules[i].minAngle);
}
void default_pose(float *out) {
  out[0] = radarPose.x; out[1] = radarPose.y; out[2] = radarPose.yawDegrees;
  out[3] = radarPose.xDirection;
}
void set_pose(float x, float y, float yaw, int direction) { pose = {x, y, yaw, direction}; reset(); }
void region(float *out) {
  out[0] = roi.minX; out[1] = roi.maxX; out[2] = roi.minY; out[3] = roi.maxY;
}
int count_modules() { return moduleCount; }
const char *module_id(int i) { return modules[i].id; }
void module_info(int i, float *out) {
  const auto &m = modules[i];
  out[0] = m.position.x; out[1] = m.position.y; out[2] = m.radius;
  out[3] = m.fullDepth; out[4] = m.maxDepth; out[5] = m.minAngle; out[6] = m.maxAngle;
  out[7] = m.maxSpeed; out[8] = m.acceleration;
}
void observe(const float *xy, int count, uint32_t now) {
  Point points[3];
  if (count < 0 || count > 3) return;
  for (int i = 0; i < count; ++i) points[i] = {xy[2*i], xy[2*i+1]};
  model.track.observe(points, count, now, pose, roi, trackingFor(responses[response]));
}
void step(uint32_t now) {
  model.computeGoals(modules, roi, tracking, now);
  model.advance(modules, responses[response], tickSeconds);
}
int track_state(uint32_t now, float *xy) {
  const auto point = model.track.point();
  xy[0] = point.x; xy[1] = point.y;
  return model.track.status(now, tracking);
}
void motion(int i, float *out) {
  const auto &motor = model.motors[i];
  out[0] = motor.goal; out[1] = motor.angle; out[2] = motor.velocity;
  out[3] = 100 * opening(modules[i], motor.angle);
}
}
