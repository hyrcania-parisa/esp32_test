#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace wall {
struct Point { float x, y; };
struct Pose { float x, y, yawDegrees; int xDirection; };
struct Region { float minX, maxX, minY, maxY, reentryMargin, sideFade; };
struct Tracking {
  float gate, timeConstant;
  uint32_t holdMs, releaseMs;
  unsigned acquireFrames, exitFrames;
};
struct Response { const char *name; float filterSeconds, speedScale, accelerationScale; };
struct Module {
  const char *id;
  uint8_t pin;
  Point position;
  float radius, fullWidth, fullDepth, maxDepth;
  float minAngle, maxAngle;
  int direction;
  float maxSpeed, acceleration;
  int minPulse, maxPulse;
};

inline float clamp(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline float smooth(float x) {
  x = clamp(x, 0, 1);
  return x*x*(3 - 2*x);
}
inline Point transform(Point raw, Pose pose) {
  const float yaw = pose.yawDegrees * 0.01745329252f;
  const float c = std::cos(yaw), s = std::sin(yaw), x = raw.x * pose.xDirection;
  return {pose.x + c*x - s*raw.y, pose.y + s*x + c*raw.y};
}
inline bool contains(Point p, Region r, float margin = 0) {
  return p.x >= r.minX + margin && p.x <= r.maxX - margin &&
         p.y >= r.minY + margin && p.y <= r.maxY - margin;
}
inline float separation(Point a, Point b) {
  const float x = a.x-b.x, y = a.y-b.y;
  return x*x + y*y;
}

class Tracker {
  Point filtered{}, last{}, candidate{};
  uint32_t observed = 0, candidateAt = 0, acquiredAt = 0;
  unsigned confirmations = 0, outsideFrames = 0;
  bool locked = false, reacquiring = false, exited = false, matched = false;
public:
  enum Status { Empty, Tracked, Holding, Lost, Exited };
  static const char *label(Status state) {
    switch (state) {
      case Tracked: return "TRACKED";
      case Holding: return "HOLD";
      case Lost: return "LOST";
      case Exited: return "EXIT";
      default: return "EMPTY";
    }
  }
  Status status(uint32_t now, Tracking config) const {
    if (!locked) return exited ? Exited : Empty;
    const uint32_t age = now - observed;
    return age <= config.holdMs ? (age <= 120 && matched && !outsideFrames ? Tracked : Holding) : Lost;
  }
  Point point() const { return filtered; }
  float activation(uint32_t now, uint32_t rampMs) const {
    return locked ? smooth(float(now - acquiredAt) / rampMs) : 0;
  }

  void observe(const Point *raw, std::size_t count, uint32_t now,
               Pose pose, Region roi, Tracking config) {
    matched = false;
    if (locked && now - observed >= config.releaseMs) {
      locked = false;
      confirmations = 0;
      reacquiring = true;
      outsideFrames = 0;
    }
    if (now - candidateAt > 220) confirmations = 0;
    Point best{};
    float bestCost = -1;
    const float gateSquared = config.gate * config.gate;
    for (std::size_t i = 0; i < count; ++i) {
      const Point p = transform(raw[i], pose);
      const float margin = !locked && reacquiring ? roi.reentryMargin : 0;
      // Only assess exterior observations for an already-associated track.
      if (!locked && !contains(p, roi, margin)) continue;
      const float cost = locked ? separation(p, last) :
                         confirmations ? separation(p, candidate) : p.y;
      if ((locked || confirmations) && cost > gateSquared) continue;
      if (bestCost < 0 || cost < bestCost) {
        best = p;
        bestCost = cost;
      }
    }
    if (bestCost < 0) {
      confirmations = outsideFrames = 0;
      return;
    }
    if (locked && !contains(best, roi)) {
      if (++outsideFrames >= config.exitFrames) {
        locked = false;
        reacquiring = exited = true;
        confirmations = outsideFrames = 0;
      }
      return;
    }
    outsideFrames = 0;
    if (!locked) {
      candidate = best;
      candidateAt = now;
      if (++confirmations < config.acquireFrames) return;
      locked = true;
      exited = false;
      filtered = best;
      acquiredAt = now;
      confirmations = 0;
    } else {
      const uint32_t elapsed = now - observed;
      if (elapsed > config.holdMs) {
        filtered = best;
        acquiredAt = now;
      }
      // A brief gap must not count as many clean samples in the filter.
      const float dt = clamp(elapsed * 0.001f, 0, 0.12f);
      const float blend = 1 - std::exp(-dt / config.timeConstant);
      filtered.x += blend * (best.x - filtered.x);
      filtered.y += blend * (best.y - filtered.y);
    }
    matched = true;
    last = best;
    observed = now;
  }
};

inline float sideFade(Point point, Region roi) {
  if (!contains(point, roi)) return 0;
  if (roi.sideFade <= 0) return 1;
  const float left = point.x - roi.minX, right = roi.maxX - point.x;
  return smooth((left < right ? left : right) / roi.sideFade);
}

inline float horizontalInfluence(Module module, Point target) {
  const float lateral = std::fabs(target.x - module.position.x);
  return 1 - smooth((lateral - module.fullWidth) / (module.radius - module.fullWidth));
}

inline float influence(Module m, Point target) {
  const float depth = 1 - smooth((target.y - m.fullDepth) / (m.maxDepth - m.fullDepth));
  return horizontalInfluence(m, target) * depth;
}

inline float spatialTarget(Module module, Point point, Region roi, bool visible, bool xOnly = false) {
  const float weight = visible
      ? (xOnly ? horizontalInfluence(module, point) : influence(module, point)) * sideFade(point, roi)
      : 0;
  return module.minAngle + weight * (module.maxAngle - module.minAngle);
}

struct VirtualWalk {
  bool active = false;
  uint32_t started = 0;
  float speed = 250;
  Point position(uint32_t now, Region roi, float y) const {
    const float x = active ? roi.minX + speed * (now-started) * 0.001f : roi.minX;
    return {clamp(x, roi.minX, roi.maxX), y};
  }
  void begin(uint32_t now) { started = now; active = true; }
  bool finished(uint32_t now, Region roi, float y) const {
    return active && position(now, roi, y).x >= roi.maxX;
  }
};

struct Motion {
  float angle = 0, velocity = 0, goal = 0;
  void reset(float initial) { goal = angle = initial; velocity = 0; }
  void step(Module m, float aim, float dt) {
    goal = clamp(aim, m.minAngle, m.maxAngle);
    const float error = goal - angle;
    const float dv = m.acceleration * dt;
    // End-of-step velocity with enough room to brake on later samples.
    const float brakingSpeed = std::sqrt(dv*dv + 2*m.acceleration*std::fabs(error)) - dv;
    const float desired = std::copysign(clamp(brakingSpeed, 0, m.maxSpeed), error);
    const float nextVelocity = velocity + clamp(desired - velocity, -dv, dv);
    const float nextAngle = angle + 0.5f * (velocity + nextVelocity) * dt;
    angle = clamp(nextAngle, m.minAngle, m.maxAngle);
    if (std::fabs(goal-angle) < 0.001f && std::fabs(velocity) <= dv && std::fabs(nextVelocity) <= dv) {
      angle = goal;
      velocity = 0;
    } else {
      velocity = nextVelocity;
    }
  }
};

inline float opening(Module m, float angle) {
  return clamp((angle - m.minAngle) / (m.maxAngle - m.minAngle), 0, 1);
}
inline int pulse(Module m, float angle) {
  const float fraction = opening(m, angle);
  return std::lround(m.minPulse + (m.maxPulse-m.minPulse) *
                     (m.direction > 0 ? fraction : 1-fraction));
}
inline float angleForPulse(Module m, int us) {
  const float fraction = clamp(float(us-m.minPulse)/(m.maxPulse-m.minPulse), 0, 1);
  return m.minAngle + (m.maxAngle-m.minAngle) * (m.direction > 0 ? fraction : 1-fraction);
}
template<std::size_t Count> struct Control {
  Tracker track;
  Motion motors[Count];
  float targetFor(Module module, Region roi, Tracking config, uint32_t now) const {
    const auto state = track.status(now, config);
    const bool visible = state == Tracker::Tracked || state == Tracker::Holding;
    return spatialTarget(module, track.point(), roi, visible);
  }

  void computeGoals(const Module (&modules)[Count], Region roi, Tracking config, uint32_t now) {
    for (std::size_t i = 0; i < Count; ++i)
      motors[i].goal = targetFor(modules[i], roi, config, now);
  }

  void advance(const Module (&modules)[Count], Response response, float dt) {
    for (std::size_t i = 0; i < Count; ++i) {
      Module limits = modules[i];
      limits.maxSpeed *= response.speedScale;
      limits.acceleration *= response.accelerationScale;
      motors[i].step(limits, motors[i].goal, dt);
    }
  }
};
}
