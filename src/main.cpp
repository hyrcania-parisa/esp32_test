#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_arduino_version.h>
#include <string.h>
#include <math.h>
#include "wall_config.h"

constexpr uint8_t RADAR_RX_PIN = 17, RADAR_TX_PIN = 16;
constexpr int MIN_US = 500, CENTER_US = 1500, MAX_US = 2500;
constexpr uint8_t PWM_BITS = 14;
HardwareSerial radar(1);

constexpr uint32_t SETTLE_MS = 500;
enum Phase { HOME, READY, OUTBOUND, RETURNING };
const char *const phaseNames[] = {"home", "ready", "out", "back"};
char mode = 'x'; // Select an experiment before enabling physical outputs.
bool pwmReady, detailedLog, commandReceived;
uint32_t lastReport, lastFrame, bytes, frames, badTails, rejected;
uint8_t raw[32], packet[30];
size_t rawSize, used;
wall::Point targets[3];
unsigned countTargets;

// Local fallback: LEDC accepts duty ticks, not microseconds.
// Verify GPIO18 and GPIO15 with a scope: 20 ms period, 500-2500 us high.
static bool ledcWriteMicroseconds(uint8_t pin, unsigned channel, int us) {
  if (us != 0) us = constrain(us, MIN_US, MAX_US);
  const uint32_t duty = (us * (1UL << PWM_BITS) + 10000UL) / 20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
  return ledcRead(channel) == duty;
#endif
}

static int coordinate(const uint8_t *p) {
  const int magnitude = p[0] | ((p[1] & 0x7f) << 8);
  return (p[1] & 0x80) ? magnitude : -magnitude;
}

// Integrate a smoothstep velocity ramp at each 50 Hz update.
// The middle of each diagnostic stroke has a constant speed.
constexpr int AUTO_STEP_US = 9, RAMP_TICKS = 30;
constexpr int OUTBOUND_RAMP_TICKS = 10;  // Reach the normal speed in 200 ms.
// Ease into reverse over 1.2 s, without adding a hold at full travel.
constexpr int REVERSE_RAMP_TICKS = 60, RETURN_STEP_US = 7;

struct ServoAxis {
  uint8_t activePin = 0;
  unsigned channel = 0;
  Phase phase = HOME;
  bool resting = true;
  int pulse = CENTER_US;
  float position = CENTER_US, velocity = 0;
  int sweepGoal = 2000, trackGoal = CENTER_US, manualGoal = CENTER_US;
  float filtered = CENTER_US;
  uint32_t lastDrive = 0, lastMove = 0, processedFrame = 0;
  unsigned cycles = 0;
  int rampIn, rampOut;
  int strokeStart, strokeGoal = -1, strokeTick, strokeLength;
  uint32_t maxTickMs;
  int maxStepUs, manualTargetUs = CENTER_US;
  uint32_t allowedJumpUs = 30;

  void advanceStroke(int goal) {
    if (strokeGoal != goal) {
      strokeStart = pulse;
      strokeGoal = goal;
      strokeTick = 0;
      const int distance = abs(goal - pulse);
      const int limit = phase == RETURNING ? RETURN_STEP_US : AUTO_STEP_US;
      const int ticks = (distance + limit - 1) / limit;
      int accelerationTicks = RAMP_TICKS;
      if (phase == OUTBOUND) accelerationTicks = OUTBOUND_RAMP_TICKS;
      if (phase == RETURNING) accelerationTicks = REVERSE_RAMP_TICKS;
      rampIn = min(ticks, accelerationTicks);
      rampOut = min(ticks, phase == RETURNING ? 45 : RAMP_TICKS);
      strokeLength = ticks + (rampIn + rampOut + 1) / 2;
    }
    if (strokeTick < strokeLength) ++strokeTick;
    if (strokeTick == strokeLength) {
      position = goal;
      velocity = 0;
      return;
    }
    // Integrated smoothstep, with separate acceleration and braking durations.
    const float span = strokeLength - 0.5f * (rampIn + rampOut);
    const int remaining = strokeLength - strokeTick;
    const bool braking = remaining < rampOut;
    const int ramp = braking ? rampOut : rampIn;
    const int elapsed = braking ? remaining : strokeTick;
    float travel = elapsed - 0.5f * ramp;
    if (elapsed < ramp) {
      const float u = float(elapsed) / ramp;
      travel = ramp * u*u*u * (1.0f - 0.5f*u);
    }
    const float offset = (goal - strokeStart) * (travel / span);
    const float next = braking ? goal - offset : strokeStart + offset;
    velocity = next - position;
    position = next;
  }

  // Arduino's GPIO interrupt enables input sensing on the existing LEDC output.
  // Times at the MCU pad include ISR latency, not motor position or supply voltage.
  volatile uint32_t fallCount, highUs, periodUs;
  volatile uint32_t rise;
  bool high;
  void ARDUINO_ISR_ATTR servoEdge() {
    const uint32_t t = micros();
    if (gpio_get_level((gpio_num_t)activePin)) {
      periodUs = t - rise;
      rise = t;
      high = true;
    } else if (high) {
      high = false;
      highUs = t - rise;
      fallCount = fallCount + 1;
    }
  }

  uint32_t lastFall, lastWidth, peakJump, samples, timingErrors;

  void resetMotion(uint32_t now) {
    lastFall = fallCount;
    lastWidth = 0;
    lastMove = now;
    strokeGoal = -1;
    position = pulse;
    velocity = 0;
  }
  void drive(int us, uint32_t now) {
    if (!ledcWriteMicroseconds(activePin, channel, us)) pwmReady = false;
    resting = us == 0;
    if (resting) lastWidth = 0;
    else pulse = us;
    lastDrive = now;
  }
  void begin(Phase next, uint32_t now) {
    resetMotion(now);
    phase = next;
    if (next == OUTBOUND) ++cycles;
    drive(pulse, now);
  }
  bool samplePwm(uint32_t now) {
    // Update in the low portion of the hardware pulse, once per frame.
    // With PWM off, use the clock so a new stroke can start.
    const uint32_t edges = fallCount;
    if (edges != lastFall) {
      const uint32_t width = highUs;
      const uint32_t period = periodUs;
      if (lastWidth) {
        const uint32_t jump = width > lastWidth ? width-lastWidth : lastWidth-width;
        if (jump > peakJump) peakJump = jump;
        if (period < 19500 || period > 20500 || jump > allowedJumpUs) ++timingErrors;
      }
      if (width < 470 || width > 2530 || edges-lastFall > 1) ++timingErrors;
      ++samples;
      lastWidth = width;
      lastFall = edges;
      if (now - lastMove < 10) return false;
    } else {
      const bool active = !resting && mode == 'p';
      if (now - lastMove < (active ? 30u : 20u)) return false;
      if (active) ++timingErrors;
    }
    const uint32_t tickMs = now - lastMove;
    if (tickMs > maxTickMs) maxTickMs = tickMs;
    lastMove = now;

    return true;
  }
  void moveServo(uint32_t now) {
    if (mode == 'x' || mode == 'h' || !pwmReady || resting ||
        (mode == 'p' && phase == READY) || !samplePwm(now)) return;
    int goal = CENTER_US;
    if (mode == 'p') {
      goal = phase == OUTBOUND ? MAX_US : MIN_US;
      if (phase == OUTBOUND && pulse == MAX_US && velocity == 0) {
        phase = RETURNING;
        goal = MIN_US;
      }
    }
    if (mode == 's') {
      if (pulse >= 2000) sweepGoal = 1000;
      if (pulse <= 1000) sweepGoal = 2000;
      goal = sweepGoal;
    }
    if (mode == 't' && countTargets && now - lastFrame < 600) {
      if (processedFrame != lastFrame) {
        processedFrame = lastFrame;
        const int x = constrain(int(targets[0].x), -2000, 2000);
        filtered += 0.3f * (CENTER_US + x / 4.0f - filtered);
        if (fabsf(filtered - trackGoal) >= 12) trackGoal = lroundf(filtered);
      }
      goal = trackGoal;
    } else {
      filtered = position;
      trackGoal = pulse;
    }

    if (mode == 'm') goal = manualGoal;
    manualTargetUs = goal;

    if (mode == 'p') {
      advanceStroke(goal);
    } else {
      // Limit speed and acceleration per 20 ms PWM cycle. Brake near the goal.
      const float speed = 7.0f;
      const float accel = 0.35f;
      const float error = goal - position;
      const float brakingSpeed = sqrtf(2 * accel * fabsf(error));
      const float desired = copysignf(fminf(speed, brakingSpeed), error);
      velocity += constrain(desired - velocity, -accel, accel);
      if (fabsf(error) <= fabsf(velocity) && error * velocity >= 0) {
        position = goal;
        velocity = 0;
      } else {
        position = constrain(position + velocity, float(MIN_US), float(MAX_US));
      }
    }
    const int next = lroundf(position);
    if (next != pulse) {
      maxStepUs = max(maxStepUs, abs(next - pulse));
      drive(next, now);
    } else if (mode == 'p' && pulse == goal && velocity == 0 &&
               now - lastDrive >= SETTLE_MS && phase != OUTBOUND) {
      drive(0, now);
      phase = READY;
    }
  }
};
ServoAxis axes[wall::moduleCount];
wall::Control<wall::moduleCount> controller;
std::size_t manualAxis = 0;
bool testing;
std::size_t testStarted;
uint32_t controlDeadline;
int trialIndex = -1;
bool liveProfile;
float liveGoal[wall::moduleCount];
static bool boundedPulse() { return liveProfile || trialIndex >= 0; }
enum Bench { Spatial, SeekLow, OpenBench, CloseBench, BenchDone };
Bench bench = Spatial;
const char *const benchNames[] = {"", "BENCH READYING", "BENCH OPEN", "BENCH CLOSE", "BENCH DONE"};
float benchPeak[wall::moduleCount];
uint32_t benchMin[wall::moduleCount], benchMax[wall::moduleCount];
unsigned responseIndex = wall::defaultResponse;
wall::Response selectedResponse() { return wall::responses[responseIndex]; }
static wall::SpeedTrial limitsFor(const wall::Module &module) {
  if (liveProfile) return wall::liveMotion;
  if (trialIndex >= 0) return wall::trials[trialIndex];
  const auto &response = wall::responses[responseIndex];
  return {module.maxSpeed * response.speedScale, module.acceleration * response.accelerationScale};
}
static wall::Tracking activeTracking() {
  return liveProfile ? wall::liveTracking : wall::trackingFor(selectedResponse());
}
const char *eventText = nullptr;

static void ARDUINO_ISR_ATTR sampleEdge(void *arg) {
  static_cast<ServoAxis *>(arg)->servoEdge();
}

struct Timing {
  uint32_t peak = 0, count = 0;
  uint64_t sum = 0;
  void add(uint32_t us) { if (us > peak) peak = us; sum += us; ++count; }
  unsigned long mean() const { return count ? sum / count : 0; }
};
Timing frameInterval, frameRead, decodeTime, trackTime, frameToTick, goalTime, stepTime, tickPeriod, serialTime;
Timing writeTime[wall::moduleCount], tickToWrite[wall::moduleCount], edgeWait[wall::moduleCount];
uint32_t writeUs[wall::moduleCount];
uint32_t lastFrameUs, frameStartUs, controlUs;
bool unconsumedFrame;
bool showTiming = true;

static void resetControl() {
  controlDeadline = micros() + wall::tickUs;
  controlUs = 0;
  for (std::size_t i = 0; i < wall::moduleCount; ++i)
    controller.motors[i].reset(wall::angleForPulse(wall::modules[i], axes[i].pulse));
}

enum class Experiment : char { Virtual = 'A', XOnly = 'B', XY = 'C' };
Experiment experiment = Experiment::XY;
wall::VirtualWalk virtualWalk;
uint32_t lastVirtualLog;

static float spatialGoal(const wall::Module &module, uint32_t now) {
  if (experiment == Experiment::Virtual)
    return wall::spatialTarget(module, virtualWalk.position(now, wall::roi, wall::virtualYmm),
                               wall::roi, virtualWalk.active);
  const auto state = controller.track.status(now, activeTracking());
  const bool visible = state == wall::Tracker::Tracked || state == wall::Tracker::Holding;
  const float goal = wall::spatialTarget(module, controller.track.point(), wall::roi, visible,
                                         experiment == Experiment::XOnly);
  return liveProfile
      ? module.minAngle + (goal-module.minAngle) * controller.track.activation(now, wall::liveRampMs)
      : goal;
}

static void advanceBounded() {
  bool settled = true;
  for (std::size_t i = 0; i < wall::moduleCount; ++i) {
    const auto &module = wall::modules[i];
    auto limits = module;
    const auto motionLimits = limitsFor(module);
    limits.maxSpeed = motionLimits.speed;
    limits.acceleration = motionLimits.acceleration;
    auto &motor = controller.motors[i];
    const float lo = wall::trialMin(module), hi = wall::trialMax(module);
    float goal = wall::trialGoal(module, motor.goal);
    if (bench != Spatial) goal = bench == OpenBench ? hi : lo;
    // Enter the test range gradually from the last commanded pulse.
    if (motor.angle < lo || motor.angle > hi) {
      limits.maxSpeed = module.maxSpeed;
      limits.acceleration = module.acceleration;
      goal = wall::clamp(motor.angle, lo, hi);
    } else {
      limits.minAngle = lo;
      limits.maxAngle = hi;
    }
    if (liveProfile) {
      // Keep tiny detection oscillations from repeatedly shifting a held position.
      if (goal == lo || goal == hi || fabsf(goal-liveGoal[i]) >= wall::liveGoalDeadbandDeg)
        liveGoal[i] = goal;
      goal = liveGoal[i];
    }
    motor.step(limits, goal, wall::tickSeconds);
    if (bench == OpenBench || bench == CloseBench)
      benchPeak[i] = fmaxf(benchPeak[i], fabsf(motor.velocity));
    settled = settled && fabsf(motor.angle - goal) < 0.02f && fabsf(motor.velocity) < 0.1f;
  }
  if (settled && bench >= SeekLow && bench < BenchDone) {
    bench = static_cast<Bench>(bench + 1);
    eventText = benchNames[bench];
  }
}

static void automaticControl(uint32_t now) {
  if (!pwmReady) return;
  if (testing) {
    if (testStarted < wall::moduleCount && axes[testStarted-1].phase == RETURNING)
      axes[testStarted++].begin(OUTBOUND, now);
    bool finished = testStarted == wall::moduleCount;
    for (auto &axis : axes) {
      axis.moveServo(now);
      finished = finished && axis.phase == READY;
    }
    if (finished) {
      testing = false;
      resetControl();
    }
    return;
  }
  const uint32_t start = micros();
  if (int32_t(start - controlDeadline) >= 0) {
    const uint32_t late = start - controlDeadline;
    controlDeadline += (late / wall::tickUs + 1) * wall::tickUs;
    if (controlUs) tickPeriod.add(start - controlUs);
    if (unconsumedFrame) {
      frameToTick.add(start - lastFrameUs);
      unconsumedFrame = false;
    }
    controlUs = start;
    const auto response = selectedResponse();
    if (virtualWalk.finished(now, wall::roi, wall::virtualYmm)) {
      virtualWalk.active = false;
      eventText = "A DONE";
    }
    for (std::size_t i = 0; i < wall::moduleCount; ++i)
      controller.motors[i].goal = spatialGoal(wall::modules[i], now);
    const uint32_t advancedAt = micros();
    goalTime.add(advancedAt - start);
    if (boundedPulse()) advanceBounded();
    else controller.advance(wall::modules, response, wall::tickSeconds);
    stepTime.add(micros() - advancedAt);
  }
  for (std::size_t i = 0; i < wall::moduleCount; ++i) {
    auto &axis = axes[i];
    const uint32_t rise = axis.rise;
    if (writeUs[i] && int32_t(rise - writeUs[i]) > 0) {
      edgeWait[i].add(rise - writeUs[i]);
      writeUs[i] = 0;
    }
    const auto &module = wall::modules[i];
    const auto &motor = controller.motors[i];
    const int home = wall::pulse(module, boundedPulse() ? wall::trialMin(module) : module.minAngle);
    const float limit = limitsFor(module).speed;
    // Faster valid commands have a larger step between adjacent PWM pulses.
    axis.allowedJumpUs = max(uint32_t(30), uint32_t(ceilf(limit * wall::tickSeconds *
        (module.maxPulse - module.minPulse) / (module.maxAngle - module.minAngle))) + 12u);
    const int next = wall::pulse(module, motor.angle);
    if (axis.resting && next == axis.pulse && next == home) continue;
    const uint32_t before = axis.lastFall;
    const bool ready = axis.samplePwm(now);
    if ((bench == OpenBench || bench == CloseBench) && axis.lastFall != before && axis.lastWidth) {
      if (axis.lastWidth < benchMin[i]) benchMin[i] = axis.lastWidth;
      if (axis.lastWidth > benchMax[i]) benchMax[i] = axis.lastWidth;
    }
    if (!ready) continue;
    if (axis.resting || next != axis.pulse) {
      axis.maxStepUs = max(axis.maxStepUs, abs(next - axis.pulse));
      const uint32_t writeStart = micros();
      if (controlUs) tickToWrite[i].add(writeStart - controlUs);
      axis.drive(next, now);
      writeUs[i] = writeStart;
      writeTime[i].add(micros() - writeStart);
    } else if (next == home && wall::pulse(module, motor.goal) == home &&
               fabsf(motor.velocity) < 0.01f && now - axis.lastDrive >= SETTLE_MS) {
      axis.drive(0, now);
    }
  }
}

// Fixed queue decouples per-frame telemetry from the motion loop.
struct FrameLine {
  static constexpr std::size_t capacity = 192 + 112 * wall::moduleCount;
  char text[capacity];
  std::size_t size;

  template<class... Args>
  void append(const char *format, Args... values) {
    const std::size_t left = sizeof text - size;
    const int written = snprintf(text + size, left, format, values...);
    if (written > 0) size += std::min(std::size_t(written), left - 1);
  }

};
FrameLine frameLog[16];
std::size_t logHead, logCount, logSent;
uint32_t frameSequence, droppedFrameLogs;

static float frameTarget(std::size_t i, uint32_t now) {
  const auto &module = wall::modules[i];
  if (mode != 'p' || testing) {
    if (mode == 'm' && i == manualAxis)
      return wall::angleForPulse(module, axes[i].manualGoal);
    if (!axes[i].resting && mode != 'h')
      return wall::angleForPulse(module, axes[i].manualTargetUs);
    return wall::angleForPulse(module, axes[i].pulse);
  }
  if (!boundedPulse())
    return spatialGoal(module, now);
  if (bench != Spatial)
    return bench == OpenBench ? wall::trialMax(module) : wall::trialMin(module);
  return wall::trialGoal(module, spatialGoal(module, now));
}

static void queueFrame(uint32_t now) {
  ++frameSequence;
  if (!Serial) return;
  constexpr std::size_t count = sizeof frameLog / sizeof frameLog[0];
  if (logCount == count) {
    ++droppedFrameLogs;
    return;
  }
  auto &line = frameLog[(logHead + logCount) % count];
  line.size = 0;
  line.append("FRAME %lu ms=%lu mode=%c raw=", (unsigned long)frameSequence, (unsigned long)now, mode);
  if (experiment == Experiment::Virtual) {
    line.append("none");
    if (virtualWalk.active) {
      const auto position = virtualWalk.position(now, wall::roi, wall::virtualYmm);
      line.append(" filtered=(%.1f,%.1f) VIRTUAL source=A", position.x, position.y);
    } else line.append(" filtered=none VIRTUAL_IDLE source=A");
  } else {
    if (!countTargets) line.append("none");
    for (unsigned i = 0; i < countTargets; ++i)
      line.append("(%d,%d)", int(targets[i].x), int(targets[i].y));
    const auto state = controller.track.status(now, activeTracking());
    const auto point = controller.track.point();
    if (state == wall::Tracker::Empty) line.append(" filtered=none");
    else line.append(" filtered=(%.1f,%.1f)", point.x, point.y);
    line.append(" %s source=%c", wall::Tracker::label(state), char(experiment));
  }
  for (std::size_t i = 0; i < wall::moduleCount; ++i) {
    const auto &module = wall::modules[i];
    const float target = frameTarget(i, now);
    const float commanded = wall::angleForPulse(module, axes[i].pulse);
    const float open = boundedPulse() && mode == 'p' && !testing
        ? wall::clamp((commanded - wall::trialMin(module)) /
                      (wall::trialMax(module) - wall::trialMin(module)), 0, 1)
        : wall::opening(module, commanded);
    line.append(" | %s target=%.1f cmd=%.1f gap=%+.1f open=%.1f%% pwm=%s",
           module.id, target, commanded, target-commanded, 100*open, axes[i].resting ? "off" : "on");
  }
  line.text[line.size++] = '\n';
  ++logCount;
}

static void flushFrame() {
  if (!logCount) return;
  const int room = Serial.availableForWrite();
  if (room <= 0) return;
  const auto &line = frameLog[logHead];
  logSent += Serial.write(reinterpret_cast<const uint8_t *>(line.text) + logSent,
                          std::min(line.size-logSent, std::size_t(room)));
  if (logSent == line.size) {
    logSent = 0;
    logHead = (logHead + 1) % (sizeof frameLog / sizeof frameLog[0]);
    --logCount;
  }
}

static void receiveByte(uint8_t b, uint32_t now) {
  static const uint8_t header[] = {0xaa, 0xff, 0x03, 0x00};
  ++bytes;
  if (rawSize < sizeof raw) raw[rawSize++] = b;
  const uint32_t byteReadAt = micros();
  if (!used) frameStartUs = byteReadAt;
  packet[used++] = b;
  // Retain a possible partial header after noise or a dropped byte.
  while (used >= sizeof header) {
    if (memcmp(packet, header, sizeof header) == 0) {
      if (used < sizeof packet) return;
      if (packet[28] == 0x55 && packet[29] == 0xcc) {
        if (lastFrameUs) frameInterval.add(byteReadAt - lastFrameUs);
        frameRead.add(byteReadAt - frameStartUs);
        lastFrameUs = byteReadAt;
        unconsumedFrame = true;
        ++frames;
        countTargets = 0;
        for (int i = 0; i < 3; ++i) {
          const uint8_t *p = packet + 4 + 8 * i;
          const int x = coordinate(p), y = coordinate(p + 2);
          if (!x && !y) continue;
          // Corrupted empty slots can have nonzero coordinates but no resolution.
          const unsigned resolution = p[6] | (unsigned(p[7]) << 8);
          if (!resolution || y <= 0 || y > 6000 || abs(x) > 6000) {
            ++rejected;
            continue;
          }
          targets[countTargets++] = {float(x), float(y)};
        }
        lastFrame = now;
        const uint32_t trackStart = micros();
        decodeTime.add(trackStart - byteReadAt);
        if (experiment != Experiment::Virtual) {
          controller.track.observe(targets, countTargets, now, wall::radarPose,
                                   wall::roi, activeTracking());
        }
        trackTime.add(micros() - trackStart);
        if (experiment != Experiment::Virtual) queueFrame(now);
        used = 0;
        return;
      }
      ++badTails;
    }
    --used;
    memmove(packet, packet + 1, used);
    frameStartUs = byteReadAt;
  }
}


static void diagnostics(uint32_t now) {
  static char line[1024];
  static size_t sent, length;
  static int previous = -1;
  const auto track = controller.track.status(now, activeTracking());
  const auto point = controller.track.point();
  const int state = int(track) + (testing ? 8 : 0);
  if (!Serial) {
    sent = length;
    logCount = logSent = 0;
    return;
  }
  if (logSent) {
    flushFrame();
    return;
  }
  if (sent == length && (commandReceived || state != previous || eventText ||
      now - lastReport >= (detailedLog ? 1750u : 1000u))) {
    const bool fresh = now - lastFrame < 650;
    int n = snprintf(line, sizeof line, "%lus | %c %s X=%d Y=%d mm | %s %s",
        (unsigned long)(now/1000), mode, wall::Tracker::label(track), int(point.x), int(point.y), selectedResponse().name,
        !pwmReady ? "PWM ERROR" : eventText ? eventText : "");
    n += snprintf(line+n, sizeof line-n, " source=%c", char(experiment));
    if (experiment == Experiment::Virtual)
      n += snprintf(line+n, sizeof line-n, " person=%.0fmm/s", virtualWalk.speed);
    if (boundedPulse())
      n += snprintf(line+n, sizeof line-n, " limit=%.0fdeg/s %s",
                    limitsFor(wall::modules[0]).speed, liveProfile ? "LIVE" : benchNames[bench]);
    for (std::size_t i = 0; i < wall::moduleCount; ++i) {
      auto &a = axes[i];
      const auto &m = wall::modules[i];
      const auto &motion = controller.motors[i];
      if (n < int(sizeof line)-300) {
        n += snprintf(line+n, sizeof line-n, " %s:%s %dus n=%lu err=%lu |",
            m.id, mode != 'p' ? "manual" : testing ? phaseNames[a.phase] : a.resting ? "off" : "auto",
            a.resting ? 0 : a.pulse, (unsigned long)a.samples, (unsigned long)a.timingErrors);
        if (mode == 'p' && !testing) {
          const float commanded = wall::angleForPulse(m, a.pulse);
          n += snprintf(line+n, sizeof line-n,
              " target=%.1f cmd=%.1f gap=%+.1f v=%+.0f", motion.goal, commanded,
              motion.goal - commanded, motion.velocity);
          if (trialIndex >= 0 && bench != Spatial)
            n += snprintf(line+n, sizeof line-n, " peak=%.0f pin=%lu-%luus", benchPeak[i],
                (unsigned long)(benchMax[i] ? benchMin[i] : 0), (unsigned long)benchMax[i]);
        }
        if (detailedLog)
          n += snprintf(line+n, sizeof line-n, " step=%d dt=%lu jump=%lu cycles=%u",
              a.maxStepUs, (unsigned long)a.maxTickMs, (unsigned long)a.peakJump, a.cycles);
      }
      a.samples = a.peakJump = a.timingErrors = a.maxTickMs = a.maxStepUs = 0;
    }
    if (detailedLog) {
      n += snprintf(line+n, sizeof line-n," bytes=%lu frames=%lu badTail=%lu rejected=%lu XYmm=",
          (unsigned long)bytes, (unsigned long)frames, (unsigned long)badTails, (unsigned long)rejected);
      if (fresh) for (unsigned i=0; i<countTargets; ++i)
        n += snprintf(line+n, sizeof line-n,"(%d,%d)", int(targets[i].x), int(targets[i].y));
      n += snprintf(line+n, sizeof line-n, " raw=");
      for (size_t i=0; i<rawSize && n+4 < int(sizeof line); ++i)
        n += snprintf(line+n, sizeof line-n, "%02X ", unsigned(raw[i]));
    } else if (badTails) n += snprintf(line+n, sizeof line-n, " frame error");
    if (n < int(sizeof line)-32)
      n += snprintf(line+n, sizeof line-n, " frameLogDrop=%lu", (unsigned long)droppedFrameLogs);
    if (showTiming && n < int(sizeof line)-270) {
      n += snprintf(line+n, sizeof line-n, " | us avg/max");
      const auto metric = [&](const char *label, Timing &m) {
        if (n < int(sizeof line)-48)
          n += snprintf(line+n, sizeof line-n, " %s=%lu/%lu", label, m.mean(), (unsigned long)m.peak);
        m = {};
      };
      metric("frame", frameInterval); metric("read", frameRead);
      metric("decode", decodeTime); metric("track", trackTime);
      metric("wait", frameToTick); metric("goal", goalTime); metric("motion", stepTime);
      metric("tick", tickPeriod); metric("usb", serialTime);
      for (std::size_t i=0; i<wall::moduleCount; ++i) {
        metric(wall::modules[i].id[0] == 'R' ? "Rqueue" : "Lqueue", tickToWrite[i]);
        metric(wall::modules[i].id[0] == 'R' ? "Rpwm" : "Lpwm", writeTime[i]);
        metric(wall::modules[i].id[0] == 'R' ? "Redge" : "Ledge", edgeWait[i]);
      }
    }
    line[n++] = '\n';
    previous = state;
    commandReceived = false;
    eventText = nullptr;
    rejected = 0;
    length = n;
    sent = 0;
    lastReport = now;
    bytes = frames = badTails = rawSize = 0;
  }
  if (sent < length && Serial) {
    const uint32_t serialStart = micros();
    const int room = Serial.availableForWrite();
    if (room > 0) {
      const size_t remaining = length - sent;
      sent += Serial.write((const uint8_t *)line + sent,
                           remaining < size_t(room) ? remaining : size_t(room));
    }
    serialTime.add(micros() - serialStart);
  } else {
    flushFrame();
  }
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);
#endif
  radar.setRxBufferSize(2048);
  radar.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  pwmReady = true;
  for (std::size_t i = 0; i < wall::moduleCount; ++i) {
    auto &axis = axes[i];
    axis.activePin = wall::modules[i].pin;
    axis.channel = i;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    const bool attached = ledcAttach(axis.activePin, 50, PWM_BITS);
#else
    const bool attached = ledcSetup(i, 50, PWM_BITS) > 0;
    if (attached) ledcAttachPin(axis.activePin, i);
#endif
    if (attached) {
      axis.drive(0, millis());
      attachInterruptArg(axis.activePin, sampleEdge, &axis, CHANGE);
    } else pwmReady = false;
  }
  resetControl();
  lastReport = millis();
}

static void command(int c, uint32_t now) {
  // Uppercase experiment keys preserve the lowercase manual commands.
  if (c == 'A' || c == 'B' || c == 'C') {
    if (testing || bench != Spatial) return;
    const auto next = static_cast<Experiment>(c);
    if (next != experiment) controller.track = {};
    experiment = next;
    virtualWalk.active = false;
    commandReceived = true;
    return;
  }
  if (c == '+' || c == '-') {
    if (!virtualWalk.active) {
      const float delta = c == '+' ? wall::virtualSpeedStep : -wall::virtualSpeedStep;
      virtualWalk.speed = wall::clamp(virtualWalk.speed+delta, wall::minVirtualSpeed, wall::maxVirtualSpeed);
      commandReceived = true;
    }
    return;
  }
  if (c == 'w' && experiment == Experiment::Virtual && mode == 'p' &&
      !testing && bench == Spatial && pwmReady) {
    virtualWalk.begin(now);
    eventText = "A START";
    return;
  }
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  if (c == 'j' || c == 'k') {
    const char side = c == 'j' ? 'L' : 'R';
    for (std::size_t i = 0; i < wall::moduleCount; ++i) {
      if (wall::modules[i].id[0] != side) continue;
      if (!pwmReady) return;
      virtualWalk.active = false;
      mode = 'm';
      manualAxis = i;
      testing = false;
      trialIndex = -1;
      bench = Spatial;
      for (std::size_t j = 0; j < wall::moduleCount; ++j)
        if (j != i) axes[j].drive(0, now);
      auto &axis = axes[i];
      axis.manualGoal = constrain(axis.pulse, wall::trialLowUs, wall::trialHighUs);
      axis.begin(HOME, now);
      eventText = c == 'j' ? "MANUAL LEFT" : "MANUAL RIGHT";
      commandReceived = true;
      return;
    }
    return;
  }
  if ((c == '[' || c == ']') && mode == 'm') {
    auto &axis = axes[manualAxis];
    axis.manualGoal = constrain(axis.manualGoal + (c == ']' ? 50 : -50),
                                wall::trialLowUs, wall::trialHighUs);
    commandReceived = true;
    return;
  }
  if (c == 'g' && experiment != Experiment::Virtual && mode == 'p' && !testing && pwmReady) {
    for (const auto &axis : axes) if (!axis.resting) return;
    for (auto &axis : axes) axis.phase = READY;
    testing = true;
    testStarted = 1;
    axes[0].begin(OUTBOUND, now);
    eventText = "TEST";
    return;
  }
  if (c == 'v' && !testing) {
    liveProfile = true;
    for (std::size_t i = 0; i < wall::moduleCount; ++i) {
      const auto &module = wall::modules[i];
      liveGoal[i] = wall::clamp(controller.motors[i].angle, wall::trialMin(module), wall::trialMax(module));
    }
    trialIndex = -1;
    bench = Spatial;
    commandReceived = true;
    return;
  }
  if (c >= '4' && c <= '6' && !testing) {
    liveProfile = false;
    trialIndex = c - '4';
    commandReceived = true;
    return;
  }
  if (c == 'b' && experiment != Experiment::Virtual && boundedPulse() && mode == 'p' && !testing && pwmReady) {
    bench = SeekLow;
    for (std::size_t i = 0; i < wall::moduleCount; ++i) {
      benchPeak[i] = 0;
      benchMin[i] = UINT32_MAX;
      benchMax[i] = 0;
    }
    eventText = benchNames[bench];
    return;
  }
  if (c == '0') {
    liveProfile = false;
    trialIndex = -1;
    bench = Spatial;
    commandReceived = true;
    return;
  }
  if (c >= '1' && c <= '3') {
    liveProfile = false;
    responseIndex = c - '1';
    trialIndex = -1;
    bench = Spatial;
    commandReceived = true;
    return;
  }
  if (c == 'l') { showTiming = !showTiming; commandReceived = true; return; }
  if (c == 'd') {
    detailedLog = !detailedLog;
    commandReceived = true;
    return;
  }
  if (c != 'p' && c != 'c' && c != 's' && c != 't' && c != 'h' && c != 'x') return;
  commandReceived = true;
  if (mode == c && c != 'x' && !testing && bench == Spatial) return;
  bench = Spatial;
  mode = c;
  if (mode != 'p') virtualWalk.active = false;
  testing = false;
  if (mode != 'p') { trialIndex = -1; liveProfile = false; }
  resetControl();
  for (auto &a : axes) {
    a.resetMotion(now);
    a.phase = HOME;
    if (mode != 'h') a.drive(0, now);
  }
  if (!pwmReady || mode == 'x' || mode == 'h' || mode == 'p') return;
  // Manual center/sweep/tracking only drive S1.
  axes[0].begin(HOME, now);
}

void loop() {
  const uint32_t now = millis();
  for (int i = 0; i < 256 && radar.available(); ++i) {
    const int b = radar.read();
    if (b >= 0) receiveByte(b, now);
  }
  for (int i = 0; i < 16 && Serial.available(); ++i) {
    command(Serial.read(), now);
  }
  if (mode == 'p') automaticControl(millis());
  else axes[mode == 'm' ? manualAxis : 0].moveServo(millis());
  if (!pwmReady) {
    for (const auto &axis : axes)
      if (!axis.resting) { command('x', now); break; }
  }
  if (experiment == Experiment::Virtual && now - lastVirtualLog >= 100) {
    lastVirtualLog = now;
    queueFrame(now);
  }
  diagnostics(now);
}
