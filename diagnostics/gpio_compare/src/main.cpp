#include <Arduino.h>
#include <driver/gpio.h>
#include <hal/gpio_hal.h>
#include <driver/ledc.h>
#include <esp32-hal-periman.h>

namespace {
constexpr unsigned hz = 50, periodUs = 20000, bits = 14;
constexpr int pulseSteps[] = {1000, 1500, 2000};
constexpr uint32_t settleMs = 500, sampleMs = 2200;

struct Range {
  uint32_t sum = 0, count = 0, min = UINT32_MAX, max = 0;
  void add(uint32_t value) {
    sum += value; ++count;
    if (value < min) min = value;
    if (value > max) max = value;
  }
};

struct Output {
  uint8_t pin = 0;
  int8_t channel = -1, timer = -1;
  bool attached = false;
  volatile bool high = false;
  volatile uint32_t rise = 0, width = 0, period = 0, pulses = 0;
  uint32_t processed = 0;
  Range widths, periods;
};
Output outputs[2];
char test = 0;
bool interrupts = false, splitTimers = false, sequence = false;
unsigned step = 0;
uint32_t stepStart = 0;

void ARDUINO_ISR_ATTR recordEdge(Output &output, bool high, uint32_t now) {
  if (high) {
    output.period = output.rise ? now - output.rise : 0;
    output.rise = now;
  } else if (output.rise) {
    output.width = now - output.rise;
    output.pulses = output.pulses + 1;
  }
  output.high = high;
}

void ARDUINO_ISR_ATTR gpioEdge(void *argument) {
  auto &output = *static_cast<Output *>(argument);
  recordEdge(output, gpio_get_level(static_cast<gpio_num_t>(output.pin)), micros());
}

bool writePulse(const Output &output, int us) {
  const uint32_t duty = (uint32_t(us) * (1u << bits) + periodUs / 2) / periodUs;
  if (!splitTimers) return ledcWrite(output.pin, duty);
  const auto channel = static_cast<ledc_channel_t>(output.channel);
  return ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty) == ESP_OK &&
         ledc_update_duty(LEDC_LOW_SPEED_MODE, channel) == ESP_OK;
}

void stop() {
  for (auto &output : outputs) {
    if (!output.attached) continue;
    if (interrupts) detachInterrupt(output.pin);
    if (splitTimers) {
      writePulse(output, 0);
      ledc_stop(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(output.channel), 0);
      gpio_reset_pin(static_cast<gpio_num_t>(output.pin));
    } else {
      writePulse(output, 0);
      ledcDetach(output.pin);
    }
    output.attached = false;
  }
  if (splitTimers) {
    ledc_timer_rst(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0);
    ledc_timer_rst(LEDC_LOW_SPEED_MODE, LEDC_TIMER_1);
  }
  test = 0;
  splitTimers = false;
}

bool attachSplit(Output &output, unsigned index) {
  output.channel = index;
  output.timer = index;
  ledc_timer_config_t timer{};
  timer.speed_mode = LEDC_LOW_SPEED_MODE;
  timer.duty_resolution = LEDC_TIMER_14_BIT;
  timer.timer_num = static_cast<ledc_timer_t>(index);
  timer.freq_hz = hz;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) return false;
  ledc_channel_config_t channel{};
  channel.gpio_num = output.pin;
  channel.speed_mode = timer.speed_mode;
  channel.channel = static_cast<ledc_channel_t>(index);
  channel.timer_sel = timer.timer_num;
  return ledc_channel_config(&channel) == ESP_OK;
}

void beginStep() {
  for (auto &output : outputs) {
    output.widths = {};
    output.periods = {};
    output.processed = output.pulses;
    if (!writePulse(output, pulseSteps[step])) {
      stop();
      Serial.println("ERROR duty write");
      return;
    }
  }
  stepStart = millis();
  Serial.printf("STEP case=%c pulse=%dus\n", test, pulseSteps[step]);
}

void begin(char selected) {
  stop();
  test = selected;
  interrupts = selected == 'a' || selected == 'c' || selected == 'e';
  splitTimers = selected == 'd';
  outputs[0].pin = 18;
  outputs[1].pin = selected == 'e' ? 13 : 15;
  for (unsigned i = 0; i < 2; ++i) {
    auto &output = outputs[i];
    output.rise = output.width = output.period = output.pulses = 0;
    output.high = false;
    if (splitTimers) output.attached = attachSplit(output, i);
    else if (selected == 'a' || selected == 'b') output.attached = ledcAttach(output.pin, hz, bits);
    else output.attached = ledcAttachChannel(output.pin, hz, bits, selected == 'c' ? 1-i : i);
    if (!output.attached) {
      stop();
      Serial.println("ERROR LEDC attach");
      return;
    }
    if (!splitTimers) {
      output.channel = perimanGetPinBusNum(output.pin);
      output.timer = perimanGetPinBusChannel(output.pin);
    }
    if (interrupts) attachInterruptArg(output.pin, gpioEdge, &output, CHANGE);
    else {
      // Enable pad sampling without installing an interrupt or changing the LEDC route.
      gpio_hal_context_t hal{};
      hal.dev = GPIO_LL_GET_HW(GPIO_PORT_0);
      gpio_hal_input_enable(&hal, output.pin);
    }
    const unsigned frequency = splitTimers
        ? ledc_get_freq(LEDC_LOW_SPEED_MODE, static_cast<ledc_timer_t>(output.timer))
        : ledcReadFreq(output.pin);
    Serial.printf("CONFIG case=%c gpio=%u channel=%d timer=%d freq=%u bits=%u irq=%u\n",
                  test, output.pin, output.channel, output.timer, frequency, bits, interrupts);
  }
  step = 0;
  beginStep();
}

void printRange(const char *label, const Range &range) {
  if (!range.count) Serial.printf(" %s=none", label);
  else Serial.printf(" %s=%lu/%.1f/%lu", label, (unsigned long)range.min,
                     double(range.sum)/range.count, (unsigned long)range.max);
}
} // namespace

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);
#endif
}

void loop() {
  if (Serial.available()) {
    const int c = Serial.read();
    if (c == 'x') {
      sequence = false;
      stop();
      Serial.println("OFF");
    } else if (c == 's') {
      sequence = true;
      begin('a');
    } else if (c >= 'a' && c <= 'e') {
      sequence = false;
      begin(c);
    } else if (c == '?') Serial.println("READY a/b/c/d compare, s all 15/18, e GPIO13, x off");
  }
  if (!test) {
    delay(1);
    return;
  }
  const uint32_t elapsed = millis() - stepStart;
  for (auto &output : outputs) {
    if (!interrupts) {
      const bool high = gpio_get_level(static_cast<gpio_num_t>(output.pin));
      if (high != output.high) recordEdge(output, high, micros());
    }
    const uint32_t count = output.pulses;
    if (count == output.processed) continue;
    output.processed = count;
    if (elapsed < settleMs) continue;
    const uint32_t width = output.width, period = output.period;
    if (width && period) {
      output.widths.add(width);
      output.periods.add(period);
    }
  }
  if (elapsed < settleMs + sampleMs) return;
  for (auto &output : outputs) {
    Serial.printf("RESULT case=%c gpio=%u pulse=%d n=%lu", test, output.pin, pulseSteps[step],
                  (unsigned long)output.widths.count);
    printRange("high_us", output.widths);
    printRange("period_us", output.periods);
    Serial.println();
  }
  if (++step < sizeof pulseSteps / sizeof pulseSteps[0]) {
    beginStep();
    return;
  }
  const char completed = test;
  stop();
  Serial.printf("DONE case=%c OFF\n", completed);
  if (sequence && completed < 'd') begin(completed+1);
  else sequence = false;
}
