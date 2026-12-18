// Real ESPHome sensors, Sensirion framing/CRC and STCC4 driver. Drive each poll
// manually and let the component register one outstanding transaction at a time.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <utility>

#include "esphome/components/text_sensor/text_sensor.h"
#include "stcc4.h"

namespace esphome {
static uint32_t now_ms, due_ms;
static std::function<void()> pending, compensation;
static bool polling;

uint32_t millis() { return now_ms; }
uint32_t micros() { return now_ms * 1000; }
void delay(uint32_t ms) { now_ms += ms; }
void delayMicroseconds(uint32_t us) {
  assert(us == 1000);
  now_ms++;
}
bool random_bytes(uint8_t *, size_t) { std::abort(); }
void get_mac_address_raw(uint8_t *) { std::abort(); }
void Component::set_timeout(uint32_t ms, std::function<void()> &&callback) {
  assert(!pending);
  due_ms = millis() + ms;
  pending = std::move(callback);
}
void Component::set_timeout(const char *name, uint32_t ms, std::function<void()> &&callback) {
  assert(std::string(name) == "compensation" && ms == 1);
  compensation = std::move(callback);
}
void Component::setup() {}
void Component::loop() {}
void Component::dump_config() {}
void Component::call_setup() { setup(); }
float Component::get_setup_priority() const { return setup_priority::DATA; }
bool Component::can_proceed() { return true; }
void Component::mark_failed() { set_component_state_(COMPONENT_STATE_FAILED); }
void Component::status_set_error(const LogString *) { component_state_ |= STATUS_LED_ERROR; }
void Component::status_set_warning() { component_state_ |= STATUS_LED_WARNING; }
void Component::status_clear_warning_slow_path_() { component_state_ &= ~STATUS_LED_WARNING; }
PollingComponent::PollingComponent(uint32_t interval) : update_interval_(interval) {}
void PollingComponent::call_setup() {
  start_poller();
  setup();
}
uint32_t PollingComponent::get_update_interval() const { return update_interval_; }
void PollingComponent::start_poller() { polling = true; }
void PollingComponent::stop_poller() { polling = false; }
void log_update_interval(const char *, PollingComponent *) {}
bool log_entity_header(const char *, const char *, const char *, const EntityBase *) { return false; }
void log_entity_device_class(const char *, const char *, const EntityBase &) {}
}  // namespace esphome

using namespace esphome;

struct Fixture : i2c::I2CBus {
  stcc4::STCC4Component driver;
  sensor::Sensor co2, pressure, temperature, humidity;
  text_sensor::TextSensor status, error, test;
  uint16_t product = 0x018A, self_test = 0, ppm = 725, status_word = 0, fail_next_write = 0;
  unsigned nacks = 0, bad_crc = 0, pressure_timeouts = 0;
  uint16_t bad_crc_command = 0;
  bool lost_continuous_mode = false;
  std::vector<uint16_t> commands;
  std::vector<uint32_t> times;
  std::vector<uint16_t> pressures;
  uint32_t ready_at = 0;

  Fixture() {
    assert(!pending && !compensation);
    now_ms = 0;
    driver.set_i2c_bus(this);
    driver.set_i2c_address(0x64);
    driver.set_update_interval(5000);
    driver.set_co2_sensor(&co2);
    driver.set_status_text_sensor(&status);
    driver.set_last_error_text_sensor(&error);
    driver.set_self_test_result_text_sensor(&test);
  }

  // Assert the D1 command timings at the wire, including the intentionally NACKed wake byte.
  i2c::ErrorCode write_readv(uint8_t address, const uint8_t *tx, size_t nw, uint8_t *rx, size_t nr) override {
    assert(millis() >= ready_at);
    if (address == 0) {
      assert(nw == 1 && tx[0] == 0x06 && !nr);
      times.push_back(millis());
      commands.push_back(tx[0]);
      ready_at = millis() + 10;
      return i2c::ERROR_NOT_ACKNOWLEDGED;
    }
    assert(address == 0x64);
    if (nw) {
      assert(!nr && (nw == 1 || nw == 2 || nw == 5 || nw == 8));
      times.push_back(millis());
      commands.push_back(nw == 1 ? tx[0] : encode_uint16(tx[0], tx[1]));
      if (nw == 1) {
        assert(tx[0] == 0);
        ready_at = millis() + 5;
        return i2c::ERROR_NOT_ACKNOWLEDGED;
      }
      assert(commands.back() != 0);
      if (commands.back() == 0xE016 && pressure_timeouts) {
        --pressure_timeouts;
        return i2c::ERROR_TIMEOUT;
      }
      if (commands.back() == fail_next_write) {
        fail_next_write = 0;
        return i2c::ERROR_NOT_ACKNOWLEDGED;
      }
      for (size_t i = 2; i < nw; i += 3)
        assert(tx[i + 2] == crc8(tx + i, 2, 0xFF, 0x31, true));
      ready_at = millis() + 1;
      switch (commands.back()) {
        case 0x3F86: ready_at = millis() + 1500; break;
        case 0x278C: ready_at = millis() + 360; break;
        case 0x219D: ready_at = millis() + 500; break;
        case 0x218B:
          lost_continuous_mode = false;
          ready_at = millis();
          break;
        case 0xE016:
          assert(nw == 5);
          pressures.push_back(encode_uint16(tx[2], tx[3]));
          break;
        case 0xE000: {
          // D1 3.4.4 example for 25 °C, 50 %RH, including both CRCs.
          constexpr uint8_t expected[] = {0xE0, 0x00, 0x66, 0x66, 0x93, 0x72, 0xB0, 0xDC};
          assert(nw == sizeof(expected) && std::equal(tx, tx + nw, expected));
          break;
        }
        default: assert(nw == 2);
      }
      return i2c::ERROR_OK;
    }
    std::vector<uint16_t> reply;
    switch (commands.back()) {
      case 0x365B: reply = {0x0901, product, 1, 2, 3, 4}; break;
      case 0x278C: reply = {self_test}; break;
      case 0xEC05:
        if (lost_continuous_mode)
          return i2c::ERROR_NOT_ACKNOWLEDGED;
        if (!bad_crc && nacks) {
          --nacks;
          return i2c::ERROR_NOT_ACKNOWLEDGED;
        }
        reply = {ppm, 26214, 29360, status_word};
        break;
      default: assert(false);
    }
    assert(nr == reply.size() * 3);
    for (auto word : reply) {
      rx[0] = word >> 8;
      rx[1] = word & 0xFF;
      rx[2] = crc8(rx, 2, 0xFF, 0x31, true);
      rx += 3;
    }
    if (bad_crc && (bad_crc_command == 0 || bad_crc_command == commands.back())) {
      --bad_crc;
      rx[-1] ^= 1;
    }
    return i2c::ERROR_OK;
  }

  void drain() {
    for (int i = 0; pending || compensation; i++) {
      assert(i < 40);
      if (compensation) {
        delay(1);
        std::exchange(compensation, {})();
      } else {
        // Simulate component.update while a transaction or recovery is still in flight.
        auto before = commands.size();
        driver.update();
        assert(commands.size() == before);
        now_ms = due_ms;
        std::exchange(pending, {})();
      }
    }
  }

  void boot() {
    driver.call_setup();
    assert(!polling);
    drain();
    assert(polling != driver.is_failed());
    if (!driver.is_failed())
      assert(!driver.status_has_warning() && error.state == "none");
  }

  void poll(uint32_t after = 5000) {
    delay(after);
    driver.update();
    drain();
  }
};

static void boot_diagnostics() {
  Fixture wrong;
  wrong.product = 0x1234;
  wrong.boot();
  assert(wrong.driver.is_failed() && wrong.commands.back() == 0x365B);
  assert(wrong.error.state == "unsupported_product");
  Fixture fault;
  fault.self_test = 0x0020;
  fault.boot();
  assert(fault.driver.is_failed() && fault.commands.back() == 0x278C);
  assert(fault.error.state == "self_test_failed" && fault.test.state == "failed (0x0020)");
  Fixture supply_fault;
  supply_fault.self_test = 0x0011;  // No SHT4x does not mask the supply fault.
  supply_fault.boot();
  assert(supply_fault.driver.is_failed() && supply_fault.test.state == "failed (0x0011)");
  Fixture retry;
  sensor::Sensor crc_count;
  retry.driver.set_crc_error_count_sensor(&crc_count);
  retry.bad_crc = 2;
  retry.driver.set_self_test_on_boot(false);
  retry.boot();
  assert(!retry.driver.is_failed() && retry.test.state == "disabled");
  assert(crc_count.state == 2);
  assert(std::count(retry.commands.begin(), retry.commands.end(), 0x365B) == 3);
  assert(std::count(retry.commands.begin(), retry.commands.end(), 0x278C) == 0);
}

static void prolonged_startup_failure() {
  Fixture f;
  f.bad_crc_command = 0x365B;
  f.bad_crc = 4;
  f.boot();
  assert(!f.driver.is_failed() && polling && f.test.state == "passed (0x0000)");
  std::vector<uint32_t> backoffs;
  for (size_t i = 1; i < f.commands.size(); ++i) {
    // Measure from the end of the 1 ms product ID read to the next STOP.
    if (f.commands[i - 1] == 0x365B && f.commands[i] == 0x3F86)
      backoffs.push_back(f.times[i] - f.times[i - 1] - 1);
  }
  assert((backoffs == std::vector<uint32_t>{250, 250, 30000, 30000}));
  f.poll();
  assert(f.co2.state == 725 && f.error.state == "none");
}

static void crc_diagnostics() {
  Fixture f;
  sensor::Sensor counter;
  std::vector<float> readings;
  counter.add_on_state_callback([&readings](float value) { readings.push_back(value); });
  f.driver.set_crc_error_count_sensor(&counter);
  f.bad_crc_command = 0x278C;  // Corrupt the first self-test response.
  f.bad_crc = 1;
  f.boot();
  assert((readings == std::vector<float>{0, 1}));
  assert(f.test.state == "passed (0x0000)");

  f.bad_crc_command = 0xEC05;
  f.bad_crc = 2;  // Both attempts count even though the third read succeeds.
  f.poll();
  assert(counter.state == 3 && f.co2.state == 725 && f.error.state == "none");
  f.bad_crc = 1;
  f.nacks = 2;
  f.poll();
  assert(counter.state == 4 && f.error.state == "crc_mismatch");
  f.bad_crc = 3;
  f.poll();
  assert(counter.state == 7 && f.error.state == "crc_mismatch");
  f.nacks = 3;
  f.poll();  // Third failed cycle restarts the sensor.
  assert(f.commands.back() == 0x218B && f.error.state == "communication_failed");
  f.ppm = 0xFFFF;
  f.poll();
  assert(f.error.state == "measurement_invalid");
  f.ppm = 710;
  f.poll();
  assert(f.co2.state == 710 && f.error.state == "none");
  assert((readings == std::vector<float>{0, 1, 2, 3, 4, 5, 6, 7}));
}

static void continuous(bool dynamic_pressure) {
  Fixture f;
  f.status_word = 0x0040;
  if (dynamic_pressure) {
    // The self-test detected an attached SHT4x. Host RHT writes must be suppressed.
    f.temperature.publish_state(25);
    f.humidity.publish_state(50);
    f.driver.set_temperature_source_sensor(&f.temperature);
    f.driver.set_humidity_source_sensor(&f.humidity);
    f.pressure.publish_state(1012.5f);
    f.driver.set_ambient_pressure_source_sensor(&f.pressure);
  } else {
    f.driver.set_ambient_pressure_compensation(1012.5f);
  }
  f.boot();
  assert(f.test.state == "passed (0x0000)" && f.commands.back() == 0x218B);
  const auto start = f.times.back();
  f.nacks = 1;
  f.poll(0);
  assert(f.times[f.times.size() - 2] >= start + 1000);
  assert(f.co2.state == 725 && f.status.state == "0x0040" && !f.driver.status_has_warning());

  // A corrupted read consumes the sample, so the retries see an empty buffer.
  f.bad_crc = 1;
  f.nacks = 2;
  f.poll();
  assert(f.driver.status_has_warning() && f.error.state == "crc_mismatch");
  f.poll();  // A good sample breaks the failed-cycle streak.
  assert(!f.driver.status_has_warning());

  // The device keeps acknowledging commands but has no data until START succeeds.
  f.lost_continuous_mode = true;
  if (!dynamic_pressure)
    f.fail_next_write = 0x218B;  // First restart fails. Expect a 5 s backoff, then another STOP.
  auto base = f.commands.size();
  for (int i = 0; i < 3; ++i) {
    f.poll();
    for (size_t j = base; j < base + 3; ++j) {
      assert(f.commands.at(j) == 0xEC05);
      if (j != base)
        assert(f.times[j] - f.times[j - 1] == 151);  // 1 ms read + 150 ms retry
    }
    base += 3;
    if (i < 2)
      assert(f.commands.size() == base && f.driver.status_has_warning());
  }
  const size_t restarts = dynamic_pressure ? 1 : 2;
  assert(f.commands.size() == base + 3 * restarts);
  for (size_t i = base; i < f.commands.size(); i += 3) {
    assert(f.commands[i] == 0x3F86 && f.commands[i + 1] == 0xE016 && f.commands[i + 2] == 0x218B);
    assert(f.times[i + 1] - f.times[i] == 1500);
    if (i > base)
      assert(f.times[i] - f.times[i - 1] == 5000);
  }
  assert(f.pressures == std::vector<uint16_t>(restarts + 1, 50625));
  assert(std::count(f.commands.begin(), f.commands.end(), 0xE000) == 0);
  assert(f.driver.status_has_warning() && f.error.state == "communication_failed");
  f.ppm = 390;
  f.poll();
  assert(!f.driver.status_has_warning() && f.co2.state == 390 && f.error.state == "none");
  f.ppm = 0xFFFF;
  f.poll();
  assert(f.co2.state == 390 && f.error.state == "measurement_invalid");
  if (dynamic_pressure) {
    f.pressure.publish_state(1000);
    f.pressure.publish_state(1013);
    f.drain();
    assert((f.pressures == std::vector<uint16_t>{50625, 50625, 50650}));
  }
}

static void general_call_recovery() {
  auto stall = [](Fixture &f, unsigned failures) {
    f.lost_continuous_mode = true;
    f.pressure_timeouts = failures;
    for (int i = 0; i < 3; ++i)
      f.poll();
  };
  for (bool enabled : {false, true}) {
    Fixture f;
    f.driver.set_ambient_pressure_compensation(993);
    if (enabled)
      f.driver.set_allow_general_call_reset(true);
    f.boot();
    stall(f, 2);  // A successful ordinary restart breaks the failure streak.
    assert(std::count(f.commands.begin(), f.commands.end(), 0x06) == 0);
    f.poll();
    const auto base = f.commands.size();
    stall(f, 3);
    const auto next = base + 9 + 3 * 2;  // Nine reads and three STOP/pressure pairs.
    assert(f.commands.at(next) == (enabled ? 0x06 : 0x3F86));
    if (enabled) {
      assert(f.commands.at(next + 1) == 0x365B && f.times[next + 1] - f.times[next] >= 10);
      assert(std::count(f.commands.begin(), f.commands.end(), 0x278C) == 1);
    }
    assert(f.commands[f.commands.size() - 2] == 0xE016 && f.commands.back() == 0x218B);
    assert(f.pressures.back() == 49650 && f.driver.status_has_warning());
    f.poll();
    assert(f.co2.state == 725 && !f.driver.status_has_warning());
    if (!enabled)
      continue;

    // A new outage can reset once. Even if ID verification and subsequent
    // restarts fail, keep retrying with backoff without another broadcast.
    f.bad_crc = 1;
    f.bad_crc_command = 0x365B;
    stall(f, 7);
    assert(std::count(f.commands.begin(), f.commands.end(), 0x06) == 2);
    auto pos = std::find(f.commands.begin() + next + 1, f.commands.end(), 0x06) - f.commands.begin();
    assert(f.commands.at(pos + 1) == 0x365B && f.commands.at(pos + 2) == 0x3F86);
    assert(f.times[pos + 2] - f.times[pos + 1] >= 30000);
    assert(f.commands.at(pos + 3) == 0x365B && f.commands.back() == 0x218B);
    f.poll();
    assert(!f.driver.status_has_warning());
  }

  Fixture wrong;
  wrong.driver.set_ambient_pressure_compensation(993);
  wrong.driver.set_allow_general_call_reset(true);
  wrong.boot();
  wrong.product = 0x1234;
  stall(wrong, 3);
  assert(wrong.driver.is_failed() && wrong.error.state == "unsupported_product");
  assert(wrong.commands.back() == 0x365B);
}

static void invalid_co2_recovery() {
  Fixture f;
  f.driver.set_ambient_pressure_compensation(993);
  f.boot();
  f.poll();
  f.ppm = 0xFFFF;
  f.poll();
  f.poll();
  f.ppm = 390;  // A real sample, including bypass, breaks the streak.
  f.poll();
  assert(f.co2.state == 390 && f.error.state == "none");

  f.commands.clear();
  f.ppm = 379;
  f.poll();
  f.ppm = 32001;
  f.poll();
  f.ppm = 0xFFFF;
  f.poll();
  // A CRC-valid frame consumes the sample. Count one failure without rereading it.
  assert((f.commands == std::vector<uint16_t>{0xEC05, 0xEC05, 0xEC05, 0x3F86, 0xE016, 0x218B}));
  assert(f.co2.state == 390 && f.error.state == "measurement_invalid");
  assert((f.pressures == std::vector<uint16_t>{49650, 49650}));
  f.ppm = 780;
  f.poll();
  assert(f.co2.state == 780 && f.error.state == "none" && !f.driver.status_has_warning());

  // A missing sample followed by two unusable frames is still three failed polls.
  f.nacks = 3;
  f.poll();
  f.ppm = 0;
  f.poll();
  f.poll();
  assert(f.commands.back() == 0x218B && f.pressures.size() == 3);

  Fixture temperature_only;
  temperature_only.driver.set_co2_sensor(nullptr);
  temperature_only.driver.set_temperature_sensor(&temperature_only.temperature);
  temperature_only.boot();
  temperature_only.ppm = 0xFFFF;
  for (int i = 0; i < 3; ++i)
    temperature_only.poll();
  assert(temperature_only.commands.back() == 0xEC05 && temperature_only.temperature.state == 25.f);
}

static void external_compensation() {
  Fixture f;
  f.self_test = 0x0010;
  f.driver.set_temperature_source_sensor(&f.temperature);
  f.driver.set_humidity_source_sensor(&f.humidity);
  sensor::Sensor t, rh;
  f.driver.set_temperature_sensor(&t);
  f.driver.set_humidity_sensor(&rh);
  f.boot();
  f.temperature.publish_state(25);
  f.drain();
  assert(f.commands.back() == 0x218B);  // Wait for a complete pair.
  f.humidity.publish_state(50);
  f.drain();
  assert(f.commands.back() == 0xE000);
  f.poll();
  assert(f.status.state == "0x0000");
  assert(std::abs(t.state - 25.f) < 0.01f && std::abs(rh.state - 50.f) < 0.01f);
  f.nacks = 9;
  for (int i = 0; i < 3; i++)
    f.poll();
  assert(std::count(f.commands.begin(), f.commands.end(), 0xE000) == 2);
  assert(f.commands[f.commands.size() - 2] == 0xE000 && f.commands.back() == 0x218B);
}

static void single_shot() {
  Fixture f;
  f.driver.set_measurement_mode(stcc4::MeasurementMode::SINGLE_SHOT);
  f.self_test = 0x0010;
  f.fail_next_write = 0x3650;
  f.driver.set_temperature_source_sensor(&f.temperature);
  f.driver.set_humidity_source_sensor(&f.humidity);
  f.driver.set_ambient_pressure_compensation(1013);
  f.boot();
  assert(!f.driver.is_failed() && f.test.state == "passed (0x0010)" && f.commands.back() == 0x3650);
  assert(std::count(f.commands.begin(), f.commands.end(), 0x3650) == 2 && f.pressures.empty());
  f.commands.clear();
  f.temperature.publish_state(25);
  f.humidity.publish_state(50);
  f.drain();
  assert(f.commands.empty());
  f.poll();
  assert((f.commands == std::vector<uint16_t>{0x00, 0xE000, 0xE016, 0x219D, 0xEC05, 0x3650}));
  assert(f.co2.state == 725);
  f.commands.clear();
  f.nacks = 3;
  f.poll();
  assert((f.commands == std::vector<uint16_t>{0x00, 0xE000, 0xE016, 0x219D, 0xEC05, 0xEC05, 0xEC05, 0x3650}));
  assert((f.pressures == std::vector<uint16_t>{50650, 50650}) && f.driver.status_has_warning());
  f.ppm = 0xFFFF;
  for (int i = 0; i < 3; ++i)
    f.poll();
  assert(f.commands.back() == 0x3650 && std::count(f.commands.begin(), f.commands.end(), 0x218B) == 0);
}

int main() {
  boot_diagnostics();
  invalid_co2_recovery();
  prolonged_startup_failure();
  crc_diagnostics();
  continuous(false);
  continuous(true);
  general_call_recovery();
  external_compensation();
  single_shot();
}
