// Adapted from ESPHome 2026.11.3 with recovery and optional diagnostics (see THIRD_PARTY.md).
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>

#include "stcc4.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::stcc4 {

ESPHOME_LOG_TAG(TAG, "stcc4");

// I2C Commands
static constexpr uint16_t STCC4_CMD_START_CONTINUOUS_MEASUREMENT = 0x218b;
static constexpr uint16_t STCC4_CMD_STOP_CONTINUOUS_MEASUREMENT = 0x3f86;
static constexpr uint16_t STCC4_CMD_MEASURE_SINGLE_SHOT = 0x219d;
static constexpr uint16_t STCC4_CMD_READ_MEASUREMENT = 0xec05;
static constexpr uint16_t STCC4_CMD_GET_PRODUCT_ID = 0x365b;
static constexpr uint16_t STCC4_CMD_SET_RHT_COMPENSATION = 0xe000;
static constexpr uint16_t STCC4_CMD_SET_PRESSURE_COMPENSATION = 0xe016;
static constexpr uint16_t STCC4_CMD_ENTER_SLEEP_MODE = 0x3650;
static constexpr uint16_t STCC4_CMD_PERFORM_SELF_TEST = 0x278c;

// Exit sleep is an 8-bit command (single byte 0x00), not 16-bit
static constexpr uint8_t STCC4_CMD_EXIT_SLEEP_MODE = 0x00;

static constexpr uint32_t STCC4_PRODUCT_ID = 0x0901018a;

// D1 sections 3.4.1–3.4.3. Keep the recovery branch's margin over the 1200 ms STOP time.
static constexpr uint32_t STOP_TIME_MS = 1500;
static constexpr uint32_t SAMPLE_TIME_MS = 1000;
static constexpr uint32_t RETRY_DELAY_MS = 150;
// Allow a millisecond for scheduler clock granularity (sections 3.4.8 and 3.4.12).
static constexpr uint32_t WAKE_TIME_MS = 5 + 1;
static constexpr uint32_t SELF_TEST_TIME_MS = 360 + 1;
// ESPHome 2026.10's delay(1) may only wait for the next FreeRTOS tick.
static constexpr uint32_t COMMAND_TIME_US = 1000;
static constexpr uint8_t READ_ATTEMPTS = 3;
static constexpr uint8_t STALL_CYCLES = 3;
static constexpr uint8_t RESTART_LIMIT = 3;
static constexpr uint32_t RESET_TIME_MS = 10 + 1;  // D1 section 3.4.10 plus scheduler margin
static constexpr uint8_t FAST_SETUP_ATTEMPTS = 3;
static constexpr uint32_t SETUP_BACKOFF_MS = 30000;
static constexpr uint16_t STATUS_TESTING = 0x0040;  // Byte 10, second most significant bit (3.4.13)

// D1 section 3.5. Round to the nearest tick, including 50% RH -> 0x72b0.
constexpr uint16_t temperature_in_c_to_ticks(float temperature_in_c) {
  return uint16_t((std::clamp(temperature_in_c, -45.f, 130.f) + 45.f) * 65535.f / 175.f + 0.5f);
}

constexpr float temperature_in_ticks_to_c(uint16_t temperature_in_ticks) {
  return temperature_in_ticks * 175.f / 65535.f - 45.f;
}

constexpr uint16_t humidity_in_percent_to_ticks(float humidity_in_percent) {
  return uint16_t((std::clamp(humidity_in_percent, 0.f, 100.f) + 6.f) * 65535.f / 125.f + 0.5f);
}

constexpr float humidity_in_ticks_to_percent(uint16_t humidity_in_ticks) {
  return humidity_in_ticks * 125.f / 65535.f - 6.f;
}

constexpr uint16_t pressure_in_hpa_to_pa_2(float pressure_in_hpa) {
  return uint16_t(std::clamp(pressure_in_hpa, 400.f, 1100.f) * 50.f + 0.5f);
}

constexpr float pressure_in_pa_2_to_hpa(uint16_t pressure_in_pa_2) { return pressure_in_pa_2 / 50.f; }

#ifdef USE_TEXT_SENSOR
static void publish_if_changed(text_sensor::TextSensor *sensor, const char *value) {
  if (sensor != nullptr && sensor->get_raw_state() != value)
    sensor->publish_state(value);
}
#endif

const char *STCC4Component::bus_error_() const {
  return this->last_error_ == i2c::ERROR_CRC ? "crc_mismatch" : "communication_failed";
}

void STCC4Component::set_error_(const char *error) {
  if (error != nullptr) {
    this->status_set_warning();
  } else {
    this->status_clear_warning();
  }
#ifdef USE_TEXT_SENSOR
  publish_if_changed(this->last_error_text_sensor_, error == nullptr ? "none" : error);
#endif
}

void STCC4Component::setup() {
  this->stop_poller();
  if (this->crc_error_count_sensor_ != nullptr)
    this->crc_error_count_sensor_->publish_state(this->crc_error_count_);
  this->set_timeout(100, [this]() { this->begin_setup_(); });  // power-up time, D1 table 6
}

void STCC4Component::begin_setup_() {
  if (this->setup_attempts_ < FAST_SETUP_ATTEMPTS)
    ++this->setup_attempts_;
  // The ESP may have restarted while the STCC4 was measuring or asleep. Don't require
  // STOP to be acknowledged. The product ID read confirms the device reached idle.
  this->write_command(STCC4_CMD_STOP_CONTINUOUS_MEASUREMENT);
  this->set_timeout(STOP_TIME_MS, [this]() {
    this->write_command(STCC4_CMD_EXIT_SLEEP_MODE);  // payload deliberately NACKed (3.4.8)
    this->set_timeout(WAKE_TIME_MS, [this]() { this->identify_(); });
  });
}

void STCC4Component::retry_setup_() {
  this->set_error_(this->bus_error_());
  // A late sensor or transient bus fault can clear without a reboot. Keep the
  // poller stopped until identification, self-test and setup have succeeded.
  const uint32_t retry_ms = this->setup_attempts_ < FAST_SETUP_ATTEMPTS ? 250 : SETUP_BACKOFF_MS;
  ESP_LOGW(TAG, "Setup communication failed, retrying in %" PRIu32 " ms", retry_ms);
  this->set_timeout(retry_ms, [this]() { this->begin_setup_(); });
}

// Product ID and measurement reads both require a full 1 ms between the
// command and the read. read_data() checks each word's CRC and allows NACKs.
bool STCC4Component::read_words_(uint16_t command, uint16_t *words, uint8_t count) {
  if (!this->write_command(command))
    return false;
  delayMicroseconds(COMMAND_TIME_US);
  return this->read_response_(words, count);
}

// Count each rejected response once, including reads recovered by a retry.
bool STCC4Component::read_response_(uint16_t *words, uint8_t count) {
  if (this->read_data(words, count))
    return true;
  if (this->last_error_ == i2c::ERROR_CRC && this->crc_error_count_sensor_ != nullptr) {
    ++this->crc_error_count_;
    this->crc_error_count_sensor_->publish_state(this->crc_error_count_);
  }
  return false;
}

bool STCC4Component::check_product_() {
  uint16_t raw_product_id[6];
  if (!this->read_words_(STCC4_CMD_GET_PRODUCT_ID, raw_product_id, 6))
    return false;
  const uint32_t product_id = (uint32_t(raw_product_id[0]) << 16) | raw_product_id[1];
  const uint64_t serial_number = (uint64_t(raw_product_id[2]) << 48) | (uint64_t(raw_product_id[3]) << 32) |
                                 (uint64_t(raw_product_id[4]) << 16) | raw_product_id[5];
  ESP_LOGD(TAG, "Product ID: 0x%08" PRIX32 ", Serial: 0x%016" PRIX64, product_id, serial_number);
  if (product_id != STCC4_PRODUCT_ID) {
    this->set_error_("unsupported_product");
    this->mark_failed(LOG_STR("Unsupported product ID"));
    return false;
  }
  return true;
}

void STCC4Component::identify_() {
  if (!this->check_product_()) {
    if (!this->is_failed())
      this->retry_setup_();
    return;
  }

  if (!this->self_test_on_boot_) {
#ifdef USE_TEXT_SENSOR
    publish_if_changed(this->self_test_result_text_sensor_, "disabled");
#endif
    this->finish_setup_();
    return;
  }
  // D1 section 3.4.12: idle only. Keep this separate from runtime stall recovery.
  if (!this->write_command(STCC4_CMD_PERFORM_SELF_TEST)) {
    this->retry_setup_();
    return;
  }
  this->set_timeout(SELF_TEST_TIME_MS, [this]() { this->read_self_test_(); });
}

void STCC4Component::read_self_test_() {
  uint16_t result;
  if (!this->read_response_(&result, 1)) {
    this->retry_setup_();
    return;
  }
  const bool passed = result == 0 || result == 0x0010;
#ifdef USE_TEXT_SENSOR
  char value[20];
  snprintf(value, sizeof(value), "%s (0x%04X)", passed ? "passed" : "failed", result);
  publish_if_changed(this->self_test_result_text_sensor_, value);
#endif
  if (!passed) {
    ESP_LOGE(TAG, "Self-test failed (0x%04X)", result);
    if (result & 0x0001)
      ESP_LOGE(TAG, "Supply voltage out of range");
    if (result & 0x000e)
      ESP_LOGE(TAG, "Debug field %u, contact Sensirion", (result >> 1) & 7);
    if (result & 0x0060)
      ESP_LOGE(TAG, "Memory error, power-cycle and repeat self-test");
    this->set_error_("self_test_failed");
    this->mark_failed(LOG_STR("STCC4 self-test failed"));
    return;
  }

  ESP_LOGD(TAG, "Self-test passed (0x%04X)", result);
  if (result == 0 && this->temperature_source_sensor_ != nullptr) {
    // Section 3.4.4 prohibits host RHT writes when the STCC4 controls an SHT4x.
    ESP_LOGW(TAG, "Onboard SHT4x detected, ignoring external temperature and humidity");
    this->temperature_source_sensor_ = nullptr;
    this->humidity_source_sensor_ = nullptr;
  } else if (result == 0x0010 && this->temperature_source_sensor_ == nullptr) {
    ESP_LOGW(TAG, "No onboard SHT4x or external RHT input, sensor will use 25 °C and 50 %%RH");
  }
  this->finish_setup_();
}

void STCC4Component::finish_setup_() {
  if (this->measurement_mode_ == MeasurementMode::CONTINUOUS) {
    if (!this->start_continuous_()) {
      this->retry_setup_();
      return;
    }
    // Coalesce paired T/RH publications. While busy the next poll picks up any changes.
    for (auto *source :
         {this->temperature_source_sensor_, this->humidity_source_sensor_, this->ambient_pressure_source_sensor_}) {
      if (source != nullptr) {
        source->add_on_state_callback([this](float) {
          this->set_timeout("compensation", 1, [this]() {
            if (!this->busy_ && !this->apply_compensation_(false))
              this->set_error_(this->bus_error_());
          });
        });
      }
    }
  } else if (!this->sleep_()) {
    this->retry_setup_();
    return;
  }
  this->set_error_(nullptr);
  this->busy_ = false;
  this->start_poller();
}

bool STCC4Component::start_continuous_() {
  // A sensor-only power cycle resets both compensation registers, even if our cached
  // values and the current source readings still match (D1 sections 3.4.4 and 3.4.5).
  if (!this->apply_compensation_(true) || !this->write_command(STCC4_CMD_START_CONTINUOUS_MEASUREMENT))
    return false;
  this->last_measurement_ms_ = millis();
  return true;
}

void STCC4Component::restart_continuous_() {
  // START isn't legal during measurement. STOP first even if the device may be idle.
  this->write_command(STCC4_CMD_STOP_CONTINUOUS_MEASUREMENT);
  this->set_timeout(STOP_TIME_MS, [this]() { this->resume_continuous_(); });
}

void STCC4Component::resume_continuous_() {
  // After a broadcast, verify identity before restoring compensation. Don't run
  // boot self-test or register another set of compensation callbacks.
  if ((!this->reset_attempted_ || this->check_product_()) && this->start_continuous_()) {
    this->failed_restarts_ = 0;
    this->busy_ = false;
    return;  // Only a usable sample clears the warning and re-arms the broadcast.
  }
  if (this->is_failed())
    return;  // A CRC-checked ID identified a different product.

  this->set_error_(this->bus_error_());
  if (this->allow_general_call_reset_ && !this->reset_attempted_ && ++this->failed_restarts_ >= RESTART_LIMIT) {
    this->reset_attempted_ = true;
    ESP_LOGW(TAG, "Three restarts failed, sending I2C general-call reset to the entire bus");
    // D1 section 3.4.10: one raw byte to address 0. The STCC4 deliberately
    // NACKs the reset, so the product ID read determines success.
    constexpr uint8_t reset = 0x06;
    this->bus_->write_readv(0x00, &reset, 1, nullptr, 0);
    this->set_timeout(RESET_TIME_MS, [this]() { this->resume_continuous_(); });
    return;
  }
  const uint32_t retry_ms = this->reset_attempted_ ? 30000 : 5000;
  ESP_LOGW(TAG, "Continuous restart failed, retrying in %" PRIu32 " ms", retry_ms);
  this->set_timeout(retry_ms, [this]() { this->restart_continuous_(); });
}

void STCC4Component::dump_config() {
  ESP_LOGCONFIG(TAG, "STCC4:");
  LOG_I2C_DEVICE(this);
  ESP_LOGCONFIG(TAG, "  Measurement mode: %s",
                this->measurement_mode_ == MeasurementMode::CONTINUOUS ? LOG_STR_LITERAL("Continuous (1s)")
                                                                       : LOG_STR_LITERAL("Single shot"));
  ESP_LOGCONFIG(TAG, "  General-call reset on stall: %s", YESNO(this->allow_general_call_reset_));
  ESP_LOGCONFIG(TAG, "  Self-test on boot: %s", YESNO(this->self_test_on_boot_));
  if (this->ambient_pressure_source_sensor_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Dynamic ambient pressure compensation");
  } else if (this->ambient_pressure_in_pa_2_ != 0) {
    ESP_LOGCONFIG(TAG, "  Ambient pressure compensation: %.2f hPa",
                  pressure_in_pa_2_to_hpa(this->ambient_pressure_in_pa_2_));
  }
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "CO2", this->co2_sensor_);
  LOG_SENSOR("  ", "Temperature", this->temperature_sensor_);
  LOG_SENSOR("  ", "Humidity", this->humidity_sensor_);
  LOG_SENSOR("  ", "CRC error count", this->crc_error_count_sensor_);
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Status", this->status_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Last error", this->last_error_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Self-test result", this->self_test_result_text_sensor_);
#endif
}

void STCC4Component::update() {
  // Also guards component.update actions during setup, read retries, sleep and recovery.
  if (this->busy_) {
    ESP_LOGD(TAG, "Update skipped while STCC4 is busy");
    return;
  }
  this->busy_ = true;
  const uint32_t elapsed = millis() - this->last_measurement_ms_;
  if (this->measurement_mode_ == MeasurementMode::CONTINUOUS) {
    // An early poll after START or a 150 ms retry must not consume the next
    // cycle's retry budget. Schedule relative to the previous completed read.
    if (elapsed < SAMPLE_TIME_MS) {
      this->set_timeout(SAMPLE_TIME_MS - elapsed, [this]() { this->read_measurement_(); });
    } else {
      this->read_measurement_();
    }
    return;
  }

  this->write_command(STCC4_CMD_EXIT_SLEEP_MODE);
  this->set_timeout(WAKE_TIME_MS, [this]() { this->begin_single_shot_(); });
}

void STCC4Component::begin_single_shot_() {
  // Sleep retains compensation, but a sensor-only power loss between shots is
  // indistinguishable from a normal wake and resets the registers to defaults.
  if (!this->apply_compensation_(true) || !this->write_command(STCC4_CMD_MEASURE_SINGLE_SHOT)) {
    ESP_LOGW(TAG, "Failed to start single shot measurement");
    this->set_error_(this->bus_error_());
    this->sleep_();
    this->busy_ = false;
    return;
  }
  const uint32_t now = millis();
  const uint32_t gap = now - this->last_measurement_ms_;
  if (this->last_measurement_ms_ != 0 &&
      (gap > 600000 || (this->get_update_interval() == SCHEDULER_DONT_RUN && gap < 5000)))
    ESP_LOGW(TAG, "Single-shot gap %" PRIu32 " ms is outside the 5–600 s interval recommended for ASC", gap);
  this->last_measurement_ms_ = now;
  this->set_timeout(550, [this]() { this->read_measurement_(); });  // 500 ms plus margin
}

bool STCC4Component::sleep_() {
  if (!this->write_command(STCC4_CMD_ENTER_SLEEP_MODE)) {
    ESP_LOGW(TAG, "Failed to enter sleep mode");
    this->set_error_(this->bus_error_());
    return false;
  }
  delayMicroseconds(COMMAND_TIME_US);
  return true;
}

void STCC4Component::read_measurement_(uint8_t attempt, bool crc_failed) {
  const bool continuous = this->measurement_mode_ == MeasurementMode::CONTINUOUS;
  bool usable = false;

  uint16_t raw_data[4];
  if (this->read_words_(STCC4_CMD_READ_MEASUREMENT, raw_data, 4)) {
    // Even an invalid CO2 reading consumes the sample. Wait for the next poll.
    usable = this->publish_measurement_(raw_data);
    if (continuous && !this->apply_compensation_(false))
      this->set_error_(this->bus_error_());
  } else {
    // A CRC failure can empty the buffer. Preserve it even if subsequent attempts NACK.
    crc_failed |= this->last_error_ == i2c::ERROR_CRC;
    if (attempt < READ_ATTEMPTS) {
      this->set_timeout(RETRY_DELAY_MS,
                        [this, attempt, crc_failed]() { this->read_measurement_(attempt + 1, crc_failed); });
      return;
    }
    this->set_error_(crc_failed ? "crc_mismatch" : "communication_failed");
    ESP_LOGW(TAG, "Measurement unavailable after %u attempts", READ_ATTEMPTS);
  }
  if (continuous) {
    // Count complete cycles only. A valid CRC alone doesn't mean CO2 is usable.
    if (usable) {
      this->failed_cycles_ = 0;
      this->reset_attempted_ = false;
    } else if (++this->failed_cycles_ >= STALL_CYCLES) {
      ESP_LOGW(TAG, "Restarting continuous measurement after %u failed cycles", this->failed_cycles_);
      this->failed_cycles_ = 0;
      this->restart_continuous_();
      return;
    }
    this->last_measurement_ms_ = millis();
  } else {
    this->sleep_();
  }
  this->busy_ = false;
}

bool STCC4Component::publish_measurement_(const uint16_t *raw_data) {
  const uint16_t status = raw_data[3];
#ifdef USE_TEXT_SENSOR
  if (this->status_text_sensor_ != nullptr) {
    char value[7];
    snprintf(value, sizeof(value), "0x%04X", status);
    publish_if_changed(this->status_text_sensor_, value);
  }
#endif
  if (status & STATUS_TESTING)
    ESP_LOGD(TAG, "STCC4 testing mode active, automatic calibration paused");

  const int16_t co2_raw = int16_t(raw_data[0]);
  const bool valid = co2_raw >= 380 && co2_raw <= 32000;  // D1 table 1, including the 390 ppm bypass
  if (this->co2_sensor_ != nullptr && valid)
    this->co2_sensor_->publish_state(co2_raw);
  if (this->temperature_sensor_ != nullptr)
    this->temperature_sensor_->publish_state(temperature_in_ticks_to_c(raw_data[1]));
  if (this->humidity_sensor_ != nullptr)
    this->humidity_sensor_->publish_state(humidity_in_ticks_to_percent(raw_data[2]));
  this->set_error_(valid ? nullptr : "measurement_invalid");
  return valid || this->co2_sensor_ == nullptr;
}

void STCC4Component::set_ambient_pressure_compensation(float pressure_in_hpa) {
  this->ambient_pressure_in_pa_2_ = pressure_in_hpa_to_pa_2(pressure_in_hpa);
}

bool STCC4Component::apply_compensation_(bool force) {
  // Use the last successfully written pair if a source is temporarily unavailable
  // during recovery. A zero humidity tick cannot represent a valid 0–100 %RH value.
  if (this->temperature_source_sensor_ != nullptr && this->humidity_source_sensor_ != nullptr) {
    uint16_t t = this->temperature_in_ticks_;
    uint16_t rh = this->humidity_in_ticks_;
    const float temperature = this->temperature_source_sensor_->state;
    const float humidity = this->humidity_source_sensor_->state;
    if (std::isfinite(temperature) && std::isfinite(humidity)) {
      t = temperature_in_c_to_ticks(temperature);
      rh = humidity_in_percent_to_ticks(humidity);
    }
    if (rh != 0 && (force || t != this->temperature_in_ticks_ || rh != this->humidity_in_ticks_)) {
      if (!this->write_rht_compensation_(t, rh))
        return false;
      this->temperature_in_ticks_ = t;
      this->humidity_in_ticks_ = rh;
    }
  }

  uint16_t pressure = this->ambient_pressure_in_pa_2_;
  if (this->ambient_pressure_source_sensor_ != nullptr) {
    const float hpa = this->ambient_pressure_source_sensor_->state;
    if (std::isfinite(hpa)) {
      if (hpa < 100.f || hpa > 10000.f) {
        if (!this->ambient_pressure_unit_warning_logged_) {
          ESP_LOGW(TAG, "Ignoring pressure %.2f, check sensor units (expected hPa)", hpa);
          this->ambient_pressure_unit_warning_logged_ = true;
        }
      } else {
        this->ambient_pressure_unit_warning_logged_ = false;
        pressure = pressure_in_hpa_to_pa_2(hpa);
      }
    }
  }

  if (pressure != 0 && (force || pressure != this->ambient_pressure_in_pa_2_)) {
    if (!this->write_ambient_pressure_compensation_(pressure))
      return false;
    this->ambient_pressure_in_pa_2_ = pressure;
  }
  return true;
}

bool STCC4Component::write_rht_compensation_(uint16_t temperature_in_ticks, uint16_t humidity_in_ticks) {
  ESP_LOGVV(TAG, "Set RHT compensation: %f °C, %f %%RH", temperature_in_ticks_to_c(temperature_in_ticks),
            humidity_in_ticks_to_percent(humidity_in_ticks));
  const uint16_t data[2] = {temperature_in_ticks, humidity_in_ticks};
  if (!this->write_command(STCC4_CMD_SET_RHT_COMPENSATION, data, 2)) {
    ESP_LOGE(TAG, "Failed to set RHT compensation");
    return false;
  }
  delayMicroseconds(COMMAND_TIME_US);
  return true;
}

bool STCC4Component::write_ambient_pressure_compensation_(uint16_t pressure_in_pa_2) {
  ESP_LOGVV(TAG, "Set pressure compensation: %f hPa", pressure_in_pa_2_to_hpa(pressure_in_pa_2));
  if (!this->write_command(STCC4_CMD_SET_PRESSURE_COMPENSATION, pressure_in_pa_2)) {
    ESP_LOGE(TAG, "Failed to set ambient pressure compensation");
    return false;
  }
  delayMicroseconds(COMMAND_TIME_US);
  return true;
}

}  // namespace esphome::stcc4
