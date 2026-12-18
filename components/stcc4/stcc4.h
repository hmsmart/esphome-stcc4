#pragma once

#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/sensirion_common/i2c_sensirion.h"
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

namespace esphome::stcc4 {

enum class MeasurementMode : uint8_t {
  CONTINUOUS = 0,
  SINGLE_SHOT,
};

class STCC4Component final : public PollingComponent, public sensirion_common::SensirionI2CDevice {
  SUB_SENSOR(co2)
  SUB_SENSOR(temperature)
  SUB_SENSOR(humidity)
  SUB_SENSOR(crc_error_count)
  // Input sensors for compensation
  SUB_SENSOR(temperature_source)
  SUB_SENSOR(humidity_source)
  SUB_SENSOR(ambient_pressure_source)
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(status)
  SUB_TEXT_SENSOR(last_error)
  SUB_TEXT_SENSOR(self_test_result)
#endif

 public:
  void setup() override;
  void dump_config() override;
  void update() override;

  void set_ambient_pressure_compensation(float pressure_in_hpa);
  void set_measurement_mode(MeasurementMode mode) { this->measurement_mode_ = mode; }
  void set_allow_general_call_reset(bool enabled) { this->allow_general_call_reset_ = enabled; }
  void set_self_test_on_boot(bool enabled) { this->self_test_on_boot_ = enabled; }

 protected:
  void begin_setup_();
  bool check_product_();
  void identify_();
  void read_self_test_();
  void retry_setup_();
  void finish_setup_();
  bool start_continuous_();
  void restart_continuous_();
  void resume_continuous_();
  void begin_single_shot_();
  bool sleep_();
  bool read_words_(uint16_t command, uint16_t *words, uint8_t count);
  bool read_response_(uint16_t *words, uint8_t count);
  void read_measurement_(uint8_t attempt = 1, bool crc_failed = false);
  bool publish_measurement_(const uint16_t *raw_data);
  void set_error_(const char *error);
  const char *bus_error_() const;
  bool apply_compensation_(bool force);
  bool write_rht_compensation_(uint16_t temperature_in_ticks, uint16_t humidity_in_ticks);
  bool write_ambient_pressure_compensation_(uint16_t pressure_in_pa_2);

  MeasurementMode measurement_mode_{MeasurementMode::CONTINUOUS};

  uint32_t last_measurement_ms_{0};
  uint32_t crc_error_count_{0};
  uint16_t temperature_in_ticks_{0};
  uint16_t humidity_in_ticks_{0};
  uint16_t ambient_pressure_in_pa_2_{0};
  uint8_t setup_attempts_{0};
  uint8_t failed_cycles_{0};
  uint8_t failed_restarts_{0};
  bool allow_general_call_reset_{false};
  bool reset_attempted_{false};
  bool self_test_on_boot_{true};
  bool busy_{true};
  bool ambient_pressure_unit_warning_logged_{false};
};

}  // namespace esphome::stcc4
