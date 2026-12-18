# Based on ESPHome's STCC4 platform (2026.11.3, @j9brown and @will-tm).
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import i2c, sensirion_common, sensor
from esphome.components.const import CONF_HUMIDITY_SOURCE
from esphome.const import (
    CONF_ADDRESS,
    CONF_AMBIENT_PRESSURE_COMPENSATION,
    CONF_AMBIENT_PRESSURE_COMPENSATION_SOURCE,
    CONF_CO2,
    CONF_HUMIDITY,
    CONF_ID,
    CONF_MEASUREMENT_MODE,
    CONF_TEMPERATURE,
    CONF_TEMPERATURE_SOURCE,
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_CARBON_DIOXIDE,
    DEVICE_CLASS_HUMIDITY,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_COUNTER,
    ICON_MOLECULE_CO2,
    ICON_THERMOMETER,
    ICON_WATER_PERCENT,
    SCHEDULER_DONT_RUN,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
    UNIT_PARTS_PER_MILLION,
    UNIT_PERCENT,
)
from esphome.types import ConfigType

DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["sensirion_common"]

CONF_ALLOW_GENERAL_CALL_RESET = "allow_general_call_reset"
CONF_CRC_ERROR_COUNT = "crc_error_count"
CONF_SELF_TEST_ON_BOOT = "self_test_on_boot"

stcc4_ns = cg.esphome_ns.namespace("stcc4")
STCC4Component = stcc4_ns.class_(
    "STCC4Component", cg.PollingComponent, sensirion_common.SensirionI2CDevice
)

MeasurementMode = stcc4_ns.enum("MeasurementMode", is_class=True)

MEASUREMENT_MODE_OPTIONS = {
    "continuous": MeasurementMode.CONTINUOUS,
    "single_shot": MeasurementMode.SINGLE_SHOT,
}


def _pressure_in_hpa(value) -> float:
    """Accept legacy bare hPa and ESPHome pressure values in bar or mbar."""
    if isinstance(value, bool):
        raise cv.Invalid("Expected a pressure, got a boolean")
    try:
        pressure = cv.float_(value)
    except cv.Invalid:
        # Only a bare number can use the legacy convention. For example,
        # "993 bar" must fail even though a bare 993 means 993 hPa.
        pressure = cv.pressure(value)
    else:
        if 400 <= pressure <= 1100:
            return pressure
    if not 0.4 <= pressure <= 1.1:
        raise cv.Invalid("Expected 400–1100 hPa (bare number) or 0.4–1.1 bar")
    return pressure * 1000


def validate_config(config: ConfigType) -> ConfigType:
    if config[CONF_ADDRESS] not in (0x64, 0x65):
        raise cv.Invalid("STCC4 address must be 0x64 or 0x65", path=[CONF_ADDRESS])

    if config[CONF_ALLOW_GENERAL_CALL_RESET] and config[CONF_MEASUREMENT_MODE] != "continuous":
        raise cv.Invalid(
            "General-call recovery requires continuous measurement mode",
            path=[CONF_ALLOW_GENERAL_CALL_RESET],
        )

    interval_ms = config[CONF_UPDATE_INTERVAL].total_milliseconds
    if interval_ms == SCHEDULER_DONT_RUN:
        return config

    if config[CONF_MEASUREMENT_MODE] == "continuous":
        if interval_ms < 1000:
            raise cv.Invalid(
                "STCC4 produces one sample per second. Use at least 1s or never",
                path=[CONF_UPDATE_INTERVAL],
            )
    elif not 5000 <= interval_ms <= 600_000:
        # The STCC4 self-calibration algorithm assumes this range (§3.4.6).
        raise cv.Invalid(
            "Single-shot mode requires 5s to 600s or never for manual updates",
            path=[CONF_UPDATE_INTERVAL],
        )
    return config


CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(STCC4Component),
            cv.Optional(CONF_CO2): sensor.sensor_schema(
                unit_of_measurement=UNIT_PARTS_PER_MILLION,
                icon=ICON_MOLECULE_CO2,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_CARBON_DIOXIDE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_TEMPERATURE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                icon=ICON_THERMOMETER,
                accuracy_decimals=2,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_HUMIDITY): sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                icon=ICON_WATER_PERCENT,
                accuracy_decimals=2,
                device_class=DEVICE_CLASS_HUMIDITY,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_CRC_ERROR_COUNT): sensor.sensor_schema(
                icon=ICON_COUNTER,
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                state_class=STATE_CLASS_TOTAL_INCREASING,
            ),
            cv.Inclusive(CONF_TEMPERATURE_SOURCE, "rht_compensation"): cv.use_id(
                sensor.Sensor
            ),
            cv.Inclusive(CONF_HUMIDITY_SOURCE, "rht_compensation"): cv.use_id(
                sensor.Sensor
            ),
            cv.Exclusive(
                CONF_AMBIENT_PRESSURE_COMPENSATION, "ambient_pressure_compensation"
            ): _pressure_in_hpa,
            cv.Exclusive(
                CONF_AMBIENT_PRESSURE_COMPENSATION_SOURCE,
                "ambient_pressure_compensation",
            ): cv.use_id(sensor.Sensor),
            cv.Optional(CONF_ALLOW_GENERAL_CALL_RESET, default=False): cv.boolean,
            cv.Optional(CONF_SELF_TEST_ON_BOOT, default=True): cv.boolean,
            cv.Optional(CONF_MEASUREMENT_MODE, default="continuous"): cv.enum(
                MEASUREMENT_MODE_OPTIONS, lower=True
            ),
        }
    )
    .extend(cv.polling_component_schema("60s"))
    .extend(i2c.i2c_device_schema(0x64))
    .add_extra(validate_config)
)

FINAL_VALIDATE_SCHEMA = i2c.final_validate_device_schema("stcc4", max_frequency="1MHz")


async def to_code(config: ConfigType) -> None:
    # The combined i2c.new_i2c_component helper is absent in ESPHome 2026.10.
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)

    sensors = sensor.sub_sensors(config)
    await sensors(CONF_CO2, var.set_co2_sensor)
    await sensors(CONF_TEMPERATURE, var.set_temperature_sensor)
    await sensors(CONF_HUMIDITY, var.set_humidity_sensor)
    await sensors(CONF_CRC_ERROR_COUNT, var.set_crc_error_count_sensor)

    for key, setter in (
        (CONF_TEMPERATURE_SOURCE, var.set_temperature_source_sensor),
        (CONF_HUMIDITY_SOURCE, var.set_humidity_source_sensor),
        (
            CONF_AMBIENT_PRESSURE_COMPENSATION_SOURCE,
            var.set_ambient_pressure_source_sensor,
        ),
    ):
        if key in config:
            cg.add(setter(await cg.get_variable(config[key])))

    if (pressure := config.get(CONF_AMBIENT_PRESSURE_COMPENSATION)) is not None:
        cg.add(var.set_ambient_pressure_compensation(pressure))

    cg.add(var.set_allow_general_call_reset(config[CONF_ALLOW_GENERAL_CALL_RESET]))
    cg.add(var.set_self_test_on_boot(config[CONF_SELF_TEST_ON_BOOT]))
    cg.add(var.set_measurement_mode(config[CONF_MEASUREMENT_MODE]))
