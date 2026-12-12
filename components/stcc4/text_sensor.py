"""Optional STCC4 diagnostics using Romkey's sensor_status and last_error keys."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import CONF_ID, ENTITY_CATEGORY_DIAGNOSTIC
from esphome.types import ConfigType

from .sensor import STCC4Component

DEPENDENCIES = ["sensor"]

CONF_SENSOR_STATUS = "sensor_status"
CONF_LAST_ERROR = "last_error"
CONF_SELF_TEST_RESULT = "self_test_result"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.use_id(STCC4Component),
        cv.Optional(CONF_SENSOR_STATUS): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        cv.Optional(CONF_LAST_ERROR): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        cv.Optional(CONF_SELF_TEST_RESULT): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
    }
).add_extra(
    cv.has_at_least_one_key(CONF_SENSOR_STATUS, CONF_LAST_ERROR, CONF_SELF_TEST_RESULT)
)


async def to_code(config: ConfigType) -> None:
    parent = await cg.get_variable(config[CONF_ID])
    diagnostics = text_sensor.sub_text_sensors(config)
    await diagnostics(CONF_SENSOR_STATUS, parent.set_status_text_sensor)
    await diagnostics(CONF_LAST_ERROR, parent.set_last_error_text_sensor)
    await diagnostics(CONF_SELF_TEST_RESULT, parent.set_self_test_result_text_sensor)
