from esphome import automation
import esphome.codegen as cg
from esphome.components import (
    binary_sensor,
    climate,
    sensor,
    switch,
    uart,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_BEEPER,
    CONF_DISPLAY,
    CONF_ID,
    CONF_OUTDOOR_TEMPERATURE,
    CONF_SENSOR,
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_FAN,
    ICON_POWER,
    ICON_THERMOMETER,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
    UNIT_WATT,
)
from esphome.core import coroutine

CODEOWNERS = ["@mikesmitty"]
DEPENDENCIES = ["climate", "uart"]
AUTO_LOAD = ["binary_sensor", "sensor", "switch"]

CONF_DEFROST_STATUS = "defrost_status"
CONF_INDOOR_FAN_SPEED = "indoor_fan_speed"
CONF_INDOOR_TEMPERATURE = "indoor_temperature"
CONF_OUTDOOR_FAN_SPEED = "outdoor_fan_speed"
CONF_POWER_USAGE = "power_usage"
CONF_ROOM_COMPENSATION = "room_compensation"
CONF_KP = "kp"
CONF_KI = "ki"
CONF_DEADBAND = "deadband"
CONF_TARGET_CHANGE_HOLD = "target_change_hold"
CONF_HEAT_OFFSET = "heat_offset"
CONF_COOL_OFFSET = "cool_offset"
CONF_SWITCH = "switch"
CONF_OFFSET_SENSOR = "offset_sensor"
# Removed with IR Follow Me
CONF_FOLLOW_ME_SENSOR = "follow_me_sensor"
CONF_TRANSMITTER_ID = "transmitter_id"
FOLLOW_ME_REMOVED = (
    "Follow Me was removed because the unit barely weights the readings it's sent (see FOLLOW_ME.md). "
    "Use room_compensation to regulate on a room sensor, or pin pioneer-v0.5.0 to keep Follow Me."
)
ICON_HVAC = "mdi:hvac"
ICON_SNOWFLAKE_THERMOMETER = "mdi:snowflake-thermometer"

pioneer_wyt_ns = cg.esphome_ns.namespace("pioneer").namespace("wyt")
WytClimate = pioneer_wyt_ns.class_(
    "WytClimate", climate.Climate, cg.PollingComponent, uart.UARTDevice
)
RoomCompensationSwitch = pioneer_wyt_ns.class_(
    "RoomCompensationSwitch", switch.Switch, cg.Parented.template(WytClimate)
)

# Regulate on a room sensor by steering the unit's setpoint. While it's on, the climate's target temperature is the
# room temperature to hold.
ROOM_COMPENSATION_SCHEMA = cv.Schema(
    {
        # The room temperature in °C
        cv.Required(CONF_SENSOR): cv.use_id(sensor.Sensor),
        cv.Optional(
            CONF_UPDATE_INTERVAL, default="5min"
        ): cv.positive_time_period_milliseconds,
        # The P term: °C on the unit's setpoint per °C the room is off target
        cv.Optional(CONF_KP, default=1.0): cv.positive_float,
        # The I term: °C added to the learned offset per hour, per °C the room is off target
        cv.Optional(CONF_KI, default=0.24): cv.positive_float,
        # The offset doesn't learn while the room is this close to the target
        cv.Optional(CONF_DEADBAND, default=0.15): cv.All(
            cv.temperature_delta, cv.float_range(min=0)
        ),
        # After a target change, the offset holds until the room reaches it or this long has passed
        cv.Optional(
            CONF_TARGET_CHANGE_HOLD, default="2h"
        ): cv.positive_time_period_milliseconds,
        # Starting offsets from the room target to the unit's setpoint, until learned ones are saved
        cv.Optional(CONF_HEAT_OFFSET, default=4.0): cv.temperature_delta,
        cv.Optional(CONF_COOL_OFFSET, default=2.0): cv.temperature_delta,
        cv.Optional(CONF_SWITCH): switch.switch_schema(
            RoomCompensationSwitch,
            icon="mdi:thermometer-auto",
            default_restore_mode="RESTORE_DEFAULT_ON",
            block_inverted=True,
        ),
        # A temperature difference, so no device class: Home Assistant would convert it like an absolute temperature
        cv.Optional(CONF_OFFSET_SENSOR): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            icon="mdi:thermometer-plus",
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


CONFIG_SCHEMA = (
    climate.climate_schema(WytClimate)
    .extend(
        {
            cv.Optional(CONF_BEEPER, default=False): cv.boolean,
            cv.Optional(CONF_DISPLAY, default=True): cv.boolean,
            cv.Optional(CONF_TRANSMITTER_ID): cv.invalid(FOLLOW_ME_REMOVED),
            cv.Optional(CONF_FOLLOW_ME_SENSOR): cv.invalid(FOLLOW_ME_REMOVED),
            cv.Optional(CONF_DEFROST_STATUS): binary_sensor.binary_sensor_schema(
                icon=ICON_SNOWFLAKE_THERMOMETER,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_INDOOR_FAN_SPEED): sensor.sensor_schema(
                icon=ICON_FAN,
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_OUTDOOR_FAN_SPEED): sensor.sensor_schema(
                icon=ICON_HVAC,
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_OUTDOOR_TEMPERATURE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                icon=ICON_THERMOMETER,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_POWER_USAGE): sensor.sensor_schema(
                unit_of_measurement=UNIT_WATT,
                icon=ICON_POWER,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_POWER,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            # The unit's own temperature reading
            cv.Optional(CONF_INDOOR_TEMPERATURE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                icon=ICON_THERMOMETER,
                accuracy_decimals=1,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_ROOM_COMPENSATION): ROOM_COMPENSATION_SCHEMA,
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
    .extend(cv.polling_component_schema("2s"))
)

DisplayToggleAction = pioneer_wyt_ns.class_("DisplayToggleAction", automation.Action)
BeeperOnAction = pioneer_wyt_ns.class_("BeeperOnAction", automation.Action)
BeeperOffAction = pioneer_wyt_ns.class_("BeeperOffAction", automation.Action)

PIONEER_WYT_ACTION_BASE_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ID): cv.use_id(WytClimate),
    }
)

def templatize(value):
    if isinstance(value, cv.Schema):
        value = value.schema
    ret = {}
    for key, val in value.items():
        ret[key] = cv.templatable(val)
    return cv.Schema(ret)


def register_action(name, type_, schema, synchronous=True):
    validator = templatize(schema).extend(PIONEER_WYT_ACTION_BASE_SCHEMA)
    registerer = automation.register_action(
        f"pioneer_wyt.{name}", type_, validator, synchronous=synchronous
    )

    def decorator(func):
        async def new_func(config, action_id, template_arg, args):
            wyt = await cg.get_variable(config[CONF_ID])
            var = cg.new_Pvariable(action_id, template_arg)
            cg.add(var.set_parent(wyt))
            await coroutine(func)(var, config, args)
            return var

        return registerer(new_func)

    return decorator


@register_action(
    "display_toggle",
    DisplayToggleAction,
    cv.Schema({}),
)
async def display_toggle_to_code(var, config, args):
    pass


@register_action(
    "beeper_on",
    BeeperOnAction,
    cv.Schema({}),
)
async def beeper_on_to_code(var, config, args):
    pass


@register_action(
    "beeper_off",
    BeeperOffAction,
    cv.Schema({}),
)
async def beeper_off_to_code(var, config, args):
    pass


async def to_code(config):
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_beeper(config[CONF_BEEPER]))
    cg.add(var.set_display(config[CONF_DISPLAY]))
    if CONF_DEFROST_STATUS in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_DEFROST_STATUS])
        cg.add(var.set_defrost_binary_sensor(sens))
    if CONF_INDOOR_FAN_SPEED in config:
        sens = await sensor.new_sensor(config[CONF_INDOOR_FAN_SPEED])
        cg.add(var.set_indoor_fan_speed_sensor(sens))
    if CONF_OUTDOOR_FAN_SPEED in config:
        sens = await sensor.new_sensor(config[CONF_OUTDOOR_FAN_SPEED])
        cg.add(var.set_outdoor_fan_speed_sensor(sens))
    if CONF_OUTDOOR_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_OUTDOOR_TEMPERATURE])
        cg.add(var.set_outdoor_temperature_sensor(sens))
    if CONF_POWER_USAGE in config:
        sens = await sensor.new_sensor(config[CONF_POWER_USAGE])
        cg.add(var.set_power_sensor(sens))
    if CONF_INDOOR_TEMPERATURE in config:
        sens = await sensor.new_sensor(config[CONF_INDOOR_TEMPERATURE])
        cg.add(var.set_indoor_temperature_sensor(sens))
    if CONF_ROOM_COMPENSATION in config:
        conf = config[CONF_ROOM_COMPENSATION]
        sens = await cg.get_variable(conf[CONF_SENSOR])
        cg.add(var.set_room_compensation_sensor(sens))
        cg.add(var.set_room_compensation_update_interval(conf[CONF_UPDATE_INTERVAL]))
        cg.add(var.set_room_compensation_kp(conf[CONF_KP]))
        cg.add(var.set_room_compensation_ki(conf[CONF_KI]))
        cg.add(var.set_room_compensation_deadband(conf[CONF_DEADBAND]))
        cg.add(
            var.set_room_compensation_target_change_hold(
                conf[CONF_TARGET_CHANGE_HOLD]
            )
        )
        cg.add(
            var.set_room_compensation_initial_offsets(
                conf[CONF_HEAT_OFFSET], conf[CONF_COOL_OFFSET]
            )
        )
        if CONF_SWITCH in conf:
            sw = await switch.new_switch(conf[CONF_SWITCH])
            await cg.register_parented(sw, var)
            cg.add(var.set_room_compensation_switch(sw))
        if CONF_OFFSET_SENSOR in conf:
            sens = await sensor.new_sensor(conf[CONF_OFFSET_SENSOR])
            cg.add(var.set_room_compensation_offset_sensor(sens))
