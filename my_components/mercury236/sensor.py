"""Read-only ESPHome sensor platform for Mercury 236."""
import re

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor, uart
from esphome.const import CONF_ID

DEPENDENCIES = ["uart", "esp32"]

Mercury236 = cg.esphome_ns.namespace("mercury236").class_(
    "Mercury236", cg.PollingComponent, uart.UARTDevice
)


def password_hex(value):
    value = cv.string_strict(value)
    if not re.fullmatch(r"[0-9a-fA-F]{12}", value):
        raise cv.Invalid("password_hex must contain exactly 12 hexadecimal digits")
    return value


# Sensor indices match the register groups in mercury236.cpp.
SENSORS = {}
for key in ("energy_total", "energy_t1", "energy_t2", "energy_t3", "energy_t4"):
    SENSORS[key] = ("kWh", 3, "energy", "total_increasing")
for phase in range(1, 4):
    SENSORS[f"voltage_l{phase}"] = ("V", 2, "voltage", "measurement")
for phase in range(1, 4):
    SENSORS[f"current_l{phase}"] = ("A", 3, "current", "measurement")
for suffix in ("total", "l1", "l2", "l3"):
    SENSORS[f"power_{suffix}"] = ("W", 2, "power", "measurement")
SENSORS["frequency"] = ("Hz", 2, "frequency", "measurement")
for suffix in ("total", "l1", "l2", "l3"):
    SENSORS[f"power_factor_{suffix}"] = (cv.UNDEFINED, 3, "power_factor", "measurement")


def require_sensor(config):
    if not any(key in config for key in SENSORS):
        raise cv.Invalid("Configure at least one Mercury 236 sensor")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Mercury236),
            cv.Optional("address", default=34): cv.int_range(min=1, max=240),
            cv.Optional("password_hex", default="010101010101"): password_hex,
            cv.Optional("auto_baud", default=False): cv.boolean,
            cv.Optional("response_timeout", default="450ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=100), max=cv.TimePeriod(seconds=5)),
            ),
            **{
                cv.Optional(key): sensor.sensor_schema(
                    unit_of_measurement=unit,
                    accuracy_decimals=decimals,
                    device_class=device_class,
                    state_class=state_class,
                )
                for key, (unit, decimals, device_class, state_class) in SENSORS.items()
            },
        }
    )
    .extend(cv.polling_component_schema("30s"))
    .extend(uart.UART_DEVICE_SCHEMA),
    require_sensor,
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "mercury236", require_tx=True, require_rx=True, data_bits=8, stop_bits=1
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_address(config["address"]))
    password = bytes.fromhex(config["password_hex"])
    literals = ", ".join(f"0x{byte:02X}" for byte in password)
    cg.add(var.set_password(cg.RawExpression(f"{{{literals}}}")))
    cg.add(var.set_response_timeout(config["response_timeout"].total_milliseconds))
    cg.add(var.set_auto_baud(config["auto_baud"]))
    for index, key in enumerate(SENSORS):
        if key in config:
            entity = await sensor.new_sensor(config[key])
            cg.add(var.set_sensor(index, entity))
