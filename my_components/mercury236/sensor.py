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


Spodes = cg.esphome_ns.namespace("mercury236").class_("Spodes", Mercury236)


AutoMeter = cg.esphome_ns.namespace("mercury236").class_("AutoMeter", Spodes)


def low_password(value):
    value = cv.string_strict(value)
    if not re.fullmatch(r"[ -~]{1,32}", value):
        raise cv.Invalid("Expected 1 to 32 printable ASCII characters")
    return value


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


PROFILES = {"auto": 0, "single_phase": 1, "mercury236": 3, "three_phase": 3, "mercury234": 4,
            "three_phase_individual": 4}
DIAGNOSTICS = ("poll_ok", "failed_polls", "poll_duration", "phase_count",
               "variant_code", "model_number")


DEFAULT_NAMES = {
    "energy_total": "Активная энергия A+ всего",
    "energy_t1": "Активная энергия A+ Т1",
    "energy_t2": "Активная энергия A+ Т2",
    "energy_t3": "Активная энергия A+ Т3",
    "energy_t4": "Активная энергия A+ Т4",
    "voltage_l1": "Напряжение L1",
    "voltage_l2": "Напряжение L2",
    "voltage_l3": "Напряжение L3",
    "current_l1": "Ток L1",
    "current_l2": "Ток L2",
    "current_l3": "Ток L3",
    "power_total": "Активная мощность всего",
    "power_l1": "Активная мощность L1",
    "power_l2": "Активная мощность L2",
    "power_l3": "Активная мощность L3",
    "frequency": "Частота",
    "power_factor_total": "Коэффициент мощности всего",
    "power_factor_l1": "Коэффициент мощности L1",
    "power_factor_l2": "Коэффициент мощности L2",
    "power_factor_l3": "Коэффициент мощности L3",
}

SINGLE_KEYS = {"voltage_l1", "current_l1", "power_total", "power_factor_total", "frequency"}


def generate_sensors(value):
    # Expand before sensor_schema so ESPHome assigns normal entity IDs and metadata.
    if not isinstance(value, dict):
        return value
    config = dict(value)
    # Legacy YAML only supplies a Mercury address. Never guess a DLMS destination.
    config.setdefault("protocol", "auto" if "hdlc" in config else "mercury")
    if config["protocol"] == "auto" and "address" not in config:
        raise cv.Invalid("Set address and hdlc.physical_address for automatic detection")
    if config.get("protocol", "mercury") in ("spodes", "dlms"):
        if any(k in config for k in ("password_hex", "address", "model_codes", "model_number", "variant_code")):
            raise cv.Invalid("Use DLMS addresses and credentials only, without Mercury-only options")
    explicit = any(key in config for key in SENSORS)
    generate = cv.boolean(config.get("auto_sensors", not explicit))
    config["auto_sensors"] = generate
    if generate:
        for key, name in DEFAULT_NAMES.items():
            if config.get("profile") == "single_phase" and key not in SINGLE_KEYS and not key.startswith("energy_"):
                continue
            config.setdefault(key, {"name": name})
    return config


def check_code(value):
    if not re.fullmatch(r"[0-9A-F]{4}", cv.string_strict(value)):
        raise cv.Invalid("Expected four uppercase hex digits in wire order")
    return value


def require_sensor(config):
    if config["protocol"] != "mercury":
        if "hdlc" not in config:
            raise cv.Invalid("Specify hdlc.physical_address for DLMS")
        if config["auto_baud"] and config["protocol"] != "auto":
            raise cv.Invalid("Set the actual UART baud_rate for Direct HDLC")
        link = config["hdlc"]
        if link["address_length"] == 2 and max(link["physical_address"], link["logical_address"]) > 127:
            raise cv.Invalid("Use address_length: 4 for addresses above 127")
        if (link["client_address"] == 32) != ("password" in link):
            raise cv.Invalid("Client 32 requires password, public client 16 does not use one")
        config[CONF_ID].type = AutoMeter if config["protocol"] == "auto" else Spodes
    elif "hdlc" in config:
        raise cv.Invalid("Set protocol: spodes or dlms when using hdlc")
    if config["profile"] == "single_phase":
        for key in SENSORS:
            if key in config and (key.endswith(("_l2", "_l3")) or
                                  key in ("power_l1", "power_factor_l1")):
                raise cv.Invalid(f"Remove {key} for single_phase; use totals for power and PF")
    if config["profile"] != "auto" and any(
        key in config for key in ("model_codes", "variant_code", "model_number")
    ):
        raise cv.Invalid("Variant identification requires profile: auto")
    if "model_number" in config and not config.get("model_codes"):
        raise cv.Invalid("model_number requires a verified model_codes mapping")

    if not any(key in config for key in SENSORS):
        raise cv.Invalid("Configure at least one Mercury 236 sensor")
    return config


CONFIG_SCHEMA = cv.All(
    generate_sensors,
    cv.Schema(
        {
            cv.Optional("protocol"): cv.one_of("auto", "mercury", "dlms", "spodes"),
            cv.Optional("hdlc"): cv.Schema({
                cv.Required("physical_address"): cv.int_range(min=1, max=16381),
                cv.Optional("logical_address", default=1): cv.int_range(min=1, max=16383),
                cv.Optional("address_length", default=2): cv.one_of(2, 4, int=True),
                cv.Optional("client_address", default=16): cv.one_of(16, 32, int=True),
                cv.Optional("password"): low_password,
            }),
            cv.Optional("auto_sensors"): cv.boolean,
            cv.Optional("profile", default="auto"): cv.one_of(*PROFILES),
            cv.Optional("model_codes"): cv.Schema({check_code: cv.int_range(min=1, max=65535)}),
            **{
                cv.Optional(key): sensor.sensor_schema(
                    accuracy_decimals=0,
                    entity_category="diagnostic",
                    **({"unit_of_measurement": "ms"} if key == "poll_duration" else {}),
                )
                for key in DIAGNOSTICS
            },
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
    if "hdlc" in config:
        link = config["hdlc"]
        cg.add(var.set_link(link["logical_address"], link["physical_address"],
                            link["address_length"], link.get("password", "")))
    if config["protocol"] in ("auto", "mercury"):
        cg.add(var.set_address(config["address"]))
        password = bytes.fromhex(config["password_hex"])
        literals = ", ".join(f"0x{byte:02X}" for byte in password)
        cg.add(var.set_password(cg.RawExpression(f"{{{literals}}}")))
    cg.add(var.set_response_timeout(config["response_timeout"].total_milliseconds))
    cg.add(var.set_auto_baud(config["auto_baud"]))
    cg.add(var.set_profile(PROFILES[config["profile"]]))
    cg.add(var.set_auto_sensors(config["auto_sensors"]))
    for code, model in config.get("model_codes", {}).items():
        cg.add(var.add_model(int(code, 16), model))
    for index, key in enumerate(DIAGNOSTICS):
        if key in config:
            entity = await sensor.new_sensor(config[key])
            cg.add(var.set_diagnostic(index, entity))
    for index, key in enumerate(SENSORS):
        if key in config:
            entity = await sensor.new_sensor(config[key])
            cg.add(var.set_sensor(index, entity))
