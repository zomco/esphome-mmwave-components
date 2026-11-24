"""ESPHome component for Ai-Thinker RD03E 24 GHz precise ranging radar."""

import esphome.codegen as cg
import importlib
from pathlib import Path
import esphome.config_validation as cv
from esphome.components import uart, sensor, binary_sensor
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_OCCUPANCY,
    DEVICE_CLASS_PRESENCE,
    STATE_CLASS_MEASUREMENT,
    UNIT_CENTIMETER,
    ICON_EMPTY,
)

# ── HACS / ESPHome 元数据 ─────────────────────────────────────────────────────

CODEOWNERS    = ["@zomco"]
DEPENDENCIES  = ["uart"]
AUTO_LOAD     = ["sensor", "binary_sensor"]

# ── C++ 命名空间 ──────────────────────────────────────────────────────────────

rd03e_ns         = cg.esphome_ns.namespace("rd03e")
def _mwcp_radar_base():
    # A legal components filter may name only this radar. The host is then
    # not importable, and a plain build must not require it.
    try:
        return importlib.import_module("esphome.components.mmwave_host").MwcpRadar
    except ImportError as err:
        if "mmwave_host" not in str(err):
            raise
        return None


_MWCP_RADAR = _mwcp_radar_base()

RD03EComponent   = rd03e_ns.class_(
    "RD03EComponent", cg.Component, uart.UARTDevice,
    *([_MWCP_RADAR] if _MWCP_RADAR is not None else []),
)

# ── 配置键常量 ────────────────────────────────────────────────────────────────

# 校准参数
CONF_RADAR_X        = "radar_x"
CONF_RADAR_Y        = "radar_y"
CONF_RADAR_Z        = "radar_z"
CONF_YAW            = "yaw"
CONF_PITCH          = "pitch"
CONF_ROLL           = "roll"
CONF_BOUNDARY_GATES_PRESENCE = "boundary_gates_presence"
CONF_DISTANCE_MIN   = "distance_min"
CONF_DISTANCE_MAX   = "distance_max"
CONF_TARGET_TIMEOUT = "target_timeout"

# 传感器
CONF_PRESENCE       = "presence"
CONF_AREA_1_OCCUPIED = "area_1_occupied"
CONF_AREA_2_OCCUPIED = "area_2_occupied"
CONF_MOTION_STATE   = "motion_state"
CONF_DISTANCE       = "distance"
CONF_ROOM_X         = "room_x"
CONF_ROOM_Y         = "room_y"
CONF_ROOM_Z         = "room_z"
CONF_IN_BOUNDARY    = "in_boundary"

# ── 组件完整 Schema ───────────────────────────────────────────────────────────

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RD03EComponent),

            # ── 校准参数（编译期默认值；运行时可通过 number 实体覆盖）────────
            cv.Optional(CONF_RADAR_X,      default=0.0):   cv.float_,
            cv.Optional(CONF_RADAR_Y,      default=0.0):   cv.float_,
            cv.Optional(CONF_RADAR_Z,      default=240.0): cv.positive_float,
            cv.Optional(CONF_YAW,          default=0.0):   cv.float_range(-180, 180),
            cv.Optional(CONF_PITCH,        default=0.0):   cv.float_range(-90, 90),
            cv.Optional(CONF_ROLL,         default=0.0):   cv.float_range(-90, 90),
            # 边界外的目标（隔墙鬼影）默认不计入 presence
            cv.Optional(CONF_BOUNDARY_GATES_PRESENCE, default=True): cv.boolean,
            cv.Optional(CONF_DISTANCE_MIN, default=0.0):   cv.float_,
            cv.Optional(CONF_DISTANCE_MAX, default=0.0):   cv.float_,

            cv.Optional(CONF_TARGET_TIMEOUT, default="3s"): cv.positive_time_period_milliseconds,

            # ── 存在与运动 ─────────────────────────────────────────────────────
            cv.Optional(CONF_PRESENCE): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_PRESENCE,
            ),
            cv.Optional(CONF_AREA_1_OCCUPIED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
            ),
            cv.Optional(CONF_AREA_2_OCCUPIED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
            ),
            cv.Optional(CONF_MOTION_STATE): sensor.sensor_schema(
                icon="mdi:motion-sensor",
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_DISTANCE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                icon="mdi:ruler",
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_DISTANCE,
                state_class=STATE_CLASS_MEASUREMENT,
            ),

            # ── 变换后坐标（房间坐标系）──────────────────────────────────────
            cv.Optional(CONF_ROOM_X): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                icon="mdi:map-marker-radius",
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_ROOM_Y): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                icon="mdi:map-marker-radius",
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_ROOM_Z): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                icon="mdi:human-male-height",
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_IN_BOUNDARY): binary_sensor.binary_sensor_schema(
                icon="mdi:ruler-square-compass",
            ),
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

# ── 代码生成 ──────────────────────────────────────────────────────────────────

async def to_code(config):
    # Header-only adapter. The sibling directory exists even when the
    # components filter does not copy mmwave_host.
    cg.add_cxx_build_flag("-I" + (Path(__file__).resolve().parents[1] / "mmwave_host").as_posix())
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    # 校准参数（编译期写入）
    cg.add(var.set_radar_x(config[CONF_RADAR_X]))
    cg.add(var.set_radar_y(config[CONF_RADAR_Y]))
    cg.add(var.set_radar_z(config[CONF_RADAR_Z]))
    cg.add(var.set_yaw(config[CONF_YAW]))
    cg.add(var.set_pitch(config[CONF_PITCH]))
    cg.add(var.set_roll(config[CONF_ROLL]))
    cg.add(var.set_boundary_gates_presence(config[CONF_BOUNDARY_GATES_PRESENCE]))
    cg.add(var.set_distance_min(config[CONF_DISTANCE_MIN]))
    cg.add(var.set_distance_max(config[CONF_DISTANCE_MAX]))
    cg.add(var.set_target_timeout(config[CONF_TARGET_TIMEOUT]))

    # sensor 传感器
    _sensor_map = {
        CONF_MOTION_STATE:  "set_motion_state_sensor",
        CONF_DISTANCE:      "set_distance_sensor",
        CONF_ROOM_X:        "set_room_x_sensor",
        CONF_ROOM_Y:        "set_room_y_sensor",
        CONF_ROOM_Z:        "set_room_z_sensor",
    }
    for conf_key, setter in _sensor_map.items():
        if conf_key in config:
            sens = await sensor.new_sensor(config[conf_key])
            cg.add(getattr(var, setter)(sens))

    # binary_sensor 传感器
    _binary_map = {
        CONF_PRESENCE:    "set_presence_sensor",
        CONF_IN_BOUNDARY: "set_in_boundary_sensor",
    }
    for conf_key, setter in _binary_map.items():
        if conf_key in config:
            sens = await binary_sensor.new_binary_sensor(config[conf_key])
            cg.add(getattr(var, setter)(sens))
    for index, key in enumerate((CONF_AREA_1_OCCUPIED, CONF_AREA_2_OCCUPIED)):
        if key in config:
            sens = await binary_sensor.new_binary_sensor(config[key])
            cg.add(var.set_area_occupied_sensor(index, sens))
