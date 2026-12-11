import esphome.codegen as cg
import importlib
import logging
from pathlib import Path
import esphome.config_validation as cv
from esphome.components import uart, binary_sensor, sensor
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_OCCUPANCY,
    DEVICE_CLASS_PRESENCE,
    UNIT_CENTIMETER,
)

_LOGGER = logging.getLogger(__name__)

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["binary_sensor", "sensor"]

ld2412_ns = cg.esphome_ns.namespace("ld2412")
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

ld2412Component = ld2412_ns.class_("ld2412Component", cg.Component, uart.UARTDevice, *([_MWCP_RADAR] if _MWCP_RADAR is not None else []))

CONF_PRESENCE = "presence"
CONF_AREA_1_OCCUPIED = "area_1_occupied"
CONF_AREA_2_OCCUPIED = "area_2_occupied"
CONF_TARGET_STATE = "target_state"
CONF_MOVING_DISTANCE = "moving_distance"
CONF_MOVING_ENERGY = "moving_energy"
CONF_STATIONARY_DISTANCE = "stationary_distance"
CONF_STATIONARY_ENERGY = "stationary_energy"
CONF_DETECTION_DISTANCE = "detection_distance"
CONF_LIGHT_SENSOR = "light"
# Engineering mode is diagnostic: it adds the per-gate energies and the light
# value, and it needs a config session that silences reporting while it runs.
# The key has no default on purpose: a config that declares the diagnostic
# entities without setting the key keeps the historical behaviour, while a
# config that sets it to false gets no diagnostic entities at all.
CONF_ENGINEERING_MODE = "engineering_mode"

# Gate Energy Sensors
CONF_GATE_MOVE_ENERGY = "gate_move_energy"
CONF_GATE_STILL_ENERGY = "gate_still_energy"

# Calibration parameters
CONF_RADAR_X = "radar_x"
CONF_RADAR_Y = "radar_y"
CONF_RADAR_Z = "radar_z"
CONF_YAW = "yaw"
CONF_PITCH = "pitch"
CONF_ROLL = "roll"
CONF_BOUNDARY_GATES_PRESENCE = "boundary_gates_presence"
CONF_DISTANCE_MIN = "distance_min"
CONF_DISTANCE_MAX = "distance_max"

# Spatial Projection Entities
CONF_ROOM_X = "room_x"
CONF_ROOM_Y = "room_y"
CONF_ROOM_Z = "room_z"
CONF_IN_BOUNDARY = "in_boundary"

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ld2412Component),
            # Calibration parameters
            cv.Optional(CONF_RADAR_X, default=0.0): cv.float_,
            cv.Optional(CONF_RADAR_Y, default=0.0): cv.float_,
            cv.Optional(CONF_RADAR_Z, default=240.0): cv.float_,
            cv.Optional(CONF_YAW, default=0.0): cv.float_range(min=-180.0, max=180.0),
            cv.Optional(CONF_PITCH, default=0.0): cv.float_range(min=-90.0, max=90.0),
            cv.Optional(CONF_ROLL, default=0.0): cv.float_range(min=-90.0, max=90.0),
            # 边界外的目标（隔墙鬼影）默认不计入 presence
            cv.Optional(CONF_BOUNDARY_GATES_PRESENCE, default=True): cv.boolean,
            cv.Optional(CONF_ENGINEERING_MODE): cv.boolean,
            cv.Optional(CONF_DISTANCE_MIN, default=0.0): cv.float_,
            cv.Optional(CONF_DISTANCE_MAX, default=0.0): cv.float_,
            
            # Entities
            cv.Optional(CONF_PRESENCE): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_PRESENCE,
            ),
            cv.Optional(CONF_AREA_1_OCCUPIED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
            ),
            cv.Optional(CONF_AREA_2_OCCUPIED): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
            ),
            cv.Optional(CONF_TARGET_STATE): sensor.sensor_schema(
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_MOVING_DISTANCE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_MOVING_ENERGY): sensor.sensor_schema(
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_STATIONARY_DISTANCE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_STATIONARY_ENERGY): sensor.sensor_schema(
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_DETECTION_DISTANCE): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=0,
            ),
            cv.Optional(CONF_LIGHT_SENSOR): sensor.sensor_schema(
                accuracy_decimals=0,
            ),
            
            # Spatial Projection Entities
            cv.Optional(CONF_ROOM_X): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=1,
            ),
            cv.Optional(CONF_ROOM_Y): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=1,
            ),
            cv.Optional(CONF_ROOM_Z): sensor.sensor_schema(
                unit_of_measurement=UNIT_CENTIMETER,
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=1,
            ),
            cv.Optional(CONF_IN_BOUNDARY): binary_sensor.binary_sensor_schema(),
        }
    )
    .extend(
        {
            cv.Optional(f"g{x}"): cv.Schema(
                {
                    cv.Optional(CONF_GATE_MOVE_ENERGY): sensor.sensor_schema(
                        accuracy_decimals=0,
                    ),
                    cv.Optional(CONF_GATE_STILL_ENERGY): sensor.sensor_schema(
                        accuracy_decimals=0,
                    ),
                }
            )
            for x in range(14)
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

async def to_code(config):
    # Header-only adapter. The sibling directory exists even when the
    # components filter does not copy mmwave_host.
    cg.add_cxx_build_flag("-I" + (Path(__file__).resolve().parents[1] / "mmwave_host").as_posix())
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    # The gate energies and the light value only exist in engineering mode, so a
    # config that declares them without setting the key keeps the historical
    # behaviour. A config that sets the key to false declares entities that
    # could never publish; they are dropped instead of left dead.
    diagnostics_declared = CONF_LIGHT_SENSOR in config or any(f"g{x}" in config for x in range(14))
    engineering_mode = config.get(CONF_ENGINEERING_MODE, False)
    if diagnostics_declared and not engineering_mode:
        if CONF_ENGINEERING_MODE in config:
            _LOGGER.warning(
                "ld2412: gate energies and the light sensor are declared while engineering_mode is false; "
                "they will not be created"
            )
        else:
            engineering_mode = True
            _LOGGER.warning(
                "ld2412: gate energies or the light sensor are declared, so engineering_mode was enabled; "
                "set engineering_mode: false and remove them to keep the module read-only"
            )

    # Calibration parameters
    cg.add(var.set_radar_x(config[CONF_RADAR_X]))
    cg.add(var.set_radar_y(config[CONF_RADAR_Y]))
    cg.add(var.set_radar_z(config[CONF_RADAR_Z]))
    cg.add(var.set_yaw(config[CONF_YAW]))
    cg.add(var.set_pitch(config[CONF_PITCH]))
    cg.add(var.set_roll(config[CONF_ROLL]))
    cg.add(var.set_boundary_gates_presence(config[CONF_BOUNDARY_GATES_PRESENCE]))
    cg.add(var.set_engineering_mode(engineering_mode))
    cg.add(var.set_distance_min(config[CONF_DISTANCE_MIN]))
    cg.add(var.set_distance_max(config[CONF_DISTANCE_MAX]))

    if CONF_PRESENCE in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_PRESENCE])
        cg.add(var.set_presence_sensor(sens))
    for index, key in enumerate((CONF_AREA_1_OCCUPIED, CONF_AREA_2_OCCUPIED)):
        if key in config:
            sens = await binary_sensor.new_binary_sensor(config[key])
            cg.add(var.set_area_occupied_sensor(index, sens))
    if CONF_TARGET_STATE in config:
        sens = await sensor.new_sensor(config[CONF_TARGET_STATE])
        cg.add(var.set_target_state_sensor(sens))
    if CONF_MOVING_DISTANCE in config:
        sens = await sensor.new_sensor(config[CONF_MOVING_DISTANCE])
        cg.add(var.set_moving_distance_sensor(sens))
    if CONF_MOVING_ENERGY in config:
        sens = await sensor.new_sensor(config[CONF_MOVING_ENERGY])
        cg.add(var.set_moving_energy_sensor(sens))
    if CONF_STATIONARY_DISTANCE in config:
        sens = await sensor.new_sensor(config[CONF_STATIONARY_DISTANCE])
        cg.add(var.set_stationary_distance_sensor(sens))
    if CONF_STATIONARY_ENERGY in config:
        sens = await sensor.new_sensor(config[CONF_STATIONARY_ENERGY])
        cg.add(var.set_stationary_energy_sensor(sens))
    if CONF_DETECTION_DISTANCE in config:
        sens = await sensor.new_sensor(config[CONF_DETECTION_DISTANCE])
        cg.add(var.set_detection_distance_sensor(sens))
    if CONF_LIGHT_SENSOR in config and engineering_mode:
        sens = await sensor.new_sensor(config[CONF_LIGHT_SENSOR])
        cg.add(var.set_light_sensor(sens))
        
    if CONF_ROOM_X in config:
        sens = await sensor.new_sensor(config[CONF_ROOM_X])
        cg.add(var.set_room_x_sensor(sens))
    if CONF_ROOM_Y in config:
        sens = await sensor.new_sensor(config[CONF_ROOM_Y])
        cg.add(var.set_room_y_sensor(sens))
    if CONF_ROOM_Z in config:
        sens = await sensor.new_sensor(config[CONF_ROOM_Z])
        cg.add(var.set_room_z_sensor(sens))
    if CONF_IN_BOUNDARY in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_IN_BOUNDARY])
        cg.add(var.set_in_boundary_sensor(sens))
        
    if engineering_mode:
        for x in range(14):
            if gate_conf := config.get(f"g{x}"):
                if move_config := gate_conf.get(CONF_GATE_MOVE_ENERGY):
                    sens = await sensor.new_sensor(move_config)
                    cg.add(var.set_gate_move_sensor(x, sens))
                if still_config := gate_conf.get(CONF_GATE_STILL_ENERGY):
                    sens = await sensor.new_sensor(still_config)
                    cg.add(var.set_gate_still_sensor(x, sens))
