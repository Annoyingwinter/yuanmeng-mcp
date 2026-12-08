"""Hardware component, actuator, battery, MCU, and subcircuit catalog schemas."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field

SymbolKind = Literal[
    "ic_box",
    "resistor",
    "capacitor",
    "inductor",
    "diode",
    "led",
    "power",
    "gnd",
]

VerificationStatus = Literal["vendor_ref_pending_ee_review", "ee_verified"]


class ActuatorSpec(BaseModel):
    """Specification for a rotary servo actuator."""

    id: str
    model_name: str
    voltage_range_v: tuple[float, float]
    torque_kg_cm_by_v: dict[str, float]
    idle_ma: float
    run_ma: float
    stall_ma_by_v: dict[str, float]
    mass_g: float
    body_dims_mm: tuple[float, float, float]
    mounting_ear_spec: dict[str, Any]
    horn_axis_offset_mm: float
    connector_type: str
    cable_length_mm: float
    procurement_ref: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool


class BatterySpec(BaseModel):
    """Specification for a battery pack."""

    id: str
    model_name: str
    cells_s: int
    capacity_ah: float = Field(gt=0, allow_inf_nan=False)
    c_rate: float = Field(gt=0, allow_inf_nan=False)
    v_min: float = Field(gt=0, allow_inf_nan=False)
    v_nom: float = Field(gt=0, allow_inf_nan=False)
    v_max: float = Field(gt=0, allow_inf_nan=False)
    dims_mm: tuple[float, float, float]
    connector: Literal["XT30", "PH2.0"]
    mass_g: float
    procurement_ref: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool


class PinSpec(BaseModel):
    """Pin-level definition for an electronic component."""

    pin_num: str
    pin_name: str
    electrical_type: Literal[
        "power_in",
        "power_out",
        "gnd",
        "input",
        "output",
        "bidirectional",
        "passive",
        "no_connect",
    ]
    power_domain: str | None = None
    mandatory: bool = True


class ComponentSpec(BaseModel):
    """Electronic component catalog entry with footprint and pin metadata."""

    id: str
    category: str
    symbol_kind: SymbolKind
    value: str
    package: str
    kicad_footprint_ref: str
    footprint_pad_count: int
    courtyard_mm: tuple[float, float, float]
    model_3d_source: str
    mating_keepout_mm: dict[str, Any] | None = None
    pins: list[PinSpec]
    procurement_ref: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool


class PadGeometry(BaseModel):
    """One pad of a vendored KiCad footprint (local y-down coordinates, millimetres)."""

    number: str
    pad_type: Literal["smd", "thru_hole", "np_thru_hole", "connect"]
    shape: str
    at_mm: tuple[float, float]
    angle_deg: float = 0.0
    size_mm: tuple[float, float]
    drill_mm: float | None = None
    layers: list[str] = Field(default_factory=list)


class FootprintGeometry(BaseModel):
    """Parsed geometry of a vendored KiCad footprint."""

    ref: str
    courtyard_bbox_mm: tuple[float, float, float, float]
    pads: list[PadGeometry]
    named_pad_numbers: frozenset[str]
    sha256: str
    source_text: str
    keepout_zones_mm: list[tuple[float, float, float, float]] = Field(default_factory=list)
    """Local bbox of each footprint keepout zone polygon (e.g. the ESP32 antenna clearance)."""
    occupancy_bbox_mm: tuple[float, float, float, float] | None = None
    """Local bbox of the physical body (courtyard minus keepout regions); ``None`` = courtyard bbox."""


class McuPinRule(BaseModel):
    """GPIO capability and reservation rule for an MCU pin."""

    gpio: str
    pin_num: str
    capabilities: list[str]
    restriction: Literal[
        "none",
        "forbidden_flash_psram",
        "strapping_forbidden",
        "usb_native_reserved",
        "uart0_debug_reserved",
    ] = "none"
    adc_unit: Literal["ADC1", "ADC2", "none"] = "none"
    note: str = ""


class McuPinTable(BaseModel):
    """Pin mux table and verified default pin assignments for an MCU."""

    mcu_id: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool
    pins: list[McuPinRule]
    golden_defaults: dict[str, str]


class BlockComponentInstance(BaseModel):
    """Component instance inside a reusable subcircuit block."""

    local_ref: str
    component_id: str
    role: str
    value_override: str | None = None
    datasheet_page: str = ""


class BlockInternalNet(BaseModel):
    """Internal net connectivity within a subcircuit block."""

    name: str
    pins: list[str]
    power_domain: str | None = None


class BlockExternalPort(BaseModel):
    """External connection port exposed by a subcircuit block."""

    port_name: str
    pin_ref: str
    port_kind: Literal["power", "gnd", "signal"]
    required_capability: str | None = None
    power_domain: str | None = None
    i2c_address_7bit: str | None = None


class SubcircuitBlockSpec(BaseModel):
    """Reusable schematic subcircuit block with verification provenance."""

    block_id: str
    name: str
    mandatory: bool
    source_reference: str
    datasheet_url: str
    datasheet_page: str
    datasheet_verified: bool
    verification_status: VerificationStatus = "vendor_ref_pending_ee_review"
    electrical_ratings: dict[str, float] = Field(default_factory=dict)
    internal_components: list[BlockComponentInstance]
    internal_nets: list[BlockInternalNet]
    external_ports: list[BlockExternalPort]
    parameters: dict[str, Any] = Field(default_factory=dict)
