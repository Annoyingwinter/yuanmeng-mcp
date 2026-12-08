"""Datasheet-verified hardware catalog loader and integrity verifier."""

from __future__ import annotations

import hashlib
import json
from importlib import resources
from importlib.resources.abc import Traversable
from typing import Any, Literal

from yuanmeng_mcp.kicad.footprint import parse_footprint
from yuanmeng_mcp.models.catalog import (
    ActuatorSpec,
    BatterySpec,
    ComponentSpec,
    FootprintGeometry,
    McuPinTable,
    SubcircuitBlockSpec,
)

CatalogCategory = Literal["template", "actuator", "battery", "component", "block"]

_DEFAULT_TEMPLATES: list[dict[str, Any]] = [
    {
        "id": "quadruped_8dof_pet",
        "name": "8-DOF Servo Quadruped Desktop Pet (v1)",
        "description": (
            "4-legged 8-DOF mammal-kinematics desktop pet driven by micro 9g-14g servos "
            "(SG90/MG90S/MG92B), ESP32-S3-WROOM-1-N16R8, PCA9685 split-rail driver, "
            "and 2S LiPo battery."
        ),
        "dof": 8,
        "legs": ["fl", "fr", "rl", "rr"],
        "joints_per_leg": 2,
        "joint_topology": "mammal_pitch_pitch_y",
        "coordinate_frame": "ROS_XYZ (+X forward, +Y left, +Z up)",
        "default_actuator_id": "mg90s",
        "supported_actuator_ids": ["sg90", "mg90s", "mg92b"],
        "default_battery_id": "lipo_2s_800mah_20c_xt30",
        "mcu_id": "esp32_s3_wroom_1_n16r8",
        "mandatory_blocks": [
            "power_input_2s_usb_iso",
            "buck_servo_dual_5v",
            "buck_logic_3v3",
            "mcu_esp32s3_wroom_core",
            "servo_pca9685_8ch_split",
        ],
        "planned_optional_blocks": [
            "camera_ov2640_fpc24",
            "audio_max98357a_i2s",
            "sensor_imu_i2c",
        ],
    }
]


def _read_json_resource(resource: Traversable) -> Any:
    return json.loads(resource.read_text(encoding="utf-8"))


def _resolve_pin_refs(
    comp: ComponentSpec, pin_token: str
) -> tuple[list[str], str | None]:
    """Resolve a pin token (by exact pin_num first, else unique pin_name)."""
    for pin in comp.pins:
        if pin.pin_num == pin_token:
            return [pin.pin_num], None
    matching = [pin.pin_num for pin in comp.pins if pin.pin_name == pin_token]
    if len(matching) == 1:
        return matching, None
    if len(matching) > 1:
        return [], (
            f"ambiguous pin name {pin_token!r} on {comp.id!r} "
            f"(matches pads {matching}; reference explicit pin_num instead)"
        )
    return [], f"unknown pin {pin_token!r} on {comp.id!r}"


class CatalogRepository:
    """In-memory repository of datasheet-verified actuators, batteries, components, MCU rules, and blocks."""

    def __init__(
        self,
        actuators: dict[str, ActuatorSpec],
        batteries: dict[str, BatterySpec],
        components: dict[str, ComponentSpec],
        blocks: dict[str, SubcircuitBlockSpec],
        mcu_pin_tables: dict[str, McuPinTable],
        templates: list[dict[str, Any]] | None = None,
    ) -> None:
        self._actuators = dict(actuators)
        self._batteries = dict(batteries)
        self._components = dict(components)
        self._blocks = dict(blocks)
        self._mcu_pin_tables = dict(mcu_pin_tables)
        self._templates = list(templates if templates is not None else _DEFAULT_TEMPLATES)
        self._footprint_cache: dict[str, FootprintGeometry] = {}
        self._manifest_cache: dict[str, Any] | None = None

    @classmethod
    def load_default(cls) -> CatalogRepository:
        """Load the bundled curated hardware catalog via ``importlib.resources`` (UTF-8)."""
        data_root = resources.files("yuanmeng_mcp.catalog").joinpath("data")

        actuators_raw = _read_json_resource(data_root.joinpath("actuators.json"))
        actuators = {
            spec.id: spec for spec in (ActuatorSpec.model_validate(item) for item in actuators_raw)
        }

        batteries_raw = _read_json_resource(data_root.joinpath("batteries.json"))
        batteries = {
            spec.id: spec for spec in (BatterySpec.model_validate(item) for item in batteries_raw)
        }

        components_raw = _read_json_resource(data_root.joinpath("components.json"))
        components = {
            spec.id: spec for spec in (ComponentSpec.model_validate(item) for item in components_raw)
        }

        mcu_raw = _read_json_resource(data_root.joinpath("mcu_esp32s3_pins.json"))
        mcu_table = McuPinTable.model_validate(mcu_raw)

        blocks_dir = data_root.joinpath("blocks")
        blocks: dict[str, SubcircuitBlockSpec] = {}
        for entry in sorted(blocks_dir.iterdir(), key=lambda p: p.name):
            if entry.name.endswith(".json"):
                blk = SubcircuitBlockSpec.model_validate(_read_json_resource(entry))
                blocks[blk.block_id] = blk

        return cls(
            actuators=actuators,
            batteries=batteries,
            components=components,
            blocks=blocks,
            mcu_pin_tables={mcu_table.mcu_id: mcu_table},
        )

    def with_overrides(
        self,
        *,
        actuators: dict[str, ActuatorSpec] | None = None,
        batteries: dict[str, BatterySpec] | None = None,
        components: dict[str, ComponentSpec] | None = None,
        blocks: dict[str, SubcircuitBlockSpec] | None = None,
        mcu_pin_tables: dict[str, McuPinTable] | None = None,
    ) -> CatalogRepository:
        """Return a new repository instance with selected entries replaced."""
        return CatalogRepository(
            actuators={**self._actuators, **(actuators or {})},
            batteries={**self._batteries, **(batteries or {})},
            components={**self._components, **(components or {})},
            blocks={**self._blocks, **(blocks or {})},
            mcu_pin_tables={**self._mcu_pin_tables, **(mcu_pin_tables or {})},
            templates=self._templates,
        )

    def query(
        self,
        category: CatalogCategory,
        keyword: str | None = None,
    ) -> list[dict[str, Any]]:
        """Query catalog entries in ``category``, optionally filtered by case-insensitive substring."""
        if category == "template":
            items = [dict(item) for item in self._templates]
        elif category == "actuator":
            items = [item.model_dump(mode="json") for item in self._actuators.values()]
        elif category == "battery":
            items = [item.model_dump(mode="json") for item in self._batteries.values()]
        elif category == "component":
            items = [item.model_dump(mode="json") for item in self._components.values()]
        elif category == "block":
            items = [item.model_dump(mode="json") for item in self._blocks.values()]
        else:
            raise ValueError(f"Unsupported catalog category: {category!r}")

        if keyword is None or not keyword.strip():
            return items

        needle = keyword.strip().lower()
        return [
            item
            for item in items
            if needle in json.dumps(item, ensure_ascii=False).lower()
        ]

    def list_components(self) -> list[ComponentSpec]:
        """Return all catalog components in definition order."""
        return list(self._components.values())

    def _footprint_root(self) -> Traversable:
        return resources.files("yuanmeng_mcp.catalog").joinpath("data", "kicad_footprints")

    def _manifest(self) -> dict[str, Any]:
        if self._manifest_cache is None:
            self._manifest_cache = _read_json_resource(
                self._footprint_root().joinpath("MANIFEST.json")
            )
        return self._manifest_cache

    def get_footprint(self, ref: str) -> FootprintGeometry:
        """Return parsed vendored KiCad footprint geometry for ``Lib:Name`` or raise ``KeyError``."""
        cached = self._footprint_cache.get(ref)
        if cached is not None:
            return cached
        entry = self._manifest()["footprints"].get(ref)
        if entry is None:
            raise KeyError(f"Unknown footprint ref: {ref!r}")
        raw = self._footprint_root().joinpath(entry["path"]).read_bytes()
        geometry = parse_footprint(ref, raw.decode("utf-8"))
        geometry = geometry.model_copy(update={"sha256": hashlib.sha256(raw).hexdigest()})
        self._footprint_cache[ref] = geometry
        return geometry

    def get_actuator(self, actuator_id: str) -> ActuatorSpec:
        """Return an ``ActuatorSpec`` by ID or raise ``KeyError``."""
        try:
            return self._actuators[actuator_id]
        except KeyError as exc:
            raise KeyError(f"Unknown actuator_id: {actuator_id!r}") from exc

    def get_battery(self, battery_id: str) -> BatterySpec:
        """Return a ``BatterySpec`` by ID or raise ``KeyError``."""
        try:
            return self._batteries[battery_id]
        except KeyError as exc:
            raise KeyError(f"Unknown battery_id: {battery_id!r}") from exc

    def get_component(self, component_id: str) -> ComponentSpec:
        """Return a ``ComponentSpec`` by ID or raise ``KeyError``."""
        try:
            return self._components[component_id]
        except KeyError as exc:
            raise KeyError(f"Unknown component_id: {component_id!r}") from exc

    def get_block(self, block_id: str) -> SubcircuitBlockSpec:
        """Return a ``SubcircuitBlockSpec`` by ID or raise ``KeyError``."""
        try:
            return self._blocks[block_id]
        except KeyError as exc:
            raise KeyError(f"Unknown block_id: {block_id!r}") from exc

    def get_mcu_pin_table(
        self, mcu_id: str = "esp32_s3_wroom_1_n16r8"
    ) -> McuPinTable:
        """Return an ``McuPinTable`` by MCU ID or raise ``KeyError``."""
        try:
            return self._mcu_pin_tables[mcu_id]
        except KeyError as exc:
            raise KeyError(f"Unknown mcu_id: {mcu_id!r}") from exc

    def validate_integrity(self) -> list[str]:
        """Run deterministic pin/pad, datasheet provenance, block connectivity, and MCU golden-pin checks."""
        issues: list[str] = []

        issues.extend(self._validate_provenance_records())
        issues.extend(self._validate_components())
        issues.extend(self._validate_blocks())
        issues.extend(self._validate_mcu_tables())
        return issues

    def _validate_provenance_records(self) -> list[str]:
        issues: list[str] = []
        for kind, mapping in (
            ("actuator", self._actuators),
            ("battery", self._batteries),
            ("component", self._components),
            ("block", self._blocks),
            ("mcu", self._mcu_pin_tables),
        ):
            for entry_id, item in mapping.items():
                if not item.datasheet_url.strip():
                    issues.append(f"{kind} {entry_id!r} missing datasheet_url")
                if not item.datasheet_page.strip():
                    issues.append(f"{kind} {entry_id!r} missing datasheet_page")
        return issues

    def _validate_components(self) -> list[str]:
        issues: list[str] = []
        for comp in self._components.values():
            if len(comp.pins) != comp.footprint_pad_count:
                issues.append(
                    f"Component {comp.id!r} pin count ({len(comp.pins)}) != "
                    f"footprint_pad_count ({comp.footprint_pad_count})"
                )
            issues.extend(self._validate_component_footprint(comp))
            seen_nums: set[str] = set()
            for pin in comp.pins:
                if not pin.pin_num.strip():
                    issues.append(f"Component {comp.id!r} contains empty pin_num")
                elif pin.pin_num in seen_nums:
                    issues.append(
                        f"Component {comp.id!r} has duplicate pin_num {pin.pin_num!r}"
                    )
                seen_nums.add(pin.pin_num)
                if not pin.pin_name.strip():
                    issues.append(
                        f"Component {comp.id!r} pad {pin.pin_num!r} missing pin_name"
                    )
        return issues

    def _validate_component_footprint(self, comp: ComponentSpec) -> list[str]:
        issues: list[str] = []
        entry = self._manifest()["footprints"].get(comp.kicad_footprint_ref)
        if entry is None:
            return [
                f"Component {comp.id!r} footprint {comp.kicad_footprint_ref!r} "
                "is not listed in the vendored footprint manifest"
            ]
        try:
            fp = self.get_footprint(comp.kicad_footprint_ref)
        except (OSError, ValueError) as exc:
            return [f"Component {comp.id!r} footprint {comp.kicad_footprint_ref!r} unreadable: {exc}"]
        if fp.sha256 != entry["sha256"]:
            issues.append(
                f"Component {comp.id!r} footprint {comp.kicad_footprint_ref!r} "
                "file hash does not match manifest"
            )
        pin_nums = {p.pin_num for p in comp.pins}
        if fp.named_pad_numbers != pin_nums:
            issues.append(
                f"Component {comp.id!r} pin numbers differ from footprint pads: "
                f"missing in catalog {sorted(fp.named_pad_numbers - pin_nums)}, "
                f"extra in catalog {sorted(pin_nums - fp.named_pad_numbers)}"
            )
        if len(fp.named_pad_numbers) != comp.footprint_pad_count:
            issues.append(
                f"Component {comp.id!r} footprint_pad_count ({comp.footprint_pad_count}) != "
                f"footprint named pads ({len(fp.named_pad_numbers)})"
            )
        xmin, ymin, xmax, ymax = fp.courtyard_bbox_mm
        w, h = xmax - xmin, ymax - ymin
        if abs(comp.courtyard_mm[0] - w) > 0.05 or abs(comp.courtyard_mm[1] - h) > 0.05:
            issues.append(
                f"Component {comp.id!r} courtyard_mm ({comp.courtyard_mm[0]}, {comp.courtyard_mm[1]}) "
                f"differs from footprint F.CrtYd size ({w:.2f}, {h:.2f})"
            )
        return issues

    def _validate_blocks(self) -> list[str]:
        issues: list[str] = []
        for blk in self._blocks.values():
            if not blk.source_reference.strip():
                issues.append(f"Block {blk.block_id!r} missing source_reference")

            comp_by_ref: dict[str, ComponentSpec] = {}
            for inst in blk.internal_components:
                if not inst.local_ref.strip():
                    issues.append(f"Block {blk.block_id!r} has empty local_ref")
                    continue
                if inst.local_ref in comp_by_ref:
                    issues.append(
                        f"Block {blk.block_id!r} has duplicate local_ref {inst.local_ref!r}"
                    )
                    continue
                comp = self._components.get(inst.component_id)
                if comp is None:
                    issues.append(
                        f"Block {blk.block_id!r} instance {inst.local_ref!r} references "
                        f"unknown component_id {inst.component_id!r}"
                    )
                    continue
                comp_by_ref[inst.local_ref] = comp

            connected: set[tuple[str, str]] = set()
            for net in blk.internal_nets:
                for endpoint in net.pins:
                    issues.extend(
                        self._record_endpoint(
                            blk.block_id, f"internal net {net.name!r}", endpoint, comp_by_ref, connected
                        )
                    )
            for port in blk.external_ports:
                issues.extend(
                    self._record_endpoint(
                        blk.block_id,
                        f"external port {port.port_name!r}",
                        port.pin_ref,
                        comp_by_ref,
                        connected,
                    )
                )

            for local_ref, comp in comp_by_ref.items():
                for pin in comp.pins:
                    if not pin.mandatory or pin.electrical_type == "no_connect":
                        continue
                    if (local_ref, pin.pin_num) not in connected:
                        issues.append(
                            f"Block {blk.block_id!r} has dangling mandatory pin "
                            f"{local_ref}.{pin.pin_name} (pad {pin.pin_num}) on {comp.id!r}"
                        )
        return issues

    def _record_endpoint(
        self,
        block_id: str,
        context: str,
        endpoint: str,
        comp_by_ref: dict[str, ComponentSpec],
        connected: set[tuple[str, str]],
    ) -> list[str]:
        if "." not in endpoint:
            return [f"Block {block_id!r} {context} invalid endpoint {endpoint!r} (expected ref.pin)"]
        local_ref, pin_token = endpoint.split(".", 1)
        comp = comp_by_ref.get(local_ref)
        if comp is None:
            return [
                f"Block {block_id!r} {context} references unknown local_ref {local_ref!r} in {endpoint!r}"
            ]
        pin_nums, err = _resolve_pin_refs(comp, pin_token)
        if err is not None:
            return [f"Block {block_id!r} {context} endpoint {endpoint!r}: {err}"]
        for pnum in pin_nums:
            connected.add((local_ref, pnum))
        return []

    def _validate_mcu_tables(self) -> list[str]:
        issues: list[str] = []
        for mcu in self._mcu_pin_tables.values():
            by_gpio = {}
            seen_nums: set[str] = set()
            for rule in mcu.pins:
                if rule.gpio in by_gpio:
                    issues.append(f"MCU {mcu.mcu_id!r} duplicate gpio rule {rule.gpio!r}")
                by_gpio[rule.gpio] = rule
                if rule.pin_num in seen_nums:
                    issues.append(f"MCU {mcu.mcu_id!r} duplicate pin_num {rule.pin_num!r}")
                seen_nums.add(rule.pin_num)

            for signal_key, gpio_name in mcu.golden_defaults.items():
                rule = by_gpio.get(gpio_name)
                if rule is None:
                    issues.append(
                        f"MCU {mcu.mcu_id!r} golden_defaults[{signal_key!r}] references unknown GPIO {gpio_name!r}"
                    )
                    continue
                if rule.restriction != "none":
                    issues.append(
                        f"MCU {mcu.mcu_id!r} golden_defaults[{signal_key!r}] uses restricted GPIO "
                        f"{gpio_name!r} ({rule.restriction})"
                    )
                if "." in signal_key:
                    blk_id, port_name = signal_key.split(".", 1)
                    blk = self._blocks.get(blk_id)
                    if blk is not None:
                        port = next((p for p in blk.external_ports if p.port_name == port_name), None)
                        if port is None:
                            issues.append(
                                f"MCU {mcu.mcu_id!r} golden_defaults[{signal_key!r}] references missing port on {blk_id!r}"
                            )
                        elif port.required_capability == "ADC1" and rule.adc_unit != "ADC1":
                            issues.append(
                                f"MCU {mcu.mcu_id!r} golden_defaults[{signal_key!r}] requires ADC1 but "
                                f"{gpio_name!r} has adc_unit={rule.adc_unit!r}"
                            )
        return issues
