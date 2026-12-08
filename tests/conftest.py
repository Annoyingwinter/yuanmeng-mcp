"""Shared session fixtures for the yuanmeng_mcp test suite."""

from __future__ import annotations

from pathlib import Path

import pytest

from yuanmeng_mcp.catalog.loader import CatalogRepository
from yuanmeng_mcp.models.project import RobotSpecInput
from yuanmeng_mcp.solvers.circuit import CircuitComposeInput, compose_circuit
from yuanmeng_mcp.solvers.kinematics import KinematicsInput, solve_kinematics_and_power

MANDATORY_BLOCKS = [
    "power_input_2s_usb_iso",
    "buck_servo_dual_5v",
    "buck_logic_3v3",
    "mcu_esp32s3_wroom_core",
    "servo_pca9685_8ch_split",
]


@pytest.fixture(scope="session")
def catalog() -> CatalogRepository:
    return CatalogRepository.load_default()


@pytest.fixture(scope="session")
def kin(catalog: CatalogRepository):
    return solve_kinematics_and_power(
        KinematicsInput(
            spec=RobotSpecInput(name="pet", target_length_mm=120.0, target_width_mm=80.0),
            actuator_id="mg90s",
            battery_id="lipo_2s_800mah_20c_xt30",
            hip_spacing_x_mm=84.0,
            hip_spacing_y_mm=64.0,
            thigh_length_mm=45.0,
            shin_length_mm=48.0,
        ),
        catalog,
    )


def _compose(kin, catalog: CatalogRepository, out_dir: Path, header_orientation: str):
    res = compose_circuit(
        CircuitComposeInput(
            block_ids=MANDATORY_BLOCKS,
            block_params={"servo_pca9685_8ch_split": {"header_orientation": header_orientation}},
        ),
        kin,
        catalog,
        out_dir,
    )
    assert not [e for e in res.errors if e.severity == "error"], res.errors
    assert res.circuit is not None
    return res.circuit


@pytest.fixture(scope="session")
def circ_vert(kin, catalog: CatalogRepository, tmp_path_factory: pytest.TempPathFactory):
    return _compose(kin, catalog, tmp_path_factory.mktemp("circ_vert"), "vertical")


@pytest.fixture(scope="session")
def circ_ra(kin, catalog: CatalogRepository, tmp_path_factory: pytest.TempPathFactory):
    return _compose(kin, catalog, tmp_path_factory.mktemp("circ_ra"), "right_angle")


def _solve_pcb(kin, circuit, catalog: CatalogRepository):
    from yuanmeng_mcp.solvers.pcb_form import PcbFormInput, solve_pcb_form

    res = solve_pcb_form(PcbFormInput(), kin, circuit, catalog)
    assert not [e for e in res.errors if e.severity == "error"], res.errors
    return res


@pytest.fixture(scope="session")
def pcb_vert(kin, circ_vert, catalog: CatalogRepository):
    return _solve_pcb(kin, circ_vert, catalog)


@pytest.fixture(scope="session")
def pcb_ra(kin, circ_ra, catalog: CatalogRepository):
    return _solve_pcb(kin, circ_ra, catalog)
