"""End-to-end and live stdio subprocess tests for the M1 MCP server."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest

from yuanmeng_mcp.server import YuanmengService
from yuanmeng_mcp.workflow import load_workflow_guide

MANDATORY_BLOCKS = [
    "power_input_2s_usb_iso",
    "buck_servo_dual_5v",
    "buck_logic_3v3",
    "mcu_esp32s3_wroom_core",
    "servo_pca9685_8ch_split",
]


def test_m1_end_to_end_loop_and_mg92b_upgrade_keeps_power_block_valid(
    tmp_path: Path,
) -> None:
    """Walk the full M1 loop and verify MG90S->MG92B + +15mm leg upgrade keeps buck_servo_dual_5v valid."""
    svc = YuanmengService(tmp_path)
    tool_calls = 0

    # 1. Catalog query
    actuators_res = svc.catalog_query(category="actuator")
    tool_calls += 1
    assert actuators_res["category"] == "actuator"
    assert actuators_res["count"] >= 3
    actuator_ids = {item["id"] for item in actuators_res["items"]}
    assert {"sg90", "mg90s", "mg92b"}.issubset(actuator_ids)

    bad_cat = svc.catalog_query(category="nonexistent")
    assert bad_cat["count"] == 0
    assert bad_cat["items"] == []
    assert any(err["code"] == "INVALID_CATALOG_CATEGORY" for err in bad_cat["errors"])

    # 2. Initial kinematics + power solve with MG90S
    kin1 = svc.kinematics_and_power_solve(
        project_id="pet_m1_e2e",
        name="yuanmeng_pet",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    tool_calls += 1
    assert kin1["project_id"] == "pet_m1_e2e"
    assert kin1["status"] == "valid"
    assert kin1["revision"] == 1
    assert kin1["errors"] == []
    assert kin1["actuator_torque_kg_cm"] == pytest.approx(2.0)

    # 3. Compose circuit with the 5 mandatory blocks
    circ1 = svc.circuit_compose(
        project_id="pet_m1_e2e",
        block_ids=MANDATORY_BLOCKS,
    )
    tool_calls += 1
    assert circ1["project_id"] == "pet_m1_e2e"
    assert circ1["status"] == "valid"
    assert circ1["revision"] == 1
    assert circ1["errors"] == []
    assert circ1["bom_count"] > 0
    assert circ1["passive_count"] > 0
    assert circ1["net_count"] > 0
    assert "vendor_ref_pending_ee_review" in circ1["verification_banner"]
    for artifact_name in ("bom.csv", "netlist.json", "pinmap.md", "schematic_graph.json"):
        path = Path(circ1["artifact_paths"][artifact_name])
        assert path.exists(), f"Missing exported artifact: {artifact_name}"
        assert path.read_text(encoding="utf-8").strip() != ""

    # 4. Upgrade legs +15mm and servo mg90s -> mg92b -> circuit becomes stale
    kin2 = svc.kinematics_and_power_solve(
        project_id="pet_m1_e2e",
        name="yuanmeng_pet",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg92b",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=60.0,
        shin_length_mm=63.0,
    )
    tool_calls += 1
    assert kin2["status"] == "valid"
    assert kin2["revision"] == 2
    assert kin2["errors"] == []
    assert "circuit" in kin2["staled_downstream"]
    assert kin2["actuator_torque_kg_cm"] == pytest.approx(3.1)

    status_mid = svc.project_status(project_id="pet_m1_e2e")
    tool_calls += 1
    assert status_mid["stages"]["kinematics_power"]["status"] == "valid"
    assert status_mid["stages"]["circuit"]["status"] == "stale"
    assert "circuit" in status_mid["stale_stages"]

    # 5. Re-run circuit_compose with the same buck_servo_dual_5v -> valid!
    circ2 = svc.circuit_compose(
        project_id="pet_m1_e2e",
        block_ids=MANDATORY_BLOCKS,
    )
    tool_calls += 1
    assert circ2["status"] == "valid"
    assert circ2["revision"] == 2
    assert circ2["errors"] == []
    assert tool_calls <= 6

    status_end = svc.project_status(project_id="pet_m1_e2e")
    assert status_end["stages"]["circuit"]["status"] == "valid"
    assert status_end["stale_stages"] == []
    assert status_end["open_errors"] == []


def test_circuit_compose_before_kinematics_returns_upstream_error(
    tmp_path: Path,
) -> None:
    """Calling circuit_compose before kinematics_and_power_solve must fail with UPSTREAM_STAGE_INVALID."""
    svc = YuanmengService(tmp_path)

    res = svc.circuit_compose(
        project_id="no_kinematics_yet",
        block_ids=MANDATORY_BLOCKS,
    )
    assert res["project_id"] == "no_kinematics_yet"
    assert res["status"] == "failed"
    assert res["bom_count"] == 0
    assert res["passive_count"] == 0
    assert res["net_count"] == 0
    assert res["artifact_paths"] == {}
    assert any(
        err["code"] == "UPSTREAM_STAGE_INVALID" and err["severity"] == "error"
        for err in res["errors"]
    )

    status = svc.project_status(project_id="no_kinematics_yet")
    assert status["stages"]["kinematics_power"]["status"] == "empty"
    assert status["stages"]["circuit"]["status"] == "failed"
    assert status["stages"]["circuit"]["error_count"] >= 1
    assert any(err["code"] == "UPSTREAM_STAGE_INVALID" for err in status["open_errors"])

    # Invalid project_id must return structured error cleanly rather than crashing
    bad_pid = svc.project_status(project_id="../escape")
    assert any(err["code"] == "INVALID_PROJECT_ID" for err in bad_pid["open_errors"])

    # Failed upstream kinematics must also block circuit_compose with UPSTREAM_STAGE_INVALID
    failed_kin = svc.kinematics_and_power_solve(
        project_id="failed_kin_proj",
        name="bad_torque",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="sg90",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=75.0,
        shin_length_mm=75.0,
    )
    assert failed_kin["status"] == "failed"
    assert any(err["code"] == "TORQUE_INSUFFICIENT" for err in failed_kin["errors"])
    blocked_circ = svc.circuit_compose(
        project_id="failed_kin_proj",
        block_ids=MANDATORY_BLOCKS,
    )
    assert blocked_circ["status"] == "failed"
    assert any(err["code"] == "UPSTREAM_STAGE_INVALID" for err in blocked_circ["errors"])


def _read_jsonrpc_response(
    stdout_stream: Any,
    expected_id: int,
    collected_lines: list[str],
) -> dict[str, Any]:
    while True:
        raw_line = stdout_stream.readline()
        if raw_line == "":
            raise AssertionError(
                f"EOF on MCP stdout before receiving JSON-RPC response id={expected_id}; "
                f"collected={collected_lines!r}"
            )
        stripped = raw_line.strip()
        if not stripped:
            continue
        collected_lines.append(stripped)
        msg = json.loads(stripped)
        assert isinstance(msg, dict)
        assert msg.get("jsonrpc") == "2.0"
        if msg.get("id") == expected_id:
            return msg


def test_mcp_stdio_subprocess_emits_only_valid_jsonrpc_on_stdout(
    tmp_path: Path,
) -> None:
    """Launch python -m yuanmeng_mcp.server over stdio and verify JSON-RPC cleanliness, instructions, and prompt."""
    short_instructions, full_prompt = load_workflow_guide()
    assert short_instructions.strip()
    assert "catalog_query" in short_instructions
    assert "vendor_ref_pending_ee_review" in full_prompt

    env = dict(os.environ)
    env.pop("PYTHONUTF8", None)
    proc = subprocess.Popen(
        [sys.executable, "-m", "yuanmeng_mcp.server", "--workspace", str(tmp_path)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        env=env,
    )
    assert proc.stdin is not None
    assert proc.stdout is not None
    assert proc.stderr is not None

    collected_lines: list[str] = []
    try:
        # 1. initialize
        init_req = {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "pytest-e2e", "version": "0.1.0"},
            },
        }
        proc.stdin.write(json.dumps(init_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        init_resp = _read_jsonrpc_response(proc.stdout, 1, collected_lines)
        assert "result" in init_resp
        result = init_resp["result"]
        assert result.get("instructions") == short_instructions
        assert "catalog_query" in result["instructions"]

        # 2. notifications/initialized
        notif = {
            "jsonrpc": "2.0",
            "method": "notifications/initialized",
        }
        proc.stdin.write(json.dumps(notif, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        # 3. prompts/list
        prompts_req = {
            "jsonrpc": "2.0",
            "id": 2,
            "method": "prompts/list",
            "params": {},
        }
        proc.stdin.write(json.dumps(prompts_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        prompts_resp = _read_jsonrpc_response(proc.stdout, 2, collected_lines)
        prompt_names = {p["name"] for p in prompts_resp["result"]["prompts"]}
        assert "design_robot" in prompt_names

        # 3b. prompts/get for design_robot verifies single-source workflow guide
        prompt_get_req = {
            "jsonrpc": "2.0",
            "id": 4,
            "method": "prompts/get",
            "params": {
                "name": "design_robot",
                "arguments": {"user_idea": "想要一只 120mm 桌上机器狗"},
            },
        }
        proc.stdin.write(json.dumps(prompt_get_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        prompt_get_resp = _read_jsonrpc_response(proc.stdout, 4, collected_lines)
        messages = prompt_get_resp["result"]["messages"]
        assert len(messages) >= 1
        prompt_text = messages[0]["content"]["text"]
        assert "vendor_ref_pending_ee_review" in prompt_text
        assert "想要一只 120mm 桌上机器狗" in prompt_text

        # 4. tools/list
        tools_req = {
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/list",
            "params": {},
        }
        proc.stdin.write(json.dumps(tools_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        tools_resp = _read_jsonrpc_response(proc.stdout, 3, collected_lines)
        tool_names = {t["name"] for t in tools_resp["result"]["tools"]}
        assert {
            "catalog_query",
            "kinematics_and_power_solve",
            "circuit_compose",
            "project_status",
        }.issubset(tool_names)

        # 5. tools/call -> kinematics_and_power_solve with Chinese name on native Windows locale
        kin_call_req = {
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": {
                "name": "kinematics_and_power_solve",
                "arguments": {
                    "project_id": "stdio_live_pet",
                    "name": "四足桌宠实时测试",
                    "target_length_mm": 120.0,
                    "target_width_mm": 70.0,
                    "actuator_id": "mg90s",
                    "battery_id": "lipo_2s_800mah_20c_xt30",
                    "hip_spacing_x_mm": 100.0,
                    "hip_spacing_y_mm": 60.0,
                    "thigh_length_mm": 45.0,
                    "shin_length_mm": 48.0,
                },
            },
        }
        proc.stdin.write(json.dumps(kin_call_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        kin_call_resp = _read_jsonrpc_response(proc.stdout, 5, collected_lines)
        kin_result = kin_call_resp["result"]
        assert kin_result.get("isError") is not True
        kin_payload = kin_result.get("structuredContent") or json.loads(
            kin_result["content"][0]["text"]
        )
        assert kin_payload["project_id"] == "stdio_live_pet"
        assert kin_payload["status"] == "valid"
        assert kin_payload["errors"] == []

        # 6. tools/call -> circuit_compose
        circ_call_req = {
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": {
                "name": "circuit_compose",
                "arguments": {
                    "project_id": "stdio_live_pet",
                    "block_ids": MANDATORY_BLOCKS,
                },
            },
        }
        proc.stdin.write(json.dumps(circ_call_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        circ_call_resp = _read_jsonrpc_response(proc.stdout, 6, collected_lines)
        circ_result = circ_call_resp["result"]
        assert circ_result.get("isError") is not True
        circ_payload = circ_result.get("structuredContent") or json.loads(
            circ_result["content"][0]["text"]
        )
        assert circ_payload["project_id"] == "stdio_live_pet"
        assert circ_payload["status"] == "valid"
        assert circ_payload["errors"] == []
        assert circ_payload["bom_count"] > 0
        assert "待电子工程师复核" in circ_payload["verification_banner"]

        proc.stdin.close()
        remaining_stdout = proc.stdout.read()
        stderr_output = proc.stderr.read()
        returncode = proc.wait(timeout=10)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)

    assert returncode == 0, f"Server exited with {returncode}; stderr={stderr_output!r}"
    for extra_line in remaining_stdout.splitlines():
        stripped = extra_line.strip()
        if not stripped:
            continue
        collected_lines.append(stripped)
        msg = json.loads(stripped)
        assert isinstance(msg, dict)
        assert msg.get("jsonrpc") == "2.0"

    assert len(collected_lines) >= 6

    project_json = json.loads(
        (tmp_path / "projects" / "stdio_live_pet" / "project.json").read_text(encoding="utf-8")
    )
    assert project_json["stages"]["spec"]["data"]["name"] == "四足桌宠实时测试"
    assert "待电子工程师复核" in (
        tmp_path / "projects" / "stdio_live_pet" / "artifacts" / "circuit" / "bom.csv"
    ).read_text(encoding="utf-8")


def test_malformed_inputs_return_invalid_input_without_mutating_valid_state(
    tmp_path: Path,
) -> None:
    """Pydantic ValidationError in kinematics/circuit must return INVALID_INPUT without mutating or staling valid stages."""
    svc = YuanmengService(tmp_path)
    project_id = "valid_state_guard"

    kin_ok = svc.kinematics_and_power_solve(
        project_id=project_id,
        name="yuanmeng_pet",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    assert kin_ok["status"] == "valid"

    circ_ok = svc.circuit_compose(
        project_id=project_id,
        block_ids=MANDATORY_BLOCKS,
    )
    assert circ_ok["status"] == "valid"

    baseline_status = svc.project_status(project_id=project_id)

    # 1. Malformed nested KinematicsInput field (joint_limits_deg wrong tuple arity / type)
    bad_kin = svc.kinematics_and_power_solve(
        project_id=project_id,
        name="yuanmeng_pet",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
        joint_limits_deg={"fl_hip_joint": ("not_a_float", 45.0)},  # type: ignore[dict-item]
    )
    assert bad_kin["status"] == "failed"
    assert bad_kin["revision"] == 0
    assert bad_kin["staled_downstream"] == []
    assert any(err["code"] == "INVALID_INPUT" for err in bad_kin["errors"])

    # 2. Malformed RobotSpecInput field (optional_features non-list)
    bad_spec = svc.kinematics_and_power_solve(
        project_id=project_id,
        name="yuanmeng_pet",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg90s",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
        optional_features=123,  # type: ignore[arg-type]
    )
    assert bad_spec["status"] == "failed"
    assert any(err["code"] == "INVALID_INPUT" for err in bad_spec["errors"])

    # 3. Malformed CircuitComposeInput field (signal_overrides non-dict)
    bad_circ = svc.circuit_compose(
        project_id=project_id,
        block_ids=MANDATORY_BLOCKS,
        signal_overrides=["not", "a", "dict"],  # type: ignore[arg-type]
    )
    assert bad_circ["status"] == "failed"
    assert bad_circ["revision"] == 0
    assert any(err["code"] == "INVALID_INPUT" for err in bad_circ["errors"])

    # Verify previously valid stages and revisions were neither mutated nor staled
    after_status = svc.project_status(project_id=project_id)
    assert after_status == baseline_status


def test_unknown_catalog_ids_return_unknown_catalog_item(
    tmp_path: Path,
) -> None:
    """Unknown actuator_id or battery_id returns UNKNOWN_CATALOG_ITEM with matching field."""
    svc = YuanmengService(tmp_path)

    bad_act = svc.kinematics_and_power_solve(
        project_id="unknown_act_proj",
        name="unknown_act",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="nonexistent_servo",
        battery_id="lipo_2s_800mah_20c_xt30",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    assert bad_act["status"] == "failed"
    assert any(
        err["code"] == "UNKNOWN_CATALOG_ITEM"
        and err["severity"] == "error"
        and err["field"] == "actuator_id"
        for err in bad_act["errors"]
    )

    bad_bat = svc.kinematics_and_power_solve(
        project_id="unknown_bat_proj",
        name="unknown_bat",
        target_length_mm=120.0,
        target_width_mm=70.0,
        actuator_id="mg90s",
        battery_id="nonexistent_battery",
        hip_spacing_x_mm=100.0,
        hip_spacing_y_mm=60.0,
        thigh_length_mm=45.0,
        shin_length_mm=48.0,
    )
    assert bad_bat["status"] == "failed"
    assert any(
        err["code"] == "UNKNOWN_CATALOG_ITEM"
        and err["severity"] == "error"
        and err["field"] == "battery_id"
        for err in bad_bat["errors"]
    )

