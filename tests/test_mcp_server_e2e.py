"""End-to-end and live stdio subprocess tests for the M1 MCP server."""

from __future__ import annotations

import json
import os
import queue
import subprocess
import sys
import threading
import time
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


def _pump_lines(stream: Any, sink: queue.Queue[str | None]) -> None:
    """Forward every line of ``stream`` into ``sink``; ``None`` marks EOF."""
    try:
        for line in iter(stream.readline, ""):
            sink.put(line)
    finally:
        sink.put(None)


def _start_pump(stream: Any) -> queue.Queue[str | None]:
    sink: queue.Queue[str | None] = queue.Queue()
    threading.Thread(target=_pump_lines, args=(stream, sink), daemon=True).start()
    return sink


def _read_jsonrpc_response(
    stdout_lines: queue.Queue[str | None],
    expected_id: int,
    collected_lines: list[str],
    timeout_s: float = 60.0,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    while True:
        remaining = deadline - time.monotonic()
        try:
            raw_line = stdout_lines.get(timeout=max(remaining, 0.0))
        except queue.Empty:
            raise AssertionError(
                f"Timed out after {timeout_s}s waiting for JSON-RPC response id={expected_id}; "
                f"collected={collected_lines!r}"
            ) from None
        if raw_line is None:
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
    """Launch the stdio server, run the M1 loop plus pcb_form_solve, and verify JSON-RPC-only stdout."""
    short_instructions, full_prompt = load_workflow_guide()
    assert short_instructions.strip()
    assert "catalog_query" in short_instructions
    assert "vendor_ref_pending_ee_review" in full_prompt
    assert "`circuit_compose` → `pcb_form_solve`" in short_instructions
    for repair_hint in ("EDGE_CONFLICT", "right_angle", ".kicad_sch", "kicad_pcb_disclaimer"):
        assert repair_hint in full_prompt, repair_hint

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

    stdout_lines = _start_pump(proc.stdout)
    stderr_lines = _start_pump(proc.stderr)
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

        init_resp = _read_jsonrpc_response(stdout_lines, 1, collected_lines)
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

        prompts_resp = _read_jsonrpc_response(stdout_lines, 2, collected_lines)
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

        prompt_get_resp = _read_jsonrpc_response(stdout_lines, 4, collected_lines)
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

        tools_resp = _read_jsonrpc_response(stdout_lines, 3, collected_lines)
        tool_names = {t["name"] for t in tools_resp["result"]["tools"]}
        assert {
            "catalog_query",
            "kinematics_and_power_solve",
            "circuit_compose",
            "project_status",
            "pcb_form_solve",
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

        kin_call_resp = _read_jsonrpc_response(stdout_lines, 5, collected_lines)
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

        circ_call_resp = _read_jsonrpc_response(stdout_lines, 6, collected_lines)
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

        # 7. tools/call -> pcb_form_solve with default args (first build123d import + STEP/GLB)
        pcb_call_req = {
            "jsonrpc": "2.0",
            "id": 7,
            "method": "tools/call",
            "params": {
                "name": "pcb_form_solve",
                "arguments": {"project_id": "stdio_live_pet"},
            },
        }
        proc.stdin.write(json.dumps(pcb_call_req, ensure_ascii=False) + "\n")
        proc.stdin.flush()

        pcb_call_resp = _read_jsonrpc_response(
            stdout_lines, 7, collected_lines, timeout_s=180.0
        )
        pcb_result = pcb_call_resp["result"]
        assert pcb_result.get("isError") is not True, pcb_result
        pcb_payload = pcb_result.get("structuredContent") or json.loads(
            pcb_result["content"][0]["text"]
        )
        assert pcb_payload["project_id"] == "stdio_live_pet"
        assert pcb_payload["status"] == "valid", pcb_payload["errors"]
        assert pcb_payload["errors"] == []
        assert pcb_payload["kicad_pcb_disclaimer"].strip()
        assert "vendor_ref_pending_ee_review" in pcb_payload["verification_banner"]
        pcb_artifacts = dict(pcb_payload["artifact_paths"])

        proc.stdin.close()
        remaining_stdout: list[str] = []
        while (line := stdout_lines.get(timeout=30)) is not None:
            remaining_stdout.append(line)
        returncode = proc.wait(timeout=30)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)

    stderr_chunks: list[str] = []
    try:
        while (chunk := stderr_lines.get(timeout=10)) is not None:
            stderr_chunks.append(chunk)
    except queue.Empty:
        pass
    stderr_output = "".join(stderr_chunks)
    assert returncode == 0, f"Server exited with {returncode}; stderr={stderr_output!r}"
    for extra_line in remaining_stdout:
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
    pcb_dir = tmp_path / "projects" / "stdio_live_pet" / "artifacts" / "pcb"
    for name in PCB_ARTIFACTS:
        assert Path(pcb_artifacts[name]) == pcb_dir / name
        assert (pcb_dir / name).stat().st_size > 0, name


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



# --------------------------------------------------------------------------- M2 pcb_form_solve

PCB_ARTIFACTS = ("pcb_layout.json", "board.kicad_pcb", "pcb_assembly.step", "pcb_assembly.glb")

DEMO_KINEMATICS: dict[str, Any] = {
    "name": "pet",
    "target_length_mm": 120.0,
    "target_width_mm": 80.0,
    "actuator_id": "mg90s",
    "battery_id": "lipo_2s_800mah_20c_xt30",
    "hip_spacing_x_mm": 84.0,
    "hip_spacing_y_mm": 64.0,
    "thigh_length_mm": 45.0,
    "shin_length_mm": 48.0,
}


def _usbc_xy(pcb_res: dict[str, Any]) -> tuple[float, float]:
    layout = json.loads(
        Path(pcb_res["artifact_paths"]["pcb_layout.json"]).read_text(encoding="utf-8")
    )
    usbc = next(p for p in layout["placements"] if p["local_ref"] == "J_USBC")
    return usbc["x_mm"], usbc["y_mm"]


def test_m1_m2_e2e_usb_linkage_conflict_and_stale(tmp_path: Path) -> None:
    """M1 -> pcb_form_solve: exports, USB-C edge move, EDGE_CONFLICT failed save, upstream staleness."""
    svc = YuanmengService(tmp_path)
    pid = "pet_m2_e2e"

    # 1. demo kinematics + circuit + pcb_form_solve -> valid with the 4 artifacts
    assert svc.kinematics_and_power_solve(project_id=pid, **DEMO_KINEMATICS)["status"] == "valid"
    assert svc.circuit_compose(project_id=pid, block_ids=MANDATORY_BLOCKS)["status"] == "valid"
    pcb1 = svc.pcb_form_solve(project_id=pid)
    assert pcb1["project_id"] == pid
    assert pcb1["status"] == "valid", pcb1["errors"]
    assert pcb1["revision"] == 1
    assert pcb1["errors"] == []
    assert pcb1["target_layers"] == 2
    assert len(pcb1["board_mm"]) == 3 and pcb1["board_mm"][2] == pytest.approx(1.6)
    assert pcb1["placement_count"] > 0
    assert pcb1["mating_keepouts"] and pcb1["power_corridors"]
    assert all(c["passed"] for c in pcb1["power_corridors"])
    assert pcb1["pca9685_rotation_deg"] in (0.0, 90.0, 180.0, 270.0)
    assert pcb1["courtyard_area_ratio"] > 0
    assert pcb1["kicad_pcb_disclaimer"].strip()
    assert "vendor_ref_pending_ee_review" in pcb1["verification_banner"]
    assert set(PCB_ARTIFACTS).issubset(pcb1["artifact_paths"])
    for name in PCB_ARTIFACTS:
        path = Path(pcb1["artifact_paths"][name])
        assert path.exists() and path.stat().st_size > 0, name
        assert path.parent == tmp_path / "projects" / pid / "artifacts" / "pcb"
    usbc_before = _usbc_xy(pcb1)

    # 2. swap USB-C and battery connector slots -> valid revision 2, USB-C moved
    pcb2 = svc.pcb_form_solve(
        project_id=pid,
        edge_assignments={"usb_c": "rear_right", "battery_conn": "rear_center"},
    )
    assert pcb2["status"] == "valid", pcb2["errors"]
    assert pcb2["revision"] == 2
    assert _usbc_xy(pcb2) != usbc_before

    # 3. USB-C on the left edge clashes with the servo bank -> saved as failed (Ruling 2)
    pcb3 = svc.pcb_form_solve(project_id=pid, edge_assignments={"usb_c": "left"})
    assert pcb3["status"] == "failed"
    assert pcb3["revision"] == 3
    assert any(e["code"] == "EDGE_CONFLICT" for e in pcb3["errors"])
    assert pcb3["kicad_pcb_disclaimer"].strip()
    st3 = svc.project_status(project_id=pid)
    assert st3["stages"]["pcb_form"]["status"] == "failed"
    assert st3["stages"]["pcb_form"]["revision"] == 3
    assert any(
        e["stage"] == "pcb_form" and e["code"] == "EDGE_CONFLICT" for e in st3["open_errors"]
    )

    # 4. upgrade the servo -> circuit and pcb_form stale; pcb_form_solve is blocked, not saved
    kin2 = svc.kinematics_and_power_solve(
        project_id=pid, **{**DEMO_KINEMATICS, "actuator_id": "mg92b"}
    )
    assert kin2["status"] == "valid"
    assert {"circuit", "pcb_form"}.issubset(kin2["staled_downstream"])
    st4 = svc.project_status(project_id=pid)
    assert st4["stages"]["circuit"]["status"] == "stale"
    assert st4["stages"]["pcb_form"]["status"] == "stale"
    blocked = svc.pcb_form_solve(project_id=pid)
    assert blocked["status"] == "failed"
    assert any(e["code"] == "UPSTREAM_STAGE_INVALID" for e in blocked["errors"])
    assert blocked["revision"] == 3
    assert blocked["artifact_paths"] == {}
    st5 = svc.project_status(project_id=pid)
    assert st5["stages"]["pcb_form"] == st4["stages"]["pcb_form"]


def test_pcb_form_solve_invalid_input_does_not_mutate(tmp_path: Path) -> None:
    """Invalid PcbFormInput or project_id returns failed without touching any stage."""
    svc = YuanmengService(tmp_path)
    pid = "pcb_invalid_guard"
    assert svc.kinematics_and_power_solve(project_id=pid, **DEMO_KINEMATICS)["status"] == "valid"
    assert svc.circuit_compose(project_id=pid, block_ids=MANDATORY_BLOCKS)["status"] == "valid"
    baseline = svc.project_status(project_id=pid)

    bad = svc.pcb_form_solve(project_id=pid, board_length_mm=-5)
    assert bad["status"] == "failed"
    assert bad["revision"] == 0
    assert bad["staled_downstream"] == []
    assert bad["artifact_paths"] == {}
    assert bad["kicad_pcb_disclaimer"].strip()
    assert any(
        e["code"] == "INVALID_INPUT" and e["field"] == "board_length_mm" for e in bad["errors"]
    )

    bad_layers = svc.pcb_form_solve(project_id=pid, target_layers=3)
    assert any(e["code"] == "INVALID_INPUT" for e in bad_layers["errors"])

    typo = svc.pcb_form_solve(project_id=pid, edge_assignments={"usbc": "rear_right"})
    assert typo["status"] == "failed" and typo["revision"] == 0
    assert any(
        e["code"] == "INVALID_INPUT" and "edge_assignments" in (e["field"] or "")
        for e in typo["errors"]
    )

    bad_pid = svc.pcb_form_solve(project_id="../escape")
    assert bad_pid["status"] == "failed"
    assert any(e["code"] == "INVALID_PROJECT_ID" for e in bad_pid["errors"])

    assert svc.project_status(project_id=pid) == baseline
    assert not (tmp_path / "projects" / pid / "artifacts" / "pcb").exists()


def _artifact_snapshot(art_dir: Path) -> dict[str, bytes]:
    return {name: (art_dir / name).read_bytes() for name in PCB_ARTIFACTS}


def test_pcb_form_export_failure_is_export_failed_and_atomic(tmp_path: Path, monkeypatch) -> None:
    """Exporter raise / GLB writer False -> EXPORT_FAILED failed save; old artifacts untouched."""
    import build123d as bd

    import yuanmeng_mcp.server as server_mod

    svc = YuanmengService(tmp_path)
    pid = "pcb_export_fail"
    assert svc.kinematics_and_power_solve(project_id=pid, **DEMO_KINEMATICS)["status"] == "valid"
    assert svc.circuit_compose(project_id=pid, block_ids=MANDATORY_BLOCKS)["status"] == "valid"
    ok = svc.pcb_form_solve(project_id=pid)
    assert ok["status"] == "valid" and ok["revision"] == 1, ok["errors"]
    artifacts_root = tmp_path / "projects" / pid / "artifacts"
    art_dir = artifacts_root / "pcb"
    before = _artifact_snapshot(art_dir)
    entries_before = sorted(p.name for p in artifacts_root.iterdir())

    # A typo in edge_assignments never overwrites the valid stage.
    typo = svc.pcb_form_solve(project_id=pid, edge_assignments={"usbc": "rear_right"})
    assert any(e["code"] == "INVALID_INPUT" for e in typo["errors"])
    st = svc.project_status(project_id=pid)["stages"]["pcb_form"]
    assert st["status"] == "valid" and st["revision"] == 1

    def boom(*args, **kwargs):
        raise RuntimeError("simulated disk full")

    real_replace = os.replace

    def locked_glb_replace(src, dst):
        # The final move onto a GLB held open by a viewer fails (Windows sharing violation).
        if Path(dst) == art_dir / "pcb_assembly.glb" and ".previous" not in str(src):
            raise PermissionError("simulated locked GLB")
        return real_replace(src, dst)

    swap = {"usb_c": "rear_right", "battery_conn": "rear_center"}
    expected_revision = 1
    for patch, fragment in (
        (lambda: monkeypatch.setattr(server_mod, "export_pcb_3d", boom), "simulated disk full"),
        (lambda: monkeypatch.setattr(bd, "export_gltf", lambda *a, **k: False), "glb"),
        (lambda: monkeypatch.setattr(server_mod.os, "replace", locked_glb_replace), "locked glb"),
    ):
        monkeypatch.undo()
        patch()
        expected_revision += 1
        res = svc.pcb_form_solve(project_id=pid, edge_assignments=swap)
        assert res["status"] == "failed"
        assert res["revision"] == expected_revision
        assert res["artifact_paths"] == {}
        assert res["kicad_pcb_disclaimer"].strip()
        assert "vendor_ref_pending_ee_review" in res["verification_banner"]
        err = next(e for e in res["errors"] if e["code"] == "EXPORT_FAILED")
        assert err["severity"] == "error" and err["suggestion"]
        assert fragment in err["message"].lower()
        st = svc.project_status(project_id=pid)
        assert st["stages"]["pcb_form"]["status"] == "failed"
        assert st["stages"]["pcb_form"]["revision"] == expected_revision
        assert any(e["code"] == "EXPORT_FAILED" for e in st["open_errors"])
        # The previously valid artifacts are byte-identical and no staging dir is left behind.
        assert _artifact_snapshot(art_dir) == before
        assert sorted(p.name for p in artifacts_root.iterdir()) == entries_before
        assert sorted(p.name for p in art_dir.iterdir()) == sorted(PCB_ARTIFACTS)
