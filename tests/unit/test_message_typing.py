"""Task 1 static construction, registry and two confirmed nested-revalidation bugs."""

import json
import os
import subprocess
import sys
from pathlib import Path

from pydantic import TypeAdapter
from senior_contracts.base import ContractSpec, EnvelopeMetadata
from senior_contracts.recovery import (
    ModuleRecoverySnapshot,
    ModuleRestartEnvelope,
    ModuleRestartReceipt,
    ModuleRestartResult,
    ModuleRestartStatusEnvelope,
    ModuleStatusEnvelope,
)
from senior_contracts.responses import (
    ModuleRestartStatusSuccess,
    ModuleRestartSuccess,
    ModuleStatusSuccess,
    SettingsGetSuccess,
)
from senior_contracts.snapshot import ModuleFault, SnapshotPayload, VehicleUI
from senior_contracts.wire import Frame, ResponsePayload, contract_specs

ROOT = Path(__file__).resolve().parents[2]


def test_real_shared_constructors_are_statically_checked():
    result = subprocess.run(
        [sys.executable, str(ROOT / "tools/check_message_types.py")],
        cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT / "contracts/src")},
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "all five negatives" in result.stdout


def test_registry_covers_exact_existing_frame_types_and_all_schemas():
    specs = contract_specs()
    assert isinstance(specs, tuple)
    assert len(specs) == 62
    assert all(isinstance(spec, ContractSpec) for spec in specs)
    frame_names = set(TypeAdapter(Frame).json_schema()["discriminator"]["mapping"])
    assert {spec.name for spec in specs if spec.channel == "frame"} == frame_names
    assert len(frame_names) == 46
    assert len({spec.name for spec in specs}) == len(specs)
    for spec in specs:
        for model in (spec.input_model, spec.output_model, spec.success_model, spec.failure_model):
            if model is not None:
                assert model.model_json_schema(mode="validation")
                assert model.model_json_schema(mode="serialization")
    by_name = {spec.name: spec for spec in specs}
    assert by_name["module.status"].input_model is ModuleStatusEnvelope
    assert by_name["module.status"].success_model is ModuleStatusSuccess
    assert ModuleStatusSuccess.model_fields["data"].annotation is ModuleRecoverySnapshot
    assert by_name["module.restart"].input_model is ModuleRestartEnvelope
    assert by_name["module.restart"].success_model is ModuleRestartSuccess
    assert ModuleRestartSuccess.model_fields["data"].annotation is ModuleRestartReceipt
    assert by_name["module.restart.status"].input_model is ModuleRestartStatusEnvelope
    assert by_name["module.restart.status"].success_model is ModuleRestartStatusSuccess
    assert ModuleRestartStatusSuccess.model_fields["data"].annotation is ModuleRestartResult
    assert by_name["settings.get"].success_model is SettingsGetSuccess
    assert by_name["drive.intent"].success_model is None
    assert by_name["drive.intent"].failure_model is None
    assert EnvelopeMetadata.model_fields["v"].is_required()
    assert "drive.intent" not in ResponsePayload.model_fields["request_type"].annotation.__args__


def test_nested_vehicle_ui_revalidation_preserves_extras_and_schema_alias():
    fault = ModuleFault(module="camera", phase="failed", detail="unavailable")
    ui = VehicleUI(
        schema=1,
        sequence=1,
        mode="unknown",
        reason="missing",
        estop_revision=0,
        fault_revision=0,
        confirmed_estop_status="unknown",
        body_reference=None,
        wheel_linear_mps=None,
        task=None,
        allowed_actions=[],
        capabilities=[],
        manual_authority=None,
        module_faults={"camera": fault},
    )
    # Unknown JSON keys are parsed at the network boundary, not passed via unchecked kwargs.
    extended = VehicleUI.model_validate({**ui.model_dump(), "future": {"diagnostic": [1, "ok"]}})
    assert extended.model_dump()["future"] == {"diagnostic": [1, "ok"]}
    assert extended.model_dump()["module_faults"]["camera"] == {
        "module": "camera",
        "phase": "failed",
        "detail": "unavailable",
    }
    snapshot = SnapshotPayload(
        connected=True,
        localized=False,
        map_ref=None,
        home=None,
        task_revision=0,
        runnable_task_ids=[],
        execution_status="idle",
        collected_at=1.0,
        vehicle_ui=extended,
    )
    output = json.loads(snapshot.model_dump_json())
    assert output["vehicle_ui"]["schema"] == 1
    assert "schema_version" not in output["vehicle_ui"]
    # Revalidating through SnapshotPayload must neither leak internal extras nor lose schema.
    assert output["vehicle_ui"]["future"] == {"diagnostic": [1, "ok"]}
    assert output["vehicle_ui"]["module_faults"]["camera"] == {
        "module": "camera",
        "phase": "failed",
        "detail": "unavailable",
    }
