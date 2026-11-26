"""Loading and hashing of the frozen scenario/plant/workload specs."""
import dataclasses
import hashlib
import json
from pathlib import Path

from stm32_pil_harness.hil_plant_dynamics import PlantConfig

HERE = Path(__file__).resolve().parent
SCENARIO_PATH = HERE / "scenario_s1.json"
CORRECTED_SCENARIO_PATH = HERE / "scenario_s1_v3.json"
PATCH_AUDIT_PATH = HERE / "patch_audit.json"
CONTRACT_SCENARIO_PATHS = {
    "cw-1.1.0": SCENARIO_PATH,
    "cw-1.2.0": CORRECTED_SCENARIO_PATH,
    "cw-1.3.0": CORRECTED_SCENARIO_PATH,  # TASK-029: identical flight scenario, adds the experiment block
    "cw-1.4.0": CORRECTED_SCENARIO_PATH,  # TASK-034: identical flight scenario, memory-bandwidth experiment block
    "cw-1.5.0": CORRECTED_SCENARIO_PATH,  # TASK-034 design mb-3: identical flight scenario, sequence-integrity contract
}


def canonical_sha256(obj):
    blob = json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(blob).hexdigest()


def load_scenario(path=SCENARIO_PATH):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def load_scenario_for_contract(contract_version):
    try:
        path = CONTRACT_SCENARIO_PATHS[contract_version]
    except KeyError as exc:
        raise ValueError(f"unsupported common-workload contract {contract_version!r}") from exc
    return load_scenario(path)


def scenario_sha256(spec=None):
    return canonical_sha256(spec if spec is not None else load_scenario())


def workload_sha256(spec, workload_id):
    return canonical_sha256({"scenario_gates": spec["gates"], "workload": spec["workloads"][workload_id],
                             "front_ends": spec["front_ends"]})


def plant_config_dict(config=None):
    return dataclasses.asdict(config or PlantConfig())


def plant_config_sha256(config=None):
    return canonical_sha256(plant_config_dict(config))


def plant_implementation_sha256():
    """Identity of the actual dynamics, sensor encoders and tick scheduler."""
    root = HERE.parent
    paths = ("stm32_pil_harness/hil_plant_dynamics.py",
             "stm32_pil_harness/hil_plant_mavlink.py", "common_pil/session.py")
    return canonical_sha256({p: hashlib.sha256((root / p).read_bytes()).hexdigest()
                             for p in paths})
