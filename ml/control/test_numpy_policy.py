"""numpy_policy.py is the same function as the exported ONNX model (the one the robot runs)."""

import pathlib

import numpy as np
import pytest

import numpy_policy as N
import spec

PACKAGE = pathlib.Path(__file__).resolve().parents[2] / "ros2_ws" / "src" / "capstone_control" / "models"
MODELS = pathlib.Path(__file__).resolve().parents[2] / "data" / "g4" / "models"


def test_forward_pass_formula():
    rng = np.random.default_rng(0)
    w1, b1 = rng.normal(size=(8, spec.OBS_SIZE)), rng.normal(size=8)
    w2, b2 = rng.normal(size=(8, 8)), rng.normal(size=8)
    w3, b3 = rng.normal(size=(2, 8)) * 5, rng.normal(size=2)
    policy = N.NumpyPolicy({
        "mlp_extractor.policy_net.0.weight": w1, "mlp_extractor.policy_net.0.bias": b1,
        "mlp_extractor.policy_net.2.weight": w2, "mlp_extractor.policy_net.2.bias": b2,
        "action_net.weight": w3, "action_net.bias": b3,
    })
    obs = rng.uniform(-1, 1, spec.OBS_SIZE)
    expected = np.clip(w3 @ np.tanh(w2 @ np.tanh(w1 @ obs + b1) + b2) + b3, -1, 1)
    assert np.allclose(policy(obs), expected, atol=1e-6)
    assert np.all(np.abs(policy(obs)) <= 1.0)  # clipped like SB3 / the exported actor


def test_unknown_architecture_is_rejected():
    with pytest.raises(ValueError):
        N.NumpyPolicy({"action_net.weight": np.zeros((2, 4)), "action_net.bias": np.zeros(2)})


@pytest.mark.skipif(not (PACKAGE / "ppo_policy.onnx").exists(), reason="no exported model in the package")
def test_matches_the_onnx_model_of_the_package():
    ort = pytest.importorskip("onnxruntime")
    import json

    manifest = json.loads((PACKAGE / "ppo_policy.json").read_text())["training_manifest"]
    checkpoint = MODELS / manifest["name"] / "best_model.zip"
    if not checkpoint.exists():
        pytest.skip("training checkpoint is not in data/g4 (not in Git)")
    policy = N.load_policy(checkpoint)
    session = ort.InferenceSession(str(PACKAGE / "ppo_policy.onnx"), providers=["CPUExecutionProvider"])
    obs = np.random.default_rng(1).uniform(-1, 1, (200, spec.OBS_SIZE)).astype(np.float32)
    for o in obs:
        onnx = session.run(None, {"observation": o[None]})[0][0]
        assert np.max(np.abs(policy(o) - onnx)) < 1e-5
