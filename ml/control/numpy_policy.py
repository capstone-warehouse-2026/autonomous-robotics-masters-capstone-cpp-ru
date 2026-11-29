"""Torch-free loader of a Stable-Baselines3 PPO checkpoint (best_model.zip): the deterministic policy as numpy.

    policy = load_policy("../../data/g4/models/seed_0/best_model.zip")
    action = policy(observation)          # (OBS_SIZE,) float32 -> (ACTION_SIZE,) float32, clipped to [-1, 1]

Why: evaluation must not need PyTorch (a 2 x 128 MLP is a few thousand multiplications) and must be the same
function as the exported ONNX model. test_numpy_policy.py checks the loader against models/ppo_policy.onnx.
Only the architecture of train.py is supported: MlpPolicy, net_arch pi [H, H], Tanh, no observation
normalization; anything else raises, so a changed architecture can not be evaluated silently wrong.
Action = clip(action_net(tanh(W2 tanh(W1 obs + b1) + b2)), -1, 1), exactly SB3's deterministic predict and
export_onnx.DeterministicActor.
"""

import io
import pickle
import zipfile

import numpy as np

_PREFIX = ("mlp_extractor.policy_net.0", "mlp_extractor.policy_net.2", "action_net")


class _Storage:
    """Placeholder for a torch storage: the raw bytes of one tensor file inside policy.pth."""

    def __init__(self, dtype, key):
        self.dtype, self.key = dtype, key


class _TensorRef:
    def __init__(self, storage, offset, size, stride):
        self.storage, self.offset, self.size, self.stride = storage, offset, tuple(size), tuple(stride)


def _rebuild_tensor_v2(storage, offset, size, stride, *args):
    return _TensorRef(storage, offset, size, stride)


_DTYPES = {"FloatStorage": np.float32, "DoubleStorage": np.float64}


class _Unpickler(pickle.Unpickler):
    """Reads torch's zip pickle format without torch: tensors become _TensorRef, storages are resolved later."""

    def find_class(self, module, name):
        if name == "_rebuild_tensor_v2":
            return _rebuild_tensor_v2
        if module == "collections" and name == "OrderedDict":
            import collections

            return collections.OrderedDict
        if module == "torch" and name in _DTYPES:
            return name
        raise pickle.UnpicklingError(f"unsupported object in policy.pth: {module}.{name}")

    def persistent_load(self, pid):
        # ("storage", storage_type, key, location, numel)
        if pid[0] != "storage":
            raise pickle.UnpicklingError(f"unsupported persistent id {pid[0]!r}")
        return _Storage(_DTYPES[pid[1]], str(pid[2]))


def _read_state_dict(blob):
    with zipfile.ZipFile(io.BytesIO(blob)) as z:
        names = z.namelist()
        root = names[0].split("/")[0]
        state = _Unpickler(io.BytesIO(z.read(f"{root}/data.pkl"))).load()
        out = {}
        for name, ref in state.items():
            raw = np.frombuffer(z.read(f"{root}/data/{ref.storage.key}"), dtype=ref.storage.dtype)
            count = int(np.prod(ref.size)) if ref.size else 1
            flat = raw[ref.offset:ref.offset + count]
            if ref.size and tuple(ref.stride) != tuple(np.cumprod((1,) + ref.size[:0:-1])[::-1]):
                raise ValueError(f"{name}: non-contiguous tensor")
            out[name] = flat.reshape(ref.size).astype(np.float32)
        return out


class NumpyPolicy:
    def __init__(self, state):
        try:
            self.layers = [(state[f"{p}.weight"], state[f"{p}.bias"]) for p in _PREFIX]
        except KeyError as error:
            raise ValueError(f"unexpected policy architecture, missing {error}") from None
        (w1, _), (w2, _), (w3, _) = self.layers
        if w1.shape[0] != w2.shape[1] or w2.shape[0] != w3.shape[1]:
            raise ValueError("layer sizes do not chain")

    def __call__(self, observation):
        x = np.asarray(observation, dtype=np.float32).reshape(-1)
        (w1, b1), (w2, b2), (w3, b3) = self.layers
        x = np.tanh(w1 @ x + b1)
        x = np.tanh(w2 @ x + b2)
        return np.clip(w3 @ x + b3, -1.0, 1.0).astype(np.float32)

    # SB3-like call used by evaluate.py / train.py helpers
    def predict(self, observation, deterministic=True):
        del deterministic  # only the deterministic policy exists here
        return self(observation), None


def load_policy(path):
    """NumpyPolicy from an SB3 best_model.zip / last_model.zip."""
    with zipfile.ZipFile(path) as z:
        state = _read_state_dict(z.read("policy.pth"))
    return NumpyPolicy(state)
