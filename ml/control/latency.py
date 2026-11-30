"""Inference cost of method B as a Python proxy: observation build + ONNX Runtime, one thread, CPU.

    python3 latency.py            # prints p50 / p95 / p99 / max in ms over N cycles of a real scene rollout

This is NOT the end-to-end cycle latency of the node: C++ (ppo_observation.cpp + PpoPolicy) and the ROS
executor are faster and slower in different places. It bounds the model cost; the C++ p95/p99 and missed
deadlines come from capstone_benchmark on the target hardware. The observations are the ones of val scenes.
"""

import pathlib
import time

import numpy as np
import onnxruntime as ort

import env as E

MODEL = pathlib.Path(__file__).resolve().parents[2] / "ros2_ws" / "src" / "capstone_control" / "models" / "ppo_policy.onnx"
CYCLES = 5000


def main():
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(MODEL), options, providers=["CPUExecutionProvider"])
    environment = E.WarehouseEnv("val", domain_randomization=False)
    observation_times, model_times = [], []
    seeds = iter(sorted(E.SPLITS["val"]) * 100)
    obs, _ = environment.reset(seed=next(seeds), options={"randomize": False})
    while len(model_times) < CYCLES:
        t0 = time.perf_counter()
        obs = environment._observe()  # spec.path_features + spec.build_observation, as the node does per cycle
        t1 = time.perf_counter()
        action = session.run(None, {"observation": obs[None]})[0][0]
        t2 = time.perf_counter()
        observation_times.append(t1 - t0)
        model_times.append(t2 - t1)
        obs, _, terminated, truncated, _ = environment.step(action)
        if terminated or truncated:
            obs, _ = environment.reset(seed=next(seeds), options={"randomize": False})
    for name, values in [("observation", observation_times), ("onnx run", model_times)]:
        ms = np.array(values) * 1e3
        print(f"{name:12s} p50 {np.percentile(ms, 50):.3f}  p95 {np.percentile(ms, 95):.3f}  "
              f"p99 {np.percentile(ms, 99):.3f}  max {ms.max():.3f} ms")
    total = (np.array(observation_times) + np.array(model_times)) * 1e3
    print(f"{'total':12s} p50 {np.percentile(total, 50):.3f}  p95 {np.percentile(total, 95):.3f}  "
          f"p99 {np.percentile(total, 99):.3f}  max {total.max():.3f} ms  (period 50 ms, deadline misses "
          f"{int((total > 50).sum())} of {len(total)})")


if __name__ == "__main__":
    main()
