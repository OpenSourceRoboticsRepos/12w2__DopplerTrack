#!/usr/bin/env python3
"""Run the repo's eval/eval.py (point-based IoU MOTA) on the synthetic sequence.

eval.py hard-codes its dataset list and relative paths (./output, ./groundtruth,
../data/dynamic_pcd), so this wrapper is executed from a working copy of eval/,
registers the extra dataset and calls run_evaluation() unchanged.
"""
import importlib.util
import os
import sys

name = sys.argv[1] if len(sys.argv) > 1 else "Synthetic"
frames = int(sys.argv[2]) if len(sys.argv) > 2 else 60
# distances.calculate_iou spawns a process pool of 0.8*os.cpu_count() workers for
# every box pair; keep it small inside the container.
os.cpu_count = lambda: 2

sys.path.insert(0, os.getcwd())
spec = importlib.util.spec_from_file_location("dt_eval", os.path.join(os.getcwd(), "eval.py"))
ev = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ev)
ev.dataset_configs[name] = {"frame_start": 1, "frame_end": frames}
ev.run_evaluation(name)
