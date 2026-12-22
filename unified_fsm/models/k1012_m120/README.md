# K1012 m120 | SIM_ONLY | motion_gate CLOSED | hardware_enabled false
native/policy.onnx is the 342 (6 x 57) input, 16 output stair policy. Training wheel kd=2.0. See training/stack/contract.py, native/train_config.json and native/export.json.
diagnostic_only/v454r2.onnx is a memory wrapper for the v454 FSM kd1 diagnostic. Do not interchange these models. No hardware runtime flags certified. Do not copy the old v454 flags. Require contract alignment, offline audit, dual-engine acceptance and separate on-site approval before motion.
The training script records original paths and depends on external P3 assets. Do not overwrite its output. training/manifest.json describes the full run, not the m120 snapshot. Use native/identity.json for checkpoint identity.
