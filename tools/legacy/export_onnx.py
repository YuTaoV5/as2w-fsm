"""Re-export the frozen V9-14000 policy mean actor."""
import hashlib
from pathlib import Path
import sys

import onnx
import torch

CHECKPOINT_SHA = "3b6bf59663ff320dee9d036be4082621727b07fc0671db9577bcb9166b7902d9"
source = Path(__file__).with_name("model_14000.pt")
output = Path(sys.argv[1])
if output.exists():
    raise FileExistsError(output)
if hashlib.sha256(source.read_bytes()).hexdigest() != CHECKPOINT_SHA:
    raise ValueError("checkpoint digest mismatch")
torch.set_num_threads(1)
state = torch.load(source, map_location="cpu", weights_only=True)
if state["iter"] != 14000:
    raise ValueError("checkpoint iteration mismatch")
actor = torch.nn.Sequential(
    torch.nn.Linear(53, 512), torch.nn.ELU(), torch.nn.Linear(512, 256), torch.nn.ELU(),
    torch.nn.Linear(256, 128), torch.nn.ELU(), torch.nn.Linear(128, 16))
actor.load_state_dict({k.removeprefix("actor."): v for k, v in state["model_state_dict"].items()
                       if k.startswith("actor.")}, strict=True)
torch.onnx.export(actor.eval(), torch.zeros(1, 53), str(output), input_names=["observation"],
                  output_names=["action"], dynamic_axes={"observation": {0: "batch"}, "action": {0: "batch"}},
                  opset_version=17, dynamo=False)
onnx.checker.check_model(onnx.load(output), full_check=True)
