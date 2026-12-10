"""Load a model folder exactly the way the cyclo lerobot engine does (validate, input pipeline, weights, processors)."""
import sys, torch
sys.path[:0] = ["/app", "/policy_runtime", "/catalog", "/zenoh_sdk", "/robot_client_sdk"]
from lerobot_engine.loading import LoadingMixin
from lerobot_engine.policy_validation import validate_requested_policy
from lerobot_engine.input_pipeline import load_input_pipeline
p = LoadingMixin._resolve_model_dir(sys.argv[1])
validate_requested_policy(p, '')
ipc = load_input_pipeline(p)
pol, pre, post = LoadingMixin._load_policy_assets(p, torch.device('cuda'))
print('LOAD_OK', p, type(pol).__name__, 'input pipeline:', type(ipc).__name__)
