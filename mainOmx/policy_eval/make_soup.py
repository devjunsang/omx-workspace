"""Average two SmolVLA checkpoints (same base, same dataset stats): out = (1-w)*A + w*B for float tensors.
Copies every non-weight file (config, processors) from A. Usage: make_soup.py A_DIR B_DIR OUT_DIR [w=0.5]"""
import sys, shutil, os
from safetensors.torch import load_file, save_file
a, b, out = sys.argv[1:4]; w = float(sys.argv[4]) if len(sys.argv) > 4 else 0.5
os.makedirs(out, exist_ok=True)
for f in os.listdir(a):
    if f != 'model.safetensors': shutil.copy(os.path.join(a, f), out)
A = load_file(os.path.join(a, 'model.safetensors')); B = load_file(os.path.join(b, 'model.safetensors'))
assert A.keys() == B.keys(), 'different parameter sets'
S = {k: ((1 - w) * A[k].float() + w * B[k].float()).to(A[k].dtype) if A[k].is_floating_point() else A[k] for k in A}
save_file(S, os.path.join(out, 'model.safetensors'), metadata={'format': 'pt'})
print('soup written', out, len(S), 'tensors, w =', w)
