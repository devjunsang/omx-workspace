# Target platform linux/amd64. The digest is the image used on the Secure A6000.
FROM runpod/pytorch:1.0.3-cu1281-torch291-ubuntu2404@sha256:3e874356857adfa3e8faa3fd913b65bd127f77a0fe2e489513e7775e1c1e16b1

COPY . /opt/omx-act-cloud/
RUN cd /opt/omx-act-cloud \
    && if [ "$(dpkg-query -W -f='${Version}' ffmpeg 2>/dev/null)" != '7:6.1.1-3ubuntu5' ]; then \
         apt-get update && apt-get install -y --no-install-recommends 'ffmpeg=7:6.1.1-3ubuntu5' \
         && rm -rf /var/lib/apt/lists/*; \
       fi \
    && bash bootstrap.sh --install-only \
    && venv/bin/python -c 'import importlib.metadata as m, json, pathlib, sys; s=json.loads(pathlib.Path("evidence/a6000_environment.json").read_text()); assert sys.version.split()[0] == s["python"]; actual=dict((d.metadata["Name"], d.version) for d in m.distributions() if d.metadata["Name"]); expected=s["python_packages"]; delta={name: (expected.get(name), actual.get(name)) for name in expected.keys() | actual.keys() if actual.get(name) != expected.get(name)}; assert not delta, delta' \
    && rm -rf cache bootstrap-venv

# Inherit the base image startup path so RunPod can configure SSH.
