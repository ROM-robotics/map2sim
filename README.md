```bash
pipx install uv
uv python install 3.11
```

```bash
uv venv --python 3.11 .venv
unset PYTHONPATH
source .venv/bin/activate
```

```bash
unset PYTHONPATH
source .venv/bin/activate
uv pip install "mujoco==4.1.0"
#uv pip install -r requirements.txt
```
