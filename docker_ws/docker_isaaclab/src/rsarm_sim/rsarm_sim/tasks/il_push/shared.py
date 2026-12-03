"""The repo's shared imitation-learning definitions (src/python/lib/il: the task, the demo files, the policy server's
wire format), importable in this container as ``lib.il``.

Import this module before ``lib.il``. The mount, and why this is not in the package's __init__: rsarm_sim.md「il_push」.
"""

import os
import sys
from pathlib import Path

ROOT = Path(os.environ.get("SKUNK_PYTHON", "/workspace/skunk_python"))
if not (ROOT / "lib" / "il").is_dir():
    raise ImportError(
        f"{ROOT}/lib/il is not there. The container was created before docker-compose.yaml mounted "
        "src/python/lib/il: recreate it (docker compose up -d in docker_ws/docker_isaaclab)")
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))
