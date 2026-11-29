"""The repo's shared imitation-learning definitions (src/python/lib/il: the task, the demo files, the policy server's
wire format), importable in this container as ``lib.il``.

That folder is bind-mounted read-only at /workspace/skunk_python/lib/il (docker-compose.yaml; the environment
variable SKUNK_PYTHON names another place), the way src/data_format is at /workspace/skunk_data_format. Import
this module before ``lib.il``:

    from . import shared  # noqa: F401
    from lib.il.tasks import push

Kept out of the package's __init__: that one runs whenever any rsarm_sim task is registered, and the tasks that
do not use lib.il must not depend on the mount.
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
