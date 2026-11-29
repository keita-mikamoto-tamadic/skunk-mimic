"""Serve a trained LeRobot policy to a process that cannot import LeRobot: Isaac Lab's il_play.py, to run it in the
simulated push task, and the dora node rsarm_policy, to run it on the real robot.

    cd lerobot_ws
    uv run policy_server.py outputs/run_20261123_181150_dp                    # the last checkpoint
    uv run policy_server.py outputs/run_20261123_181150_dp/checkpoints/010000
    # then, in the Isaac Lab container:
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --starts area
    # or, on the real robot: dora_dataflow/dataflow_rsarm_policy.yaml (src/python/rsarm_policy)

The wire format is src/python/lib/il/protocol.py. On connect the server says what the policy is (policy.py
Policy.info: its task, what it reads and puts out), so the client needs no knowledge of the policy. One client at a
time; it stays up for the next one until Ctrl-C. Listens on 127.0.0.1 only unless ``--host`` says otherwise (the
container shares the host's network).
"""

import argparse
import socket
import time

import torch

from policy import Policy  # also puts lib.il on the path

from lib.il import protocol


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("policy", help="lerobot-train output folder or a checkpoint folder")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=protocol.DEFAULT_PORT)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    torch.manual_seed(args.seed)

    policy = Policy(args.policy, args.device)
    cfg = policy.cfg
    info = policy.info()
    print(f"[server] {policy.dir}: task {info['task']}, action {info['action']}, {len(info['demos'])} demos, "
          f"{cfg.n_action_steps} of {cfg.horizon} steps executed, "
          f"{cfg.noise_scheduler_type} {cfg.num_inference_steps or cfg.num_train_timesteps} steps"
          + (f", camera image {policy.image['width']}x{policy.image['height']}" if policy.image else ""))

    with socket.create_server((args.host, args.port)) as server:
        print(f"[server] listening on {args.host}:{args.port}", flush=True)
        while True:
            conn, peer = server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            requests, chunks, spent = 0, 0, 0.0
            with conn:
                protocol.send(conn, info)
                try:
                    while True:
                        header, obs = protocol.recv(conn)
                        start = time.perf_counter()
                        protocol.send(conn, {}, policy.chunk(obs, header.get("steps"), header.get("image")))
                        spent += time.perf_counter() - start
                        requests, chunks = requests + 1, chunks + len(obs)
                except ConnectionError:
                    pass
                except ValueError as e:  # e.g. il_play.py asking a policy trained on images, without images
                    print(f"[server] {peer[0]}: {e}", flush=True)
            if requests:
                print(f"[server] {peer[0]}: {chunks} chunks in {requests} requests, "
                      f"{spent / requests * 1e3:.1f} ms per request", flush=True)


if __name__ == "__main__":
    main()
