"""Serve a trained LeRobot policy to a process that cannot import LeRobot: Isaac Lab's il_play.py, to run it in the
simulated push task, and the dora node rsarm_policy, to run it on the real robot.

    cd lerobot_ws
    uv run policy_server.py outputs/<name>[/checkpoints/<step>]

The wire format is src/python/lib/il/protocol.py. One client at a time; 127.0.0.1 only unless ``--host`` says
otherwise. How it is used: README.md, "手順" and "別プロセスで動かす仕組み".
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
    parser.add_argument("--inference-steps", type=int, default=None,
                        help="denoising steps, in place of the policy's own setting")
    args = parser.parse_args()
    torch.manual_seed(args.seed)

    policy = Policy(args.policy, args.device, args.inference_steps)
    cfg = policy.cfg
    info = policy.info()
    print(f"[server] {policy.dir}: task {info['task']}, action {info['action']}, {len(info['demos'])} demos, "
          f"{cfg.n_action_steps} of {cfg.horizon} steps executed, "
          f"{cfg.noise_scheduler_type} {cfg.num_inference_steps or cfg.num_train_timesteps} steps"
          + (f", camera image {policy.image['width']}x{policy.image['height']}" if policy.image else "")
          + (f" of crop {policy.image['crop']}" if policy.image and policy.image.get("crop") else "")
          + (f", continues a plan of up to {policy.prefix} decided steps" if policy.prefix else ""))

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
                        protocol.send(conn, {}, policy.chunk(obs, header.get("steps"), header.get("image"),
                                                             header.get("prefix")))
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
