"""Clone a push policy from the real robot's demos (behavior cloning; no simulator needed).

    cd /workspace/isaaclab_ws/src/rsarm_sim
    /opt/isaaclab-venv/bin/python scripts/il_train.py data/demos/run_20261123_164231
    /opt/isaaclab-venv/bin/python scripts/il_train.py data/demos/run_A data/demos/run_B --drop arm_target --name both

Arguments: run directories (all their demo_NNN.npz) or single files. Every ``--val-every``-th demo is held out for
validation. Demos without joint_cmd are skipped unless ``--drop arm_target`` takes that term out of the observation.
Writes data/il_push/<name>/policy.pt (+ train.json), read by il_play.py.
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch

from rsarm_sim.tasks.il_push.data import HORIZON, OBS_TERMS, find_demos, load_demo, obs_slice
from rsarm_sim.tasks.il_push.policy import ChunkPolicy

# noise added to the training observations, per term (std): the policy meets states off the demos' paths
NOISE = {"joint_pos": 0.003, "joint_vel": 0.02, "arm_target": 0.003, "tcp_pos": 0.001, "tcp_goal": 0.001,
         "box_xy": 0.002, "box_yaw4": 0.05}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("demos", nargs="+", help="run directories or demo_NNN.npz files")
    parser.add_argument("--name", default=None, help="output folder under data/il_push (default: date and time)")
    parser.add_argument("--drop", nargs="*", default=[], choices=list(OBS_TERMS), help="observation terms to leave out")
    parser.add_argument("--val-every", type=int, default=5, help="hold out every N-th demo (0: none)")
    parser.add_argument("--horizon", type=int, default=HORIZON)
    parser.add_argument("--epochs", type=int, default=400)
    parser.add_argument("--batch", type=int, default=256)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--weight-decay", type=float, default=1e-4)
    parser.add_argument("--noise", type=float, default=1.0, help="scale of the observation noise (0: off)")
    parser.add_argument("--keep-idle", action="store_true",
                        help="keep the steps where the operator pauses mid-push (dropped by default: a policy that "
                             "learns them stops there and never restarts)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    terms = [t for t in OBS_TERMS if t not in args.drop]
    demos, skipped = [], []
    for path in find_demos(args.demos):
        demo = load_demo(path, args.horizon)
        if "arm_target" in terms and np.isnan(demo["obs"][:, obs_slice("arm_target")]).any():
            skipped.append(path)
            continue
        if not args.keep_idle:
            # idle: the goal is where it is now at the end of the chunk. The steps after the push stay: stopping there
            # is part of the task.
            use = (np.linalg.norm(demo["chunk"][:, -1], axis=1) > 0.0005) | demo["tail"]
            demo = {k: (v[use] if isinstance(v, np.ndarray) else v) for k, v in demo.items()}
        demos.append(demo)
    if skipped:
        print(f"[il_train] skipped {len(skipped)} demos without joint_cmd (use --drop arm_target to include them)")
    if not demos:
        raise SystemExit("[il_train] no usable demos")
    val_ids = [i for i in range(len(demos)) if args.val_every and i % args.val_every == args.val_every - 1]
    train = [d for i, d in enumerate(demos) if i not in val_ids]
    val = [demos[i] for i in val_ids]

    def tensors(group):
        obs = torch.tensor(np.concatenate([d["obs"] for d in group]), dtype=torch.float32, device=args.device)
        chunk = torch.tensor(np.concatenate([d["chunk"] for d in group]), dtype=torch.float32, device=args.device)
        return torch.nan_to_num(obs), chunk  # nan only in a dropped arm_target

    obs, chunk = tensors(train)
    print(f"[il_train] {len(train)} demos / {len(obs)} steps to train, {len(val)} demos to validate; "
          f"observation: {terms}; chunk: {args.horizon} steps")
    policy = ChunkPolicy(terms, args.horizon).to(args.device)
    policy.set_normalization(obs, chunk)
    noise = torch.zeros(obs.shape[1], device=args.device)
    for term, std in NOISE.items():
        noise[obs_slice(term)] = std * args.noise

    def loss_of(o, c):
        return (policy.forward_normalized(policy.normalized(o)) - c / policy.act_scale).abs().mean()

    @torch.no_grad()
    def error_mm(group):
        """Mean distance between the predicted and the demo's goal [mm]: (next step, end of the chunk)."""
        if not group:
            return (float("nan"), float("nan"))
        o, c = tensors(group)
        d = torch.norm(policy(o) - c, dim=-1) * 1e3
        return float(d[:, 0].mean()), float(d[:, -1].mean())

    optimizer = torch.optim.AdamW(policy.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    steps = args.epochs * max(len(obs) // args.batch, 1)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps)
    start, history = time.time(), []
    for epoch in range(1, args.epochs + 1):
        policy.train()
        total, count = 0.0, 0
        for batch in torch.randperm(len(obs), device=args.device).split(args.batch):
            loss = loss_of(obs[batch] + torch.randn_like(obs[batch]) * noise, chunk[batch])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            scheduler.step()
            total, count = total + float(loss.detach()) * len(batch), count + len(batch)
        if epoch % max(args.epochs // 10, 1) == 0 or epoch == 1:
            policy.eval()
            with torch.no_grad():
                val_loss = float(loss_of(*tensors(val))) if val else float("nan")
            row = {"epoch": epoch, "train_loss": total / count, "val_loss": val_loss,
                   "train_mm": error_mm(train), "val_mm": error_mm(val)}
            history.append(row)
            print(f"[il_train] epoch {epoch:4d}  loss train {row['train_loss']:.4f} val {val_loss:.4f}   "
                  f"goal error [mm] next step / chunk end: train {row['train_mm'][0]:.2f} / {row['train_mm'][1]:.2f}, "
                  f"val {row['val_mm'][0]:.2f} / {row['val_mm'][1]:.2f}")

    # what "predict no motion" scores on the same data, to read the errors against
    def still_mm(group):
        if not group:
            return (float("nan"), float("nan"))
        c = np.concatenate([d["chunk"] for d in group])
        d = np.linalg.norm(c, axis=-1) * 1e3
        return float(d[:, 0].mean()), float(d[:, -1].mean())

    out = Path(__file__).resolve().parents[1] / "data" / "il_push" / (args.name or time.strftime("%Y%m%d_%H%M%S"))
    out.mkdir(parents=True, exist_ok=True)
    policy.eval()
    info = {"demos_train": [d["path"] for d in train], "demos_val": [d["path"] for d in val], "terms": terms,
            "steps_train": len(obs), "args": vars(args), "history": history,
            "still_mm": {"train": still_mm(train), "val": still_mm(val)}, "seconds": time.time() - start}
    torch.save(policy.checkpoint(info=info), out / "policy.pt")
    (out / "train.json").write_text(json.dumps(info, indent=1))
    print(f"[il_train] baseline (no motion) goal error [mm] next step / chunk end: train {info['still_mm']['train'][0]:.2f} / "
          f"{info['still_mm']['train'][1]:.2f}, val {info['still_mm']['val'][0]:.2f} / {info['still_mm']['val'][1]:.2f}")
    print(f"[il_train] saved {out / 'policy.pt'} ({info['seconds']:.0f} s)")


if __name__ == "__main__":
    main()
