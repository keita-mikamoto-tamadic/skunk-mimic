"""flywheel ホイール軸の armature/摩擦を実測データに mujoco.sysid でフィットする (ホスト実行)。

flywheel_sysid dora ノードの記録 CSV (sysid/flywheel/data/record_*.csv, t,q1,dq1,cmd1 @1kHz)
に対し、robot_file/fly_wheel/flywheel_sysid.xml (ベース固定 + PD アクチュエータ) の
gain_scale / tau_max / armature / damping / frictionloss をロールアウト残差最小化で推定する。
依存は mujoco + numpy + matplotlib のみ (isaaclab 不要)。src/python の uv 環境で回す:

    cd src/python && uv run ../../sysid/flywheel/scripts/sysid_fit.py \
        ../../sysid/flywheel/data/record_*.csv

結果: fit_result.json と、記録ごとの実測 vs ロールアウト比較 fit_<record>.jpg
(いずれも最初の record と同じディレクトリ)。--model / --out / --no-plot で変更可。
同定の健全性チェックはシム既知真値で可能: sysid_record.py --armature 2e-4 --friction 0.01
で作った CSV をフィットして真値が戻るか見る。
"""

import argparse
import json
import os

import mujoco
import numpy as np
from mujoco import sysid

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
# <repo>/sysid/flywheel/scripts/ → 3 階層上がリポジトリルート
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", ".."))


def find_default_model() -> str:
    path = os.path.join(REPO_ROOT, "robot_file", "fly_wheel", "flywheel_sysid.xml")
    if os.path.exists(path):
        return path
    raise FileNotFoundError("flywheel_sysid.xml not found (pass --model)")


MJCF_KP = 30.0  # flywheel_sysid.xml の <position kp>
MJCF_KV = 0.2   # 同 kv


def _joint_modifier(attr: str):
    def modifier(spec: mujoco.MjSpec, param: sysid.Parameter):
        for j in spec.joints:
            if j.name == "wheel":
                setattr(j, attr, float(np.asarray(param.value).flat[0]))
                break
        return spec
    return modifier


def _gain_scale_modifier():
    """kp/kv を同率スケール (firmware の imp_kp/imp_kd 比は既知として保存)。

    実測の Kd/Kp 比 ≈ 1/144 は firmware 設定比 0.2/30 = 1/150 とほぼ一致しており、
    単位換算 (A/rad → N·m/rad、おそらく torq_const) が両ゲインに同率で掛かる
    という仮説に基づく。<position> は内部的に general actuator
    (gainprm[0]=kp, biasprm=[0,-kp,-kv]) なので 3 箇所を書き換える。
    """
    def modifier(spec: mujoco.MjSpec, param: sysid.Parameter):
        s = float(np.asarray(param.value).flat[0])
        for a in spec.actuators:
            if a.name == "wheel":
                a.gainprm[0] = MJCF_KP * s
                a.biasprm[1] = -MJCF_KP * s
                a.biasprm[2] = -MJCF_KV * s
                break
        return spec
    return modifier


def _tau_max_modifier():
    """アクチュエータ出力トルクの飽和 (forcerange)。"""
    def modifier(spec: mujoco.MjSpec, param: sysid.Parameter):
        tm = float(np.asarray(param.value).flat[0])
        for a in spec.actuators:
            if a.name == "wheel":
                a.forcerange = [-tm, tm]
                break
        return spec
    return modifier


def _torque_actuator(spec: mujoco.MjSpec) -> mujoco.MjSpec:
    """<position> アクチュエータを直接トルク (gain=1, bias なし) に変換する。

    torque モードの記録 (flywheel_sysid --mode torque) は cmd1 列が τ [N·m] で、
    firmware 側は kp_scale=kv_scale=0 の τ_FF のみ (台形プロファイル非経由) なので、
    モデル側も ctrl がそのままトルクになる形にする。
    """
    for a in spec.actuators:
        if a.name == "wheel":
            a.gainprm[0] = 1.0
            a.biasprm[0] = 0.0
            a.biasprm[1] = 0.0
            a.biasprm[2] = 0.0
            a.forcerange = [0.0, 0.0]  # 無制限 (励起は実機リミットよりずっと下)
            break
    return spec


def _torque_gain_modifier():
    """torque モード: 指令 τ → 実トルクのスケール (torq_const/gear 設定の誤差を吸収)。"""
    def modifier(spec: mujoco.MjSpec, param: sysid.Parameter):
        s = float(np.asarray(param.value).flat[0])
        for a in spec.actuators:
            if a.name == "wheel":
                a.gainprm[0] = s
                break
        return spec
    return modifier


def build_params_torque() -> sysid.ParameterDict:
    return sysid.ParameterDict({
        "kt_scale": sysid.Parameter(
            name="kt_scale", nominal=1.0, min_value=0.2, max_value=2.0,
            modifier=_torque_gain_modifier(),
        ),
        "armature": sysid.Parameter(
            name="armature", nominal=1e-3, min_value=1e-6, max_value=1e-2,
            modifier=_joint_modifier("armature"),
        ),
        "damping": sysid.Parameter(
            name="damping", nominal=1e-2, min_value=0.0, max_value=0.2,
            modifier=_joint_modifier("damping"),
        ),
        "frictionloss": sysid.Parameter(
            name="frictionloss", nominal=0.1, min_value=0.0, max_value=1.0,
            modifier=_joint_modifier("frictionloss"),
        ),
    })


def build_params() -> sysid.ParameterDict:
    return sysid.ParameterDict({
        # 実効 kp = 30*s [N·m/rad]。nominal 0.085 = torq_const (imp_kp が A/rad 仮説)
        "gain_scale": sysid.Parameter(
            name="gain_scale", nominal=0.085, min_value=0.01, max_value=2.0,
            modifier=_gain_scale_modifier(),
        ),
        "tau_max": sysid.Parameter(
            name="tau_max", nominal=0.4, min_value=0.05, max_value=5.0,
            modifier=_tau_max_modifier(),
        ),
        "armature": sysid.Parameter(
            name="armature", nominal=2e-4, min_value=1e-6, max_value=5e-3,
            modifier=_joint_modifier("armature"),
        ),
        "damping": sysid.Parameter(
            name="damping", nominal=1e-3, min_value=0.0, max_value=0.05,
            modifier=_joint_modifier("damping"),
        ),
        "frictionloss": sysid.Parameter(
            name="frictionloss", nominal=1e-2, min_value=0.0, max_value=0.5,
            modifier=_joint_modifier("frictionloss"),
        ),
    })


def rollout_fitted(spec: mujoco.MjSpec, csv_path: str, input_src: str = "cmd") -> tuple:
    """フィット済み spec で記録と同じ入力をロールアウトし (t, q, dq, cmd, q_sim, dq_sim) を返す。"""
    d = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    t, q, dq, cmd = d.T
    cmd = effective_control(csv_path, t, cmd, input_src)
    m = spec.compile()
    data = mujoco.MjData(m)
    data.qpos[0], data.qvel[0] = q[0], dq[0]
    sub = round((t[1] - t[0]) / m.opt.timestep)
    q_sim = np.empty(len(t))
    dq_sim = np.empty(len(t))
    for k in range(len(t)):
        q_sim[k], dq_sim[k] = data.qpos[0], data.qvel[0]
        data.ctrl[0] = cmd[k]
        for _ in range(sub):
            mujoco.mj_step(m, data)
    return t, q, dq, cmd, q_sim, dq_sim


def save_plot(csv_path: str, rollout, out_path: str):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t, q, dq, cmd, q_sim, dq_sim = rollout
    err = q_sim - q
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    axes[0].plot(t, cmd, "k--", lw=0.8, label="cmd")
    axes[0].plot(t, q, lw=0.8, label="real q")
    axes[0].plot(t, q_sim, lw=0.8, label="fit q")
    axes[0].set_ylabel("q [rad]")
    axes[0].legend(loc="upper right", ncol=3)
    axes[1].plot(t, dq, lw=0.8, label="real dq")
    axes[1].plot(t, dq_sim, lw=0.8, label="fit dq")
    axes[1].set_ylabel("dq [rad/s]")
    axes[1].legend(loc="upper right", ncol=2)
    axes[2].plot(t, err * 1e3, lw=0.8, color="tab:red")
    axes[2].set_ylabel("q error [mrad]")
    axes[2].set_xlabel("t [s]")
    fig.suptitle(f"{os.path.basename(csv_path)}  —  fit rms {err.std()*1e3:.1f} mrad, "
                 f"max {np.abs(err).max()*1e3:.1f} mrad")
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"wrote {out_path}  (rms {err.std()*1e3:.1f} mrad)")


def shape_trapezoid(cmd, dt, vel_limit, accel_limit):
    """firmware TrajProfile 位置モードの忠実移植 (ref/foctive lib/traj_profile.cc)。

    毎サンプル SetTargetPos(cmd[i]) → UpdatePosMode(dt) 相当。(pos_ref, vel_ref) を返す。
    firmware は制御タスク周期で回しているが、形状は a/v 制限が支配的なので
    1 kHz 離散化で実用上一致する (残差で検証)。
    """
    pos_cmd = float(cmd[0])
    vel_cmd = 0.0
    pos_out = np.empty_like(cmd)
    vel_out = np.empty_like(cmd)
    a = accel_limit
    vl = vel_limit
    for i in range(len(cmd)):
        target = float(cmd[i])
        dx = target - pos_cmd
        if a <= 0.0:
            # 加速度無制限: 速度制限のみ or 素通し
            if vl <= 0.0:
                pos_cmd, vel_cmd = target, 0.0
            else:
                v = vl if dx >= 0.0 else -vl
                if dx * (dx - v * dt) <= 0.0:
                    pos_cmd, vel_cmd = target, 0.0
                else:
                    vel_cmd = v
                    pos_cmd += v * dt
            pos_out[i], vel_out[i] = pos_cmd, vel_cmd
            continue

        # CalcPosModeAccel
        v0 = vel_cmd
        v0_abs = abs(v0)
        if vl > 0.0 and v0_abs > vl:
            accel = -a if v0 > 0.0 else a
        elif v0 * dx >= 0.0 and dx != 0.0:
            inv_2a = 1.0 / (2.0 * a)
            stop_distance = v0 * v0 * inv_2a
            dx_abs = abs(dx)
            inv_2dx = 1.0 / (2.0 * dx_abs)
            if dx_abs > stop_distance:
                v_next = v0_abs + a * dt
                dx_after = dx_abs - (v0_abs + v_next) * 0.5 * dt
                if dx_after < v_next * v_next * inv_2a:
                    decel = min(v0_abs * v0_abs * inv_2dx, a)
                    accel = -decel if v0 > 0.0 else decel
                elif vl <= 0.0 or v0_abs < vl:
                    accel = a if dx > 0.0 else -a
                else:
                    accel = 0.0
            else:
                decel = min(v0_abs * v0_abs * inv_2dx, a)
                accel = -decel if v0 > 0.0 else decel
        else:
            accel = -a if v0 > 0.0 else a

        vel_cmd = v0 + accel * dt
        if vl > 0.0:
            lo = min(abs(v0), abs(vel_cmd))
            hi = max(abs(v0), abs(vel_cmd))
            if lo < vl and hi > vl:
                accel = 0.0
                vel_cmd = vl if v0 >= 0.0 else -vl
        pos_cmd += (v0 + vel_cmd) * 0.5 * dt if accel != 0.0 else vel_cmd * dt

        vel_cross = min(v0, vel_cmd) <= 0.0 <= max(v0, vel_cmd)
        vel_near = abs(vel_cmd) < a * 0.5 * dt
        pos_near = abs(target - pos_cmd) <= abs(vel_cmd) * 10.0 * dt
        if (vel_cross or vel_near) and pos_near:
            vel_cmd = 0.0
        pos_out[i], vel_out[i] = pos_cmd, vel_cmd
    return pos_out, vel_out


def load_shaping_limits(csv_path: str):
    """record の meta から firmware の velocity_limit / accel_limit を読む (無ければ None)。"""
    meta_path = csv_path.replace(".csv", ".meta.json")
    if not os.path.exists(meta_path):
        return None
    with open(meta_path) as f:
        rb = json.load(f).get("readbacks", {})
    if "accel_limit" not in rb:
        return None
    return float(rb.get("velocity_limit", 0.0)), float(rb["accel_limit"])


def effective_control(csv_path: str, t, cmd, input_src: str):
    """モデルに与える実効 ctrl 列を作る。

    - input=measured: record_*_ext.csv の実測トルク
    - それ以外: meta の accel_limit > 0 なら firmware の台形プロファイルを再現し、
      kd 項の速度 FF を等価な位置オフセットに畳み込む:
        τ = kp(pos_ref−q) + kd(vel_ref−dq) = kp(ctrl−q) − kd·dq,
        ctrl = pos_ref + (kd/kp)·vel_ref   (kp,kd は同率スケールなので比は固定)
    """
    if input_src == "measured":
        ext = np.loadtxt(csv_path.replace(".csv", "_ext.csv"), delimiter=",", skiprows=1)
        return ext[:, 1]
    limits = load_shaping_limits(csv_path)
    if limits is None or limits[1] <= 0.0:
        return cmd
    vl, al = limits
    dt = float(t[1] - t[0])
    pos_ref, vel_ref = shape_trapezoid(cmd, dt, vl, al)
    print(f"  台形プロファイル適用 (vel_limit={vl:g}, accel_limit={al:g})")
    return pos_ref + (MJCF_KV / MJCF_KP) * vel_ref


def build_model_sequences(csv_path: str, model_path: str,
                          mode: str = "position",
                          input_src: str = "cmd",
                          tau_sensor: bool = False) -> sysid.ModelSequences:
    d = np.loadtxt(csv_path, delimiter=",", skiprows=1)
    t, q, dq, cmd = d.T
    print(f"{os.path.basename(csv_path)}: {len(t)} samples, {t[-1]:.1f} s, "
          f"|q|max {np.abs(q).max():.3f} rad")

    cmd = effective_control(csv_path, t, cmd, input_src)
    if input_src == "measured":
        print(f"  input=measured torque (|tau|max {np.abs(cmd).max():.2f} N·m)")

    spec = mujoco.MjSpec.from_file(model_path)
    if mode == "torque" or input_src == "measured":
        spec = _torque_actuator(spec)
    model = spec.compile()

    control = sysid.TimeSeries.from_control_names(
        times=t, data=cmd[:, None], model=model, names=["wheel"])
    sensor_cols = [q, dq]
    sensor_names = ["jpos_wheel", "jvel_wheel"]
    if tau_sensor:
        # 実測トルクを第3センサ (actuatorfrc) として残差に追加。閉ループロールアウトの
        # まま力も照合するので、飽和なし線形データのスケール縮退 (ゲイン/慣性/摩擦の
        # 同率スケール不定) が解ける。開ループ再生 (--input measured) と違い well-posed。
        ext_path = csv_path.replace(".csv", "_ext.csv")
        ext = np.loadtxt(ext_path, delimiter=",", skiprows=1)
        sensor_cols.append(ext[:, 1])
        sensor_names.append("jtau_wheel")
        print(f"  +tau sensor ({os.path.basename(ext_path)}, "
              f"|tau|max {np.abs(ext[:, 1]).max():.2f} N·m)")
    sensordata = sysid.TimeSeries.from_names(
        times=t, data=np.column_stack(sensor_cols), model=model,
        names=sensor_names)
    initial_state = sysid.create_initial_state(
        model=model, qpos=q[:1], qvel=dq[:1])

    name = os.path.splitext(os.path.basename(csv_path))[0]
    return sysid.ModelSequences(
        name=name, spec=spec, sequence_name=name,
        initial_state=initial_state, control=control, sensordata=sensordata)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("records", nargs="+", help="record_*.csv (t,q1,dq1,cmd1)")
    parser.add_argument("--model", default=None, help="SysID MJCF (default: auto-locate)")
    parser.add_argument("--optimizer", default="mujoco", choices=["scipy", "mujoco"])
    parser.add_argument("--out", default=None,
                        help="result JSON (default: fit_result.json next to the first record)")
    parser.add_argument("--no-plot", action="store_true",
                        help="フィット後の実測 vs ロールアウト比較 jpg を保存しない")
    parser.add_argument("--mode", choices=["position", "torque"], default="position",
                        help="記録モード (flywheel_sysid --mode と合わせる)。torque は "
                             "cmd1 列が τ [N·m] で、アクチュエータを直接トルクに差し替える")
    parser.add_argument("--tau-sensor", action="store_true",
                        help="record_*_ext.csv の実測トルクを第3センサとして残差に追加 "
                             "(閉ループのままスケール縮退を解く。飽和なしデータで推奨)")
    parser.add_argument("--input", dest="input_src", choices=["cmd", "measured"],
                        default="cmd",
                        help="measured: 指令の代わりに record_*_ext.csv の実測トルクを入力にする。"
                             "注意: 閉ループ (position モード) 記録に使うと開ループ再生になり "
                             "摩擦ドリフトで ill-posed (kt/armature が境界に張り付く)。"
                             "開ループな torque モード記録にのみ有効")
    args = parser.parse_args()

    model_path = args.model or find_default_model()
    print(f"model: {model_path} (mode={args.mode}, input={args.input_src})")

    sequences = [build_model_sequences(p, model_path, args.mode, args.input_src,
                                       tau_sensor=args.tau_sensor)
                 for p in args.records]
    use_torque_params = args.mode == "torque" or args.input_src == "measured"
    params = build_params_torque() if use_torque_params else build_params()

    sensor_weights = {"jpos_wheel": 1.0, "jvel_wheel": 1.0}
    if args.tau_sensor:
        sensor_weights["jtau_wheel"] = 1.0
    residual_fn = sysid.build_residual_fn(
        models_sequences=sequences,
        sensor_weights=sensor_weights,
    )

    print(f"optimizing ({args.optimizer}) ...")
    opt_params, opt_result = sysid.optimize(
        initial_params=params, residual_fn=residual_fn,
        optimizer=args.optimizer, verbose=True)

    print("\n=== fitted parameters ===")
    result = {"records": [os.path.basename(p) for p in args.records],
              "model": os.path.basename(model_path),
              "cost": float(getattr(opt_result, "cost", float("nan"))),
              "parameters": {}}
    for name, p in opt_params.items():
        val = float(np.asarray(p.value).flat[0])
        nom = float(np.asarray(p.nominal).flat[0])
        result["parameters"][name] = val
        print(f"  {name:14s} {nom:g} -> {val:.6g}")

    result["mode"] = args.mode
    result["input"] = args.input_src
    if not use_torque_params:
        s = result["parameters"]["gain_scale"]
        result["kp_eff_Nm_per_rad"] = MJCF_KP * s
        result["kd_eff_Nms_per_rad"] = MJCF_KV * s

    out = args.out or os.path.join(os.path.dirname(os.path.abspath(args.records[0])),
                                   "fit_result.json")
    with open(out, "w") as f:
        json.dump(result, f, indent=2)
    print(f"\nwrote {out}")
    if not use_torque_params:
        print(f"実効ゲイン: kp={MJCF_KP * s:.3f} N·m/rad, kd={MJCF_KV * s:.5f} N·m·s/rad "
              f"(MJCF 値 x {s:.4f}); tau_max={result['parameters']['tau_max']:.3f} N·m")
    else:
        print(f"kt_scale={result['parameters']['kt_scale']:.4f} "
              f"(1.0 = firmware の torq_const/gear 設定どおり)")
    print("MJCF: <joint name=\"wheel\" armature=\"{armature:.6g}\" damping=\"{damping:.6g}\" "
          "frictionloss=\"{frictionloss:.6g}\"/>".format(**result["parameters"]))

    if not args.no_plot:
        # フィット済みパラメータを適用した spec で各記録をロールアウトし比較図を保存
        spec = mujoco.MjSpec.from_file(model_path)
        if use_torque_params:
            spec = _torque_actuator(spec)
        for p in opt_params.values():
            spec = p.modifier(spec, p)
        for csv_path in args.records:
            name = os.path.splitext(os.path.basename(csv_path))[0]
            jpg = os.path.join(os.path.dirname(os.path.abspath(csv_path)), f"fit_{name}.jpg")
            save_plot(csv_path, rollout_fitted(spec, csv_path, args.input_src), jpg)


if __name__ == "__main__":
    main()
