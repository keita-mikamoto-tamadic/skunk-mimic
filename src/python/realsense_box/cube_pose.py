"""AprilCube の検出とカメラ外部パラメータ (realsense_box.py / calibrate.py 共用)。

検出は aprilcube (https://github.com/younghyopark/aprilcube): 見えている全面のタグ隅点を
1 回の PnP にまとめて解き、立方体中心の 6 自由度をカメラ座標で返す (机のタグも depth も不要)。

ただし 5 cm の立方体を 1 台のカメラで PnP すると、画面内の位置は 1 mm 以下で決まる一方、
奥行きは距離の 1 % 程度 (0.8 m で 7〜9 mm) ずれる。そこで奥行きは PnP から取らず、
「キューブは机の上に平らに置かれている」という拘束で決める:

  - 実行時 (locate_on_table):  未知数を机上の (x, y, yaw) の 3 つに絞り、タグ隅点の再投影誤差を最小化
  - キャリブ (solve_extrinsic): 既知点に置いた複数のキューブを 1 つの大きな既知物体とみなして
                                カメラ姿勢を解く (物差しが 5 cm の立方体から点間距離になる)

座標系: カメラは OpenCV 流儀 (x 右, y 下, z 前方)。p_base = R_base_cam @ p_cam + t_base_cam。
"""

import json
import math
import re
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
MAX_TILT_DEG = 20.0   # これ以上傾いていたら「机に平らに置かれている」とみなさない


def repo_path(rel: str) -> Path:
    p = Path(rel)
    return p if p.is_absolute() else REPO / p


# 箱の位置推定とキャリブが robot_config から使う値: 名前 → robot_config の中の場所 (どれもリポジトリルート相対のパス)
CFG_WHERE = {
    "cube_config": "motion_task.cube_config",          # 対象物 (aprilcube) の定義
    "calib_points": "device.camera.calib_points",      # キャリブ点の CSV
    "extrinsic": "device.camera.extrinsic",            # カメラの外部パラメータ (calibrate.py が書く)
}


def box_cfg(config: dict) -> dict:
    """robot_config (dict) から CFG_WHERE の値を集める。書かれていないものは入らない。"""
    found = {}
    for name, where in CFG_WHERE.items():
        value = config
        for key in where.split("."):
            value = value.get(key) if isinstance(value, dict) else None
        if value is not None:
            found[name] = value
    return found


def load_box_cfg(robot_config: str) -> dict:
    """robot_config のファイル (パス) → box_cfg。dataflow の外で動くキャリブ用。"""
    return box_cfg(json.loads(repo_path(robot_config).read_text()))


def cube_edge_m(cube_config: Path) -> float:
    dims = json.loads(Path(cube_config).read_text())["box_dims"]
    if max(dims) - min(dims) > 1e-6:
        raise ValueError(f"立方体でない box_dims は未対応: {dims}")
    return dims[0] / 1000.0


def load_calib_points(csv_path: Path) -> list[tuple[str, np.ndarray]]:
    """`name = Xmm, Ymm, Zmm` 形式の行を読む。座標はロボット基底、キューブ中心を机に投影した点。"""
    pat = re.compile(r"^\s*(\w+)\s*=\s*(-?[\d.]+)\s*mm\s*,\s*(-?[\d.]+)\s*mm\s*,\s*(-?[\d.]+)\s*mm")
    pts = []
    for line in Path(csv_path).read_text().splitlines():
        m = pat.match(line)
        if m:
            pts.append((m.group(1), np.array([float(v) for v in m.groups()[1:]]) / 1000.0))
    if len(pts) < 2:
        raise ValueError(f"{csv_path}: キャリブ点が 2 点以上必要 (読めたのは {len(pts)} 点)")
    if max(p[2] for _, p in pts) - min(p[2] for _, p in pts) > 1e-6:
        raise ValueError(f"{csv_path}: キャリブ点の z (机の高さ) が揃っていない")
    return pts


class CubeDetector:
    """aprilcube の薄いラッパ。detect() は 1 フレームの観測 dict か None を返す:

        p_cam       立方体中心 [m] (PnP。奥行きは粗い — 初期値として使う)
        R_cam_cube  立方体の姿勢 (PnP)
        corners     [(tag_id, 画素座標 4x2), ...]  実際に検出されたタグの隅点
    """

    def __init__(self, cube_config: Path, intrinsics: dict):
        import aprilcube
        import cv2
        from aprilcube.detect import build_tag_corner_map, load_cube_config
        self.cv2 = cv2
        self.K = np.array([[intrinsics["fx"], 0.0, intrinsics["cx"]],
                           [0.0, intrinsics["fy"], intrinsics["cy"]],
                           [0.0, 0.0, 1.0]])
        self.dist = np.asarray(intrinsics.get("dist", [0.0] * 5), dtype=np.float64)
        config, _ = load_cube_config(str(cube_config))
        # tag_id → 立方体座標での隅点 4x3 [m]
        self.corner_map = {i: c / 1000.0 for i, c in build_tag_corner_map(config).items()}
        # 隅点から自前で幾何を解くので、aprilcube の時系列フィルタ (予測値を返すことがある) は使わない
        self._det = aprilcube.detector(str(cube_config), self.K, dist_coeffs=self.dist,
                                       enable_filter=False)

    def _forget(self):
        # aprilcube は前フレームの姿勢を PnP の初期値にする追跡型 (0.3.1 の内部状態)。
        # キューブが大きく動いた直後は古い初期値に引きずられて解けなくなる
        for name in ("prev_rvec", "prev_tvec", "_prev_gray", "_prev_corners_2d", "_prev_corners_3d"):
            setattr(self._det, name, None)

    def detect(self, bgr: np.ndarray):
        r = self._det.process_frame(bgr, store_latest=False)
        if not r["success"] and r["detections"]:   # タグは見えているのに解けない → 追跡を捨てて解き直す
            self._forget()
            r = self._det.process_frame(bgr, store_latest=False)
        corners = [(int(i), np.asarray(c, dtype=float).reshape(4, 2))
                   for i, c in r["detections"] if int(i) in self.corner_map]
        if not r["success"] or not corners:
            return None
        R, _ = self.cv2.Rodrigues(r["rvec"])
        return {"p_cam": np.asarray(r["tvec"], dtype=float).reshape(3) / 1000.0,
                "R_cam_cube": R, "corners": corners}

    def project(self, pts_cam: np.ndarray) -> np.ndarray:
        """カメラ座標の点 (N,3) → 画素 (N,2)。歪み込み。"""
        px, _ = self.cv2.projectPoints(pts_cam.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                                       self.K, self.dist)
        return px.reshape(-1, 2)


# ---- 幾何 ---------------------------------------------------------------------------------

def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rodrigues(w: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * K @ K


def _snap_upright(R_base_cube: np.ndarray):
    """いちばん鉛直に近い立方体軸をちょうど ±z に合わせた姿勢と、合わせる前の傾き [deg]。"""
    k = int(np.argmax(np.abs(R_base_cube[2, :])))
    a = math.copysign(1.0, R_base_cube[2, k]) * R_base_cube[:, k]     # ≈ +z
    tilt = math.degrees(math.acos(np.clip(a[2], -1.0, 1.0)))
    axis = np.cross(a, [0.0, 0.0, 1.0])
    s = np.linalg.norm(axis)
    R_align = _rodrigues(axis / s * math.asin(min(s, 1.0))) if s > 1e-12 else np.eye(3)
    return R_align @ R_base_cube, tilt


def _least_squares(fun, x0, iters: int = 15):
    """小規模な Levenberg–Marquardt (数値ヤコビアン)。未知数は高々十数個。"""
    x = np.asarray(x0, dtype=float)
    r = fun(x)
    cost, lam = r @ r, 1e-3
    for _ in range(iters):
        J = np.empty((r.size, x.size))
        for j in range(x.size):
            dx = np.zeros_like(x)
            dx[j] = 1e-6
            J[:, j] = (fun(x + dx) - r) / 1e-6
        A, g = J.T @ J, J.T @ r
        step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), -g)
        r_new = fun(x + step)
        if r_new @ r_new < cost:
            x, r, cost, lam = x + step, r_new, r_new @ r_new, lam * 0.3
            if np.linalg.norm(step) < 1e-9:
                break
        else:
            lam *= 10.0
    return x, r


def _reproj(det: CubeDetector, corners, R_bc, t_bc, center, R_base_cube) -> np.ndarray:
    """机上のキューブ (center, R_base_cube) を外部パラメータ (R_bc, t_bc) で見たときの再投影残差 [px]。"""
    obj = np.vstack([det.corner_map[i] for i, _ in corners])
    pts_cam = ((obj @ R_base_cube.T) + center - t_bc) @ R_bc
    return (det.project(pts_cam) - np.vstack([c for _, c in corners])).ravel()


def locate_on_table(det: CubeDetector, obs: dict, R_bc, t_bc, z_center: float):
    """机上に平らに置かれたキューブの (x, y, yaw) をタグ隅点から解く。

    戻り値 (p_base [m], yaw [rad], on_table)。大きく傾いている (持ち上げられた・倒れかけ) ときは
    拘束が成り立たないので PnP の値をそのまま返し、on_table=False。
    """
    S, tilt = _snap_upright(R_bc @ obs["R_cam_cube"])
    if tilt > MAX_TILT_DEG:
        p = R_bc @ obs["p_cam"] + t_bc
        return p, cube_yaw(R_bc @ obs["R_cam_cube"]), False
    # 初期値: キューブ中心への視線と平面 z = z_center の交点 (PnP の奥行きを使わない)
    d = R_bc @ obs["p_cam"]
    xy0 = (t_bc + d * ((z_center - t_bc[2]) / d[2]))[:2]

    def resid(x):
        return _reproj(det, obs["corners"], R_bc, t_bc,
                       np.array([x[0], x[1], z_center]), _rot_z(x[2]) @ S)

    x, _ = _least_squares(resid, [xy0[0], xy0[1], 0.0], iters=6)
    return np.array([x[0], x[1], z_center]), cube_yaw(_rot_z(x[2]) @ S), True


def _up_axis_cam(obs, baselines) -> np.ndarray:
    """机の法線 (基底 +z) のカメラ座標での向き (初期値用)。

    机に平らに置いたキューブは必ずどれかの軸が鉛直なので、全観測に共通し、キャリブ点を結ぶ
    線 (水平) に直交し、カメラ側を向く立方体軸がそれ。どの面を上にして置いてもよい。
    """
    c_mean = np.mean([o["p_cam"] for o in obs], axis=0)
    best, best_score = None, 1e9
    R0 = obs[0]["R_cam_cube"]
    for k in range(3):
        for sign in (1.0, -1.0):
            cand = sign * R0[:, k]
            members = [cand]
            for o in obs[1:]:
                dots = o["R_cam_cube"].T @ cand
                j = int(np.argmax(np.abs(dots)))
                if abs(dots[j]) < math.cos(math.radians(10.0)):
                    members = None
                    break
                members.append(math.copysign(1.0, dots[j]) * o["R_cam_cube"][:, j])
            if members is None:
                continue
            n = np.mean(members, axis=0)
            n /= np.linalg.norm(n)
            if n @ -c_mean <= 0.0:                      # カメラは机の上側にある
                continue
            score = max(abs(n @ d) for d in baselines)
            if score < best_score:
                best, best_score = n, score
    if best is None or best_score > 0.2:
        raise ValueError("机の法線を決められない: キューブが平らに置かれていないか、検出が不安定")
    return best


def solve_extrinsic(det: CubeDetector, obs, table_points, edge: float) -> dict:
    """既知点に置いたキューブの観測からカメラ外部パラメータを解く。

    obs:          各キャリブ点での観測 (CubeDetector.detect の戻り値。順序は table_points と同じ)
    table_points: [xyz [m], ...]  キューブ中心を机に投影した点 (ロボット基底)
    edge:         立方体の一辺 [m]

    ① PnP の中心と机の法線から粗い初期値 (Kabsch)
    ② 「各キューブは既知点の上に平らに置かれ、未知なのは机上の向きだけ」として、全タグ隅点の
       再投影誤差をカメラ姿勢 6 + 各キューブの向きについて最小化
    """
    if len(obs) != len(table_points) or len(obs) < 2:
        raise ValueError("観測とキャリブ点は同数で 2 点以上必要")
    c = np.array([o["p_cam"] for o in obs])
    b = np.array(table_points, dtype=float) + np.array([0.0, 0.0, edge / 2.0])
    n_pts = len(b)
    pairs = [(i, j) for i in range(n_pts) for j in range(i + 1, n_pts)]
    n = _up_axis_cam(obs, [(c[j] - c[i]) / np.linalg.norm(c[j] - c[i]) for i, j in pairs])

    # ① 初期値
    c0, b0 = c.mean(axis=0), b.mean(axis=0)
    w = max(np.linalg.norm(b[j] - b[i]) for i, j in pairs)
    U, _, Vt = np.linalg.svd(np.vstack([c - c0, w * n]).T @ np.vstack([b - b0, [0.0, 0.0, w]]))
    R0 = Vt.T @ np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    t0 = b0 - R0 @ c0
    S = [_snap_upright(R0 @ o["R_cam_cube"])[0] for o in obs]

    # ② 再投影誤差の最小化。x = [回転の微小変化 3, 並進 3, 各キューブの向き n_pts]
    def resid(x):
        R = _rodrigues(x[:3]) @ R0
        return np.concatenate([
            _reproj(det, o["corners"], R, x[3:6], b[i], _rot_z(x[6 + i]) @ S[i])
            for i, o in enumerate(obs)])

    x, r = _least_squares(resid, np.concatenate([np.zeros(3), t0, np.zeros(n_pts)]), iters=30)
    R, t = _rodrigues(x[:3]) @ R0, x[3:6]
    # キャリブ点が一直線 (2 点) だと、その線まわりのカメラの回転は 5 cm の立方体だけで決まり弱い
    spread = b[:, :2] - b[:, :2].mean(axis=0)
    sv = np.linalg.svd(spread, compute_uv=False)
    return {
        "R_base_cam": R, "t_base_cam": t,
        "table_z": float(table_points[0][2]),
        "reproj_rms_px": float(np.sqrt(np.mean(r ** 2))),
        "n_corners": int(r.size // 2),
        "points_spread_mm": [float(v * 1000.0) for v in sv],   # [主方向, それに直交する方向]
    }


def cube_yaw(R_base_cube: np.ndarray) -> float:
    """机上のキューブの向き [rad]: いちばん水平な立方体軸の方位。正方形なので mod π/2 の意味しか
    無く、どの軸が選ばれるかはフレームごとに入れ替わるので、[-π/4, π/4) に畳んで返す。"""
    k = int(np.argmin(np.abs(R_base_cube[2, :])))
    yaw = math.atan2(R_base_cube[1, k], R_base_cube[0, k])
    return (yaw + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0
