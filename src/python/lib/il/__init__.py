"""模倣学習 (IL) パイプラインの共有部分。収録・変換・学習・配信・実行のどの段階も、ここの定義を使う。

    rsarm.py        RSARM の関節の並び・既定姿勢・TCP の順運動学 (観測の定義の一部)
    task.py         Task: 1 つのタスクが決めること (観測の項、行動の成分、policy_command への対応 …)
    tasks/          タスクの定義。tasks.get("push")
    demo.py         デモのファイル (demo_NNN.npz / demo_NNN_image.npz) を書く・読む、方策の周期のサンプルにする
    image.py        カメラ画像を方策の入力にする (縮小)
    protocol.py     方策サーバー (lerobot_ws/policy_server.py) との通信形式
    selftest.py     自己テスト: python -m lib.il.selftest

3 つの Python 環境から import される: ロボット側のノード (src/python/.venv、Python 3.11)、lerobot_ws、
Isaac Lab のコンテナ (rsarm_sim。このフォルダだけがマウントされる)。そのため:

- numpy だけで動くこと。cv2 は画像を扱う関数の中で import する (コンテナには無い)。
- パッケージ内は相対 import だけ。lib の他のモジュールは使わない。
- Python 3.11 で動く書き方にする。
"""
