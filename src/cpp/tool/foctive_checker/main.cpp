// foctive_checker: FOCTIVE をロボット (dora) の外から 1 軸ずつ確かめるための実行ファイル。
//
//   scripts/foctive_checker_gui (Python の GUI) ⇄ 標準入出力の JSON ⇄ foctive_checker ⇄ CAN
//
// CAN とプロトコルは device_control_manager と同じ FoctiveCanDriver をそのまま使う
// (プロトコルをここに書き写さない)。dora にも arrow にも依存しない。
//
// 使い方: foctive_checker [--period-ms N] <canX> [<canY> ...]
//
// 入力 (標準入力、1 行 1 つの JSON)。"seq" を付けた要求には同じ seq の reply が 1 つ返る:
//   {"op":"nodes","seq":1,"ids":[1,2]}      対象のデバイス ID を決める。全チャンネルに Idle を送り、
//                                           応答のあったチャンネルに割り当てる (問い合わせた軸はサーボ OFF になる)
//   {"op":"ref","seq":2,"axis":0,"ref":{"motor_state":7,"ref_val":0,...}}   軸の指令 ("axis":"all" で全軸)
//   {"op":"off","seq":3}                    全軸 OFF (次の周期を待たずに送る)
//   {"op":"settings","seq":4,"axis":0,"cmd":104,"index":10,"value":0}       設定モード (cmd は FOCTIVE の
//                                           SettingsCmd。value は uint32 の生ビット)
//   {"op":"capture","seq":5,"axis":0,"channel":1,"num_samples":400,"cur_d":0,"cur_q":1.0}
//   {"op":"quit"}                           全軸 OFF を送って終了 (標準入力が閉じたとき・SIGINT / SIGTERM も同じ)
//
// 出力 (標準出力、1 行 1 つの JSON):
//   {"ev":"hello","channels":[...],"period_ms":10}   起動完了
//   {"ev":"fatal","error":"..."}                     起動できない (終了コード 2)
//   {"ev":"status","axes":[{...}]}                   毎周期の状態
//   {"ev":"busy","seq":4}                            時間のかかる処理に入った (終わるまで周期処理は止まる)
//   {"ev":"forced_off","axis":0,"device_id":1}       応答が途絶えた軸の指令を OFF に戻した
//   {"ev":"reply","seq":4,"ok":true,...}
//
// ドライバは標準出力へ直接 printf する (パラメータの一覧) ので、起動時に標準出力を退避して
// JSON 専用にし、fd 1 は標準エラーへ向ける。

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "driver/foctive_can_driver.hpp"
#include "driver/socket_can_comm.hpp"
#include "lib/vendor/nlohmann/json.hpp"

using json = nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace {

// ---- 定数 ---------------------------------------------------------------
constexpr int kDefaultPeriodMs = 10;      // 周期 (以前の FOCTIVE 単体テスト用 dataflow の tick と同じ)
constexpr int kReceiveWindowMs = 5;       // 1 周期の受信待ち (全チャンネル共有。各チャンネル最低 1 ms)
constexpr int kSilentLimitMs = 100;       // これだけ応答が無い軸は途絶とみなし、指令を OFF に戻す
constexpr int kListenBeforeSendMs = 100;  // 起動時、送信する前に他の送り手がいないかを聞く時間
constexpr int kProbeTries = 3;            // ノードの問い合わせ回数
constexpr int kProbeWaitMs = 20;          // 問い合わせ 1 回の応答待ち
constexpr size_t kMaxNodes = 32;
constexpr int kMaxDeviceId = 63;          // CAN ID の device bit は 6 bit
constexpr size_t kCaptureCapacity =
    sizeof(CaptureResult::data) / sizeof(CaptureResult::data[0]);

// 設定モードの待ち時間 [ms]。device_control_manager と同じ値
// (根拠は src/cpp/node/device_control_manager/main.cpp の settings_request の処理)
constexpr int kTimeoutCalibMs = 30000;
constexpr int kTimeoutFrictionCalibMs = 60000;
constexpr int kTimeoutPosOffsetMs = 50;
constexpr int kTimeoutReadMs = 10;
constexpr int kTimeoutReadAllMs = 100;
constexpr int kTimeoutWriteMs = 10;
constexpr int kTimeoutSaveMs = 200;
constexpr int kTimeoutLoadDefaultMs = 100;
constexpr int kTimeoutCaptureMs = 2000;

// SIGINT / SIGTERM: 終了を予約する。ドライバの受信待ち (poll) はシグナルで戻るが、待ちに入る
// 直前に届いたシグナルでは戻らない。取りこぼさないよう、以後は 10 ms ごとの SIGALRM で
// 待ちを起こし続ける (キャリブの完了待ちの最中でも、すぐ全軸 OFF を送って終了できる)。
volatile sig_atomic_t g_stop = 0;
void OnSignal(int) {
  g_stop = 1;
  struct itimerval kick{};
  kick.it_interval.tv_usec = 10000;
  kick.it_value.tv_usec = 10000;
  ::setitimer(ITIMER_REAL, &kick, nullptr);
}
void OnKick(int) {}

// ---- JSON 出力 ----------------------------------------------------------
FILE* g_out = nullptr;   // 退避した標準出力 (JSON 専用)
bool g_out_failed = false;

void Emit(const json& j) {
  if (g_out_failed) return;
  const std::string line = j.dump(-1, ' ', false, json::error_handler_t::replace);
  if (std::fputs(line.c_str(), g_out) < 0 || std::fputc('\n', g_out) < 0 ||
      std::fflush(g_out) != 0) {
    g_out_failed = true;   // 読み手 (GUI) がいなくなった → 終了へ
  }
}

void Reply(const json& req, bool ok, json extra = json::object()) {
  if (!req.contains("seq")) return;
  extra["ev"] = "reply";
  extra["seq"] = req["seq"];
  extra["ok"] = ok;
  Emit(extra);
}

void ReplyError(const json& req, const std::string& error) {
  std::fprintf(stderr, "foctive_checker: %s\n", error.c_str());
  Reply(req, false, {{"error", error}});
}

AxisRef OffRef() {
  AxisRef ref{};
  ref.motor_state = MotorState::OFF;
  return ref;
}

// ---- 対象のノードとチャンネル ---------------------------------------------
struct Node {
  int device_id = 0;
  int channel = -1;             // チャンネルの番号。-1 = どのチャンネルからも応答が無かった
  AxisRef ref = OffRef();       // 今の指令
  AxisAct act{};                // 直近の正常な応答
  bool alive = false;           // 直近 kSilentLimitMs の間に応答があった
  Clock::time_point last_seen{};
};

struct Channel {
  std::string ifname;
  std::unique_ptr<FoctiveCanDriver> driver;  // このチャンネルに割り当てたノードが無ければ空
  std::vector<AxisConfig> axes;              // ドライバへ渡す軸 (device_id だけが使われる)
  std::vector<size_t> node_index;            // axes[j] が全体の何番目のノードか
  std::vector<AxisRef> cmd_buf;
};

AxisConfig MakeAxis(int device_id, int channel) {
  AxisConfig ax{};
  ax.name = "dev" + std::to_string(device_id);
  ax.device_id = device_id;
  ax.comm_ch = channel;
  ax.motdir = 1;
  return ax;
}

class Checker {
 public:
  Checker(std::vector<std::string> ifnames, int period_ms) : period_ms_(period_ms) {
    for (auto& name : ifnames) {
      Channel ch;
      ch.ifname = std::move(name);
      channels_.push_back(std::move(ch));
    }
  }

  int period_ms() const { return period_ms_; }

  // 送信する前に各チャンネルを聞き、他の送り手 (DCM や別の checker) がいれば理由を返す。
  // FOCTIVE は指令への応答しか送らないので、何か流れていれば誰かが指令を出している。
  std::string ListenBeforeSend() {
    for (const auto& ch : channels_) {
      SocketCanComm comm;
      if (!comm.Open(ch.ifname)) {
        return ch.ifname + " を開けません (インターフェースが無いか UP していない)";
      }
      uint32_t can_id = 0;
      uint8_t data[64];
      size_t len = 0;
      if (comm.ReceiveAnyFrame(&can_id, data, &len, kListenBeforeSendMs)) {
        char id_text[16];
        std::snprintf(id_text, sizeof(id_text), "0x%03X", can_id);
        return ch.ifname + " に他の送り手がいます (CAN ID " + id_text +
               " を受信)。dataflow や別の foctive_checker を止めてから起動してください";
      }
    }
    return "";
  }

  // ---- 周期処理: 指令 (変わっていなければ直前のフレーム) を送り、状態を受ける ----
  void Tick() {
    const auto t0 = Clock::now();
    for (auto& ch : channels_) {
      if (!ch.driver) continue;
      if (dirty_) {
        for (size_t j = 0; j < ch.axes.size(); ++j) ch.cmd_buf[j] = nodes_[ch.node_index[j]].ref;
        ch.driver->SendCommands(ch.cmd_buf, ch.axes);
      } else {
        ch.driver->SendQueries(ch.axes);
      }
    }
    dirty_ = false;

    const auto rx_deadline = t0 + std::chrono::milliseconds(kReceiveWindowMs);
    for (auto& ch : channels_) {
      if (!ch.driver) continue;
      long remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
          rx_deadline - Clock::now()).count();
      if (remaining_ms < 1) remaining_ms = 1;
      const auto part = ch.driver->ReceiveStatus(ch.axes, static_cast<int>(remaining_ms));
      const auto now = Clock::now();
      for (size_t j = 0; j < ch.axes.size(); ++j) {
        Node& node = nodes_[ch.node_index[j]];
        if (part[j].fault != MotorDriver::kFaultNoResponse) {
          node.act = part[j];
          node.alive = true;
          node.last_seen = now;
        }
      }
    }

    // 途絶の判定。数周期の取りこぼしは直前の値のまま見せ、kSilentLimitMs 続いたら途絶にする。
    // 途絶した軸に指令が残っていると、復帰した瞬間にその指令で動き出すので OFF に戻す。
    const auto now = Clock::now();
    for (size_t i = 0; i < nodes_.size(); ++i) {
      Node& node = nodes_[i];
      if (node.channel < 0 || !node.alive) continue;
      if (now - node.last_seen < std::chrono::milliseconds(kSilentLimitMs)) continue;
      node.alive = false;
      node.act = AxisAct{};
      if (node.ref.motor_state != MotorState::OFF) {
        node.ref = OffRef();
        dirty_ = true;
        Emit({{"ev", "forced_off"}, {"axis", i}, {"device_id", node.device_id}});
        std::fprintf(stderr, "foctive_checker: device %d が応答しないので指令を OFF に戻した\n",
                     node.device_id);
      }
    }
    EmitStatus();
  }

  // ---- 要求の処理 ---------------------------------------------------------
  // false を返したら終了 (quit)
  bool Handle(const json& req) {
    const std::string op = req.value("op", "");
    if (op == "quit") return false;
    if (op == "nodes") {
      SetNodes(req);
    } else if (op == "ref") {
      SetRef(req);
    } else if (op == "off") {
      AllOff();
      Reply(req, true);
    } else if (op == "settings") {
      Settings(req);
    } else if (op == "capture") {
      Capture(req);
    } else {
      ReplyError(req, "unknown op: " + op);
    }
    return true;
  }

  // 全軸 OFF を今すぐ送る (指令も OFF にする)
  void AllOff() {
    for (auto& node : nodes_) node.ref = OffRef();
    dirty_ = true;
    for (auto& ch : channels_) {
      if (ch.driver) ch.driver->SendAllOff(ch.axes);
    }
  }

  // 終了時: 全軸 OFF を 2 回送る (送信キューが詰まっていて 1 回目が捨てられた場合に備える)
  void Shutdown() {
    AllOff();
    for (auto& ch : channels_) {
      if (ch.driver) ch.driver->ReceiveStatus(ch.axes, kReceiveWindowMs);
    }
    AllOff();
  }

 private:
  // ノードの指定: ids を全チャンネルに問い合わせ、応答のあったチャンネルに割り当てる。
  // 応答を得るには何かフレームを送るしかないので Idle を送る → 問い合わせた軸はサーボ OFF になる。
  void SetNodes(const json& req) {
    if (!req.contains("ids") || !req["ids"].is_array()) {
      ReplyError(req, "ids (デバイス ID の配列) が要ります");
      return;
    }
    std::vector<int> ids;
    std::set<int> seen;
    for (const auto& v : req["ids"]) {
      if (!v.is_number_integer()) {
        ReplyError(req, "デバイス ID は整数で指定してください");
        return;
      }
      const int id = v.get<int>();
      if (id < 0 || id > kMaxDeviceId) {
        ReplyError(req, "デバイス ID は 0〜63: " + std::to_string(id));
        return;
      }
      if (!seen.insert(id).second) {
        ReplyError(req, "デバイス ID が重複しています: " + std::to_string(id));
        return;
      }
      ids.push_back(id);
    }
    if (ids.size() > kMaxNodes) {
      ReplyError(req, "ノードは " + std::to_string(kMaxNodes) + " 個まで");
      return;
    }

    // 今のノードは OFF にしてから作り直す (ドライバは最初の受信で対象の ID を固定するため)
    AllOff();
    for (auto& ch : channels_) {
      ch.driver.reset();
      ch.axes.clear();
      ch.node_index.clear();
      ch.cmd_buf.clear();
    }
    nodes_.clear();
    for (int id : ids) {
      Node node;
      node.device_id = id;
      nodes_.push_back(node);
    }
    Emit({{"ev", "busy"}, {"seq", req.value("seq", json(nullptr))}});

    json warnings = json::array();
    for (size_t c = 0; c < channels_.size(); ++c) {
      // まだ見つかっていない ID を、このチャンネルに問い合わせる
      std::vector<AxisConfig> probe_axes;
      std::vector<size_t> probe_index;
      for (size_t i = 0; i < nodes_.size(); ++i) {
        if (nodes_[i].channel >= 0) continue;
        probe_axes.push_back(MakeAxis(nodes_[i].device_id, static_cast<int>(c)));
        probe_index.push_back(i);
      }
      if (probe_axes.empty()) break;
      FoctiveCanDriver probe;
      if (!probe.Open(channels_[c].ifname)) {
        warnings.push_back(channels_[c].ifname + " を開けません");
        continue;
      }
      for (int n = 0; n < kProbeTries; ++n) {
        probe.SendQueries(probe_axes);   // 指令を送っていないドライバの SendQueries は Idle
        const auto acts = probe.ReceiveStatus(probe_axes, kProbeWaitMs);
        bool all = true;
        for (size_t j = 0; j < probe_axes.size(); ++j) {
          if (acts[j].fault != MotorDriver::kFaultNoResponse) {
            Node& node = nodes_[probe_index[j]];
            node.channel = static_cast<int>(c);
            node.act = acts[j];
            node.alive = true;
            node.last_seen = Clock::now();
          } else if (nodes_[probe_index[j]].channel < 0) {
            all = false;
          }
        }
        if (all) break;
      }
    }

    // 割り当てたノードでチャンネルごとのドライバを作る
    for (size_t i = 0; i < nodes_.size(); ++i) {
      const int c = nodes_[i].channel;
      if (c < 0) continue;
      channels_[c].axes.push_back(MakeAxis(nodes_[i].device_id, c));
      channels_[c].node_index.push_back(i);
    }
    for (auto& ch : channels_) {
      if (ch.axes.empty()) continue;
      ch.cmd_buf.assign(ch.axes.size(), OffRef());
      ch.driver = std::make_unique<FoctiveCanDriver>();
      if (!ch.driver->Open(ch.ifname)) {
        warnings.push_back(ch.ifname + " を開けません");
        for (size_t i : ch.node_index) nodes_[i].channel = -1;
        ch.driver.reset();
        ch.axes.clear();
        ch.node_index.clear();
        ch.cmd_buf.clear();
      }
    }
    dirty_ = true;
    next_tick_reset_ = true;

    json list = json::array();
    for (const auto& node : nodes_) {
      list.push_back({{"device_id", node.device_id},
                      {"channel", node.channel},
                      {"ifname", node.channel >= 0 ? json(channels_[node.channel].ifname)
                                                   : json(nullptr)}});
    }
    Reply(req, true, {{"nodes", list}, {"warnings", warnings}});
  }

  // "axis" を番号にする。だめなら reply を返して -1
  int AxisOf(const json& req) {
    if (!req.contains("axis") || !req["axis"].is_number_integer()) {
      ReplyError(req, "axis (ノードの番号) が要ります");
      return -1;
    }
    const long axis = req["axis"].get<long>();
    if (axis < 0 || axis >= static_cast<long>(nodes_.size())) {
      ReplyError(req, "axis は 0〜" + std::to_string(static_cast<long>(nodes_.size()) - 1) + ": " +
                          std::to_string(axis));
      return -1;
    }
    return static_cast<int>(axis);
  }

  void SetRef(const json& req) {
    const bool all = req.contains("axis") && req["axis"].is_string() && req["axis"] == "all";
    int axis = -1;
    if (!all) {
      axis = AxisOf(req);
      if (axis < 0) return;
    }
    if (!req.contains("ref") || !req["ref"].is_object()) {
      ReplyError(req, "ref (指令) が要ります");
      return;
    }
    const json& r = req["ref"];
    AxisRef ref{};
    const int state = r.value("motor_state", -1);
    if (state < 0 || state > static_cast<int>(MotorState::PURE_IMPEDANCE)) {
      ReplyError(req, "motor_state が範囲外: " + std::to_string(state));
      return;
    }
    ref.motor_state = static_cast<MotorState>(state);
    struct Field { const char* name; double AxisRef::* member; };
    static const Field kFields[] = {
        {"ref_val", &AxisRef::ref_val},       {"ref_val_1", &AxisRef::ref_val_1},
        {"ref_val_2", &AxisRef::ref_val_2},   {"kp_scale", &AxisRef::kp_scale},
        {"kv_scale", &AxisRef::kv_scale},     {"velocity_limit", &AxisRef::velocity_limit},
        {"accel_limit", &AxisRef::accel_limit}, {"torque_limit", &AxisRef::torque_limit},
    };
    for (const auto& f : kFields) {
      if (!r.contains(f.name)) continue;
      if (!r[f.name].is_number()) {
        ReplyError(req, std::string(f.name) + " は数値で指定してください");
        return;
      }
      const double v = r[f.name].get<double>();
      if (!std::isfinite(v)) {
        ReplyError(req, std::string(f.name) + " が有限の値ではありません");
        return;
      }
      ref.*(f.member) = v;
    }
    for (size_t i = 0; i < nodes_.size(); ++i) {
      if (!all && static_cast<int>(i) != axis) continue;
      // 応答の無い軸には OFF 以外を載せない (繋がった瞬間に動き出さないように)
      if (ref.motor_state != MotorState::OFF && !nodes_[i].alive) {
        if (!all) {
          ReplyError(req, "device " + std::to_string(nodes_[i].device_id) +
                              " は応答していないので指令を送れません");
          return;
        }
        continue;
      }
      nodes_[i].ref = ref;
    }
    dirty_ = true;
    Reply(req, true);
  }

  // 設定・キャプチャを始めてよいか。だめなら reply を返して nullptr。
  // FOCTIVE は設定フレームをサーボ OFF として扱うので、全軸 OFF のときだけ受ける。
  FoctiveCanDriver* BeginBlocking(const json& req, int axis) {
    for (const auto& node : nodes_) {
      if (node.ref.motor_state != MotorState::OFF) {
        ReplyError(req, "サーボ中は実行できません (先に全軸 OFF)");
        return nullptr;
      }
    }
    const Node& node = nodes_[axis];
    if (node.channel < 0) {
      ReplyError(req, "device " + std::to_string(node.device_id) + " はどのチャンネルにも見つかっていません");
      return nullptr;
    }
    Emit({{"ev", "busy"}, {"seq", req.value("seq", json(nullptr))}});
    // 直前に必ず 1 周期ぶん送受信する。ファームは同じ設定コマンドの連続を Idle が挟まるまで
    // 無視するので、ここで全軸へ Idle を送る (dirty_ なら OFF の指令、そうでなければ直前の Idle)。
    // 受信バッファに残った状態応答もここで読み捨てられる。
    Tick();
    if (g_stop) {
      ReplyError(req, "終了処理中");
      return nullptr;
    }
    return channels_[node.channel].driver.get();
  }

  void Settings(const json& req) {
    const int axis = AxisOf(req);
    if (axis < 0) return;
    const int cmd = req.value("cmd", -1);
    const int index = req.value("index", 0);
    const uint32_t value = req.value("value", static_cast<uint32_t>(0));
    switch (cmd) {
      case 1: case 3: case 100: case 101: case 102: case 103: case 104:
      case 110: case 111: case 112:
        break;
      default:
        ReplyError(req, "未対応の cmd: " + std::to_string(cmd));
        return;
    }
    if ((cmd == 103 || cmd == 104) && (index < 0 || index >= Foctive::kParamNum)) {
      ReplyError(req, "index が範囲外: " + std::to_string(index));
      return;
    }
    if (cmd == 103 && index == Foctive::kElecAngleOfs) {
      ReplyError(req, "LUT (elec_angle_ofs) は書き込めません");
      return;
    }
    FoctiveCanDriver* driver = BeginBlocking(req, axis);
    if (!driver) return;
    const int dev = nodes_[axis].device_id;

    bool ok = false;
    uint32_t out_value = 0, out_old = 0;
    json extra = {{"cmd", cmd}, {"index", index}, {"device_id", dev}};
    // 以下の呼び出しと待ち時間は device_control_manager の settings_request の処理と同じ
    switch (cmd) {
      case 1: {   // 電気角キャリブ (value = volt_d の float ビット)。応答 = 完了時の機械角
        float volt_d, pos = 0;
        std::memcpy(&volt_d, &value, 4);
        ok = driver->Calibrate(dev, volt_d, &pos, kTimeoutCalibMs);
        std::memcpy(&out_value, &pos, 4);
        break;
      }
      case 3:     // 摩擦キャリブ (推定値は応答に載らないので、上位は完了後に 102 で読み直す)
        ok = driver->FrictionCalibrate(dev, kTimeoutFrictionCalibMs);
        break;
      case 110: { // 現在位置を任意の値に (value = 目標位置の float ビット)。応答 = 適用したオフセット
        float target, offset = 0;
        std::memcpy(&target, &value, 4);
        ok = driver->AnyValPosOffset(dev, target, &offset, kTimeoutPosOffsetMs);
        std::memcpy(&out_value, &offset, 4);
        break;
      }
      case 111:   // 現在位置を pos_out_mx / pos_out_mn に (値はファームのパラメータ)
      case 112: {
        float offset = 0;
        ok = driver->PosOutOffset(dev, cmd == 111, &offset, kTimeoutPosOffsetMs);
        std::memcpy(&out_value, &offset, 4);
        break;
      }
      case 104: {
        uint8_t val[4] = {0};
        ok = driver->ReadParam(dev, index, val, kTimeoutReadMs);
        std::memcpy(&out_value, val, 4);
        break;
      }
      case 103: {
        uint8_t oldval[4] = {0}, newval[4] = {0};
        ok = driver->WriteParam(dev, index, reinterpret_cast<const uint8_t*>(&value),
                                oldval, newval, kTimeoutWriteMs);
        std::memcpy(&out_value, newval, 4);
        std::memcpy(&out_old, oldval, 4);
        break;
      }
      case 100:
        ok = driver->SaveAllParams(dev, kTimeoutSaveMs);
        break;
      case 102:
      case 101: {  // 全パラメータ: ParamScalars (axis_data.json から生成) の生バイトを 16 進で返す
        ParamScalars dump{};
        ok = cmd == 102
                 ? driver->ReadAllParams(dev, reinterpret_cast<uint8_t*>(&dump), kTimeoutReadAllMs)
                 : driver->LoadDefaultParams(dev, reinterpret_cast<uint8_t*>(&dump),
                                             kTimeoutLoadDefaultMs);
        if (ok) extra["dump"] = Hex(reinterpret_cast<const uint8_t*>(&dump), sizeof(dump));
        break;
      }
    }
    extra["value"] = out_value;
    extra["old_value"] = out_old;
    next_tick_reset_ = true;
    Reply(req, ok, extra);
  }

  // RAM キャプチャ (電流ステップ応答)。ドライバが開始 → 全点読み出し → Idle まで行う
  void Capture(const json& req) {
    const int axis = AxisOf(req);
    if (axis < 0) return;
    const int channel = req.value("channel", -1);
    const int num = req.value("num_samples", 0);
    const double cur_d = req.value("cur_d", 0.0);
    const double cur_q = req.value("cur_q", 0.0);
    if (channel != 0 && channel != 1) {
      ReplyError(req, "channel は 0 (cur_d) か 1 (cur_q)");
      return;
    }
    if (num < 1 || num > static_cast<int>(kCaptureCapacity)) {
      ReplyError(req, "num_samples は 1〜" + std::to_string(kCaptureCapacity));
      return;
    }
    if (!std::isfinite(cur_d) || !std::isfinite(cur_q)) {
      ReplyError(req, "cur_d / cur_q が有限の値ではありません");
      return;
    }
    FoctiveCanDriver* driver = BeginBlocking(req, axis);
    if (!driver) return;
    const int dev = nodes_[axis].device_id;

    std::vector<float> data(kCaptureCapacity, 0.0f);
    uint32_t count = 0;
    const bool ok = driver->RamCapture(dev, static_cast<uint8_t>(channel),
                                       static_cast<uint16_t>(num), static_cast<float>(cur_d),
                                       static_cast<float>(cur_q), data.data(), data.size(),
                                       &count, kTimeoutCaptureMs);
    json points = json::array();
    for (uint32_t i = 0; i < count && i < data.size(); ++i) points.push_back(data[i]);
    next_tick_reset_ = true;
    Reply(req, ok, {{"device_id", dev}, {"channel", channel}, {"count", count}, {"data", points}});
  }

  void EmitStatus() {
    json axes = json::array();
    for (const auto& node : nodes_) {
      const AxisAct& a = node.act;
      axes.push_back({{"device_id", node.device_id},
                      {"channel", node.channel},
                      {"alive", node.alive},
                      {"mode", static_cast<int>(node.ref.motor_state)},
                      {"position", a.position},
                      {"velocity", a.velocity},
                      {"torque", a.torque},
                      {"cur_d", a.cur_d},
                      {"cur_q", a.cur_q},
                      {"fault", node.alive ? a.fault : MotorDriver::kFaultNoResponse}});
    }
    Emit({{"ev", "status"}, {"axes", axes}});
  }

  static std::string Hex(const uint8_t* data, size_t size) {
    static const char kDigits[] = "0123456789abcdef";
    std::string out(size * 2, '0');
    for (size_t i = 0; i < size; ++i) {
      out[2 * i] = kDigits[data[i] >> 4];
      out[2 * i + 1] = kDigits[data[i] & 0x0F];
    }
    return out;
  }

 public:
  // 時間のかかる処理の後は、遅れた周期を取り戻そうとせず今から数え直す
  bool TakeTickReset() {
    const bool r = next_tick_reset_;
    next_tick_reset_ = false;
    return r;
  }

 private:
  int period_ms_;
  std::vector<Channel> channels_;
  std::vector<Node> nodes_;
  bool dirty_ = false;            // 指令が変わった (次の周期で SendCommands)
  bool next_tick_reset_ = false;
};

int Usage() {
  std::fprintf(stderr,
               "usage: foctive_checker [--period-ms N] <canX> [<canY> ...]\n"
               "  FOCTIVE のチェック用。標準入出力の JSON で操作する "
               "(ふつうは scripts/foctive_checker_gui から起動される)\n");
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  int period_ms = kDefaultPeriodMs;
  std::vector<std::string> ifnames;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--period-ms" && i + 1 < argc) {
      period_ms = std::atoi(argv[++i]);
    } else if (arg.empty() || arg[0] == '-') {
      return Usage();
    } else {
      ifnames.push_back(arg);
    }
  }
  if (ifnames.empty() || period_ms < 2 || period_ms > 1000) return Usage();
  if (std::set<std::string>(ifnames.begin(), ifnames.end()).size() != ifnames.size()) {
    std::fprintf(stderr, "foctive_checker: 同じチャンネルが 2 回指定されています\n");
    return 2;
  }

  // 標準出力を JSON 専用にする: 元の fd 1 を退避し、fd 1 は標準エラーへ (ドライバの printf 用)
  const int json_fd = ::dup(STDOUT_FILENO);
  if (json_fd < 0 || ::dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
    std::perror("foctive_checker: dup");
    return 2;
  }
  g_out = ::fdopen(json_fd, "w");
  if (!g_out) {
    std::perror("foctive_checker: fdopen");
    return 2;
  }

  struct sigaction sa{};
  sa.sa_handler = OnSignal;   // SA_RESTART なし: ドライバの受信待ち (poll) からも戻る
  ::sigaction(SIGINT, &sa, nullptr);
  ::sigaction(SIGTERM, &sa, nullptr);
  sa.sa_handler = OnKick;
  ::sigaction(SIGALRM, &sa, nullptr);
  ::signal(SIGPIPE, SIG_IGN);  // GUI が先に終了しても書き込みで落ちない (Emit が失敗を見て終了する)

  Checker checker(ifnames, period_ms);
  const std::string busy = checker.ListenBeforeSend();
  if (!busy.empty()) {
    std::fprintf(stderr, "foctive_checker: %s\n", busy.c_str());
    Emit({{"ev", "fatal"}, {"error", busy}});
    return 2;
  }
  Emit({{"ev", "hello"}, {"channels", ifnames}, {"period_ms", period_ms}});

  const auto period = std::chrono::milliseconds(period_ms);
  auto next_tick = Clock::now() + period;
  std::string inbuf;
  bool running = true;

  while (running && !g_stop && !g_out_failed) {
    // 次の周期まで標準入力を待つ
    const auto now = Clock::now();
    if (now >= next_tick) {
      checker.Tick();
      next_tick += period;
      if (Clock::now() > next_tick) next_tick = Clock::now() + period;  // 遅れは取り戻さない
      continue;
    }
    long wait_ms = std::chrono::duration_cast<std::chrono::milliseconds>(next_tick - now).count();
    if (wait_ms < 1) wait_ms = 1;
    struct pollfd pfd = {STDIN_FILENO, POLLIN, 0};
    const int n = ::poll(&pfd, 1, static_cast<int>(wait_ms));
    if (n <= 0) continue;   // 時間切れ、またはシグナル (g_stop はループの条件で見る)

    char buf[4096];
    const ssize_t got = ::read(STDIN_FILENO, buf, sizeof(buf));
    if (got == 0) break;                       // 標準入力が閉じた = GUI がいなくなった
    if (got < 0) {
      if (errno == EINTR || errno == EAGAIN) continue;
      break;
    }
    inbuf.append(buf, static_cast<size_t>(got));
    size_t pos;
    while (running && (pos = inbuf.find('\n')) != std::string::npos) {
      const std::string line = inbuf.substr(0, pos);
      inbuf.erase(0, pos + 1);
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      const json req = json::parse(line, nullptr, /*allow_exceptions=*/false);
      if (!req.is_object()) {
        std::fprintf(stderr, "foctive_checker: JSON として読めない行を無視: %s\n", line.c_str());
        continue;
      }
      try {
        running = checker.Handle(req);
      } catch (const json::exception& e) {   // 型の違う値など
        ReplyError(req, std::string("要求の形式が不正: ") + e.what());
      }
      if (checker.TakeTickReset()) next_tick = Clock::now() + period;
      if (g_stop || g_out_failed) break;
    }
  }

  checker.Shutdown();
  std::fprintf(stderr, "foctive_checker: 全軸 OFF を送って終了\n");
  return 0;
}
