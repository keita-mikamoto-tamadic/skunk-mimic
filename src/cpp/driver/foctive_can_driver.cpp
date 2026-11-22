#include "foctive_can_driver.hpp"
#include <chrono>
#include <cstring>
#include <cstdio>
#include <limits>  // quiet_NaN (インピーダンス速度モード pos=NaN)

static constexpr size_t kMaxFrameSize = 64;

// AxisRef(アプリ指令) → Foctive::Command(プロトコル指令)
// 単位はそのまま(FOCTIVE は rad 系を想定)。機械方向は FOCTIVE 側の
// rot_dir パラメータで吸収するため、ここでは motdir を適用しない。
static Foctive::Command ToCommand(const AxisRef& ref) {
  Foctive::Command cmd;
  cmd.mode = ref.motor_state;
  switch (ref.motor_state) {
    case MotorState::VOLTAGE:
      cmd.volt_d       = ref.ref_val;
      cmd.volt_q       = ref.ref_val_1;
      cmd.vir_ang_freq = ref.ref_val_2;
      break;
    case MotorState::CURRENT:
      cmd.cur_d = ref.ref_val;
      cmd.cur_q = ref.ref_val_1;
      break;
    case MotorState::TORQUE:
      cmd.torq = ref.ref_val;
      break;
    // POSITION → インピーダンス系(moteus 互換): pos 目標 + kp/kd ゲイン。
    case MotorState::POSITION:
      cmd.pos         = ref.ref_val;
      cmd.vel         = 0.0;
      cmd.torq        = 0.0;
      cmd.kp_scale    = ref.kp_scale;
      cmd.kd_scale    = ref.kv_scale;
      cmd.accel_limit = ref.accel_limit;
      break;
    // VELOCITY → インピーダンス系: pos=NaN で速度モード(moteus と同じ規約)。
    // ファームは NaN 検出で「現在位置から vel で前進する内部目標」を作り kp で追従、
    // velocity_limit で slip クランプ。kp_scale はコマンド値をそのまま渡す(0=純速度)。
    case MotorState::VELOCITY:
      cmd.pos         = std::numeric_limits<float>::quiet_NaN();
      cmd.vel         = ref.ref_val;
      cmd.torq        = 0.0;
      cmd.kp_scale    = ref.kp_scale;
      cmd.kd_scale    = ref.kv_scale;
      cmd.accel_limit = ref.accel_limit;
      break;
    case MotorState::POSITION_PD:  // 明示インピーダンス(pos/vel/FFトルク+kp/kd)
      cmd.pos         = ref.ref_val;
      cmd.vel         = ref.ref_val_1;
      cmd.torq        = ref.ref_val_2;
      cmd.kp_scale    = ref.kp_scale;
      cmd.kd_scale    = ref.kv_scale;
      cmd.accel_limit = ref.accel_limit;
      break;
    case MotorState::PURE_IMPEDANCE:  // 上位の pos/vel/FFトルクをそのまま使う (msg_bit 8)
      cmd.pos      = ref.ref_val;
      cmd.vel      = ref.ref_val_1;
      cmd.torq     = ref.ref_val_2;
      cmd.kp_scale = ref.kp_scale;
      cmd.kd_scale = ref.kv_scale;
      break;
    // FOCTIVE ネイティブ カスケードPID (moteus 非対応)
    case MotorState::CASCADE_POS_PID:
      cmd.pos         = ref.ref_val;
      cmd.accel_limit = ref.accel_limit;
      break;
    case MotorState::CASCADE_VEL_PID:
      cmd.vel         = ref.ref_val;
      cmd.accel_limit = ref.accel_limit;
      break;
    case MotorState::STOP:
      // TODO: 現在位置保持。FOCTIVE にブレーキ保持モードが無いため暫定 idle(脱力)。
      //       将来は VELOCITY vel=0 か POSITION 現在位置保持に変更検討。
      cmd.mode = MotorState::OFF;
      break;
    default:  // SET_POSITION 等は idle 扱い
      cmd.mode = MotorState::OFF;
      break;
  }
  return cmd;
}

bool FoctiveCanDriver::Open(const std::string& device) {
  return comm_.Open(device);
}

void FoctiveCanDriver::Close() {
  comm_.Close();
}

void FoctiveCanDriver::SendCommands(const std::vector<AxisRef>& commands,
                                    const std::vector<AxisConfig>& axes) {
  if (last_frames_.size() != axes.size()) {
    last_frames_.resize(axes.size());
  }
  for (size_t i = 0; i < axes.size(); i++) {
    Foctive::Command cmd = ToCommand(commands[i]);
    // Make が CAN ID(message bit 含む)と data/size を組み立てる
    Foctive::Make(cmd, static_cast<uint8_t>(axes[i].device_id), last_frames_[i]);
    comm_.SendFrame(last_frames_[i].canid_, last_frames_[i].data,
                    last_frames_[i].size, /*extended=*/false);
  }
}

void FoctiveCanDriver::SendQueries(const std::vector<AxisConfig>& axes) {
  // FOCTIVE は純粋 Query フレームが無いため、直前コマンドを再送して返信を得る。
  if (last_frames_.size() != axes.size()) {
    // まだ一度も指令送信していない → OFF(idle)フレームで初期化
    last_frames_.resize(axes.size());
    Foctive::Command off;
    off.mode = MotorState::OFF;
    for (size_t i = 0; i < axes.size(); i++) {
      Foctive::Make(off, static_cast<uint8_t>(axes[i].device_id), last_frames_[i]);
    }
  }
  for (size_t i = 0; i < axes.size(); i++) {
    comm_.SendFrame(last_frames_[i].canid_, last_frames_[i].data,
                    last_frames_[i].size, /*extended=*/false);
  }
}

std::vector<AxisAct> FoctiveCanDriver::ReceiveStatus(
        const std::vector<AxisConfig>& axes, int timeout_ms) {
  // expected_ids を遅延構築
  if (expected_ids_.empty()) {
    for (const auto& ax : axes) {
      expected_ids_.insert(ax.device_id);
    }
  }

  std::vector<AxisAct> acts(axes.size());
  std::set<int> received_ids;
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;

  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (received_ids.size() < expected_ids_.size()) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;

    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) {
      int device_id = Foctive::ParseDevId(static_cast<uint16_t>(can_id));
      if (expected_ids_.count(device_id) == 0) continue;

      for (size_t i = 0; i < axes.size(); i++) {
        if (axes[i].device_id == device_id) {
          // 受信バイト列を CanFdFrame に詰めて Parse
          Foctive::CanFdFrame frame;
          frame.canid_ = static_cast<uint16_t>(can_id);
          std::memcpy(frame.data, rx, rxlen);
          frame.size = static_cast<uint8_t>(rxlen);

          Foctive::Reply reply{};
          // 通常運用では設定モード以外の返信なので msg bit を渡してデコード
          Foctive::Parse(frame, reply, Foctive::ParseMsgBit(frame.canid_));

          acts[i].position = reply.pos;
          acts[i].velocity = reply.vel;
          acts[i].torque   = reply.torq;
          acts[i].cur_d    = reply.cur_d;
          acts[i].cur_q    = reply.cur_q;
          acts[i].fault    = reply.alarm;
          received_ids.insert(device_id);
          break;
        }
      }
    }
  }

  // 未応答軸に途絶フォルトを立てる (acts はゼロ埋めのまま)
  for (size_t i = 0; i < axes.size(); i++) {
    if (received_ids.count(axes[i].device_id) == 0) {
      acts[i].fault = kFaultNoResponse;
    }
  }
  return acts;
}

void FoctiveCanDriver::SendAllOff(const std::vector<AxisConfig>& axes) {
  Foctive::Command off;
  off.mode = MotorState::OFF;
  Foctive::CanFdFrame frame;
  for (const auto& ax : axes) {
    Foctive::Make(off, static_cast<uint8_t>(ax.device_id), frame);
    comm_.SendFrame(frame.canid_, frame.data, frame.size, /*extended=*/false);
  }
}

bool FoctiveCanDriver::ReadParam(
        int device_id, int param_index, uint8_t* out_value4, int timeout_ms) {
  Foctive::ParamIndex index = static_cast<Foctive::ParamIndex>(param_index);

  // 1. cmd=104 個別読み出し要求を送信(設定モード = 標準ID)
  Foctive::CanFdFrame tx;
  Foctive::MakeReadParam(static_cast<uint8_t>(device_id), index, tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  // 2. 同 device の設定モード返信を待つ
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;

    // device / 設定モード でフィルタ(返信は return bit=1, message=15)
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;

    // 3. デコード → 保持 MotParam に反映
    Foctive::CanFdFrame frame;
    frame.canid_ = static_cast<uint16_t>(can_id);
    std::memcpy(frame.data, rx, rxlen);
    frame.size = static_cast<uint8_t>(rxlen);
    Foctive::SettingsReply reply = Foctive::ParseSettings(frame, params_[device_id]);

    if (reply.ok && reply.index == index) {
      // 4. 反映した 4byte 値を out へコピー
      if (out_value4) {
        std::memcpy(out_value4, Foctive::ParamPtr(params_[device_id], index), 4);
      }
      return true;
    }
    return false;  // エラー応答 / index 不一致
  }
  return false;  // タイムアウト
}

const Foctive::MotParam& FoctiveCanDriver::Params(int device_id) {
  return params_[device_id];
}

// 保持中の MotParam の scalar を stdout に表示(LUT は除外、型で float/uint32)
static void PrintParams(int device_id, const Foctive::MotParam& p) {
  std::printf("[foctive] device %d params:\n", device_id);
  for (uint8_t i = 0; i < Foctive::kParamNum; i++) {
    if (i == Foctive::kElecAngleOfs) continue;  // LUT はスキップ
    const Foctive::ParamDesc& d = Foctive::kParamDesc[i];
    const uint8_t* ptr = Foctive::ParamPtr(p, static_cast<Foctive::ParamIndex>(i));
    if (d.is_float) {
      float f;
      std::memcpy(&f, ptr, 4);
      std::printf("  [%2u] %g\n", i, f);
    } else {
      uint32_t u;
      std::memcpy(&u, ptr, 4);
      std::printf("  [%2u] %u\n", i, u);
    }
  }
  std::fflush(stdout);
}

bool FoctiveCanDriver::ReadAllParams(int device_id, uint8_t* out_dump,
                                     int timeout_ms) {
  // cmd=102 全読み出し要求 [102, param_num] → マルチフレーム返信
  Foctive::CanFdFrame tx;
  Foctive::MakeReadAllParams(static_cast<uint8_t>(device_id), tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);
  return ReceiveAllParamsMultiFrame(
      device_id, static_cast<uint8_t>(Foctive::SettingsCmd::kParamReadAll),
      out_dump, timeout_ms);
}

bool FoctiveCanDriver::LoadDefaultParams(int device_id, uint8_t* out_dump,
                                         int timeout_ms) {
  // cmd=101 初期値ロード要求 [101] → マルチフレーム返信(初期値)
  Foctive::CanFdFrame tx;
  Foctive::MakeLoadDefault(static_cast<uint8_t>(device_id), tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);
  return ReceiveAllParamsMultiFrame(
      device_id, static_cast<uint8_t>(Foctive::SettingsCmd::kParamLoadDefault),
      out_dump, timeout_ms);
}

bool FoctiveCanDriver::ReceiveAllParamsMultiFrame(
        int device_id, uint8_t expected_cmd, uint8_t* out_dump, int timeout_ms) {
  // マルチフレーム受信: 各フレーム [cmd, is_last_frame, payload chunk] を連結
  uint8_t buf[sizeof(Foctive::MotParam)];
  size_t total = 0;
  bool last = false;

  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (!last) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;
    if (rxlen < 2) continue;  // [cmd, is_last_frame] 最低
    if (rx[0] != expected_cmd)
      return false;  // cmd=255 エラー等

    last = (rx[1] != 0);
    size_t chunk = rxlen - 2;
    // 最終フレームは CAN-FD パディングで rxlen が膨らむ(例: 52→64)ため、
    // 既知の総量(sizeof MotParam)で残り容量に cap してパディングを捨てる
    size_t room = sizeof(buf) - total;
    if (chunk > room) chunk = room;
    std::memcpy(buf + total, &rx[2], chunk);
    total += chunk;
  }

  if (last && total == sizeof(Foctive::MotParam)) {
    // 3. 連結バイト列 = MotParam メモリ並び なので直接 memcpy
    std::memcpy(&params_[device_id], buf, sizeof(Foctive::MotParam));
    PrintParams(device_id, params_[device_id]);  // DCM ログ確認用

    // 4. ParamScalars(out_dump)へ詰める: 先頭 = LUT 以外の scalar (index 順), 末尾 = LUT
    if (out_dump) {
      size_t off = 0;
      for (uint8_t i = 0; i < Foctive::kParamNum; i++) {
        if (i == Foctive::kElecAngleOfs) continue;  // scalar 部には LUT を含めない
        std::memcpy(&out_dump[off],
                    Foctive::ParamPtr(params_[device_id],
                                      static_cast<Foctive::ParamIndex>(i)), 4);
        off += 4;
      }
      // 末尾に LUT 256byte
      std::memcpy(&out_dump[off], params_[device_id].elec_angle_ofs,
                  sizeof(params_[device_id].elec_angle_ofs));
    }
    return true;
  }
  return false;
}

bool FoctiveCanDriver::WriteParam(int device_id, int param_index,
                                  const uint8_t* value4, uint8_t* out_old4,
                                  uint8_t* out_new4, int timeout_ms) {
  Foctive::ParamIndex index = static_cast<Foctive::ParamIndex>(param_index);

  // 1. cmd=103 個別設定要求を送信 [103, index, 4byte data]
  Foctive::CanFdFrame tx;
  Foctive::MakeWriteParam(static_cast<uint8_t>(device_id), index, value4, tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  // 2. 同 device の設定モード返信を待つ
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;

    // 3. デコード(cmd=103: new 値を MotParam に反映)→ new 値を返す
    Foctive::CanFdFrame frame;
    frame.canid_ = static_cast<uint16_t>(can_id);
    std::memcpy(frame.data, rx, rxlen);
    frame.size = static_cast<uint8_t>(rxlen);
    Foctive::SettingsReply reply = Foctive::ParseSettings(frame, params_[device_id]);

    if (reply.ok && reply.index == index) {
      if (out_old4) std::memcpy(out_old4, reply.old_value, 4);  // before
      if (out_new4) std::memcpy(out_new4, reply.value, 4);      // after
      return true;
    }
    return false;  // エラー応答 / index 不一致
  }
  return false;  // タイムアウト
}

bool FoctiveCanDriver::SaveAllParams(int device_id, int timeout_ms) {
  // 1. cmd=100 全セーブ要求 [100, param_num]
  Foctive::CanFdFrame tx;
  Foctive::MakeSaveAll(static_cast<uint8_t>(device_id), tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  // 2. 同 device の設定モード返信 [100, done] を待つ(EEPROM 書込で時間がかかる)
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;

    Foctive::CanFdFrame frame;
    frame.canid_ = static_cast<uint16_t>(can_id);
    std::memcpy(frame.data, rx, rxlen);
    frame.size = static_cast<uint8_t>(rxlen);
    Foctive::MotParam dummy;  // セーブ応答は MotParam を書き換えない
    Foctive::SettingsReply reply = Foctive::ParseSettings(frame, dummy);
    return reply.ok;  // done=1 で true
  }
  return false;  // タイムアウト
}

bool FoctiveCanDriver::WaitSettingsReply(int device_id, Foctive::SettingsCmd cmd,
                                         int timeout_ms, Foctive::SettingsReply* out) {
  // キャリブ中は status 返信が来ないが、混入に備え cmd を確認して読み飛ばす
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;

    Foctive::CanFdFrame frame;
    frame.canid_ = static_cast<uint16_t>(can_id);
    std::memcpy(frame.data, rx, rxlen);
    frame.size = static_cast<uint8_t>(rxlen);
    Foctive::SettingsReply reply = Foctive::ParseSettings(frame, params_[device_id]);
    if (reply.cmd != cmd) continue;  // 別の設定応答
    if (out) *out = reply;
    return true;
  }
  return false;  // タイムアウト
}

bool FoctiveCanDriver::Calibrate(int device_id, float volt_d,
                                 float* out_pos, int timeout_ms) {
  // cmd=1 電気角キャリブ要求 [1, float volt_d] → 完了通知 [1, done, pos(float)]。
  // モータが実際に回り数秒かかるため timeout は長め。
  Foctive::CanFdFrame tx;
  Foctive::MakeCalibrate(static_cast<uint8_t>(device_id), volt_d, tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  Foctive::SettingsReply reply;
  if (!WaitSettingsReply(device_id, Foctive::SettingsCmd::kCalibration, timeout_ms, &reply))
    return false;
  if (out_pos) *out_pos = reply.pos;
  return reply.ok;  // done=1 で true
}

bool FoctiveCanDriver::RamCapture(int device_id, uint8_t channel, uint16_t num_samples,
                                  float cur_d, float cur_q, float* out_data,
                                  size_t capacity, uint32_t* out_count, int timeout_ms) {
  // 1 フレーム往復の待ち。応答が無ければ同じ read_index で再送する
  constexpr int kReplyWaitMs = 5;
  const uint8_t dev = static_cast<uint8_t>(device_id);
  const uint16_t want = static_cast<uint16_t>(
      num_samples < capacity ? num_samples : capacity);  // ファーム側も 1〜400 にクランプ
  uint16_t index = 0;
  bool done = false;

  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (!done && std::chrono::steady_clock::now() < deadline) {
    // アイドルから入った最初のフレームで記録開始。以降は read_index だけが意味を持つ
    Foctive::CanFdFrame tx;
    Foctive::MakeRamCapture(dev, channel, num_samples, cur_d, cur_q, index, tx);
    comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

    auto reply_deadline = std::chrono::steady_clock::now()
                          + std::chrono::milliseconds(kReplyWaitMs);
    while (std::chrono::steady_clock::now() < reply_deadline) {
      uint32_t can_id;
      if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, kReplyWaitMs)) break;
      if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
      if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kRamCapture)
        continue;  // 直前の Idle 応答などの残り

      Foctive::CanFdFrame frame;
      frame.canid_ = static_cast<uint16_t>(can_id);
      std::memcpy(frame.data, rx, rxlen);
      frame.size = static_cast<uint8_t>(rxlen);
      Foctive::CaptureReply reply;
      if (!Foctive::ParseCaptureReply(frame, reply) || reply.read_index != index) continue;

      // 有効点数は count - index (フレーム長は DLC パディング込みなので上限にだけ使う)
      const uint16_t avail = reply.count > index ? reply.count - index : 0;
      size_t n = avail < reply.max_points ? avail : reply.max_points;
      if (index + n > want) n = want - index;
      std::memcpy(&out_data[index], reply.data, n * sizeof(float));
      index += static_cast<uint16_t>(n);
      done = reply.full && index >= (reply.count < want ? reply.count : want);
      break;
    }
  }

  // 自動サーボ OFF: 成否に関わらず Idle を送る。周期再送用の最後のフレームも Idle に
  // 差し替える (残すと次 tick にキャプチャ指令が再送され記録が再開してしまう)
  Foctive::Command off;
  off.mode = MotorState::OFF;
  Foctive::CanFdFrame idle;
  Foctive::Make(off, dev, idle);
  comm_.SendFrame(idle.canid_, idle.data, idle.size, /*extended=*/false);
  for (auto& f : last_frames_) {
    if (Foctive::ParseDevId(f.canid_) == device_id) f = idle;
  }

  if (out_count) *out_count = index;
  return done;
}

bool FoctiveCanDriver::FrictionCalibrate(int device_id, int timeout_ms) {
  // cmd=3 摩擦キャリブ要求 [3] → 完了通知 [3, done, Fs, Fc, Fv, vs]。
  // ファームに打ち切り時間は無く、動き出し探索 (0.5 A/s) 次第で長くなりうる。
  Foctive::CanFdFrame tx;
  Foctive::MakeFrictionCalib(static_cast<uint8_t>(device_id), tx);
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  Foctive::SettingsReply reply;
  if (!WaitSettingsReply(device_id, Foctive::SettingsCmd::kFrictionCalib, timeout_ms, &reply))
    return false;
  if (reply.ok) PrintParams(device_id, params_[device_id]);  // DCM ログ確認用
  return reply.ok;  // done=1 で true
}

bool FoctiveCanDriver::AnyValPosOffset(int device_id, float target_pos,
                                     float* out_offset, int timeout_ms) {
  // cmd=110 現在位置設定要求 [110, float target_pos]
  Foctive::CanFdFrame tx;
  Foctive::MakeAnyValPosOffset(static_cast<uint8_t>(device_id), target_pos, tx);
  return RequestPosOffset(device_id, tx, Foctive::SettingsCmd::kAnyValPosOffset,
                          out_offset, timeout_ms);
}

bool FoctiveCanDriver::PosOutOffset(int device_id, bool at_max,
                                    float* out_offset, int timeout_ms) {
  // cmd=111 / 112 現在位置を pos_out_mx / pos_out_mn として設定 [cmd]
  Foctive::CanFdFrame tx;
  Foctive::MakePosOutOffset(static_cast<uint8_t>(device_id), at_max, tx);
  return RequestPosOffset(device_id, tx,
                          at_max ? Foctive::SettingsCmd::kPosOutMaxOffset
                                 : Foctive::SettingsCmd::kPosOutMinOffset,
                          out_offset, timeout_ms);
}

// 位置オフセット系 (cmd=110 / 111 / 112) の送信と返信待ち。返信は [cmd, offset(float)]
bool FoctiveCanDriver::RequestPosOffset(int device_id, const Foctive::CanFdFrame& tx,
                                        Foctive::SettingsCmd cmd,
                                        float* out_offset, int timeout_ms) {
  comm_.SendFrame(tx.canid_, tx.data, tx.size, /*extended=*/false);

  // 返信を待つ(即返信・単フレーム)
  uint8_t rx[kMaxFrameSize];
  size_t rxlen;
  auto deadline = std::chrono::steady_clock::now()
                  + std::chrono::milliseconds(timeout_ms);

  while (true) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) break;
    int remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - now).count();
    if (remaining_ms < 1) remaining_ms = 1;  // ms 切り捨てで 0 でも最低 1ms は poll (終了は deadline 判定)

    uint32_t can_id;
    if (!comm_.ReceiveAnyFrame(&can_id, rx, &rxlen, remaining_ms)) break;
    if (Foctive::ParseDevId(static_cast<uint16_t>(can_id)) != device_id) continue;
    if (Foctive::ParseMsgBit(static_cast<uint16_t>(can_id)) != Foctive::MsgBit::kSettings)
      continue;

    Foctive::CanFdFrame frame;
    frame.canid_ = static_cast<uint16_t>(can_id);
    std::memcpy(frame.data, rx, rxlen);
    frame.size = static_cast<uint8_t>(rxlen);
    Foctive::MotParam dummy;  // ゼロ点応答は MotParam を書き換えない
    Foctive::SettingsReply reply = Foctive::ParseSettings(frame, dummy);
    if (reply.cmd != cmd) continue;
    if (out_offset) std::memcpy(out_offset, reply.value, 4);  // 適用 offset(float)
    return reply.ok;
  }
  return false;  // タイムアウト
}
