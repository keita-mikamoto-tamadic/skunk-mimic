#pragma once
#include <vector>
#include <string>
#include <cstdint>
#include "../lib/shm_data_format.hpp"
#include "../lib/robot_config.hpp"

class MotorDriver {
public:
    virtual ~MotorDriver() = default;

    MotorDriver(const MotorDriver&) = delete;
    MotorDriver& operator=(const MotorDriver&) = delete;

    virtual bool Open(const std::string& device) = 0;
    virtual void Close() = 0;

    virtual void SendCommands(const std::vector<AxisRef>& commands,
                              const std::vector<AxisConfig>& axes) = 0;
    virtual void SendQueries(const std::vector<AxisConfig>& axes) = 0;
    // 応答が無かった軸は AxisAct をゼロ埋めし fault = kFaultNoResponse を
    // 立てて返す (呼び側が通信途絶を判定できるように)。値は
    // moteus_fault.hpp の MoteusFault::NoResponse と一致させる。
    static constexpr uint8_t kFaultNoResponse = 255;
    virtual std::vector<AxisAct> ReceiveStatus(
                              const std::vector<AxisConfig>& axes,
                              int timeout_ms) = 0;

    // 全軸 OFF 送信（シャットダウン時）
    virtual void SendAllOff(const std::vector<AxisConfig>& axes) = 0;

    // パラメータ読み出し(scalar, 単フレーム)。
    // out_value4 に 4byte の現在値を書き、成功なら true。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false を返す。
    virtual bool ReadParam(int device_id, int param_index,
                           uint8_t* out_value4, int timeout_ms) = 0;

    // 全パラメータ読み出し(マルチフレーム)。全 scalar + LUT を ParamScalars
    // として out_dump に書き出す。パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool ReadAllParams(int device_id, uint8_t* out_dump,
                               int timeout_ms) = 0;

    // 個別パラメータ設定(cmd=103)。value4 を書き、返信の old/new 値を out_old4/out_new4 へ。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool WriteParam(int device_id, int param_index, const uint8_t* value4,
                            uint8_t* out_old4, uint8_t* out_new4, int timeout_ms) = 0;

    // 全パラメータセーブ(cmd=100, EEPROM 永続化)。完了(done=1)で true。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool SaveAllParams(int device_id, int timeout_ms) = 0;

    // 全パラメータ初期値ロード(cmd=101)。返信(初期値)を ParamScalarsへ。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool LoadDefaultParams(int device_id, uint8_t* out_dump,
                                   int timeout_ms) = 0;

    // 電気角キャリブ(cmd=1)。volt_d 印加でモータが回り、完了(done=1)まで数秒。
    // 完了時の機械角を out_pos へ書く。timeout_ms は長めに(数秒)。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool Calibrate(int device_id, float volt_d,
                           float* out_pos, int timeout_ms) = 0;

    // 摩擦キャリブ(cmd=3)。無負荷・自由回転でモータが正転/逆転し、約 40 秒。
    // static/coulomb/viscous friction と stribeck_velocity をファームが推定・更新する
    // (永続化は cmd=100)。パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool FrictionCalibrate(int device_id, int timeout_ms) = 0;

    // RAM キャプチャ(FOCTIVE msg bit 7)。cur_d/cur_q のステップを掛け、channel
    // (0 = cur_d, 1 = cur_q) の実測電流を ISR 周期で num_samples 点記録し、全点を
    // out_data へ読み出す。終了時 (失敗含む) は必ず Idle を送ってサーボ OFF にする。
    // out_count には取得できた点数。全点取得で true。非対応ドライバは false。
    virtual bool RamCapture(int device_id, uint8_t channel, uint16_t num_samples,
                            float cur_d, float cur_q, float* out_data, size_t capacity,
                            uint32_t* out_count, int timeout_ms) = 0;

    // 現在位置設定(cmd=110)。現在の機械角を target_pos として読ませる。
    // ファームが適用した offset を out_offset へ書く。
    // パラメータ機能を持たないドライバ(moteus/dummy)は false。
    virtual bool AnyValPosOffset(int device_id, float target_pos,
                               float* out_offset, int timeout_ms) = 0;

    // 現在位置をパラメータ pos_out_mx (at_max) / pos_out_mn として設定 (cmd=111 / 112)。
    // 可動範囲の端 (ストッパー) に当てた姿勢で実行する。適用 offset を out_offset へ書く。
    // 非対応ドライバは false。
    virtual bool PosOutOffset(int device_id, bool at_max,
                              float* out_offset, int timeout_ms) = 0;

protected:
    MotorDriver() = default;
};
