// src/cpp/lib/dora_helpers.hpp
#pragma once

#include "dora-node-api.h"
#include <arrow/api.h>
#include <arrow/c/bridge.h>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// dora ノード用 Arrow データ送受信ヘルパー関数群
//
// ZeroCopySend*: 既存メモリを Arrow バッファとしてラップして送信（コピーなし）
// ForwardOutput: 受信した Arrow データをそのまま別出力に転送（コピーなし）
// Send*:         構造体データを Arrow バッファにコピーして送信
// Receive*:      Arrow バッファから構造体にコピーして受信

// ---------------------------------------------------------------------------
// ゼロコピー送信: 既存メモリを直接 Arrow バッファとして送信
// ---------------------------------------------------------------------------

// 構造体配列をゼロコピー送信（vector のメモリを直接使用）
template<typename T>
void ZeroCopySendStructArray(DoraNode& node, const char* output_id,
                             const std::vector<T>& data)
{
    const size_t total = data.size() * sizeof(T);
    auto buf = arrow::Buffer::Wrap(
        reinterpret_cast<const uint8_t*>(data.data()), total);
    auto array = std::make_shared<arrow::UInt8Array>(total, buf);

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}

// 単一構造体をゼロコピー送信
template<typename T>
void ZeroCopySendStruct(DoraNode& node, const char* output_id, const T& data)
{
    auto buf = arrow::Buffer::Wrap(
        reinterpret_cast<const uint8_t*>(&data), sizeof(T));
    auto array = std::make_shared<arrow::UInt8Array>(sizeof(T), buf);

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}

// ★使用禁止★ 受信した Arrow データをそのまま別出力に転送（パススルー）
//
// 「受信 event の FFI 配列を send_arrow_output に戻す」往復は dora C++ API の
// 想定外の使い方で、rc1 (fd1f050b) では受信側に長さだけ正しい全ゼロが届く
// (旧 DCM の IMU パススルーで実害。機構は未特定 —— #2149 で export が
// copy → borrow になった影響が疑わしいが確定はしていない。rc.4 にも
// この経路への修正コミットはない)。
// dora の想定パターンは「受信 → 読み取り/コピー → 破棄」。パススルーが
// 必要な場合は ReceiveStructArray で即コピーしてから
// ZeroCopySendStruct(Array) で再送すること。
inline void ForwardOutput(DoraNode& node, const char* output_id,
                          struct ArrowArray* c_array,
                          struct ArrowSchema* c_schema)
{
    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(c_array),
        reinterpret_cast<uint8_t*>(c_schema));
}

// ---------------------------------------------------------------------------
// コピーあり送信（既存互換）
// ---------------------------------------------------------------------------

// 単一構造体を UInt8Array として送信
template<typename T>
void SendStruct(DoraNode& node, const char* output_id, const T& data)
{
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&data);
    const size_t total = sizeof(T);

    arrow::UInt8Builder builder;
    ARROW_UNUSED(builder.AppendValues(bytes, total));
    std::shared_ptr<arrow::Array> array;
    ARROW_UNUSED(builder.Finish(&array));

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}

// 構造体配列を UInt8Array として送信
template<typename T>
void SendStructArray(DoraNode& node, const char* output_id, const std::vector<T>& data)
{
    const size_t total = data.size() * sizeof(T);
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(data.data());

    arrow::UInt8Builder builder;
    ARROW_UNUSED(builder.AppendValues(bytes, total));
    std::shared_ptr<arrow::Array> array;
    ARROW_UNUSED(builder.Finish(&array));

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}

// 単一値（uint8 等）を送信
template<typename T>
void SendValue(DoraNode& node, const char* output_id, T value)
{
    arrow::UInt8Builder builder;
    ARROW_UNUSED(builder.Append(static_cast<uint8_t>(value)));
    std::shared_ptr<arrow::Array> array;
    ARROW_UNUSED(builder.Finish(&array));

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}

// ---------------------------------------------------------------------------
// ゼロコピー受信: Arrow バッファを直接参照（arr が有効な間だけ使用可能）
// ---------------------------------------------------------------------------

// 構造体配列を直接参照（コピーなし）
template<typename T>
const T* ZeroCopyReceiveStructArray(const std::shared_ptr<arrow::UInt8Array>& arr)
{
    return reinterpret_cast<const T*>(arr->raw_values());
}

// 単一構造体を直接参照（コピーなし）
template<typename T>
const T& ZeroCopyReceiveStruct(const std::shared_ptr<arrow::UInt8Array>& arr)
{
    return *reinterpret_cast<const T*>(arr->raw_values());
}

// ---------------------------------------------------------------------------
// 受信（コピーあり）
// ---------------------------------------------------------------------------

// UInt8Array から構造体配列を受信
template<typename T>
std::vector<T> ReceiveStructArray(const std::shared_ptr<arrow::UInt8Array>& arr, size_t count)
{
    std::vector<T> result(count);
    const size_t expected = count * sizeof(T);
    if (static_cast<size_t>(arr->length()) >= expected) {
        std::memcpy(result.data(), arr->raw_values(), expected);
    }
    return result;
}

// UInt8Array から構造体配列を受信 (サイズ厳密一致)。一致しなければ nullopt。
// ReceiveStructArray は長さが足りないとゼロ埋めの配列を返す (= 位置 0・fault 0 の
// 実測や motor_state OFF の指令に見える) ので、安全に関わる入力ではこちらを使い、
// 合わないメッセージは捨てる。軸数の違う config を読んだノード同士の誤配線も検出できる。
template<typename T>
std::optional<std::vector<T>> ReceiveStructArrayExact(
    const std::shared_ptr<arrow::UInt8Array>& arr, size_t count)
{
    const size_t expected = count * sizeof(T);
    if (static_cast<size_t>(arr->length()) != expected) return std::nullopt;
    std::vector<T> result(count);
    std::memcpy(result.data(), arr->raw_values(), expected);
    return result;
}

// UInt8Array から単一値を受信
template<typename T>
T ReceiveValue(const std::shared_ptr<arrow::UInt8Array>& arr)
{
    return static_cast<T>(arr->Value(0));
}

// 文字列 (UTF-8) を UInt8Array として送信
inline void SendText(DoraNode& node, const char* output_id, const std::string& text)
{
    arrow::UInt8Builder builder;
    ARROW_UNUSED(builder.AppendValues(
        reinterpret_cast<const uint8_t*>(text.data()), static_cast<int64_t>(text.size())));
    std::shared_ptr<arrow::Array> array;
    ARROW_UNUSED(builder.Finish(&array));

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    if (!arrow::ExportArray(*array, &c_array, &c_schema).ok()) return;

    send_arrow_output(
        node.send_output, rust::String(output_id),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
}
