/*====================================================================
<serial_task.cpp>
・シリアル通信まわりのタスク実装

PCから送信されるデータ構造（フレーム）は以下のとおり．

Frame Structure:
[START_BYTE][DEVICE_ID][LENGTH][DATA...][CHECKSUM]
- START_BYTE: 0xAA
- DEVICE_ID: 0x02
- LENGTH: Number of data bytes (Tx16NUM * 2)
- DATA: int16 data (big-endian)
- CHECKSUM: XOR of all bytes except START_BYTE

START_BYTE（1バイト）
   - フレームの開始を示す固定値（ROS側とマイコンで揃える）
   - 0xAA

ID（1バイト）
   - 送信元または宛先デバイスID（マイコンごとに異なる値を設定する）
   - 例: DEVICE_ID

LEN（1バイト）
   - データ部分（DATA）の長さ（バイト単位）
   - 例: Tx16NUM * 2（16bitデータをバイト数に換算）

DATA（可変長）
   - 16bit単位のデータ配列
   - Tx16NUM / Rx16NUM の数だけ送信
   - 1つの16bitデータは
        上位バイト: (data >> 8)
        下位バイト: (data & 0xFF)

CHECKSUM（1バイト）
   - フレームの整合性チェック用
   - 計算方法: ID ^ LEN ^ DATA[0] ^ DATA[1] ^ ... ^ DATA[n]

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "config.hpp"
#include "damiao_relay.hpp"
#include "defs.hpp"
#include "frame_data.hpp"
#include "status_led.hpp"
#include <Arduino.h>
#include <cstring>

static portMUX_TYPE g_frame_lock = portMUX_INITIALIZER_UNLOCKED;

#define START_BYTE 0xAA // ROS側と揃える，基本的に変更する必要はない，フレーム破損時の復帰に使用

// ループバックの有効化設定（実装途中　→　消すかも）
#define ENABLE_LOOPBACK 0 // 受信したデータをそのまま送り返す

// ================= TX =================

uint8_t Tx_8Data[1 + 1 + 1 + Tx16NUM * 2 + 1];
// START + ID + LEN + DATA + CHECKSUM

// ================= RX =================

// RAW フレーム保持（loopback 用）
uint8_t Rx_raw_frame[1 + 1 + 1 + Rx16NUM * 2 + 1];
uint8_t Rx_raw_len = 0;

enum RxState {
    WAIT_START,
    WAIT_ID,
    WAIT_LEN,
    WAIT_DATA,
    WAIT_CHECKSUM
};

RxState rx_state = WAIT_START;

uint8_t rx_id = 0;
uint8_t rx_len = 0;
uint8_t rx_buf[Rx16NUM * 2];
uint8_t rx_index = 0;
uint8_t rx_checksum = 0;

// 自機宛ての有効フレームを最後に受信した時刻[ms]。0は「まだ一度も受信していない」。
// 指令途絶時の自動停止(damiao.cpp/robstride.cpp)が参照する。
static volatile uint32_t g_last_valid_rx_ms = 0;

uint32_t serialLastValidRxMs() {
    return g_last_valid_rx_ms;
}

// Rx_16Data全体をロックしてコピーする。2スロットを組み合わせたint32の値(robstride.cpp)が
// 受信の途中(上位だけ新しい値)で読まれて壊れないようにするため。
void serialSnapshotRx(int16_t *out) {
    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy(out, (const void *)Rx_16Data, sizeof(int16_t) * Rx16NUM);
    portEXIT_CRITICAL(&g_frame_lock);
}

// 中継のノード(damiao_relay.cpp)が、CANでHOSTから受け取った指令を、USBで自機宛ての
// フレームを受け取った時と同じように反映する(指令の途絶の見張りもこの時刻で動く)。
void serialInjectRx(const int16_t *values) {
    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy((void *)Rx_16Data, values, sizeof(int16_t) * Rx16NUM);
    portEXIT_CRITICAL(&g_frame_lock);
    uint32_t now = millis();
    g_last_valid_rx_ms = now == 0 ? 1 : now;
    statusLedPulseSerial();
}

// Tx_16Data全体をロックしてコピーする(中継のノードがHOSTへ帰還を送る時に使う)。
void serialSnapshotTx(int16_t *out) {
    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy(out, (const void *)Tx_16Data, sizeof(int16_t) * Tx16NUM);
    portEXIT_CRITICAL(&g_frame_lock);
}

// Tx_16Dataのstart番目からcount個をロックして書き込む(上と同じ理由)。
void serialWriteTx(int start, const int16_t *values, int count) {
    if (start < 0 || count <= 0 || start + count > Tx16NUM) {
        return;
    }
    portENTER_CRITICAL(&g_frame_lock);
    for (int i = 0; i < count; i++) {
        Tx_16Data[start + i] = values[i];
    }
    portEXIT_CRITICAL(&g_frame_lock);
}

// 入力モードでは送信周期を短くする
#if defined(MODE_INPUT)
constexpr uint32_t TX_PERIOD_MS = 20; // 送信周期（ミリ秒）
#else
constexpr uint32_t TX_PERIOD_MS = 5; // 送信周期（ミリ秒）
#endif

constexpr uint32_t RX_PERIOD_MS = 10; // 受信周期（ミリ秒）未使用なので削除予定

void send_frame();
void receive_frame();

// ================= TASK =================

// 送受信タスク
void serialTask(void *) {
    TickType_t last_tx = xTaskGetTickCount();

    while (1) {
        // RXは毎ループ呼び出す
        receive_frame();

        // TXのみ周期管理
        if (xTaskGetTickCount() - last_tx >= pdMS_TO_TICKS(TX_PERIOD_MS)) {
            send_frame();
            last_tx = xTaskGetTickCount();
        }

        // MODE_IOではcanTaskが存在しないため、ここでLEDの消灯判定を行う
        // （CANモードではcanTask側でも呼ばれるが、冪等なので問題ない）
        statusLedUpdate();

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// TX,RXでタスクを分けると不具合が発生、シリアルに２つのタスクからアクセスしているのが原因？
// 以下２つのタスクは削除予定

// 送信タスク（削除予定）
void txTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        send_frame();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TX_PERIOD_MS));
    }
}
// 受信タスク（削除予定）
void rxTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        receive_frame();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(RX_PERIOD_MS));
    }
}

// ================= TX =================
// 1フレーム(DEVICE_ID = id、値 = values 24個)を組み立てて送る
static void send_frame_values(uint8_t id, const int16_t *tx_data_snapshot) {
    Tx_8Data[0] = START_BYTE;
    Tx_8Data[1] = id;
    Tx_8Data[2] = Tx16NUM * 2;

    uint8_t checksum = 0;
    checksum ^= Tx_8Data[1];
    checksum ^= Tx_8Data[2];

    for (int i = 0; i < Tx16NUM; i++) {
        Tx_8Data[3 + i * 2] = (uint8_t)(tx_data_snapshot[i] >> 8);
        Tx_8Data[3 + i * 2 + 1] = (uint8_t)(tx_data_snapshot[i] & 0xFF);
        checksum ^= Tx_8Data[3 + i * 2];
        checksum ^= Tx_8Data[3 + i * 2 + 1];
    }

    Tx_8Data[3 + Tx16NUM * 2] = checksum;

    // #if !ENABLE_LOOPBACK
    //     // ===== LOOPBACK =====
    //     Serial.write(Tx_8Data, sizeof(Tx_8Data));
    // #endif
    Serial.write(Tx_8Data, sizeof(Tx_8Data));
}

// 送信用関数
void send_frame() {
    if (relayIsNode()) {
        return; // 中継のノードはUSBで何も送らない(帰還はCANでHOSTへ送る)
    }
    // 中継のHOST: 1回に1フレームだけ、自分→ノード→…の順に送る(一度に何フレームも書くと
    // USBで送り切れずにフレームが途中で切れたため。damiao_relay.hpp参照)。
    // ノードの番で、そのノードの帰還が新しく届いていなければ何も送らない(途絶がPCに見える)。
    const int relay_count = relayPcFrameCount();
    if (relay_count > 0) {
        static int turn = 0;
        const int now_turn = turn;
        turn = (turn + 1) % (relay_count + 1);
        if (now_turn > 0) {
            relaySendPcFrame(now_turn - 1, send_frame_values);
            return;
        }
    }
    int16_t tx_data_snapshot[Tx16NUM] = {0};

    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy(tx_data_snapshot, (const void *)Tx_16Data, sizeof(tx_data_snapshot));
    portEXIT_CRITICAL(&g_frame_lock);

    send_frame_values(DEVICE_ID, tx_data_snapshot);
}

// ================= RX =================
// 受信用関数
void receive_frame() {
    while (Serial.available()) {
        uint8_t b = Serial.read();

        // 以下ステートマシン，1バイトずつ処理し，状態を遷移させる．
        // １バイトずつ確実にフレームを積み上げる

        switch (rx_state) {

        case WAIT_START: // 同期点を待つ
            if (b == START_BYTE) {
                rx_state = WAIT_ID; // 同期できたら次の状態へ遷移
            }
            break;

        case WAIT_ID:            // IDを受信
            rx_id = b;           // IDを格納
            rx_checksum = b;     // チェックサムを更新
            rx_state = WAIT_LEN; // 次の状態へ遷移
            break;

        case WAIT_LEN:
            rx_len = b;       // データ長を格納
            rx_checksum ^= b; // チェックサムを更新

            if (rx_len > Rx16NUM * 2) {
                rx_state = WAIT_START; // データ長が不正な場合は同期からやり直し
            } else {
                rx_index = 0;
                rx_state = WAIT_DATA; // データ長が問題ない場合は次の状態に遷移
            }
            break;

        case WAIT_DATA:
            rx_buf[rx_index++] = b; // インデックスを更新しながらデータを順番に格納する
            rx_checksum ^= b;       // チェックサムを更新

            if (rx_index >= rx_len) {
                rx_state = WAIT_CHECKSUM; // データの格納が終わったら次の状態に遷移
            }
            break;

        case WAIT_CHECKSUM:
            if (rx_checksum == b && rx_id != DEVICE_ID && !relayIsNode()) {
                // 中継のHOST: ノード宛てのフレームなら、CANで中継するために覚える
                int16_t relay_values[Rx16NUM] = {0};
                for (int i = 0; i < rx_len / 2; i++) {
                    relay_values[i] = (int16_t)((rx_buf[i * 2] << 8) | rx_buf[i * 2 + 1]);
                }
                relayAcceptPcFrame(rx_id, relay_values);
            }
            // データが破損していないこと，IDが自機と一致することを確認
            // (中継のノードはUSBのフレームを使わない。指令はCANでHOSTから受け取る)
            if (rx_checksum == b && rx_id == DEVICE_ID && !relayIsNode()) {

                statusLedPulseSerial(); // シリアル受信時にLEDをパルス点灯させる

                // ===== 生フレームの保存（受信したデータをフレーム形式に復元） =====
                Rx_raw_frame[0] = START_BYTE;
                Rx_raw_frame[1] = rx_id;
                Rx_raw_frame[2] = rx_len;

                for (int i = 0; i < rx_len; i++) {
                    Rx_raw_frame[3 + i] = rx_buf[i];
                }

                Rx_raw_frame[3 + rx_len] = b;
                Rx_raw_len = 1 + 1 + 1 + rx_len + 1;

                // ===== int16 デコード =====
                // 上位・下位で分割されたデータを復元
                int16_t decoded_values[Rx16NUM] = {0};
                for (int i = 0; i < rx_len / 2; i++) {
                    decoded_values[i] =
                        (int16_t)((rx_buf[i * 2] << 8) |
                                  rx_buf[i * 2 + 1]);
                }

                portENTER_CRITICAL(&g_frame_lock);
                std::memcpy((void *)Rx_16Data, decoded_values, sizeof(decoded_values));
                portEXIT_CRITICAL(&g_frame_lock);
                g_last_valid_rx_ms = millis();

#if ENABLE_LOOPBACK
                // ===== LOOPBACK =====
                Serial.write(Rx_raw_frame, Rx_raw_len);
#endif
            }

            rx_state = WAIT_START; // 最初の状態に戻す
            break;
        }
    }
}
