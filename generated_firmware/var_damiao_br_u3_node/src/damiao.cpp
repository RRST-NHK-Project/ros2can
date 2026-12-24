/*====================================================================
<damiao.cpp>  Damiao DM3520(ESC) + DM2325(モータ) をCANで動かすドライバ(MODE_DAMIAO)

■ このファイルがやっていること(damiaoTask が5msごとに繰り返す)
  1. receiveFeedback()   モータからの返事(状態・位置・速度・トルク)を受け取り、
                         PCへ送る枠(Tx_16Data)に入れる
  2. sendCommands()      PCからの指令(Rx_16Data)を読み、各モータへ速度/角度の指令を送る。
                         有効化が必要なら「脱力→エラー解除→設定書き込み→有効化」を
                         1台ずつ・1段ずつ進める(stepInit)
  3. requestFeedbackWhileDisabled()  脱力中のモータにも返事を出させる(位置を知るため)。
                         内部の位置(レジスタ80)もここで読む
  4. twaiRecoverIfNeeded() CANの送信が止まったら復旧させる(twai_util.cpp、RobStrideと共通)

■ 止める決まり(2026-11-06、PRレビュー指摘で整理)
  次のどれかが起きたら、そのモータを脱力させて「ラッチ」する。ラッチ中は、PCが指令を
  出し続けても再始動しない。PCが一度0(脱力)を送ると解除される(人が止まったことを
  確認してから動かす、という順番にするため)。
    ・PCからの指令が DAMIAO_CMD_TIMEOUT_MS 途絶えた(ros2canが落ちた・USBが抜けた)
      ※以前は途絶を「PCが0を送った」と同じ扱いにしていたため、通信が戻ると最後の
        指令で勝手に動き出し、故障も勝手に消していた
    ・モータが故障を返した(状態が0/1以外。13=通信喪失など)
    ・有効中のモータから FEEDBACK_LOST_MS 返事が来ない(ESCの電源断・CAN線抜けなど)
    ・暴走を見つけた(runaway_guard.hpp。速度制御で指令と逆向きに速く回ったまま減速しない、
      または上限より速い、が0.2秒続いた。2026-11-17追加: DM3519が逆向きに全速で回り続けて
      モータから煙が出たため。暴走中は指令に従わないので、速度の上限では止められない)
  ラッチ中は、PCへ送る状態を 15(STATE_LATCHED)にする。暴走で止めた時は 7(STATE_RUNAWAY)。
  モータ自身の故障コードがある時はそちらを優先。故障の解除(ClearError)も、PCが0を送って
  ラッチが外れてから行う。

■ CAN IDの制約(Damiao専用のバスにすること)
  Damiaoの指令は 0x100+ESC_ID(角度)・0x200+ESC_ID(速度)を使う。ESC_ID=1,2では
  0x101,0x102,0x201,0x202 になり、ros2canのノード分配(0x100/0x180帯)やロボマス
  (0x1FE, 0x200-0x208)と重なる。そのため、このESP32のCAN線にはDamiaoのESCだけを
  つなぐこと(他のモードのESP32やロボマスと同じ線に混ぜない)。

■ よく変える場所(このファイルではなく config.hpp)
  ・モータの台数・ID       → DAMIAO_MOTORS(表の1行=1台)
  ・速度の上限             → DAMIAO_MOTORS の3列目(モータごと)。書かなければ DAMIAO_MAX_VEL_RADPS
  ・タイムアウトの時間     → DAMIAO_CMD_TIMEOUT_MS / DAMIAO_MOTOR_TIMEOUT_MS

■ PCとのデータ枠(1台6個。モータnは (n-1)*6 番から。PC側の
  damiao_ctrl/include/damiao_ctrl/slot_layout.hpp と必ず一致させること)
       PC → ESP32(指令)                    ESP32 → PC(返事)
  +0   モード 0=脱力 1=速度 2=角度          状態 0=脱力 1=有効 15=ESP32が止めている(ラッチ)
                                            7=ESP32が暴走を見つけて止めている(ラッチ)
                                            それ以外=モータの故障(13=通信喪失など)
  +1   目標 速度:0.01rad/s 角度:0.001rad   返事を受け取った回数(増えていれば通信OK)
  +2   角度制御の速さ上限 0.01rad/s         モータ内部の位置 0.1rad(不明なら-32768)
  +3   (未使用)                             位置 0.001rad(±12.5radで一周)
  +4   (未使用)                             速度 0.01rad/s
  +5   (未使用)                             トルク 0.001N·m
  ・全部0 = 脱力。PCが何も送っていない時も安全側になる。
  ・速度だけ0.01単位なのは、最高速度(58.6rad/s)が0.001単位の上限(32.767)に入らないため。

■ DamiaoのCAN通信(標準11bit ID、1Mbps)
  一次情報: 達妙公式 github.com/cmjang/DM_Control_Python の DM_CAN.py と、
  以前Arduinoで動いた実装。
  ・有効化/脱力/エラー解除/原点設定  ID=ESC_ID          data=FF×7 + cmd(FC/FD/FB/FE)
  ・設定(レジスタ)の書き込み          ID=0x7FF           data={ID下位,ID上位,0x55,RID,値(4byte)}
    読み出しは0x55の代わりに0x33。返事はMST_IDで届く。使うRID:
      10=制御モード(2=角度POS_VEL, 3=速度VEL)  ←これを書かないと制御の指令に反応しない
       9=通信タイムアウト(1=50us)   80=内部の位置(出力軸rad、何周分も数える)
  ・速度の指令  ID=0x200+ESC_ID  data=速度[rad/s](float32) + 0×4
  ・角度の指令  ID=0x100+ESC_ID  data=位置[rad](float32) + 速さ上限[rad/s](float32)
  ・返事        ID=MST_ID        byte0=状態(上4bit)とESC_IDの下4bit
                                 byte1-2=位置, byte3-4=速度, byte4-5=トルク
                                 (±P_MAX/±V_MAX/±T_MAXの範囲に割り付けた整数)
====================================================================*/

#include "damiao.hpp"
#include "config.hpp"
#include "damiao_relay.hpp"
#include "defs.hpp"
#include "frame_data.hpp"
#include "serial_task.hpp"
#include "twai_util.hpp"
#include "runaway_guard.hpp"
#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstring>

// ---------------------------------------------------------------------
// 操舵の原点センサー(MISUMI C-MSX951N-2M-R、NPN出力)  2026-11-17追加
// 配線(SOKI基板 ENC2ポート): 茶=+5V 青=GND 黒(出力1・遮光時ON)=ENC2_A(GPIO5)
//   白(出力2・入光時ON)は使わない(先端を絶縁しておく)。
//   内部プルアップ(3.3V)で読む。外付けのプルアップは付けない(5Vに引くとESP32が壊れる)。
// PCへは serial_rx の DAMIAO_ORIGIN_SENSOR_SLOT 番に次の値で送る(br_drive/origin_sensor_node が読む):
//   1=スリットは空(黒がOFF)  2=スリットに物がある = 原点(黒がON)
//   (0 のままなら、このファームはセンサーを読んでいない)
//   ※黒が断線・センサーの電源が切れた時も 1(空)になる(区別できない)。
// 使わない時は config.hpp に #define DAMIAO_ORIGIN_SENSOR_DISABLE を書く。
// ピンやスロットを変える時は、config.hpp に同じ名前で #define すればそちらが優先される。
//
// 【端の瞬間の位置の記録】(2026-12-16 追加、ブランチ feature/damiao-origin-edge-capture で試し中)
//   センサーの値が切り替わった瞬間(端を通った瞬間)の、操舵モータの位置を記録して PC へ送る。
//   PC で端を見つけると、シリアル・ROS の遅れ(約 8ms ± 5ms)の分だけ位置がずれるため。
//   ・ENC2_A の割り込みで、切り替わった時刻[µs]を取る。1ms 待ってピンを読み直し、同じ値なら本物の端とする
//     (チャタリング対策)。
//   ・その時刻の位置 = 最後に受け取った帰還の位置 + 速度 × (端の時刻 − 帰還の時刻)
//     (帰還は有効中 5ms ごと。DAMIAO_ORIGIN_EDGE_MAX_AGE_US より古い帰還しか無い時は記録しない)。
//   ・PC へは次の2つの枠で送る(1枚にモータ2台の時に空いている所):
//       DAMIAO_ORIGIN_EDGE_POS_SLOT(17): 端の瞬間の位置 0.001rad(帰還と同じ ±12.5rad で一周する値)
//       DAMIAO_ORIGIN_EDGE_SEQ_SLOT(18): 端の番号。下14bit = 端の回数(1〜16383 で回る)、bit14 = 1 なら
//                                        原点に入った(OFF→ON)、0 なら抜けた(ON→OFF)。0 = まだ端が無い
//     位置の枠を先に書いてから番号の枠を書くので、PC は「番号が変わったら位置を読む」でよい。
//   ・DAMIAO_ORIGIN_EDGE_MOTOR = 端の位置を記録するモータ(0 始まり。操舵 = モータ1 = 0)。
//   使わない時は config.hpp に #define DAMIAO_ORIGIN_EDGE_DISABLE を書く(19番の ON/OFF は今までどおり送る)。
// ---------------------------------------------------------------------
#ifndef DAMIAO_ORIGIN_SENSOR_DISABLE
#ifndef DAMIAO_ORIGIN_SENSOR_PIN
#define DAMIAO_ORIGIN_SENSOR_PIN ENC2_A // 黒線
#endif
#ifndef DAMIAO_ORIGIN_SENSOR_SLOT
#define DAMIAO_ORIGIN_SENSOR_SLOT 19
#endif
#define DAMIAO_ORIGIN_SENSOR_ENABLED 1
#ifndef DAMIAO_ORIGIN_EDGE_DISABLE
#ifndef DAMIAO_ORIGIN_EDGE_MOTOR
#define DAMIAO_ORIGIN_EDGE_MOTOR 0
#endif
#ifndef DAMIAO_ORIGIN_EDGE_POS_SLOT
#define DAMIAO_ORIGIN_EDGE_POS_SLOT 17
#endif
#ifndef DAMIAO_ORIGIN_EDGE_SEQ_SLOT
#define DAMIAO_ORIGIN_EDGE_SEQ_SLOT 18
#endif
#ifndef DAMIAO_ORIGIN_EDGE_SETTLE_US
#define DAMIAO_ORIGIN_EDGE_SETTLE_US 1000 // 割り込みの後、これだけ待ってピンを読み直す[µs]
#endif
#ifndef DAMIAO_ORIGIN_EDGE_MAX_AGE_US
#define DAMIAO_ORIGIN_EDGE_MAX_AGE_US 50000 // 端の時刻と帰還の時刻がこれ以上離れていたら記録しない[µs]
#endif
#define DAMIAO_ORIGIN_EDGE_ENABLED 1
#endif
#endif

namespace {

constexpr int SLOTS_PER_MOTOR = 6;

// 制御の周期[ms]。config.hppで書かなければ5ms(200Hz)。中継の構成では10ms(線の混み具合を下げる)
#ifndef DAMIAO_TASK_PERIOD_MS
#define DAMIAO_TASK_PERIOD_MS 5
#endif
// スロット1LSBあたりの物理量。PC側(damiao_ctrl/slot_layout.hpp)と一致させること。
constexpr double POS_SCALE = 0.001;   // rad
constexpr double VEL_SCALE = 0.01;    // rad/s (最高58.6rad/sを表すため0.01単位)
constexpr double TORQUE_SCALE = 0.001; // N・m

// PC側(Rx_16Data)のmode_word enum値。damiao_ctrl/slot_layout.hppと一致させること。
constexpr int16_t MODE_DISABLED = 0;
constexpr int16_t MODE_VEL = 1;
constexpr int16_t MODE_POS_VEL = 2;

// Damiao制御コマンド (公式DM_CAN.pyのenable()/disable()/set_zero_position()と同一)。
// 2026-10-01、ユーザーが過去に実機で動作確認済みのArduinoリファレンス
// 実装(Arduino Mega + MCP2515 + PS4USB)で確認: Enable/Disable/ClearError
// の宛先CAN IDはmotor_can_idそのまま(オフセット無し)。以前「公式STM32
// サンプル(DM3519一拖四)」を参考にmotor_can_id+モードオフセットへ変更
// したが、DM3519は別系統の製品であり誤りだった。
constexpr uint8_t CMD_ENABLE = 0xFC;
constexpr uint8_t CMD_DISABLE = 0xFD;
constexpr uint8_t CMD_CLEAR_ERROR = 0xFB;
constexpr uint8_t CMD_SET_ZERO = 0xFE;

// パラメータ書き込み(レジスタ)コマンド。固定CAN ID 0x7FFへ
// {motor_id_lo, motor_id_hi, 0x55, RID, d0,d1,d2,d3} を送る。
// RID_CMODE(=10)に制御モード値を書き込むことで、モータ側の受付モードを
// 切り替える。この書き込みを行わずに制御フレームだけ送っても、モータは
// 反応しない(今回のバグの本命)。
constexpr uint8_t RID_CMODE = 10;
// 通信タイムアウト(1あたり50us, 2026-10-14実測)。0=無効が工場出荷値。
constexpr uint8_t RID_TIMEOUT = 9;
constexpr uint32_t TIMEOUT_UNIT_US = 50;
// モータ内部の位置(レジスタ80 = p_m。出力軸のrad、何周分も数え続ける)。
// 2026-11-02実機確認: 帰還の位置は p_m を±P_MAX(12.5rad)の範囲に折り返した値。
// 速度制御で何百rad回すと p_m が大きくなり(例: 1144rad)、モータ内部の小数の精度が
// 足りなくなって、ゆっくり回した時に位置(帰還も p_m も)が変わらなくなる(実際には
// 回っている)。この状態でPOS_VELを使うと、目標(折り返した値)と p_m の差を縮めようと
// して何百radも回ってしまう。そこで脱力中に p_m を読み、|p_m| が
// POS_VEL_MAX_INTERNAL_RAD を超える(または不明な)モータはPOS_VELを有効にしない。
// p_m はPCへTxの+2スロット(0.1rad単位、不明ならINT16_MIN)で送る。
// モータの電源を入れ直すと p_m は0に戻る。
constexpr uint8_t RID_P_M = 80;
constexpr float POS_VEL_MAX_INTERNAL_RAD = 12.0f; // POS_VELを有効にしてよい|p_m|の上限
constexpr double INTERNAL_POS_SCALE = 0.1;        // Tx+2スロットの単位[rad]
constexpr int32_t CMODE_POS_VEL = 2;
constexpr int32_t CMODE_VEL = 3; // 2026-10-14 実機確認済み(0x200+id, float32速度)

// 有効中のモータから返事がこの時間来なければ、止めてラッチする[ms]。有効中は
// 制御フレーム(5ms周期)ごとに返事が来るので、200msあれば誤検知しない
// (RobStrideのFEEDBACK_LOST_MSと同じ値)。
constexpr uint32_t FEEDBACK_LOST_MS = 200;
// ラッチ中にPCへ送る状態の値(モータ自身の状態コード0〜14とは重ならない)。
constexpr int16_t STATE_LATCHED = 15;
// 暴走を見つけて止めた時にPCへ送る状態の値(モータ自身の状態コードは0,1,5,6,8〜14で、7は使われない)。
constexpr int16_t STATE_RUNAWAY = 7;
// 暴走の見張りに使う返事が、これより古ければ見ない[ms](有効中は5msごとに返事が来る)。
constexpr uint32_t RUNAWAY_FB_FRESH_MS = 50;
// 送信キューが空かない時に待つ最大時間[ms]。ESCの電源が切れてACKが返らない時に、
// 制御ループが長く止まらないよう短くする(以前は20msで、1台あたり何回も待っていた)。
constexpr uint32_t SEND_TIMEOUT_MS = 2;

// 各モータのCAN ID。config.hppの DAMIAO_MOTORS(表の1行=1台)から作る。
struct MotorIds {
    uint16_t esc_id;     // 指令を受け取るCAN ID(ESC_ID)
    uint16_t master_id;  // 返事を送ってくるCAN ID(MST_ID)
    float max_vel_radps; // 速度の上限[rad/s]。表で省略すると0になり、DAMIAO_MAX_VEL_RADPSを使う
                         // (モータの種類で最高速度が違うため。2026-11-17、DM3519用に追加)
};
constexpr MotorIds kMotors[] = DAMIAO_MOTORS;
constexpr int kMotorCount = sizeof(kMotors) / sizeof(kMotors[0]); // 表の行数=台数

// ESC_IDは1〜15にすること。返事の1バイト目は「上4bit=状態、下4bit=ESC_ID」で、ESCは
// ESC_IDを4bitに切り詰めずに入れるため、16以上だと脱力中でも状態を「有効(1)」と読み違える
// (2026-11-09実機で確認: ESC_ID 0x11で起きた)。間違えた表はビルドで止める。
constexpr bool escIdsOk(int i = 0) {
    return i >= kMotorCount ||
           (kMotors[i].esc_id >= 1 && kMotors[i].esc_id <= 0x0F && escIdsOk(i + 1));
}
constexpr bool maxVelsOk(int i = 0) {
    return i >= kMotorCount || (kMotors[i].max_vel_radps >= 0.0f &&
                                kMotors[i].max_vel_radps <= DAMIAO_V_MAX && maxVelsOk(i + 1));
}
static_assert(escIdsOk(), "DAMIAO_MOTORSのESC_IDは1〜15(0x01〜0x0F)にすること");
static_assert(maxVelsOk(), "DAMIAO_MOTORSの速度の上限は0(=DAMIAO_MAX_VEL_RADPSを使う)〜DAMIAO_V_MAXにすること");

// モータmの速度の上限[rad/s]
constexpr float maxVelRadps(int m) {
    return kMotors[m].max_vel_radps > 0.0f ? kMotors[m].max_vel_radps : DAMIAO_MAX_VEL_RADPS;
}
static_assert(kMotorCount >= 1 && kMotorCount * SLOTS_PER_MOTOR <= Rx16NUM,
              "DAMIAO_MOTORSは1〜4行(PCとのデータ枠24個 ÷ 1台6個)");

// 有効化シーケンス(Disable -> ClearError -> TIMEOUT書込 -> CMODE書込 -> Enable)の
// 各ステップ。1ステップごとにINIT_STEP_MSだけ間を空ける。以前はdelay()で
// まとめて待っていたが、1台あたり約250ms処理が止まり、その間ほかのモータへの
// 指令が途切れて、そのモータが自身の通信タイムアウト(100ms)で止まってしまうため、
// ステップごとに進める方式にした(2026-11-02、2台対応)。
enum InitStep : int8_t {
    INIT_IDLE = -1, // 有効化シーケンス中ではない
    INIT_DISABLE = 0,
    INIT_CLEAR_ERROR,
    INIT_TIMEOUT,
    INIT_CMODE,
    INIT_ENABLE,
    INIT_WAIT_ENABLED, // Enableを送った後の待ち。終わったら制御フレームを送り始める
};
constexpr uint32_t INIT_STEP_MS = 50;

// Enable済み(制御フレームを送ってよい)か。
bool g_enabled[kMotorCount] = {false};
// 有効化シーケンス中/有効中のモード(MODE_VEL/MODE_POS_VEL)。モードが変わったら
// 一旦Disable+再初期化(モードレジスタ書き込み)してからEnableし直す。
int16_t g_enabled_mode[kMotorCount] = {MODE_DISABLED};
int8_t g_init_step[kMotorCount];
uint32_t g_init_next_ms[kMotorCount] = {0};
// 帰還で最後に受け取った状態コード(0=Disable, 1=Enable, それ以外=故障)。
uint8_t g_last_state[kMotorCount] = {0};
// モータ内部の位置 p_m [rad]。脱力中はレジスタ80の読み出しで更新し、有効中は
// 帰還の位置の変化(折り返しを補正)を足して追いかける。
float g_pm[kMotorCount] = {0};
bool g_pm_valid[kMotorCount] = {false};
float g_last_fb_pos[kMotorCount] = {0};
bool g_have_fb_pos[kMotorCount] = {false};
// ラッチ(上の「止める決まり」参照)。起動直後はPCからの指令がまだ無い=途絶扱いなので
// ラッチから始まり、PCが0を送ると外れる。
bool g_latched[kMotorCount];
uint32_t g_last_fb_ms[kMotorCount] = {0}; // 最後に返事(状態フレーム)を受け取った時刻
uint32_t g_enabled_at_ms[kMotorCount] = {0}; // 有効化が終わった時刻
float g_fb_vel[kMotorCount] = {0};          // 最後に受け取った速度[rad/s](暴走の見張り用)
RunawayGuard g_guard[kMotorCount];          // 暴走の見張り(runaway_guard.hpp)
bool g_latch_runaway[kMotorCount] = {false}; // ラッチの理由が暴走か(状態7で知らせる)

#ifdef DAMIAO_ORIGIN_EDGE_ENABLED
// 端の瞬間の位置の記録(上の説明を参照)
float g_edge_fb_pos = 0.0f;           // 端を記録するモータの、最後の帰還の位置[rad](±P_MAX)
float g_edge_fb_vel = 0.0f;           //                         最後の帰還の速度[rad/s]
uint32_t g_edge_fb_us = 0;            //                         その帰還を受け取った時刻[µs]
bool g_edge_have_fb = false;          // 帰還を1回でも受け取ったか
volatile uint32_t g_edge_isr_us = 0;  // 割り込みで取った、切り替わった時刻[µs]
volatile bool g_edge_isr_pending = false; // 割り込みが来て、まだ確かめていない
bool g_edge_level_on = false;         // 最後に確かめた端の後の状態(true = 原点 = 遮光)
uint16_t g_edge_count = 0;            // 端の回数(1〜16383 で回る。0 は「まだ無い」に取っておく)
#endif

// POS_VELを有効にしてよいか(内部の位置が分かっていて、小さいこと)。
bool posVelAllowed(int m) {
    return g_pm_valid[m] && std::fabs(g_pm[m]) <= POS_VEL_MAX_INTERNAL_RAD;
}

void sendStandard(uint32_t can_id, const uint8_t *data, uint8_t len) {
    twai_message_t tx{};
    tx.identifier = can_id;
    tx.extd = 0; // Damiaoは標準11bit ID
    tx.rtr = 0;
    tx.data_length_code = len;
    for (uint8_t i = 0; i < len; i++) {
        tx.data[i] = data[i];
    }
    // 失敗しても文字は出さない(PCとのシリアルにログが混ざるとフレームが壊れるため)。
    // 失敗回数は twai_util が数えている。
    twaiSend(tx, SEND_TIMEOUT_MS);
}

void sendControlCmd(uint16_t motor_can_id, uint8_t cmd) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd};
    sendStandard(motor_can_id, data, 8);
}

// レジスタ書き込みコマンド(固定ID 0x7FF)。
void writeRegister(uint16_t motor_can_id, uint8_t rid, int32_t value) {
    uint8_t can_id_l = motor_can_id & 0xFF;
    uint8_t can_id_h = (motor_can_id >> 8) & 0x07;
    uint8_t data[8] = {can_id_l, can_id_h, 0x55, rid, 0, 0, 0, 0};
    std::memcpy(&data[4], &value, 4);
    sendStandard(0x7FF, data, 8);
}

// レジスタ読み出し要求(固定ID 0x7FF, {id_lo, id_hi, 0x33, RID})。返信はMST_IDで届く。
void readRegister(uint16_t motor_can_id, uint8_t rid) {
    uint8_t data[8] = {(uint8_t)(motor_can_id & 0xFF), (uint8_t)((motor_can_id >> 8) & 0x07), 0x33, rid,
                       0, 0, 0, 0};
    sendStandard(0x7FF, data, 8);
}

void floatToBytesLE(float value, uint8_t *out4) {
    std::memcpy(out4, &value, 4);
}

void sendVel(uint16_t motor_can_id, float vel_radps) {
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    floatToBytesLE(vel_radps, data);
    sendStandard(0x200 + motor_can_id, data, 8);
}

void sendPosVel(uint16_t motor_can_id, float pos_rad, float vel_radps) {
    uint8_t data[8];
    floatToBytesLE(pos_rad, data);
    floatToBytesLE(vel_radps, data + 4);
    sendStandard(0x100 + motor_can_id, data, 8);
}

// モード切替+Enableの初期化シーケンスを1ステップ進める。実機で動作確認済みの
// Arduinoリファレンス実装(initMotor())と同じ順序: Disable -> ClearError ->
// モードレジスタ書き込み -> Enable(各ステップの間はINIT_STEP_MS)。
// 通信タイムアウトもここで毎回書き込む(RAMのみ。電源を切ると0に戻るため)。
// Enableを送ってから最初の制御フレームまではINIT_STEP_MS(50ms)で、
// モータの通信タイムアウト(100ms)より短い。
void stepInit(int m, uint32_t now_ms) {
    if ((int32_t)(now_ms - g_init_next_ms[m]) < 0) {
        return;
    }
    // 設定の書き込み(0x7FF)は、中継の構成では自分の順番が来るまで待つ(damiao_relay.hpp)
    if ((g_init_step[m] == INIT_TIMEOUT || g_init_step[m] == INIT_CMODE) && !relayConfigTurn()) {
        return;
    }
    const uint16_t id = kMotors[m].esc_id;
    switch (g_init_step[m]) {
    case INIT_DISABLE:
        sendControlCmd(id, CMD_DISABLE);
        break;
    case INIT_CLEAR_ERROR:
        sendControlCmd(id, CMD_CLEAR_ERROR);
        break;
    case INIT_TIMEOUT:
        writeRegister(id, RID_TIMEOUT, (int32_t)(DAMIAO_MOTOR_TIMEOUT_MS * 1000UL / TIMEOUT_UNIT_US));
        break;
    case INIT_CMODE:
        writeRegister(id, RID_CMODE,
                      (g_enabled_mode[m] == MODE_POS_VEL) ? CMODE_POS_VEL : CMODE_VEL);
        break;
    case INIT_ENABLE:
        sendControlCmd(id, CMD_ENABLE);
        break;
    case INIT_WAIT_ENABLED:
        g_enabled[m] = true;
        g_enabled_at_ms[m] = now_ms;
        g_init_step[m] = INIT_IDLE;
        return;
    default:
        g_init_step[m] = INIT_IDLE;
        return;
    }
    g_init_step[m]++;
    g_init_next_ms[m] = now_ms + INIT_STEP_MS;
}

// -------- CAN送信 (指令 -> DM3520) -------- //

// PCからの有効フレームがDAMIAO_CMD_TIMEOUT_MS以上途絶えていればtrue。
// DM3520自身の通信タイムアウト(RID9, 有効化シーケンスで設定)はESP32<->モータ間の
// 途絶用なので、PC<->ESP32間の途絶はここで止める(RobStrideの
// ROBSTRIDE_CMD_TIMEOUT_MSと同じ考え方。ros2canのMODE_CUBEMARSには無い)。
bool commandLinkLost() {
    const uint32_t last_ms = serialLastValidRxMs();
    if (last_ms == 0) {
        return true; // 起動後まだ一度も指令を受け取っていない
    }
    return (millis() - last_ms) > DAMIAO_CMD_TIMEOUT_MS;
}

void sendCommands() {
    const bool link_lost = commandLinkLost();
    // 1フレーム分の指令をまとめて取り出す(mode・target・vel_limitが別フレームの値と
    // 混ざらないように、serialTaskの書き込みとロックで排他した写しを使う)。
    int16_t rx[Rx16NUM];
    serialSnapshotRx(rx);
    const uint32_t now_ms = millis();
    for (int m = 0; m < kMotorCount; m++) {
        const int off = m * SLOTS_PER_MOTOR;
        const int16_t pc_mode = rx[off + 0]; // PCが送ってきたモード(そのままの値)

        // ---- ラッチ(先頭コメントの「止める決まり」) ----
        // 有効中に返事が来なくなった(ESCの電源断・CAN線抜けなど)
        if (g_enabled[m]) {
            const uint32_t since = std::max(g_last_fb_ms[m], g_enabled_at_ms[m]);
            if (now_ms - since > FEEDBACK_LOST_MS) {
                g_latched[m] = true;
            }
        }
        // モータが故障を返している
        if (g_last_state[m] != 0 && g_last_state[m] != 1) {
            g_latched[m] = true;
        }
        // PCからの指令が途絶えた。途絶は「PCが0を送った」とは扱わない
        if (link_lost) {
            g_latched[m] = true;
        } else if (pc_mode == MODE_DISABLED) {
            g_latched[m] = false; // PCが脱力を送った = 人が止まったことを確認した
            g_latch_runaway[m] = false;
        }

        int16_t mode = g_latched[m] ? MODE_DISABLED : pc_mode;
        // 内部の位置が大きい/不明なモータはPOS_VELにしない(上の RID_P_M の説明参照)。
        // 動作中に±P_MAXを超えた場合も止める。
        if (mode == MODE_POS_VEL) {
            const bool running = g_enabled[m] && g_enabled_mode[m] == MODE_POS_VEL;
            const bool ok = running ? (g_pm_valid[m] && std::fabs(g_pm[m]) <= DAMIAO_P_MAX)
                                    : posVelAllowed(m);
            if (!ok) {
                mode = MODE_DISABLED;
            }
        }

        // ---- 指令値の範囲チェック(serial_tx_201へ直接送られた場合も守る) ----
        // 速度はモータごとの上限(maxVelRadps)に丸める。角度制御の速さ上限が0以下なら有効にしない
        // (0だとESCの動きが決まらないため。RobStrideと同じ扱い)。角度は±12radに丸める
        // (内部の位置の上限POS_VEL_MAX_INTERNAL_RADの外へは行かせない)。
        float target = (float)(rx[off + 1] * (mode == MODE_VEL ? VEL_SCALE : POS_SCALE));
        float vel_limit = (float)(rx[off + 2] * VEL_SCALE);
        const float max_vel = maxVelRadps(m);
        if (mode == MODE_VEL) {
            target = std::min(std::max(target, -max_vel), max_vel);
        } else if (mode == MODE_POS_VEL) {
            if (vel_limit <= 0.0f) {
                mode = MODE_DISABLED;
            }
            vel_limit = std::min(vel_limit, max_vel);
            target = std::min(std::max(target, -POS_VEL_MAX_INTERNAL_RAD), POS_VEL_MAX_INTERNAL_RAD);
        }
        const uint16_t motor_can_id = kMotors[m].esc_id;

        // ---- 暴走の見張り(runaway_guard.hpp) ----
        // 有効化が終わって制御中で、返事が新しい時だけ見る。暴走なら脱力させて止めたまま(状態7)。
        if (g_enabled[m] && g_enabled_mode[m] == mode && (mode == MODE_VEL || mode == MODE_POS_VEL) &&
            (int32_t)(now_ms - g_last_fb_ms[m]) <= (int32_t)RUNAWAY_FB_FRESH_MS) {
            const float limit = (mode == MODE_VEL) ? max_vel : vel_limit;
            if (g_guard[m].update(mode == MODE_VEL, target, limit, g_fb_vel[m], now_ms)) {
                g_latched[m] = true;
                g_latch_runaway[m] = true;
                mode = MODE_DISABLED;
            }
        } else {
            g_guard[m].reset();
        }

        if (mode != MODE_VEL && mode != MODE_POS_VEL) {
            // 未知の値も含め、DISABLE以外の全てを安全側(無効化)として扱う。
            if (g_enabled[m] || g_init_step[m] != INIT_IDLE) {
                sendControlCmd(motor_can_id, CMD_DISABLE);
                g_enabled[m] = false;
                g_init_step[m] = INIT_IDLE;
                g_enabled_mode[m] = MODE_DISABLED;
            }
            continue;
        }

        if (g_enabled_mode[m] != mode || (!g_enabled[m] && g_init_step[m] == INIT_IDLE)) {
            // 初回Enable、またはモードが切り替わった場合は、
            // Disable -> ClearError -> モードレジスタ書き込み -> Enable の
            // 初期化シーケンスをやり直す(実機確認済みのArduinoリファレンス
            // 実装と同じ手順)。これを行わないとモータが制御フレームに
            // 一切反応しない。
            g_enabled[m] = false;
            g_enabled_mode[m] = mode;
            g_init_step[m] = INIT_DISABLE;
            g_init_next_ms[m] = now_ms;
        }
        if (!g_enabled[m]) {
            stepInit(m, now_ms); // シーケンス中は制御フレームを送らない
            continue;
        }

        if (mode == MODE_VEL) {
            sendVel(motor_can_id, target);
        } else { // MODE_POS_VEL
            sendPosVel(motor_can_id, target, vel_limit);
        }
    }
}

// Disable中に現在位置を読むため、Disableコマンドを定期的に送ってその返信
// (状態フレーム)を受け取る。モータは元々Disableなので動かない。
// これでROS側はEnable前に現在位置を知ることができ、Enable直後に目標位置へ
// 飛び出す事故を防げる。
// (公式STM32サンプルの帰還要求 0x7FF/0xCC は、このDM3520では返信が
//  無かったため使わない。2026-10-14実機確認)
void requestFeedbackWhileDisabled() {
    // 内部の位置(レジスタ80)の読み出し(0x7FF)。中継の構成では自分の順番が来てから送る
    static bool read_due[kMotorCount] = {false};
    if (relayConfigTurn()) {
        for (int m = 0; m < kMotorCount; m++) {
            if (read_due[m] && !g_enabled[m] && g_init_step[m] == INIT_IDLE) {
                readRegister(kMotors[m].esc_id, RID_P_M);
            }
            read_due[m] = false;
        }
    }

    constexpr uint32_t PERIOD_MS = 20; // 50Hz
    static uint32_t last_ms = 0;
    const uint32_t now_ms = millis();
    if (now_ms - last_ms < PERIOD_MS) {
        return;
    }
    last_ms = now_ms;
    static uint8_t tick = 0;
    tick++;
    for (int m = 0; m < kMotorCount; m++) {
        if (g_enabled[m] || g_init_step[m] != INIT_IDLE) {
            continue; // Enable中は制御フレームへの返信で帰還が来る。シーケンス中も送らない
        }
        if (tick % 10 == 0) { // 0.2秒ごとに内部の位置(レジスタ80)を読む
            read_due[m] = true;
        }
        // 故障(通信喪失13など)はClearErrorを送るまでモータ側に残り続ける。消すのは、
        // PCが0を送ってラッチが外れてから(ClearErrorも状態フレームを返し、Enableはしない)。
        // ラッチ中はDisableを送り、故障のコードをPCから見えるままにする。
        const bool fault = (g_last_state[m] != 0 && g_last_state[m] != 1);
        sendControlCmd(kMotors[m].esc_id, (fault && !g_latched[m]) ? CMD_CLEAR_ERROR : CMD_DISABLE);
    }
}

// -------- CAN受信 (DM3520 -> 帰還) -------- //

// 帰還フレームのCAN IDはモータIDではなくMaster ID(MST_ID。1台目は0x000、
// 2026-10-14確認)。CAN IDが各モータのMST_IDと一致し、かつデータ1バイト目の
// 下位4bit(=ESC_IDの下位4bit、公式STM32サンプルdm_motor_fbdata()と同じ)も
// 一致するモータを返す(MST_IDを共有している構成でも下位4bitで判別できる)。
int motorIndexForFeedback(uint32_t can_id, const uint8_t *d) {
    const uint8_t id_low4 = d[0] & 0x0F;
    for (int m = 0; m < kMotorCount; m++) {
        if (kMotors[m].master_id == can_id && (kMotors[m].esc_id & 0x0F) == id_low4)
            return m;
    }
    return -1;
}

// レジスタ読み書きの返信 {id_lo, id_hi, 0x33/0x55, RID, value...} を、
// 位置などの状態帰還と取り違えないための判定。どちらもMST_IDで届くので、CAN IDでは
// 区別できない。以前は byte0-2 だけで判定していたため、脱力中のモータが約-12.48rad
// (位置の下位バイトが0x33/0x55)で止まっていると、通常の帰還を返信と誤認していた
// (2026-11-06 PRレビュー指摘)。このファイルが使うRID(9,10,80)のときだけ返信とみなす。
// 通常の帰還でbyte3がこれらの値になるのは速度が-75rad/s以下の時だけで、このモータの
// 最高速度(48rad/s)ではありえない。
bool isRegisterReply(const uint8_t *d) {
    if (d[2] != 0x33 && d[2] != 0x55) {
        return false;
    }
    if (d[3] != RID_TIMEOUT && d[3] != RID_CMODE && d[3] != RID_P_M) {
        return false;
    }
    for (int m = 0; m < kMotorCount; m++) {
        if (d[0] == (kMotors[m].esc_id & 0xFF) && d[1] == ((kMotors[m].esc_id >> 8) & 0x07))
            return true;
    }
    return false;
}

// DM_CAN.py uint_to_float() と同じ変換式 (x_min~x_maxの範囲へ線形展開)。
float uintToFloat(uint16_t x, float x_min, float x_max, uint8_t bits) {
    const float span = x_max - x_min;
    const float norm = (float)x / (float)((1UL << bits) - 1UL);
    return norm * span + x_min;
}

// int16スロットへの変換。Arduino.hのmin/maxマクロがstd::clampと衝突する
// ため(cubemars.cppと同じ理由)、std::min/std::maxの組み合わせで手書きする。
int16_t physicalToSlot(double physical_value, double scale) {
    const long raw = lround(physical_value / scale);
    const long clamped = std::min<long>(std::max<long>(raw, INT16_MIN), INT16_MAX);
    return (int16_t)clamped;
}

void receiveFeedback() {
    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK) {
        if (relayHandleCan(rx_msg)) {
            continue; // 中継(HOST/ノード)のフレーム。damiao_relay.cppで処理した
        }
        if (rx_msg.extd || rx_msg.data_length_code != 8) {
            continue; // Damiaoの標準フィードバックフレームではない
        }
        const uint8_t *d = rx_msg.data;
        if (isRegisterReply(d)) {
            // 内部の位置(レジスタ80)の返信。脱力中に読んだ値で上書きする。
            // 返信はそのESCのMST_IDで届く。CAN IDも確かめる(1本の線に何枚もの基板が
            // つながる中継の構成では、他の基板が送った0x7FFの読み出し要求なども見えるため)。
            if (d[2] == 0x33 && d[3] == RID_P_M) {
                for (int m = 0; m < kMotorCount; m++) {
                    if (d[0] == (kMotors[m].esc_id & 0xFF) && rx_msg.identifier == kMotors[m].master_id &&
                        !g_enabled[m]) {
                        float v;
                        std::memcpy(&v, &d[4], 4);
                        if (std::isfinite(v)) {
                            g_pm[m] = v;
                            g_pm_valid[m] = true;
                        }
                    }
                }
            }
            continue;
        }
        // 帰還は各モータのMaster ID(MST_ID)で返ってくる。それ以外は無視。
        const int m = motorIndexForFeedback(rx_msg.identifier, d);
        if (m < 0) {
            continue;
        }
        const uint16_t q_uint = (uint16_t)((d[1] << 8) | d[2]);
        const uint16_t dq_uint = (uint16_t)((d[3] << 4) | (d[4] >> 4));
        const uint16_t tau_uint = (uint16_t)(((d[4] & 0x0F) << 8) | d[5]);

        const float position = uintToFloat(q_uint, -DAMIAO_P_MAX, DAMIAO_P_MAX, 16);
        const float velocity = uintToFloat(dq_uint, -DAMIAO_V_MAX, DAMIAO_V_MAX, 12);
        const float torque = uintToFloat(tau_uint, -DAMIAO_T_MAX, DAMIAO_T_MAX, 12);

        // 有効中は、内部の位置を帰還の位置の変化で追いかける(折り返しを補正)
        if (g_have_fb_pos[m] && g_pm_valid[m] && g_enabled[m]) {
            float dp = position - g_last_fb_pos[m];
            if (dp > DAMIAO_P_MAX) {
                dp -= 2.0f * DAMIAO_P_MAX;
            } else if (dp < -DAMIAO_P_MAX) {
                dp += 2.0f * DAMIAO_P_MAX;
            }
            g_pm[m] += dp;
        }
        g_last_fb_pos[m] = position;
        g_have_fb_pos[m] = true;
#ifdef DAMIAO_ORIGIN_EDGE_ENABLED
        if (m == DAMIAO_ORIGIN_EDGE_MOTOR) {
            // 端の瞬間の位置を出すために、帰還の位置・速度と受け取った時刻[µs]を覚える
            g_edge_fb_pos = position;
            g_edge_fb_vel = velocity;
            g_edge_fb_us = micros();
            g_edge_have_fb = true;
        }
#endif

        const int off = m * SLOTS_PER_MOTOR;
        // Tx側の+0〜+2は指令(Rx側)用のスロットで帰還では未使用だったため流用する。
        // 1台分の6スロットはロックしてまとめて書く(PCへ途中の値が混ざって出ないように)。
        g_last_state[m] = d[0] >> 4;
        g_last_fb_ms[m] = millis();
        g_fb_vel[m] = velocity;
        static int16_t fb_counter[kMotorCount] = {0};
        fb_counter[m]++;
        // ラッチ中は15(暴走で止めた時は7)を送る(モータ自身の故障コードがある時はそちらを優先)
        const bool motor_ok = g_last_state[m] == 0 || g_last_state[m] == 1;
        const int16_t latched_state = g_latch_runaway[m] ? STATE_RUNAWAY : STATE_LATCHED;
        const int16_t state_to_pc = (g_latched[m] && motor_ok) ? latched_state : (int16_t)g_last_state[m];
        const int16_t slots[SLOTS_PER_MOTOR] = {
            state_to_pc,              // 状態: 0=Disable 1=Enable 15=ESP32が止めている 7=暴走で止めた それ以外=故障
            fb_counter[m],            // 帰還の受信回数
            g_pm_valid[m] ? physicalToSlot(g_pm[m], INTERNAL_POS_SCALE) : (int16_t)INT16_MIN, // 内部の位置
            physicalToSlot(position, POS_SCALE),
            physicalToSlot(velocity, VEL_SCALE),
            physicalToSlot(torque, TORQUE_SCALE),
        };
        serialWriteTx(off, slots, SLOTS_PER_MOTOR);
    }
}

#ifdef DAMIAO_ORIGIN_SENSOR_ENABLED
static_assert(DAMIAO_ORIGIN_SENSOR_SLOT >= kMotorCount * SLOTS_PER_MOTOR && DAMIAO_ORIGIN_SENSOR_SLOT < Rx16NUM,
              "DAMIAO_ORIGIN_SENSOR_SLOTがモータの帰還と重なっている(19番はモータ4台の時は使えない)");

// 原点センサーの値: 1=空 2=原点
constexpr int16_t ORIGIN_EMPTY = 1;
constexpr int16_t ORIGIN_DETECTED = 2;
// 同じ読み取りがこの回数(×5ms)続いたら値を変える(ノイズ・チャタリング対策)
constexpr int ORIGIN_STABLE_COUNT = 3;

void readOriginSensor() {
    // NPN出力: ON = GNDに落ちる = LOW
    const bool dark_on = digitalRead(DAMIAO_ORIGIN_SENSOR_PIN) == LOW;
    const int16_t now = dark_on ? ORIGIN_DETECTED : ORIGIN_EMPTY;

    static int16_t candidate = 0;
    static int count = 0;
    static int16_t stable = 0; // 0 = まだ決まっていない(PCへは送らない)
    if (now == candidate) {
        if (count < ORIGIN_STABLE_COUNT) {
            count++;
        }
    } else {
        candidate = now;
        count = 1;
    }
    if (count >= ORIGIN_STABLE_COUNT) {
        stable = candidate;
    }
    if (stable != 0) {
        serialWriteTx(DAMIAO_ORIGIN_SENSOR_SLOT, &stable, 1);
    }
}
#endif

#ifdef DAMIAO_ORIGIN_EDGE_ENABLED
static_assert(DAMIAO_ORIGIN_EDGE_MOTOR >= 0 && DAMIAO_ORIGIN_EDGE_MOTOR < kMotorCount,
              "DAMIAO_ORIGIN_EDGE_MOTORはDAMIAO_MOTORSの行の範囲(0始まり)にすること");
static_assert(DAMIAO_ORIGIN_EDGE_POS_SLOT >= kMotorCount * SLOTS_PER_MOTOR && DAMIAO_ORIGIN_EDGE_POS_SLOT < Rx16NUM &&
                  DAMIAO_ORIGIN_EDGE_SEQ_SLOT >= kMotorCount * SLOTS_PER_MOTOR && DAMIAO_ORIGIN_EDGE_SEQ_SLOT < Rx16NUM,
              "DAMIAO_ORIGIN_EDGE_POS_SLOT・SEQ_SLOTがモータの帰還と重なっている(モータ3台以上の時は使えない)");
static_assert(DAMIAO_ORIGIN_EDGE_POS_SLOT != DAMIAO_ORIGIN_EDGE_SEQ_SLOT &&
                  DAMIAO_ORIGIN_EDGE_POS_SLOT != DAMIAO_ORIGIN_SENSOR_SLOT &&
                  DAMIAO_ORIGIN_EDGE_SEQ_SLOT != DAMIAO_ORIGIN_SENSOR_SLOT,
              "原点センサーの3つの枠(ON/OFF・端の位置・端の番号)は別々の番号にすること");

// 割り込み: 切り替わった時刻だけ取る(重い処理はしない)。確かめる前に来た2回目以降(チャタリング)は、
// 最初の時刻を残す
void IRAM_ATTR originEdgeIsr() {
    if (!g_edge_isr_pending) {
        g_edge_isr_us = micros();
        g_edge_isr_pending = true;
    }
}

// damiaoTask から 5ms ごとに呼ぶ: 割り込みの後 SETTLE_US たったらピンを読み直し、本物の端なら記録して送る
void processOriginEdge() {
    if (!g_edge_isr_pending) {
        return;
    }
    const uint32_t isr_us = g_edge_isr_us;
    const uint32_t now_us = micros();
    if ((uint32_t)(now_us - isr_us) < DAMIAO_ORIGIN_EDGE_SETTLE_US) {
        return; // まだ揺れているかもしれない
    }
    g_edge_isr_pending = false;
    const bool on = digitalRead(DAMIAO_ORIGIN_SENSOR_PIN) == LOW; // NPN: ON = LOW
    if (on == g_edge_level_on) {
        return; // 行って戻っただけ(チャタリング)。端ではない
    }
    g_edge_level_on = on;
    if (!g_edge_have_fb) {
        return; // 位置が分からない
    }
    // 端の時刻と帰還の時刻の差[s](端の方が前なら負)。離れすぎていたら位置を出せないので送らない
    const int32_t dt_us = (int32_t)(isr_us - g_edge_fb_us);
    if (dt_us > DAMIAO_ORIGIN_EDGE_MAX_AGE_US || dt_us < -DAMIAO_ORIGIN_EDGE_MAX_AGE_US) {
        return;
    }
    float pos = g_edge_fb_pos + g_edge_fb_vel * (dt_us * 1e-6f);
    // 帰還と同じ ±P_MAX の範囲に戻す
    if (pos > DAMIAO_P_MAX) {
        pos -= 2.0f * DAMIAO_P_MAX;
    } else if (pos < -DAMIAO_P_MAX) {
        pos += 2.0f * DAMIAO_P_MAX;
    }
    g_edge_count = (uint16_t)(g_edge_count % 0x3FFF + 1); // 1〜16383
    const int16_t pos_slot = physicalToSlot(pos, POS_SCALE);
    const int16_t seq_slot = (int16_t)(g_edge_count | (on ? 0x4000 : 0));
    // 位置を先に書いてから番号を書く(PC は番号が変わったら位置を読む)
    serialWriteTx(DAMIAO_ORIGIN_EDGE_POS_SLOT, &pos_slot, 1);
    serialWriteTx(DAMIAO_ORIGIN_EDGE_SEQ_SLOT, &seq_slot, 1);
}
#endif

} // namespace

void damiaoInit() {
    for (int m = 0; m < kMotorCount; m++) {
        g_init_step[m] = INIT_IDLE;
        g_latched[m] = true; // PCが0を送るまで動かさない
    }
#ifdef DAMIAO_ORIGIN_SENSOR_ENABLED
    pinMode(DAMIAO_ORIGIN_SENSOR_PIN, INPUT_PULLUP);
#endif
#ifdef DAMIAO_ORIGIN_EDGE_ENABLED
    g_edge_level_on = digitalRead(DAMIAO_ORIGIN_SENSOR_PIN) == LOW;
    attachInterrupt(digitalPinToInterrupt(DAMIAO_ORIGIN_SENSOR_PIN), originEdgeIsr, CHANGE);
#endif
    // 受信キューは返事が数台分まとめて届いても溢れないよう少し長めにする。
    // 中継の構成では、線上の全部(8台のESCの指令と返事、中継)が届くので、さらに長くし、
    // 送信キューも中継の分(1周期に最大18通)を入れられるようにする。
#if DAMIAO_RELAY_ENABLED
    if (!twaiInstall(64, 32)) {
#else
    if (!twaiInstall(16)) {
#endif
        Serial.println("[ERR] damiao: TWAI install failed");
        while (1)
            ;
    }
}

void damiaoTask(void *pvParameters) {
    while (1) {
        twaiRecoverIfNeeded();
        receiveFeedback();
        relayTurnTick(millis()); // 中継: 設定の読み書き(0x7FF)をしてよい基板の順番。使わない時は何もしない
        sendCommands();
        relayTick(millis()); // 中継(HOST: 指令をノードへ、ノード: 帰還をHOSTへ)。使わない時は何もしない
        requestFeedbackWhileDisabled();
#ifdef DAMIAO_ORIGIN_SENSOR_ENABLED
        readOriginSensor();
#endif
#ifdef DAMIAO_ORIGIN_EDGE_ENABLED
        processOriginEdge();
#endif
        // 既定は5ms=200Hz (ros2canのcubemars.cpp/robomas.cppと同じ周期)。中継の構成では10ms
        vTaskDelay(pdMS_TO_TICKS(DAMIAO_TASK_PERIOD_MS));
    }
}
