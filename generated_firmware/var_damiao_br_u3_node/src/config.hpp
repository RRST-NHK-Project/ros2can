/*====================================================================
<config.h>
書き込み前にここでIDと動作モードを設定してください．MDやサーボの設定もここで行います．
MDは基本的に変更不要ですが，サーボは型番、機構に応じて適切に設定する必要があります．
Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <Arduino.h>

// ================= 基本設定 =================

// IDの設定，シリアルフレームのDEVICE_IDとして使用します。
// このディレクトリはGUIの「ファーム生成」のテンプレートなので、既定はCANホスト(101)の
// ままにする(2026-11-06 PRレビュー指摘: 既定をDamiaoにすると、設定を変えずにビルドした
// 時に既存のCANホスト構成で動かなくなる)。実機ごとの設定は generated_firmware/<名前>/ に置く。
// MODE_DAMIAO/MODE_ROBSTRIDE(独立デバイス)は既存のCANホスト/ノード(101-104)と
// 衝突しない番号を使うこと: Damiao=201(generated_firmware/soki_damiao_201)、
// RobStride=202(generated_firmware/soki_robstride_202)。
#define DEVICE_ID 208 // BR独ステ4輪: 独ステ3(ノード・USBにつながない)

// CAN_IDは3桁形式で指定します。
// 1桁目はバス番号、末尾2桁はノード番号を表します。
// 例: 101, 102, 103, 104
#define CAN_ID 101

// モードの設定，どれか一つをコメントアウト解除すること
// #define MODE_CAN
// #define MODE_CAN_HOST
// #define MODE_IO
// #define MODE_DEBUG
// #define MODE_CAN_MONITOR
// #define MODE_ROBOMAS
// #define MODE_CUBEMARS
#define MODE_DAMIAO
// #define MODE_ROBSTRIDE

// ================= 基板バリアントの設定 =================
// このマイコン(XIAO ESP32-S3)を搭載する基板ごとにピン配置が異なるため、
// defs.hppの「ピンの定義」で参照する基板を1つ選択すること。
#define BOARD_SOKI 1 // soki本体基板(root_theta/tip_theta用CubeMars、z/r用ロボマス。既存のピン配置)
#define BOARD_MES 2  // 新規基板(2026-09-03追加、ENC1/ENC2/MD1/MD2 + SW1、CAN=D6/D7)
#define BOARD_SS 3   // 新規基板(2026-09-03追加、SERVO1-5 + TR1-4(ソレノイドバルブ)、CAN=D6/D7)
#define BOARD_VAR 4  // 新規基板(2026-11-21追加、ENC1 + ENC2(MD1とピン共有) + SW1-3、CAN=RX2/TX1、SOKIと同じ)

// MES/SSはMODE_CAN/MODE_CAN_HOST(ノード/スロット方式のIO)専用に入出力ロジックを
// 実装済み(pin_ctrl_init.cpp/pin_ctrl_task.cpp)。MODE_IO(非CAN単体)はBOARD_SOKI
// とBOARD_VARのみ対応(Rx_16Data/Tx_16Dataの直接インデックスがSOKIのSERVO/SW配置前提
// のため。BOARD_VARはSOKIからサーボとMD2を除いた構成で、スロット位置はSOKIと同じ)。
// BOARD_SOKIは既存動作のまま変更なし。
#define BOARD_VARIANT BOARD_VAR

// ================= MD関連 =================
// ENC1_MD/ENC2_MD(下記)でENCポートをMDへ切替えた場合のみ有効。
// MDはENCのA/Bピンを流用するため、実機はDCモータ非搭載の想定のまま
// (この設定は使わずENC1_MD=0/ENC2_MD=0のまま)でも変更不要。
#define MD_PWM_FREQ 20000   // MDのPWM周波数（Hz）
#define MD_PWM_RESOLUTION 8 // MDのPWM分解能（bit）

// ================= サーボ関連 =================

// サーボ関連の設定、使用するサーボに応じて変更
#define SERVO_PWM_FREQ 50       // サーボPWM周波数（Hz）
#define SERVO_PWM_RESOLUTION 14 // サーボPWM分解能（bit）

// サーボの最小・最大パルス幅、角度範囲、初期角度の設定
#define SERVO1_MIN_US 500
#define SERVO1_MAX_US 2500
#define SERVO1_MIN_DEG 0
#define SERVO1_MAX_DEG 270
#define SERVO1_INIT_DEG 0

#define SERVO2_MIN_US 500
#define SERVO2_MAX_US 2500
#define SERVO2_MIN_DEG 0
#define SERVO2_MAX_DEG 270
#define SERVO2_INIT_DEG 0

#define SERVO3_MIN_US 500
#define SERVO3_MAX_US 2500
#define SERVO3_MIN_DEG 0
#define SERVO3_MAX_DEG 270
#define SERVO3_INIT_DEG 0

#define SERVO4_MIN_US 500
#define SERVO4_MAX_US 2500
#define SERVO4_MIN_DEG 0
#define SERVO4_MAX_DEG 270
#define SERVO4_INIT_DEG 0

// SERVO5はBOARD_SS専用(defs.hppでBOARD_SS選択時のみSERVO5ピンが定義される)
#define SERVO5_MIN_US 500
#define SERVO5_MAX_US 2500
#define SERVO5_MIN_DEG 0
#define SERVO5_MAX_DEG 270
#define SERVO5_INIT_DEG 0

// ================= 高度な設定（通常は変更不要） =================

// 以下の設定は必要に応じて変更
#define ENABLE_LED 1 // 状態表示LEDを有効にする場合1に設定

// 汎用（MULTI）ポートの設定（スイッチ入力:0, サーボ出力:1, デジタル出力:2）
// デジタル出力(2)はSERVOn_MIN_US等の角度/パルス幅設定を無視し、指令値が0か
// 非0かでHIGH/LOWを出力する(pin_ctrl_task.cppのIO_Servo_Outout()参照)。
#define MULTI1 0
#define MULTI2 0
#define MULTI3 0

// ENC/MDポートの設定（エンコーダ:0, MD:1）
// ENC1(ENC1_A/ENC1_B)をMD1のPWM/DIRへ、ENC2(ENC2_A/ENC2_B)をMD2のPWM/DIRへ転用する。
// MDに切替えたチャンネルはエンコーダとして読めなくなる(帰還スロットは0固定になる)。
// BOARD_MESはMD1/MD2がENCと別ピン(常時専用)のため、この2つはBOARD_SOKI専用。
// 例外としてBOARD_VARはENC2_MDだけを参照し、ENC2(ENC2_A/ENC2_B)をMD1のPWM/DIRへ転用する
// (BOARD_VARにはMD2が無く、ENC1は常時エンコーダのためENC1_MDは参照しない)。
#define ENC1_MD 1
#define ENC2_MD 0 // ENC2は原点センサーの入力(MDには使わない)

// BOARD_MES専用: ENC2(ENC2_A/ENC2_B)とSW2/SW3はピン共有のため、どちらで使うか選択する
// (0=ENC2をエンコーダとして使用、1=SW2/SW3をスイッチとして使用)。
#define ENC2_SW 0

// CANのノード割り当て設定
// 1つのCANバス上でCAN_NODE_COUNTノードまで対応し、1ノードあたりCAN_SLOTS_PER_NODE
// スロットをCANで送受信する。ビットレートは1Mbps固定(can_task.cpp)。
// MODE_ROBOMAS/MODE_CUBEMARSと同じ物理バスに同居させる場合でも指令/帰還のCAN ID帯が
// 重ならないよう設計されているが、CAN_NODE_COUNTを大きくしすぎるとロボマス側の
// ID帯(0x1FE, 0x200-0x208)に近づくため、増やす場合は帰還ID(0x180 + node*16 + chunk)
// の上限がそこへ届かないことを確認すること。
// 重要: ここは「対応可能な最大数」ではなく「実際にバスへ接続されているノード数
// (ホスト自身を含む)」に必ず合わせること。ホストは毎周期、自分以外の
// [0, CAN_NODE_COUNT) 全ノードへ指令フレームを送信するため、存在しないノード宛の
// 分だけACKエラーが発生し続け、ホスト自身のCANコントローラがBus-Offに陥る
// (実測: 4ノード設定・実接続2台の場合、起動後約40msでBus-Off)。
// 現在の実接続(BOARD_SOKI): ホスト(node0)+STM32 b-g431-esc1_can2io(node1)の2台のみ。
//
// BOARD_SS(SERVO1-5+TR1-4=9指令チャンネル)はCAN_SLOTS_PER_NODE=5に収まらないため
// 9へ拡張し、Tx_16Data/Rx_16Dataの24スロット枠に収まるようCAN_NODE_COUNTを2
// (host+1)までに抑えている(下のstatic_assert相当のチェックも参照)。この値を
// 手で変える場合は必ず CAN_NODE_COUNT * CAN_SLOTS_PER_NODE <= 24 を保つこと。
#if BOARD_VARIANT == BOARD_SS
#define CAN_NODE_COUNT 2
#define CAN_SLOTS_PER_NODE 9
#else
#define CAN_NODE_COUNT 4
#define CAN_SLOTS_PER_NODE 5
#endif

#if (CAN_NODE_COUNT * CAN_SLOTS_PER_NODE) > 24
#error "CAN_NODE_COUNT * CAN_SLOTS_PER_NODE exceeds the 24-slot Tx_16Data/Rx_16Data buffer (frame_data.hpp)"
#endif

// CAN_ID の下位2桁をノード番号として使用する。
// 例: CAN_ID=101 -> node 1, CAN_ID=102 -> node 2, CAN_ID=103 -> node 3, CAN_ID=104 -> node 4
#define CAN_NODE_INDEX ((CAN_ID % 100U) - 1U)

// ホスト自身のCAN状態(TxErrCnt/RxErrCnt/bus_error等)を500msごとにSerial.println
// で出力する診断ログ(can_task.cpp printHostCanDiagnostics, MODE_CAN_HOSTのみ有効)。
// このテキスト出力はros2canが読んでいるのと同じUSBシリアル(Serial)に直接書き込まれる
// ため、有効にするとserial_bridgeバイナリフレームと混ざり、ros2can側で
// 「不正な同期バイトを破棄」が継続的に発生する(実機で確認済み)。CAN bus_off等の
// 切り分けで必要な時だけ1にし、普段(ros2can使用時)は0のままにすること。
#define CAN_HOST_DIAG_ENABLE 0

// ================= CANモニタ関連 (MODE_CAN_MONITORのみ有効) =================
// バス上の任意のトラフィックを観測するための設定。ホスト用のCAN_NODE_COUNTとは
// 独立しており、ここで設定した範囲外のノードから来たフレームも
// CAN_MONITOR_RAW_ENABLEが1であれば生データとして出力される(汎用スニファ)。

#define CAN_MONITOR_RAW_ENABLE 1     // 1=受信した全フレームをID/DLC/生バイトでそのまま出力
#define CAN_MONITOR_SUMMARY_ENABLE 1 // 1=node/slot単位にデコードした要約も併せて出力
#define CAN_MONITOR_MAX_NODES 16     // 要約デコード対象のノード数上限(CAN_NODE_COUNTと無関係)

// ================= ロボマス関連 (MODE_ROBOMASのみ有効) =================
// MODE_ROBOMASはxiao-esp32-s3_can2ioのノード/スロット分配方式とは別系統で、
// DJI RoboMasterシリーズのCANプロトコル(1Mbps固定, ID固定)を直接喋る独立デバイス
// として動作する。1マイコン(1バス)には同一機種のみ最大4台まで接続可能。
// ノード/スロット分配方式(MODE_CAN等)側もcan_task.cppで1Mbpsに統一してあるため、
// 同一物理バスへの混在自体は可能(CAN IDが重ならないよう設計されている)。ただし
// robomasTaskの指令送信は200Hzに落としてある(1kHzのままだとCubeMars/センサノードと
// 合計したバス帯域を超えるため)。詳細・帯域見積りはREADME.md参照。

#define ROBOMAS_MOTOR_M3508 1  // C620 + M3508 (メカナム/足回り等、ギア比19.2)
#define ROBOMAS_MOTOR_M2006 2  // C610 + M2006 (小型アクチュエータ等、ギア比36.0)
#define ROBOMAS_MOTOR_GM6020 3 // GM6020 (ダイレクトドライブ、ギア無し)

// 使用するモータ機種を1つ選択すること。
#define ROBOMAS_MOTOR_TYPE ROBOMAS_MOTOR_M2006

// 速度PIDゲイン初期値。2026-09-09までは「ros2can(PC)側からは変更できない固定値」
// だったが、MITモードのkp/kd/current_ffと同様にCAN経由で毎周期ROSから可変にできる
// ようにした(下記「速度モード ゲイン/電流上限のROS可変スロット」参照、robomas.cppの
// control_mode=ROBOMAS_MODE_VELOCITY時のみ参照)。ここの#defineはPIDController構築時の
// 初期値としてのみ使われ、ROSから一度でも値が送られれば(通常は起動直後の最初の周期から)
// 上書きされて実質参照されなくなる。全ゼロ(E-STOP/未接続時)ではKp=Ki=Kd=最大電流=0に
// なり安全側(速度指令があっても出力0)なので、ROS側(homing_node.py等)は速度モードを
// 使う際に必ずゲイン・電流上限スロットも送ること。
#if ROBOMAS_MOTOR_TYPE == ROBOMAS_MOTOR_M3508
#define ROBOMAS_KP_VEL 0.8f
#define ROBOMAS_KI_VEL 0.0f
#define ROBOMAS_KD_VEL 0.05f
#define ROBOMAS_OUTPUT_GAIN 10.0f   // PID出力 -> 電流指令[A]への換算係数
#define ROBOMAS_MAX_CURRENT_A 20.0f // 電流指令の飽和値[A] (C620仕様上限、MITモード用)
// 速度モード用の電流上限(2026-09-09追加。M2006の項のコメント参照)。M3508は
// MITモードでガクガクの問題が出ていないため、ひとまずMITモードと同じ値のまま。
#define ROBOMAS_MAX_CURRENT_VEL_A 20.0f
#elif ROBOMAS_MOTOR_TYPE == ROBOMAS_MOTOR_M2006
// Kp=0.8のため誤差1.25rpm(=max_out/Kp)を超えると出力は電流上限(ROBOMAS_MAX_
// CURRENT_A)に張り付く。目標200rpmに対し実測が183rpm付近で頭打ちなのはこの
// 電流上限による飽和であり、ゲインでは解消しない(電流上限を上げない前提で
// 追い込む場合はここが天井)。
// Kdは旧増分PID(dt未除算)向けの値0.02のままだった。PID.hppのDifferential_は
// dtで除算する実装のため、dt≈1msでは同じKd値でも実効ゲインが約1000倍になり、
// 速度センサの数rpmのノイズがそのまま数十A相当に増幅されて出力を瞬間的に
// デサチュレートさせ、リップルの原因になっていた。dt換算(Kd_new≈Kd_old*dt)で
// 0とみなせる値まで下げる。
#define ROBOMAS_KP_VEL 0.8f
#define ROBOMAS_KI_VEL 0.0f
#define ROBOMAS_KD_VEL 0.0f
#define ROBOMAS_OUTPUT_GAIN 1.0f
// 2026-09-09、ユーザー指摘: 「M2006は10Aいけるはず」。C610の実仕様上限は10A
// (robomas.cppのsendCurC620()がM2006向けに MAX_CUR=10.0f / MAX_CUR_VAL=10000
// でCAN送信をクランプしているのがその根拠。以前ここは1.0Aだった)。ここ
// (ROBOMAS_MAX_CURRENT_A、MIT/速度PID制御ループ側のソフトウェア飽和値)は
// sendCurC620()より手前でconstrainFloat()により先に頭打ちにしていたため、
// 実際にはCAN配線上送れる10Aの1/10しか出せていなかった。差動z/rの「動き出し
// トルク不足」の主因はゲイン不足よりこの制限自体だった可能性が高い。
// 仕様上限10Aへ一気に引き上げるのは発熱・機構への負荷の観点で急すぎるため、
// 段階的な引き上げとしてまず5.0Aへ変更(ユーザー判断、2026-09-09)。実機で
// 発熱・振動・機構の負荷を確認しながら、必要ならさらに引き上げること。
//
// ただし5.0Aへの引き上げ後、ホーミング(速度モード)がガクガクする副作用が
// 出た(ユーザー報告、2026-09-09)。速度モードの電流上限は元々1.25rpm
// (=1.0A/ROBOMAS_KP_VEL)を超えると1.0Aへ張り付く設計で、1.0Aという飽和が
// 事実上のダンピングとして働いていた。5.0Aまで出せるようになったことで
// 誤差1.25~6.25rpmの範囲で最大5倍の電流が出るようになり、Kd=0(微分ダンピング
// 無し)のP制御がこの領域で強く効きすぎて振動するようになった。
// MITモード(位置制御、動き出しトルク不足の対策が必要)と速度モード(ホーミング、
// 元の1.0Aで安定していた)とで要求が異なるため、電流上限をモードごとに分離した
// (ユーザー指定:「速度制御モードのときのみ1.0Aに制限」)。ROBOMAS_MAX_CURRENT_A
// はMITモード用(5.0A)、ROBOMAS_MAX_CURRENT_VEL_Aは速度モード用(元の1.0Aへ復元)。
// robomas.cppのrobomasTask()側で使い分けること。
#define ROBOMAS_MAX_CURRENT_A 5.0f
#define ROBOMAS_MAX_CURRENT_VEL_A 1.0f
#elif ROBOMAS_MOTOR_TYPE == ROBOMAS_MOTOR_GM6020
// PD制御 (Ki=0)。実測: P単独でKp=0.0080から振動 -> 限界感度 Ku=0.0080。
//
// Kd: PID.hppのDifferential_は -(current - last_current)/dt とdtで除算するので、
//     Kdは連続系の単位[A*s/rpm]そのまま。微分先行時間Tdとは Kd = Kp * Td。
//     ここを増分形PID(dt未除算)の感覚で書くとdt≈1msのぶん1000倍になり、速度の
//     量子化1LSB(1rpm)だけで Kd*(1/0.001)=Kd*1000 [A] のキックが出て出力が全振幅
//     で飽和・反転し、停止中でも激しく振動する(M2006の項と同じ罠)。
//     Tdの上限を決めるのもこの量子化。Td=4msなら1LSBあたり25.6mA(上限3Aの0.9%)で
//     許容範囲、Td=10ms以上ではノイズの増幅が信号を上回る。
//     Td=4ms採用 -> Kd = Kp * 0.004。Kpを動かすときはこの比を保つこと。
// Kp: ZNのPD則 0.8*Ku = 0.0064 から開始。Dの位相進みでKu自体が上がるはずなので、
//     無音なら 0.0080 -> 0.0100 と上げられる(その都度Kdも上式で追随させる)。
//
// Kiは意図的に0。ただし摩擦・コギング抗力を打ち消す電流(実測55mA)をP項だけで
// 作ることになるため、55mA/Kp = 8.6rpm の定常偏差が恒久的に残る。PもDも偏差ゼロ
// では出力ゼロなのでこれは消えない。許容できない場合のみKiを戻すこと。
#define ROBOMAS_KP_VEL 0.02f
#define ROBOMAS_KI_VEL 0.0f
#define ROBOMAS_KD_VEL 0.0000256f
#define ROBOMAS_OUTPUT_GAIN 1.0f
// sendCurGm6020()が±3.0A(±16384)で切っているので外側もそこに合わせる。
// 10.0Aのままだと飽和点が実効上限とずれ、アンチワインドアップが機能しない。
#define ROBOMAS_MAX_CURRENT_A 3.0f
// 速度モード用の電流上限(2026-09-09追加。M2006の項のコメント参照)。GM6020は
// MITモードでガクガクの問題が出ていないため、ひとまずMITモードと同じ値のまま。
#define ROBOMAS_MAX_CURRENT_VEL_A 3.0f
#else
#error "ROBOMAS_MOTOR_TYPE: unknown motor type"
#endif

// ---- 速度モード ゲイン/電流上限のROS可変スロット (2026-09-09追加) ----
// MITモードは24スロットを全て(target/control_mode/velocity_ff/kp/kd/current_ff)
// 使い切っているが、速度モード(control_mode=ROBOMAS_MODE_VELOCITY)ではMIT専用の
// スロット8-23が未使用のまま(homing_node.py等はtarget(0-3)しか埋めていない)だった。
// これを流用し、速度PID(vel_pid[])のKp/Ki/Kd、および速度モード用電流上限
// (ROBOMAS_MAX_CURRENT_VEL_A相当)を毎周期ROSから送れるようにした(robomas.cpp
// robomasTask()のROBOMAS_MODE_VELOCITY分岐参照)。MITモード用電流上限
// (ROBOMAS_MAX_CURRENT_A)は既に24スロット使い切っているため対象外(引き続き
// この#defineのコンパイル時固定値のまま)。
// Kdは速度モードでは(上記M2006の項のコメント参照)dt換算で極小値を扱うため、
// MITのKD_LSB(0.0001)と同じ粗さだと分解能が足りない。専用に細かいLSBを使う。
#define ROBOMAS_VEL_KP_LSB 0.001f            // 比例ゲイン。0.001/LSB(速度モード出力単位)
#define ROBOMAS_VEL_KI_LSB 0.001f            // 積分ゲイン。0.001/LSB
#define ROBOMAS_VEL_KD_LSB 0.0000005f        // 微分ゲイン。0.0000005/LSB(dt換算後の極小値用)
#define ROBOMAS_VEL_MAX_CURRENT_LSB 0.001f   // 速度モード電流上限。0.001A/LSB

// ---- MIT(位置PD制御)モード関連 ----
// CubeMarsのMITモードと異なり、ロボマス側ESC(C610/C620)やGM6020はCANで生の電流指令
// しか受け付けずアクチュエータ内蔵の位置/トルク制御が無いため、位置PD制御ループ
// 自体をこのマイコン(ESP32)側で計算し、結果をそのまま既存のsendCurrentCommand()
// (電流指令)へ渡す(モータへの新しいCANフレーム形式は不要、robomas.cpp参照)。
// 位置フィードバックはロボマス内蔵ロータエンコーダ(angle[]/vel[])を使うため、
// ベルト・プーリー等の外部伝達機構のバックラッシュ/弾性誤差はここでは補正できない
// (外付けエンコーダを真値とする用途に使う場合は許容できるか要検討、
// note/hardware_mapping.txtのz_joint/r_joint節参照)。
// Kp/Kd/current_ffは速度モードのROBOMAS_KP_VEL等と異なりコンパイル時固定値ではなく、
// CAN経由で毎周期ROSから送られる可変値(robomas.cppのcontrol_mode=ROBOMAS_MODE_MIT
// 時のみ参照)。値は暫定のスケール定数であり、実機チューニングで変更してよい。
// 目標位置(target流用)はint16スロットなので、0.1deg/LSBのままだと±3276.7deg
// (出力軸換算で約±9.1回転)までしか指令できない。soki z/r軸のように出力軸換算で
// 約9回転に迫る可動域がある用途向けに1deg/LSBへ粗くし、±32767deg(約±91回転)
// まで拡張してある(プーリー半径11.46mm相当の機構なら1deg≈0.2mmでまだ十分な分解能)。
// 更に多回転が必要になった場合は、2スロットを結合してint32化する等の対応が必要。
#define ROBOMAS_MIT_POSITION_LSB_DEG 1.0f    // 目標位置(target流用)。1deg/LSB、出力軸角度
#define ROBOMAS_MIT_VELOCITY_FF_LSB_RPM 1.0f // 目標速度FF。1rpm/LSB、出力軸rpm
#define ROBOMAS_MIT_KP_LSB 0.001f            // 比例ゲイン。0.001(A/deg)/LSB
#define ROBOMAS_MIT_KD_LSB 0.0001f           // 微分ゲイン。0.0001(A/rpm)/LSB
#define ROBOMAS_MIT_CURRENT_FF_LSB_A 0.001f  // 電流フィードフォワード。0.001A/LSB

// ---- CAN帰還(ESC->本機)の途絶検出 ----
// ESC(C610/C620)側だけ電源を落とす/入れ直しても本基板(マイコン)自体は動き続ける
// 構成(ユーザー報告: マイコンの電源は入れたまま他モーターの電源を落として再起動)
// では、何もしないとreceiveFeedback()が更新しなくなったangle[]/vel[]を「現在値」
// としてMIT位置PD制御・ホストへの帰還送信の両方に使い続けてしまい、ESC電源復帰の
// 瞬間に古いangle[]と(host側は途絶に気付かず送り続けている)新しい指令値との差分
// で電流指令が急変し、モータが唐突に動き出す不具合の原因になっていた
// (2026-09-08、robomas.cpp receiveFeedback()/robomasTask()参照)。
#define ROBOMAS_FEEDBACK_STALE_MS 100  // これ以上帰還が来なければ「途絶」とみなす
                                        // (通常の帰還間隔5msに対し十分大きく、
                                        // 電源off/onの時間スケールに対しては
                                        // 十分小さい)
#define ROBOMAS_RESYNC_HOLD_MS 200     // 途絶から復帰した直後、電流指令を0に
                                        // 固定しておく猶予時間

// ================= CubeMars AK関連 (MODE_CUBEMARSのみ有効) =================
// MODE_CUBEMARSはMODE_ROBOMASと同様、xiao-esp32-s3_can2ioのノード/スロット分配方式
// とは別系統で、CubeMars AKシリーズのServo(CAN)モードプロトコル(1Mbps固定、
// AK Series Module Product Manual V3.2.0 4.1節)を直接喋る独立デバイスとして動作
// する。速度/位置ともアクチュエータ内蔵のクローズドループがそのまま追従するため、
// ロボマスのGM6020のようなホスト側速度PIDは不要。
// 1マイコン(1バス)には最大 CUBEMARS_MOTOR_COUNT 台まで接続可能。
// ノード/スロット分配方式・MODE_ROBOMASとは1Mbpsに統一済みのため同一物理バスへの
// 混在も可能(CAN IDは重ならない設計)。cubemarsTaskの指令送信は200Hzに落として
// あり、1kHzのままだと合計バス帯域を超える点に注意(README.md参照)。
// AKアクチュエータ自身の帰還フレーム(function ID 0x29)はホストの指令頻度とは
// 無関係にアクチュエータ側のタイマで自律送信されるため、こちらの帯域は
// robomasTask/cubemarsTaskの送信頻度を下げても減らない。

#define CUBEMARS_MOTOR_COUNT 4 // 1バスあたりの接続台数(最大4)

// 各モータのCAN ID (R-Link CubeMarsTool の Application Configuration -> CAN ID
// 設定と一致させること。1台ずつ重複しない値を書き込んでおく)
#define CUBEMARS_MOTOR_ID_1 101
#define CUBEMARS_MOTOR_ID_2 102
#define CUBEMARS_MOTOR_ID_3 103
#define CUBEMARS_MOTOR_ID_4 104

// ---- MIT(Force Control)モード関連 (AK Series Module Product Manual V3.2.0 4.2節) ----
// MITモードはServo(CAN)モードと同じ拡張ID方式(control_mode_id<<8 | driver_id)の
// 別モード(control_mode_id=8)で、位置・速度・トルクFF・Kp・Kdを同時に指令し
// モータ側で torque = Kp*(p_des-p) + Kd*(v_des-v) + t_ff を計算するインピーダンス制御。
// 有効化はcubemars.cpp側、ホストからの選択はcontrol_modeスロット(=2)で行う。
//
// 下記のP/V/T(位置・速度・トルク)レンジはホスト側のエンコード基準であり、
// モータ側のデコード基準(ファーム内蔵、R-Linkからは変更不可)と一致していないと
// 指令値の意味(rad, rad/s, N・m)がズレて意図しない速度・トルクが出力される。
// 値は AK Series Module Driver Manual V1.0.18 (AK 2.0 Robotic Actuator向け) 5.3節
// Parameter rangeテーブルのAK40-10行から採用。ただし同マニュアルはAK 2.0世代向けで
// あり、本機のAK40-10 V3.0(AK Series Module Product Manual V3.2.0对象、AK 3.0
// Robotic Actuator向け)にはAK40-10自体の記載が無い。ハードウェア世代差の影響は
// 小さいと考えられるが、使用前にR-Link(CubeMarsTool)のMIT Controlタブで実機の値を
// 確認することが望ましい。Kp/Kdレンジ(0-500 / 0-5)は全モータ共通の値として両
// マニュアルに明記されているためそのまま使用してよい。
#define CUBEMARS_MIT_P_MIN_RAD -12.5f
#define CUBEMARS_MIT_P_MAX_RAD 12.5f
#define CUBEMARS_MIT_V_MIN_RADPS -45.5f
#define CUBEMARS_MIT_V_MAX_RADPS 45.5f
#define CUBEMARS_MIT_T_MIN_NM -5.0f
#define CUBEMARS_MIT_T_MAX_NM 5.0f
#define CUBEMARS_MIT_KP_MIN 0.0f
#define CUBEMARS_MIT_KP_MAX 500.0f
#define CUBEMARS_MIT_KD_MIN 0.0f
#define CUBEMARS_MIT_KD_MAX 5.0f

// ================= Damiao関連 (MODE_DAMIAOのみ有効) =================
// Damiao DM3520(ESC)+DM2325(モータ) をCAN(1Mbps)で直接動かすモード。
// 【CAN線はDamiao専用にすること】Damiaoの指令ID(0x100+ESC_ID, 0x200+ESC_ID)は、
// ノード分配(0x100/0x180帯)やロボマス(0x1FE, 0x200-0x208)と重なるため、他のモードの
// ESP32・ロボマスと同じCAN線に混ぜない。
// 仕組み・使い方・モータの増やし方は damiao_ctrl/docs/開発ガイド.md を参照。
// 処理の中身は damiao.cpp(このファイルの設定を読むだけで、普段は変えなくてよい)。

// 【モータを増やす・減らす時に変える場所はここだけ】
// 1行=1台。上から順に「モータ1」「モータ2」…(PCのトピック damiao/motor1, motor2 … に対応)。
//   ESC_ID: そのESCが指令を受け取るCAN ID(ESCごとに別の番号)
//   MST_ID: そのESCが返事(帰還)を送るCAN ID(ESCごとに別の番号)
//   ※新しいESCは工場出荷時どれも ESC_ID=1, MST_ID=0x000。そのままだと2台目以降と
//     ぶつかるので、つなぐ前に damiao_ctrl/scripts/dm_usbcan_param.py で書き換える。
//   ※番号の決め方(推奨): ESC_ID=n, MST_ID=0x010+n(例: 3台目は 0x03 と 0x013)。
//     モータ1は工場出荷のMST_ID=0x000のまま使っている(2026-10-14〜)。
//   ※ESC_IDは1〜15(0x01〜0x0F)。返事の1バイト目の下4bitに入るため、16以上だと状態を読み違える
//     (2026-11-09実機で確認。間違えるとビルドで止まる)。
//   ※3列目(省略可): そのモータの速度の上限[rad/s]。省略するとDAMIAO_MAX_VEL_RADPS。
//     モータの種類で最高速度が違う時に使う(例: {0x02, 0x022, 59.4f} DM3519)。
//   ※1枚のESP32で最大4台(PCとのデータ枠24個 ÷ 1台6個)。5台以上はESP32を増やす。
//   ※PC側 damiao_ctrl/config/damiao_ctrl.yaml の motor_count も同じ台数にする。
//                ESC_ID  MST_ID  (速度の上限)
#define DAMIAO_MOTORS {                                                      \
    {0x05, 0x025, 45.6f}, /* モータ1: 独ステ3 操舵(DM2325, 減速比25)    */ \
    {0x06, 0x026, 40.0f}, /* モータ2: 独ステ3 駆動(DM3519, 減速比19.2)  */ \
}

// PCからの指令がこの時間途絶えたら、全モータを脱力させる[ms]。
// (ros2canが落ちた・USBが抜けた時用。ros2canは50msごとに送るので300msなら誤動作しない)
#define DAMIAO_CMD_TIMEOUT_MS 300

// モータ自身の通信タイムアウト[ms]。ESP32からの指令がこの時間届かないと、モータが
// 自分で止まって状態13(通信喪失)になる(ESP32が固まった・CAN線が抜けた時用)。
// 有効化のたびにESCへ書き込む(電源を切ると元の0=無効に戻る)。止まった後は、
// PCから一度0(脱力)を送ってから改めて指令すると復帰する。
#define DAMIAO_MOTOR_TIMEOUT_MS 100

// 速度の上限[rad/s]の既定値。DAMIAO_MOTORSの3列目を省略したモータに使う。速度制御の目標と、
// 角度制御の速さの上限をこの範囲に丸める(PCのdamiao_driver_nodeの上限と同じ値にする。
// serial_txへ直接送られた場合もここで守る)。
// DM2325の実機の最高速度は約48rad/s(ESCの最高速度の設定による、2026-10-15実測)で、その95%。
#define DAMIAO_MAX_VEL_RADPS 45.6f

// 返事の数値を戻すための範囲(位置±P_MAX[rad]、速度±V_MAX[rad/s]、トルク±T_MAX[N・m])。
// ESCのレジスタ RID21/22/23 と同じ値にする(2026-10-14・11-02に2台とも読み出して確認済み)。
// 違う値だと、返事の位置・速度・トルクの数値がずれる(制御そのものには影響しない)。
#define DAMIAO_P_MAX 12.5f  // RID21
#define DAMIAO_V_MAX 200.0f // RID22
#define DAMIAO_T_MAX 10.0f  // RID23

// 【中継: USBは1本で、Damiaoの基板を何枚も使う】(2026-12-24追加、BR独ステ4輪)
// 何も書かなければ今までどおり(1枚の基板をUSBでPCにつなぐ)。仕組みは damiao_relay.hpp。
//   ・HOST(USBにつなぐ基板): 自分のDEVICE_IDに加えて、ノードのDEVICE_IDのフレームもPCと
//     やり取りし、CANでノードへ中継する。PCからは、Damiaoの基板が何枚もあるのと同じに見える。
//       #define DAMIAO_RELAY_HOST
//       #define DAMIAO_RELAY_NODES { {207, 2}, {208, 3}, {209, 4} } // {ノードのDEVICE_ID, 中継の番号1〜7}
//   ・ノード(USBにつながない基板): 指令をUSBの代わりにCANでHOSTから受け取る。
//       #define DAMIAO_RELAY_NODE 2 // 中継の番号(HOSTの表と同じ番号)。DEVICE_IDもHOSTの表と同じにする
//   ・HOST・ノード・全部のESCが1本のCAN線に乗るので、ESCのESC_ID・MST_IDは全部違う番号にする。
//   ・中継を使う時は、線の混み具合を下げるため DAMIAO_TASK_PERIOD_MS を10にする。
// 制御の周期[ms](Damiaoへの指令と、中継の送信)。何も書かなければ5ms(200Hz)。
#define DAMIAO_RELAY_NODE 3 // HOSTの表の番号と同じ
#define DAMIAO_TASK_PERIOD_MS 10

// 原点センサーの黒線(信号)をつなぐピン。何も書かなければ ENC2_A(GPIO5)。
// この基板だけ ENC1 ポートにつなぐ(ENC2 で信号が届かなくなったため)
#define DAMIAO_ORIGIN_SENSOR_PIN ENC1_A // GPIO3

// ================= RobStride関連 (MODE_ROBSTRIDEのみ有効) =================
// MODE_ROBSTRIDEはMODE_DAMIAOと同様、ノード/スロット分配方式とは別系統で、
// RobStride EduLite 05(EL05)の独自(私有)プロトコル(29bit拡張ID, 1Mbps)を
// 直接喋る独立デバイスとして動作する。速度モード(run_mode=2)と位置モード
// CSP(run_mode=5)を使い、モータ内蔵のループにそのまま追従させる(ホスト側PID不要)。
// スロット割り当ては robstride.cpp の先頭コメント参照(8スロット/モータ、最大2台)。
// モータはMotorStudio等でMITプロトコル/CANopenに切り替えていないこと(工場出荷は独自プロトコル)。

#define ROBSTRIDE_MOTOR_COUNT 1 // 接続台数(最大2)

// 各モータのCAN ID(0-127)。説明書では工場出荷は1だが、実機は127(0x7F)だった例がある。
// 起動時のIDスキャン結果(帰還スロット20-23)で確認してここへ反映すること。
#define ROBSTRIDE_MOTOR_ID_1 127
#define ROBSTRIDE_MOTOR_ID_2 2

// 本機(ホスト)のCAN ID。説明書・公式ツールの例と同じ0xFD。
#define ROBSTRIDE_HOST_ID 0xFD

// PCからの有効フレームがこの時間途絶えたらモータを停止する[ms](MODE_DAMIAOと同じ考え方)。
#define ROBSTRIDE_CMD_TIMEOUT_MS 300

// EL05自身のCANタイムアウト[ms]。この時間CANフレームが届かないとモータが自分で停止
// (Resetモード)する。ESP32が固まった・CAN線が抜けたときの最後の砦。有効化のたびに
// パラメータ0x7028(1あたり50us)へ書く(RAMのみ。電源を入れ直すと工場値に戻る)。
// ESP32は約5ms周期で指令を送るので100msあれば誤停止しない。
#define ROBSTRIDE_MOTOR_TIMEOUT_MS 100

// 速度・位置モードの電流上限[A](パラメータ0x7018 limit_cur。工場値11A)。
// 初回の動作確認用に3Aへ下げてある(参考資料の実機試験で、3Aでも無負荷20rad/sまで追従)。
// 機構に組み込んでトルクが足りないときに上げること(上限11)。
#define ROBSTRIDE_LIMIT_CUR_A 3.0f

// 速度モードの加速度[rad/s^2](パラメータ0x7022 acc_rad)。実機の工場値10と同じ。
#define ROBSTRIDE_VEL_ACC_RADPS2 10.0f

// 速度指令・位置モードの速度上限をこの値で切る[rad/s](プロトコルの上限±50)。
// 実際の最高速度は電源電圧で決まる(24Vで約23.5rad/s、48Vで約45rad/s)。
#define ROBSTRIDE_V_MAX_RADPS 50.0f
