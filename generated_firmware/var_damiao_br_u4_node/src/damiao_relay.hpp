/*====================================================================
<damiao_relay.hpp>
・MODE_DAMIAO の中継(USBは1本で、Damiaoの基板を何枚も使う)  2026-12-24追加

  BR独ステ4輪: PCにUSBでつなぐのはHOSTの1枚だけ。HOSTと3枚のノードと8台のESCが、
  1本のCAN線(1Mbps)につながっている(基板のCANは1系統なので、基板間の線とESCへの線は
  同じ1本の線)。

  PC ─ USB ─ HOST: 自分のDEVICE_IDのフレーム(今までどおり)と、ノードのDEVICE_IDの
                   フレームを、同じUSBでやり取りする(ros2canは1本のポートの複数の
                   DEVICE_IDを扱える。2026-12-24)。
  HOST ═ CAN ═ ノード: ノードのDEVICE_IDの24個の値を、4個ずつのCANフレームに分けて送る。
      HOST → ノード(指令): CAN ID 0x300 + 番号×8 + 何通目(0〜5)
      ノード → HOST(帰還): CAN ID 0x380 + 番号×8 + 何通目(0〜5)
      (番号1〜7。Damiaoの 0x001〜0x2FF・0x7FF、ros2canのノード分配の 0x100〜0x1BF と
       重ならない。データは int16 × 4、リトルエンディアン)
  各基板(HOST・ノード)は、自分の DAMIAO_MOTORS の表のESCだけを今までどおり動かす。

  設定の読み書き(0x7FF)の順番:
      ESCの設定(レジスタ)の読み書きは、どの基板も同じCAN ID 0x7FF を使う。同じIDで中身の
      違うフレームを2枚が同時に出すと、IDでは優先順位が決まらずエラーになり、送り直しでも
      ぶつかり続けて、その基板の送信(モータへの指令も)が止まる。そこで HOST が
      「今使ってよい基板」を順番に知らせ、呼ばれた基板だけが 0x7FF を送る。
      HOST → 全ノード(順番): CAN ID 0x300、1バイト目 = 中継の番号(0 = HOST自身)
      ※順番を知らせない古いHOSTと組み合わせると、ノードは設定を書けず有効にならない
        (動かない側に倒れる)。HOSTとノードは必ずそろえて書き込むこと。

  使う値の範囲だけ送る(線の混み具合を下げるため。1通目=0〜3番、2通目=4〜7番 …):
      指令 DAMIAO_RELAY_CMD_CHUNKS(既定 0x07 = 0〜11番 = モータ2台分)
      帰還 DAMIAO_RELAY_FB_CHUNKS (既定 0x17 = 0〜11番 + 16〜19番(原点センサー))
  何通かに分けた値は、組が全部そろってから一度に反映する(途中の値が混ざらないように)。

  安全:
  ・HOSTは、PCからそのノード宛てのフレームが DAMIAO_CMD_TIMEOUT_MS 以内に届いている時
    だけ中継する。PCが止まると中継も止まり、ノードは今までのUSB途絶と同じく
    DAMIAO_CMD_TIMEOUT_MS 後に全モータを脱力させて止めたままにする(ラッチ)。
  ・HOSTは、ノードの帰還の組が届いた時だけPCへ送る。ノードが止まると、PCからはその
    DEVICE_IDのフレームが途絶えて見える(駆動ノードは帰還の途絶として止めたままにする)。
  ・ノードはUSBのフレームを使わない(USBをつないでも指令は受け取らず、何も送らない)。
  ・HOSTはPCへ、5msごとに1フレームだけ、自分→ノード→…の順に送る(各DEVICE_IDは
    ノードが3枚なら50Hz)。一度に4フレーム書くと、USBで送り切れずにフレームが途中で
    切れた(2026-12-24実機: 約26kB/秒を書こうとして約19kB/秒しか出ず、チェックサム
    不一致が1秒に約80回)。1秒200フレームは、基板1枚の時と同じ量。
====================================================================*/

#pragma once

#include "config.hpp"
#include "driver/twai.h"
#include <Arduino.h>

#if defined(MODE_DAMIAO) && (defined(DAMIAO_RELAY_HOST) || defined(DAMIAO_RELAY_NODE))
#define DAMIAO_RELAY_ENABLED 1
#else
#define DAMIAO_RELAY_ENABLED 0
#endif

#if defined(DAMIAO_RELAY_HOST) && defined(DAMIAO_RELAY_NODE)
#error "DAMIAO_RELAY_HOST と DAMIAO_RELAY_NODE は同時に書けない(どちらか一方)"
#endif

// CANで受け取ったフレームが中継のものなら処理して true(damiao.cppの受信ループの最初に呼ぶ)
bool relayHandleCan(const twai_message_t &msg);

// 制御の周期ごとに呼ぶ(HOST: 指令をノードへ、ノード: 帰還をHOSTへ送る)
void relayTick(uint32_t now_ms);

// 0x7FF(設定の読み書き)の順番を進める。受信の後、送信の前に毎周期呼ぶ
void relayTurnTick(uint32_t now_ms);

// この周期に 0x7FF を送ってよいか(中継を使わない時はいつも true)
bool relayConfigTurn();

// ノードなら true(USBのフレームを使わない)
bool relayIsNode();

// HOST: PCから届いたフレームがノード宛てなら、中継用に覚えて true(serial_task.cppから呼ぶ)
bool relayAcceptPcFrame(uint8_t device_id, const int16_t *values);

// HOST: 中継するノードの数(ノード・中継を使わない時は0)
int relayPcFrameCount();

// HOST: index番目(0始まり)のノードの帰還が前に送った後に新しく届いていれば、
// send(DEVICE_ID, 24個の値)でPCへ送って true(serial_task.cppから呼ぶ)
bool relaySendPcFrame(int index, void (*send)(uint8_t device_id, const int16_t *values));
