/*====================================================================
<damiao_relay.cpp>
・MODE_DAMIAO の中継(HOST/ノード)の実装。説明は damiao_relay.hpp を参照。
====================================================================*/

#include "damiao_relay.hpp"

#if DAMIAO_RELAY_ENABLED

#include "frame_data.hpp"
#include "serial_task.hpp"
#include "status_led.hpp"
#include "twai_util.hpp"
#include <cstring>

#ifndef DAMIAO_RELAY_CMD_CHUNKS
#define DAMIAO_RELAY_CMD_CHUNKS 0x07 // 0〜11番(モータ2台分の指令)
#endif
#ifndef DAMIAO_RELAY_FB_CHUNKS
#define DAMIAO_RELAY_FB_CHUNKS 0x17 // 0〜11番(モータ2台分の帰還) + 16〜19番(原点センサー)
#endif

namespace {

constexpr uint32_t RELAY_CMD_BASE = 0x300; // HOST -> ノード(指令)
constexpr uint32_t RELAY_FB_BASE = 0x380;  // ノード -> HOST(帰還)
constexpr uint32_t RELAY_TURN_ID = 0x300;  // HOST -> 全ノード(0x7FFの順番。番号0は中継では使わない)
constexpr int SLOTS_PER_CHUNK = 4;
constexpr int CHUNK_COUNT = Rx16NUM / SLOTS_PER_CHUNK; // 6
constexpr uint32_t SEND_TIMEOUT_MS = 2;
constexpr uint8_t ALL_CHUNKS = (1u << CHUNK_COUNT) - 1;

static_assert(Rx16NUM == Tx16NUM && Rx16NUM % SLOTS_PER_CHUNK == 0, "中継は24個=4個×6通の前提");
static_assert((DAMIAO_RELAY_CMD_CHUNKS & ALL_CHUNKS) == DAMIAO_RELAY_CMD_CHUNKS && DAMIAO_RELAY_CMD_CHUNKS != 0,
              "DAMIAO_RELAY_CMD_CHUNKS は 0x01〜0x3F");
static_assert((DAMIAO_RELAY_FB_CHUNKS & ALL_CHUNKS) == DAMIAO_RELAY_FB_CHUNKS && DAMIAO_RELAY_FB_CHUNKS != 0,
              "DAMIAO_RELAY_FB_CHUNKS は 0x01〜0x3F");

constexpr int lowestChunk(uint8_t mask, int i = 0) {
    return (mask >> i) & 1 ? i : lowestChunk(mask, i + 1);
}

// 番号k・何通目cのCAN ID。番号は1〜7(0x300 + 7*8 + 5 = 0x33D まで)
constexpr uint32_t chunkId(uint32_t base, int k, int c) {
    return base + (uint32_t)k * 8u + (uint32_t)c;
}

// CANで届いた1通(4個)を組に入れる。組の最初の1通で数え直し、全部そろったら true
struct ChunkAssembler {
    int16_t values[Rx16NUM] = {0};
    uint8_t received = 0;

    bool add(int c, const uint8_t *d, uint8_t mask) {
        if (((mask >> c) & 1) == 0) {
            return false; // 送ってこない決まりの番号
        }
        if (c == lowestChunk(mask)) {
            received = 0; // 新しい組の始まり
        }
        for (int i = 0; i < SLOTS_PER_CHUNK; i++) {
            values[c * SLOTS_PER_CHUNK + i] = (int16_t)(d[i * 2] | (d[i * 2 + 1] << 8));
        }
        received |= (uint8_t)(1u << c);
        if (received == mask) {
            received = 0;
            return true;
        }
        return false;
    }
};

// 24個のうち mask の通だけ、番号kのCAN IDで送る
void sendChunks(uint32_t base, int k, const int16_t *values, uint8_t mask) {
    for (int c = 0; c < CHUNK_COUNT; c++) {
        if (((mask >> c) & 1) == 0) {
            continue;
        }
        twai_message_t msg = {};
        msg.identifier = chunkId(base, k, c);
        msg.extd = 0;
        msg.data_length_code = 8;
        for (int i = 0; i < SLOTS_PER_CHUNK; i++) {
            const uint16_t v = (uint16_t)values[c * SLOTS_PER_CHUNK + i];
            msg.data[i * 2] = (uint8_t)(v & 0xFF);
            msg.data[i * 2 + 1] = (uint8_t)(v >> 8);
        }
        twaiSend(msg, SEND_TIMEOUT_MS);
    }
}

// 届いたCAN IDが base の番号kの何通目か。違えば -1
int chunkOf(uint32_t id, uint32_t base, int k) {
    const uint32_t first = chunkId(base, k, 0);
    if (id < first || id >= first + (uint32_t)CHUNK_COUNT) {
        return -1;
    }
    return (int)(id - first);
}

bool g_config_turn = false; // この周期に 0x7FF を送ってよいか(damiaoTaskだけが触る)

#if defined(DAMIAO_RELAY_HOST)

// 1枚の持ち時間[ms]。ノードは順番を最大1周期(DAMIAO_TASK_PERIOD_MS)遅れて読み、送信待ちの列に
// 残っている間も次の基板と重ならないように、2周期より短くしない
constexpr uint32_t TURN_MS = 20;
static_assert(TURN_MS >= 2 * DAMIAO_TASK_PERIOD_MS, "TURN_MS は DAMIAO_TASK_PERIOD_MS の2倍以上にする");

struct RelayNodeIds {
    uint8_t device_id; // PCとのフレームのDEVICE_ID
    int number;        // 中継の番号(1〜7)
};
constexpr RelayNodeIds kNodes[] = DAMIAO_RELAY_NODES;
constexpr int kNodeCount = sizeof(kNodes) / sizeof(kNodes[0]);

constexpr bool nodesOk(int i = 0) {
    return i >= kNodeCount ||
           (kNodes[i].number >= 1 && kNodes[i].number <= 7 && kNodes[i].device_id != DEVICE_ID && nodesOk(i + 1));
}
static_assert(nodesOk(), "DAMIAO_RELAY_NODES: 番号は1〜7、DEVICE_IDはHOST自身と違う番号にする");

constexpr bool nodesUnique(int i = 0, int j = 1) {
    return i >= kNodeCount ? true
           : j >= kNodeCount
               ? nodesUnique(i + 1, i + 2)
               : (kNodes[i].number != kNodes[j].number && kNodes[i].device_id != kNodes[j].device_id &&
                  nodesUnique(i, j + 1));
}
static_assert(nodesUnique(), "DAMIAO_RELAY_NODES: 番号・DEVICE_IDはノードごとに別にする");

portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED; // serialTask と damiaoTask の間
int16_t g_pc_cmd[kNodeCount][Rx16NUM] = {};          // PCから届いた、そのノード宛ての指令
uint32_t g_pc_cmd_ms[kNodeCount] = {};               // それが届いた時刻(0=まだ)
int16_t g_fb[kNodeCount][Tx16NUM] = {};              // ノードから届いた帰還(組がそろったもの)
uint32_t g_fb_seq[kNodeCount] = {};                  // 帰還の組がそろった回数
uint32_t g_fb_sent_seq[kNodeCount] = {};             // PCへ送った時の g_fb_seq
ChunkAssembler g_fb_asm[kNodeCount];                 // damiaoTaskだけが触る

#elif defined(DAMIAO_RELAY_NODE)

static_assert(DAMIAO_RELAY_NODE >= 1 && DAMIAO_RELAY_NODE <= 7, "DAMIAO_RELAY_NODE は1〜7");
ChunkAssembler g_cmd_asm; // damiaoTaskだけが触る
bool g_turn_received = false; // 最後に届いた順番が自分だったか(damiaoTaskだけが触る)

#endif

} // namespace

bool relayIsNode() {
#if defined(DAMIAO_RELAY_NODE)
    return true;
#else
    return false;
#endif
}

bool relayHandleCan(const twai_message_t &msg) {
    if (msg.extd || msg.data_length_code != 8) {
        return false;
    }
    const uint32_t id = msg.identifier;
    if (id < RELAY_CMD_BASE || id >= RELAY_FB_BASE + 0x40) {
        return false; // 中継の番号帯(0x300〜0x3BF)ではない
    }
#if defined(DAMIAO_RELAY_HOST)
    for (int i = 0; i < kNodeCount; i++) {
        const int c = chunkOf(id, RELAY_FB_BASE, kNodes[i].number);
        if (c < 0) {
            continue;
        }
        if (g_fb_asm[i].add(c, msg.data, DAMIAO_RELAY_FB_CHUNKS)) {
            portENTER_CRITICAL(&g_lock);
            std::memcpy(g_fb[i], g_fb_asm[i].values, sizeof(g_fb[i]));
            g_fb_seq[i]++;
            portEXIT_CRITICAL(&g_lock);
        }
        return true;
    }
#elif defined(DAMIAO_RELAY_NODE)
    if (id == RELAY_TURN_ID) {
        g_turn_received = msg.data[0] == DAMIAO_RELAY_NODE; // 何通か溜まっていたら最後の1通が正しい
        return true;
    }
    const int c = chunkOf(id, RELAY_CMD_BASE, DAMIAO_RELAY_NODE);
    if (c >= 0 && g_cmd_asm.add(c, msg.data, DAMIAO_RELAY_CMD_CHUNKS)) {
        // USBで自機宛てのフレームを受け取った時と同じ扱い(指令の途絶の見張りもこれで動く)
        serialInjectRx(g_cmd_asm.values);
    }
#endif
    return true; // 中継の番号帯のフレームは、自分宛てでなくてもDamiaoの処理に回さない
}

void relayTurnTick(uint32_t now_ms) {
#if defined(DAMIAO_RELAY_HOST)
    static uint32_t last_ms = 0;
    static int turn = 0; // 0 = HOST自身、1〜 = kNodes の順
    g_config_turn = false;
    if (now_ms - last_ms < TURN_MS) {
        return;
    }
    last_ms = now_ms;
    turn = (turn + 1) % (kNodeCount + 1);
    twai_message_t msg = {};
    msg.identifier = RELAY_TURN_ID;
    msg.extd = 0;
    msg.data_length_code = 8;
    msg.data[0] = (turn == 0) ? 0 : (uint8_t)kNodes[turn - 1].number;
    twaiSend(msg, SEND_TIMEOUT_MS);
    g_config_turn = (turn == 0);
#elif defined(DAMIAO_RELAY_NODE)
    (void)now_ms;
    g_config_turn = g_turn_received;
    g_turn_received = false;
#endif
}

bool relayConfigTurn() {
    return g_config_turn;
}

void relayTick(uint32_t now_ms) {
#if defined(DAMIAO_RELAY_HOST)
    for (int i = 0; i < kNodeCount; i++) {
        int16_t cmd[Rx16NUM];
        portENTER_CRITICAL(&g_lock);
        const uint32_t got_ms = g_pc_cmd_ms[i];
        std::memcpy(cmd, g_pc_cmd[i], sizeof(cmd));
        portEXIT_CRITICAL(&g_lock);
        // PCからそのノード宛ての指令が途絶えていたら中継しない(ノードが途絶として止める)
        if (got_ms == 0 || now_ms - got_ms > DAMIAO_CMD_TIMEOUT_MS) {
            continue;
        }
        sendChunks(RELAY_CMD_BASE, kNodes[i].number, cmd, DAMIAO_RELAY_CMD_CHUNKS);
    }
#elif defined(DAMIAO_RELAY_NODE)
    (void)now_ms;
    int16_t fb[Tx16NUM];
    serialSnapshotTx(fb);
    sendChunks(RELAY_FB_BASE, DAMIAO_RELAY_NODE, fb, DAMIAO_RELAY_FB_CHUNKS);
#endif
}

bool relayAcceptPcFrame(uint8_t device_id, const int16_t *values) {
#if defined(DAMIAO_RELAY_HOST)
    for (int i = 0; i < kNodeCount; i++) {
        if (kNodes[i].device_id != device_id) {
            continue;
        }
        portENTER_CRITICAL(&g_lock);
        std::memcpy(g_pc_cmd[i], values, sizeof(g_pc_cmd[i]));
        g_pc_cmd_ms[i] = millis();
        if (g_pc_cmd_ms[i] == 0) {
            g_pc_cmd_ms[i] = 1; // 0は「まだ」の印なので避ける
        }
        portEXIT_CRITICAL(&g_lock);
        statusLedPulseSerial();
        return true;
    }
#else
    (void)device_id;
    (void)values;
#endif
    return false;
}

int relayPcFrameCount() {
#if defined(DAMIAO_RELAY_HOST)
    return kNodeCount;
#else
    return 0;
#endif
}

bool relaySendPcFrame(int index, void (*send)(uint8_t device_id, const int16_t *values)) {
#if defined(DAMIAO_RELAY_HOST)
    if (index < 0 || index >= kNodeCount) {
        return false;
    }
    int16_t fb[Tx16NUM];
    bool fresh = false;
    portENTER_CRITICAL(&g_lock);
    if (g_fb_seq[index] != g_fb_sent_seq[index]) {
        g_fb_sent_seq[index] = g_fb_seq[index];
        std::memcpy(fb, g_fb[index], sizeof(fb));
        fresh = true;
    }
    portEXIT_CRITICAL(&g_lock);
    if (fresh) {
        send(kNodes[index].device_id, fb); // 新しい組が届いた時だけ送る(ノードが止まれば途絶える)
    }
    return fresh;
#else
    (void)index;
    (void)send;
    return false;
#endif
}

#else // 中継を使わないビルド: 何もしない

bool relayHandleCan(const twai_message_t &) { return false; }
void relayTick(uint32_t) {}
void relayTurnTick(uint32_t) {}
bool relayConfigTurn() { return true; }
bool relayIsNode() { return false; }
bool relayAcceptPcFrame(uint8_t, const int16_t *) { return false; }
int relayPcFrameCount() { return 0; }
bool relaySendPcFrame(int, void (*)(uint8_t, const int16_t *)) { return false; }

#endif
