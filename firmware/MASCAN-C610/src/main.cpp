#include <Arduino.h>
#include <ACAN2040.h>
#include <EEPROM.h>
#include <hardware/pio.h>
#include <hardware/sync.h>
#include <pico/unique_id.h>
#include <cmath>
#include "mas/can/node.h"
#include "bridge_control.h"

#ifndef MD_FIRST_CH
#define MD_FIRST_CH 0
#endif
#ifndef MOTOR_COUNT
#define MOTOR_COUNT 1
#endif
#ifndef C610_FIRST_ID
#define C610_FIRST_ID 1
#endif
static_assert(MOTOR_COUNT >= 1 && MOTOR_COUNT <= 4, "1..4 motors per bridge");
static_assert(MD_FIRST_CH >= 0 && MD_FIRST_CH + MOTOR_COUNT <= 32, "Invalid MAS channel range");
static_assert(C610_FIRST_ID >= 1 && C610_FIRST_ID + MOTOR_COUNT <= 9 &&
              (C610_FIRST_ID - 1) / 4 == (C610_FIRST_ID + MOTOR_COUNT - 2) / 4,
              "C610 IDs must belong to the same group (1..4 or 5..8)");

namespace {
constexpr uint32_t kControlUs = 2000, kFeedbackTimeoutUs = 100000;
constexpr uint32_t kHardwareCurrentMa = 10000;
mas_can_node_t node;
struct Motor {
    bool seen = false;
    uint16_t angle = 0;
    int16_t rpm = 0, current = 0;
    int64_t counts = 0;
    uint32_t feedbackUs = 0;
    bridge::SpeedController controller;
    int16_t command = 0;
} motors[MOTOR_COUNT];
struct RxQueue {
    can2040_msg frames[64];
    volatile uint8_t head = 0, tail = 0;
    volatile bool overflow = false;
};
RxQueue masRx, djiRx;
volatile bool emergencyPending = false;
volatile uint32_t djiTxDone = 0;
bool djiPending = false, djiFault = false;
uint32_t submittedAt = 0, submittedDoneCount = 0, lastControl = 0, lastReport = 0;

void enqueue(RxQueue &q, const can2040_msg &m) {
    if (uint8_t(q.head - q.tail) >= 64) { q.overflow = true; return; }
    q.frames[q.head % 64] = m;
    __dmb();
    ++q.head;
}
bool pop(RxQueue &q, can2040_msg &m) {
    const uint32_t irq = save_and_disable_interrupts();
    const bool available = q.tail != q.head;
    if (available) m = q.frames[q.tail++ % 64];
    restore_interrupts(irq);
    return available;
}
void onMas(can2040 *, uint32_t event, can2040_msg *m) {
    if (event != CAN2040_NOTIFY_RX || !m || (m->id & CAN2040_ID_EFF)) return;
    if ((m->id & 0x7FF) == 0) emergencyPending = true;
    enqueue(masRx, *m);
}
void onDji(can2040 *, uint32_t event, can2040_msg *m) {
    if (event == CAN2040_NOTIFY_TX) { ++djiTxDone; return; }
    if (event == CAN2040_NOTIFY_RX && m && !(m->id & (CAN2040_ID_EFF | CAN2040_ID_RTR)))
        enqueue(djiRx, *m);
}
// Dual_CAN-RP2040Zero.ver2.0: TEST1 pads 4/5 = GP29/28, pads 20/19 = GP3/4.
ACAN2040 masBus(0, 29, 28, 1000000, F_CPU, onMas);
ACAN2040 djiBus(1, 3, 4, 1000000, F_CPU, onDji);

void resetDji() {
    // Purge pending nonzero frames before sending a stop. Do not accumulate a TX queue.
    const uint32_t irq = save_and_disable_interrupts();
    djiBus.stop();
    djiBus.begin();
    djiPending = false;
    restore_interrupts(irq);
}
bool sendMas(const mas_can_frame_t &f) {
    if (!masBus.ok_to_send()) return false;
    can2040_msg m = {};
    m.id = f.id;
    m.dlc = f.dlc;
    memcpy(m.data, f.data, 8);
    return masBus.send_message(&m);
}
void latchStop() {
    mas_can_frame_t f = {};
    mas_can_node_on_frame(&node, &f, micros());
    resetDji();
}

bool loadSettings(void *, void *buf, size_t len) {
    EEPROM.begin(sizeof(mas_can_node_saved_t));
    memcpy(buf, EEPROM.getDataPtr(), len);
    return true;
}
bool saveSettings(void *, const void *buf, size_t len) {
    // Stop while flash operations pause execution; require fresh commands afterwards.
    latchStop();
    memcpy(EEPROM.getDataPtr(), buf, len);
    return EEPROM.commit();
}
void restart(void *) { latchStop(); rp2040.reboot(); }
uint64_t uniqueId() {
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    uint64_t value = 0;
    for (uint8_t b : id.id) value = (value << 8) | b;
    return value;
}

void receiveMas() {
    const uint32_t irq = save_and_disable_interrupts();
    const bool emergency = emergencyPending || masRx.overflow || djiRx.overflow;
    emergencyPending = false;
    masRx.overflow = djiRx.overflow = false;
    if (emergency) masRx.tail = masRx.head; // Discard commands queued before E-stop.
    restore_interrupts(irq);
    if (emergency) latchStop();
    can2040_msg m;
    for (int n = 0; n < 64 && pop(masRx, m); ++n) {
        if (m.dlc > 8) continue;
        mas_can_frame_t f = {};
        f.id = m.id & 0x7FF;
        f.rtr = (m.id & CAN2040_ID_RTR) != 0;
        f.dlc = m.dlc;
        memcpy(f.data, m.data, 8);
        // C610 cannot change commutation/encoder polarity or short-brake.
        mas_can_setting_t request;
        if (!f.rtr && mas_can_setting_decode(&f, &request) && !request.response &&
            request.kind == MAS_CAN_KIND_MD && request.op == MAS_CAN_OP_WRITE &&
            request.ch >= MD_FIRST_CH && request.ch < MD_FIRST_CH + MOTOR_COUNT &&
            (((request.item == 38 || request.item == 34) && mas_can_value_u32(request.value) == 1) ||
             (request.item == 36 && mas_can_value_u32(request.value) != 0 &&
              mas_can_value_u32(request.value) != 8192))) {
            request.response = true;
            request.result = MAS_CAN_RES_NOT_REALIZABLE;
            mas_can_value_set_u32(request.value, request.item == 36 ? 8192 : 0);
            mas_can_frame_t response;
            mas_can_setting_encode(&request, &response);
            sendMas(response);
            continue;
        }
        mas_can_node_on_frame(&node, &f, micros());
    }
}
void receiveDji() {
    can2040_msg m;
    for (int n = 0; n < 64 && pop(djiRx, m); ++n) {
        if (m.dlc != 8 || m.id < 0x200 + C610_FIRST_ID ||
            m.id >= 0x200 + C610_FIRST_ID + MOTOR_COUNT) continue;
        Motor &motor = motors[m.id - 0x200 - C610_FIRST_ID];
        const uint16_t angle = mas_can_get_u16(m.data);
        if (angle > 8191) continue;
        const uint32_t now = micros();
        if (motor.seen && now - motor.feedbackUs < kFeedbackTimeoutUs)
            motor.counts += bridge::angleDelta(angle, motor.angle);
        motor.angle = angle;
        motor.rpm = int16_t(mas_can_get_u16(m.data + 2));
        motor.current = int16_t(mas_can_get_u16(m.data + 4));
        motor.feedbackUs = now;
        motor.seen = true;
    }
}

void updateControl(uint32_t now) {
    const uint32_t elapsed = now - lastControl;
    if (elapsed < kControlUs) return;
    lastControl = now;
    if (elapsed > 20000) latchStop();
    if (djiPending && djiTxDone != submittedDoneCount) djiPending = false;
    if (djiPending && now - submittedAt > 10000) {
        resetDji();
        djiFault = true;
        latchStop();
    }
    can2040_msg tx = {};
    tx.id = C610_FIRST_ID <= 4 ? 0x200 : 0x1FF;
    tx.dlc = 8;
    bool becameZero = false;
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
        Motor &m = motors[i];
        const auto &s = *mas_can_md_settings(&node, i);
        const bool fresh = m.seen && now - m.feedbackUs < kFeedbackTimeoutUs;
        const float speed = m.rpm / s.gear_ratio;
        mas_can_md_measure_t meas = {};
        meas.current_ma = m.current;
        meas.speed_rpm = speed;
        meas.position = bridge::position(m.counts, s.encoder_cpr, s.gear_ratio);
        meas.protecting = !fresh || djiFault;
        mas_can_md_set_measure(&node, i, &meas);
        const mas_can_md_output_t out = mas_can_md_output(&node, i);
        const float limit = fminf(kHardwareCurrentMa, s.current_limit_ma);
        float current = 0;
        if (fresh && !djiFault) {
            if (out.mode == MAS_CAN_MD_OUT_CURRENT) current = out.value;
            else if (out.mode == MAS_CAN_MD_OUT_SPEED)
                current = m.controller.update(out.value, speed, s, elapsed * 1e-6f, out.reset_ctrl);
        }
        if (out.mode != MAS_CAN_MD_OUT_SPEED || !fresh || djiFault) m.controller.reset(speed);
        const int16_t next = int16_t(bridge::clamp(current, -limit, limit));
        meas.current_limited = fabsf(current) > limit || m.controller.limited;
        mas_can_md_set_measure(&node, i, &meas);
        becameZero |= m.command != 0 && next == 0;
        m.command = next;
        mas_can_put_u16(tx.data + ((C610_FIRST_ID + i - 1) % 4) * 2, uint16_t(next));
    }
    if (becameZero && djiPending) resetDji();
    if (!djiPending && djiBus.ok_to_send()) {
        submittedDoneCount = djiTxDone;
        if (djiBus.send_message(&tx)) { djiPending = true; submittedAt = now; }
    }
}
} // namespace

void setup() {
    Serial.begin(115200);
    // Each can2040 instance occupies an entire PIO. No WS2812/Servo PIO use here.
    const PIO pios[] = {pio0, pio1};
    for (PIO pio : pios)
        for (uint sm = 0; sm < 4; ++sm) pio_sm_claim(pio, sm);
    mas_can_node_config_t cfg = {};
    cfg.uid = uniqueId();
    cfg.board_type = MAS_CAN_BOARD_TYPE(MAS_CAN_BOARD_RESERVED, 1);
    cfg.fw_version = 0x00010000;
    cfg.md_first_ch = MD_FIRST_CH;
    cfg.md_count = MOTOR_COUNT;
    cfg.md_has_current = cfg.md_has_speed = cfg.md_has_coast = true;
    cfg.md_has_duty = false;
    cfg.md_current_limit_max_ma = kHardwareCurrentMa;
    cfg.md_current_limit_default_ma = 1000;
    cfg.md_fb_rate_max_hz = 200;
    cfg.md_encoder_cpr_default = 8192;
    cfg.md_gear_ratio_default = 36;
    cfg.md_speed_kp_default = 36;
    cfg.md_speed_ki_default = 108;
    cfg.md_max_speed_default = 100;
    cfg.load = loadSettings;
    cfg.save = saveSettings;
    cfg.restart = restart;
    mas_can_node_init(&node, &cfg, micros());
    masBus.begin();
    djiBus.begin();
    mas_can_node_ready(&node, micros());
    lastControl = micros();
}

void loop() {
    receiveMas();
    receiveDji();
    // Recover the link only after E-stop clear; a fresh command is still required.
    if (djiFault && !node.estop) { djiFault = false; resetDji(); }
    updateControl(micros());
    mas_can_node_tick(&node, micros());
    const mas_can_frame_t *f;
    for (int n = 0; n < 8 && (f = mas_can_node_peek_tx(&node)) && sendMas(*f); ++n)
        mas_can_node_drop_tx(&node);
    if (millis() - lastReport >= 500 && Serial && Serial.availableForWrite() >= 100) {
        lastReport = millis();
        Serial.printf("MAS ch%d -> C610 ID%d estop=%d rotor=%d rpm cmd=%d mA FB=%s\n",
                      MD_FIRST_CH, C610_FIRST_ID, node.estop, motors[0].rpm, motors[0].command,
                      motors[0].seen && micros() - motors[0].feedbackUs < kFeedbackTimeoutUs ? "OK" : "LOST");
    }
}
