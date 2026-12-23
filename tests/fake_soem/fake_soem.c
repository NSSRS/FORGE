#include "ethercat.h"
#include "bridge_pdo.h"
#include <stdatomic.h>
#include <string.h>

ec_slavet ec_slave[2];
ec_groupt ec_group[1];
int ec_slavecount = 1;
static encos_bridge_outputs_t output;
static encos_bridge_inputs_t input;
static float position[6], velocity[6];
static atomic_int bad_wkc, no_feedback, motor_error, controls, zeros, clears;
static int bad_layout, split_bus, fourth_present;
static atomic_int retained_slot, retain_pair, sample_every_other;
static encos_can_frame_t latest[6], last_position_ack[6], last_velocity_ack[6];
static unsigned exchange_index;
static atomic_int slot_controls[6], slot_frames[6];
static atomic_int slot_current_word[6];
static _Atomic float slot_feedback_current[6];
int fake_slot_current_word(int slot) { return atomic_load(&slot_current_word[slot]); }
void fake_slot_current(int slot, float amps) { atomic_store(&slot_feedback_current[slot], amps); }
static _Atomic float motor2_test_rpm;
static _Atomic float motor1_test_rpm;
static _Atomic float motor1_peak;
static atomic_int drop_after_peak;
void fake_peak_once(float rpm, int drop)
{
    atomic_store(&drop_after_peak, drop);
    atomic_store(&motor1_peak, rpm);
}
static atomic_int moving_word, stopped_word;
void fake_motor1_speed(float rpm) { atomic_store(&motor1_test_rpm, rpm); }
int fake_moving_word(void) { return atomic_load(&moving_word); }
int fake_stopped_word(void) { return atomic_load(&stopped_word); }
void fake_motor2_speed(float rpm) { atomic_store(&motor2_test_rpm, rpm); }
int fake_slot_frames(int slot) { return atomic_load(&slot_frames[slot]); }
int fake_slot_controls(int slot) { return atomic_load(&slot_controls[slot]); }
void fake_retain_reply(int slot, int both_types)
{
    atomic_store(&retain_pair, both_types);
    atomic_store(&retained_slot, slot);
}
void fake_every_other_reply(int enable) { atomic_store(&sample_every_other, enable); }

void fake_fault(int kind)
{
    atomic_store(&bad_wkc, kind == 1);
    atomic_store(&no_feedback, kind == 2);
    atomic_store(&motor_error, kind == 3);
}
int fake_controls(void) { return atomic_load(&controls); }
int fake_zeros(void) { return atomic_load(&zeros); }
int fake_clears(void) { return atomic_load(&clears); }

int ec_init(const char *name)
{
    split_bus = strcmp(name, "forge-test-can2") == 0;
    fourth_present = strcmp(name, "forge-test-four") == 0;
    split_bus |= fourth_present;
    for (int i = 0; i < 6; ++i) {
        atomic_store(&slot_controls[i], 0);
        atomic_store(&slot_frames[i], 0);
        atomic_store(&slot_current_word[i], -1);
        atomic_store(&slot_feedback_current[i], 0);
    }
    bad_layout = strcmp(name, "forge-test-bad-layout") == 0;
    memset(&output, 0, sizeof(output)); memset(&input, 0, sizeof(input));
    memset(position, 0, sizeof(position)); memset(velocity, 0, sizeof(velocity));
    memset(latest, 0, sizeof(latest));
    memset(last_position_ack, 0, sizeof(last_position_ack));
    memset(last_velocity_ack, 0, sizeof(last_velocity_ack));
    exchange_index = 0;
    fake_retain_reply(-1, 0);
    fake_every_other_reply(0);
    fake_motor2_speed(0);
    fake_motor1_speed(0);
    fake_peak_once(0, 0);
    atomic_store(&moving_word, -1);
    atomic_store(&stopped_word, -1);
    fake_fault(0); atomic_store(&controls, 0); atomic_store(&zeros, 0); atomic_store(&clears, 0);
    ec_slave[1] = (ec_slavet){.Obits=688, .Ibits=736, .Obytes=86, .Ibytes=92,
        .outputs=(uint8_t *)&output, .inputs=(uint8_t *)&input};
    ec_group[0] = (ec_groupt){1, 1};
    return 1;
}
int ec_config_init(int unused) { (void)unused; return 1; }
int ec_config_map(void *map) { (void)map; return 178; }
int ec_readPDOmap(uint16_t slave, int *output_bits, int *input_bits)
{ (void)slave; *output_bits = bad_layout ? 8192 : 688; *input_bits = 736; return 1; }
int ec_configdc(void) { return 1; }
uint16_t ec_statecheck(uint16_t slave, uint16_t state, int timeout)
{ (void)timeout; ec_slave[slave].state = state; return state; }
int ec_send_processdata(void) { return 1; }
int ec_writestate(uint16_t slave) { (void)slave; return 1; }
void ec_close(void) {}

static void put_float(uint8_t *data, float value)
{
    uint32_t bits; memcpy(&bits, &value, 4);
    for (int i=0; i<4; ++i) data[i] = (uint8_t)(bits >> (24-8*i));
}
static float get_float(const uint8_t *data)
{
    uint32_t bits = 0;
    for (int i=0; i<4; ++i) bits = (bits << 8) | data[i];
    float value; memcpy(&value, &bits, 4); return value;
}

int ec_receive_processdata(int timeout)
{
    (void)timeout;
    if (atomic_load(&bad_wkc)) return 0;
    memset(&input, 0, sizeof(input));
    if (!output.motor_num) atomic_fetch_add(&clears, 1);
    for (unsigned i=0; i<output.motor_num; ++i) {
        encos_can_frame_t *f = &output.motor[i], *r = &input.motor[i];
        if (!f->dlc) continue; /* Empty passage: no CAN data frame to emulate. */
        atomic_fetch_add(&slot_frames[i], 1);
        if (split_bus && !((i < 3 && (f->id == 1 || f->id == 2)) ||
                           (i >= 3 && (f->id == 3 || (fourth_present && f->id == 4))))) continue;
        /* Model a bridge keeping only the latest reply for a CAN ID. A
         * trailing query can replace a control reply for that same motor. */
        if (split_bus)
            for (unsigned j = 0; j < i; ++j)
                if (input.motor[j].id == f->id)
                    memset(&input.motor[j], 0, sizeof(input.motor[j]));
        r->id = f->id;
        if (f->dlc == 2 && f->data[0] == 0xe0) {
            r->dlc = 6; r->data[0] = 0xa0; r->data[1] = 1;
            put_float(&r->data[2], position[i]);
        } else {
            atomic_fetch_add(&controls, 1);
            atomic_fetch_add(&slot_controls[i], 1);
            unsigned mode = f->data[0] >> 5;
            unsigned ack = mode == 1 ? (f->data[7] & 3) : (f->data[0] & 3);
            if (mode == 2) {
                velocity[i] = get_float(&f->data[1]);
                atomic_store(&slot_current_word[i], (f->data[5] << 8) | f->data[6]);
                if (f->id == 1) {
                    int amps = (f->data[5] << 8) | f->data[6];
                    if (velocity[i] == 0) atomic_store(&stopped_word, amps);
                    else atomic_store(&moving_word, amps);
                }
                if (velocity[i] == 0) atomic_fetch_add(&zeros, 1);
                position[i] += velocity[i] * 6 * .01f;
            } else {
                uint64_t packed = 0;
                for (int b=0; b<8; ++b) packed = (packed << 8) | f->data[b];
                uint32_t bits = (uint32_t)(packed >> 29);
                memcpy(&position[i], &bits, 4);
                velocity[i] = 0;
            }
            r->dlc = 8; r->data[0] = (uint8_t)((ack << 5) | atomic_load(&motor_error));
            float override = f->id == 1 ? atomic_load(&motor1_test_rpm) :
                             f->id == 2 ? atomic_load(&motor2_test_rpm) : 0;
            float rpm = override != 0 ? override : velocity[i];
            if (f->id == 1 && ack == 3) {
                float peak = atomic_exchange(&motor1_peak, 0);
                if (peak != 0) rpm = peak;
                else if (atomic_load(&drop_after_peak)) r->dlc = 0;
            }
            put_float(&r->data[1], ack == 2 ? position[i] : rpm);
            int16_t current = (int16_t)(atomic_load(&slot_feedback_current[i]) * 100);
            r->data[5] = (uint8_t)((uint16_t)current >> 8);
            r->data[6] = (uint8_t)current;
            r->data[7] = 100;
        }
    }
    if (atomic_load(&no_feedback)) memset(&input, 0, sizeof(input));
    ++exchange_index;
    int frozen = atomic_load(&retained_slot);
    for (int i = 0; i < 6; ++i) {
        encos_can_frame_t *reply = &input.motor[i];
        if (i == frozen) {
            *reply = latest[i];
            if (atomic_load(&retain_pair)) {
                /* Both control types retained, returned entries may reorder. */
                *reply = exchange_index % 2 ? last_position_ack[i] : last_velocity_ack[i];
                input.motor[5] = exchange_index % 2 ? last_velocity_ack[i] : last_position_ack[i];
            }
            if (reply->dlc) reply->data[0] |= atomic_load(&motor_error);
        } else if (reply->dlc) {
            if (atomic_load(&sample_every_other) && exchange_index % 2) {
                memset(reply, 0, sizeof(*reply));
                continue;
            }
            latest[i] = *reply;
            if (reply->data[0] >> 5 == 2) last_position_ack[i] = *reply;
            if (reply->data[0] >> 5 == 3) last_velocity_ack[i] = *reply;
        }
    }
    return 3;
}
