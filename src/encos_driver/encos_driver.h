#ifndef ENCOS_DRIVER_H
#define ENCOS_DRIVER_H
#include <stddef.h>
#include <stdint.h>

/* One process-wide SOEM session, up to four motors. The default open uses
 * configuration order: slots 0-2 CAN1, slot 3 CAN2. Mapped open overrides slots. */
typedef struct {
    uint16_t motor_id;
    float min_position_deg, max_position_deg;
    float max_velocity_rpm, max_current_a;
} encos_motor_config_t;

typedef struct {
    float position_deg, velocity_rpm, current_a, temperature_c;
    double observed_monotonic_s;
    uint32_t flags; /* bit 0 position; bit 1 velocity; bit 2 current/temperature */
    uint32_t error;
} encos_motor_state_t;

/* Additive telemetry ABI: one mutex-protected cache copy, no bus exchange.
 * Times are host PDO observations, NOT proven CAN reception timestamps.
 * Existing read/state ABI remains unchanged. */
typedef struct {
    encos_motor_state_t state;
    double position_observed_s, velocity_observed_s, electrical_observed_s;
    uint32_t motor_id, slot;
} encos_motor_telemetry_t;

typedef struct {
    uint32_t api_version, motor_count, fault, reserved;
    uint64_t exchanges, failed_exchanges;
    int32_t last_wkc, expected_wkc;
    double captured_monotonic_s, max_cycle_gap_s;
    encos_motor_telemetry_t motors[4];
} encos_snapshot_t;

typedef struct encos_driver encos_driver_t;
/* Returns NULL on invalid config/open failure; never issues motion on open. */
encos_driver_t *encos_driver_open(const char *interface_name,
                                const encos_motor_config_t *config, size_t count);
/* Explicit zero-based PDO slots (0-2 CAN1, 3-5 CAN2), unique per motor.
 * Gaps before the highest slot remain empty (DLC=0). */
encos_driver_t *encos_driver_open_mapped(const char *interface_name,
    const encos_motor_config_t *config, size_t count, const uint8_t *slots);
/* Opt-in commissioning session only. IDs 1-4 in slots 0/1/3/4, velocity only,
 * 5 RPM and 2 A command ceilings, trip on absolute speed above 7 RPM. */
encos_driver_t *encos_driver_open_ramp_trip_7(const char *interface_name,
    const encos_motor_config_t *config, size_t count, const uint8_t *slots);
/* Isolated ID 1, slot 0, velocity only, 2.865 RPM / 2 A command caps.
 * Raw trip >6 RPM. One in-direction peak >3.865 RPM requires a fresh
 * recovery within 30 ms and a command magnitude >=2 RPM. */
encos_driver_t *encos_driver_open_m1_weld_trip_6(const char *interface_name,
    const encos_motor_config_t *config, size_t count, const uint8_t *slots);
/* mode 1 position (degrees), mode 2 velocity (RPM). Refresh each active motor
 * within 250 ms, including a stationary position hold. Failure latches globally. */
int encos_driver_command(encos_driver_t *driver, uint16_t id, int mode, float target);
int encos_driver_read(encos_driver_t *driver, uint16_t id, encos_motor_state_t *state);
int encos_driver_snapshot(encos_driver_t *driver, encos_snapshot_t *snapshot, size_t size);
/* 0 running; 1 command timeout; 2 EtherCAT; 3 feedback/limit; 4 closing. */
int encos_driver_status(encos_driver_t *driver);
/* Best-effort zero-speed commands for 500ms then empty PDOs; not a brake. */
void encos_driver_close(encos_driver_t *driver);
#endif
