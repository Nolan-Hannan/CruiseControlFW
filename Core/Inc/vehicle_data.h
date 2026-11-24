/* Measured inputs shared by cruise control and the power optimizer, each with health and age. */

#ifndef VEHICLE_DATA_H
#define VEHICLE_DATA_H

#include "defines.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Project recency requirements in milliseconds. */
#define VEHICLE_DATA_AGE_SPEED_MS    100U
#define VEHICLE_DATA_AGE_SOC_MS      1000U
#define VEHICLE_DATA_AGE_MPPT_MS     1000U
#define VEHICLE_DATA_AGE_AUX_MS      1000U
#define VEHICLE_DATA_AGE_GRADIENT_MS 1000U
#define VEHICLE_DATA_AGE_WIND_MS     1000U
#define VEHICLE_DATA_AGE_MOTOR_MS    1000U /* Non-speed motor controller telemetry. */
#define VEHICLE_DATA_AGE_BMS_MS    1000U /* Supplementary BMS telemetry. */
#define VEHICLE_DATA_PO_SOC_FLOOR_PERCENT 10.0f

typedef struct {
    float value;
    uint8_t source_healthy;     /* FALSE at boot and after an error code, TRUE after a good update */
    uint16_t max_age_ms;
    uint32_t last_updated_ms;
} data_point_t;

#define VEHICLE_DATA_MPPT_COUNT 3U

typedef struct {
    data_point_t input_voltage;  /* V */
    data_point_t input_current;  /* A as reported by the tracker */
    data_point_t output_voltage; /* V */
    data_point_t output_current; /* A as reported by the tracker */
    uint32_t status_rx_time_ms;
    uint8_t status_valid;
    uint8_t error_flags;
    uint8_t limit_flags;
    uint8_t mode;
} mppt_telemetry_t;

typedef struct {
    data_point_t motor_rpm;              /* Unsigned mechanical RPM. */
    data_point_t motor_current;          /* A as reported by the motor controller. */
    data_point_t battery_voltage;        /* V */
    data_point_t throttle_voltage;       /* V */
    data_point_t controller_temperature; /* degrees C */
    data_point_t motor_temperature;      /* degrees C, inferred conversion */
    uint32_t fault_rx_time_ms;
    uint32_t status_rx_time_ms;
    uint16_t fault_flags;                /* Raw faults, including reserved bits. */
    uint8_t fault_flags_valid;           /* Fault word came from a well-formed frame. */
    uint8_t status_valid;                /* Well-formed status with known direction codes. */
    uint8_t commanded_direction;         /* 0 = neutral, 1 = forward, 2 = reverse, 3 = reserved. */
    uint8_t actual_direction;            /* Same encoding, with 0 = stationary. */
    uint8_t switch_flags;                /* Raw bits in wire order. */
} motor_telemetry_t;

typedef struct {
    data_point_t pack_inst_voltage;  /* V, includes the DBC's +1 V offset. */
    data_point_t pack_open_voltage;  /* V */
    data_point_t input_supply_voltage; /* V */
    data_point_t charge_current_limit; /* A */
    data_point_t discharge_current_limit; /* A */
    data_point_t pack_current;       /* A per unsigned DBC, diagnostic only. */
    data_point_t pack_resistance;    /* ohms */
    uint32_t status_rx_time_ms;
    uint16_t relay_state;
    uint16_t current_limits_status;
    uint16_t dtc_flags_2;
    uint8_t failsafe_statuses;
    uint8_t dtc_flags_1;
    uint8_t status_valid;            /* Format valid. Bit meanings are unverified. */
} bms_telemetry_t;

typedef struct {
    data_point_t input_current; /* A, sign as reported. */
    data_point_t can_current;   /* A */
    data_point_t load1_current; /* A */
    data_point_t load2_current; /* A */
    data_point_t load3_current; /* A */
    data_point_t load4_current; /* A */
    uint32_t alarm_rx_time_ms;
    uint8_t alarm_flags;
    uint8_t alarm_flags_valid;
} dcdc_telemetry_t;

typedef struct {
    data_point_t current_speed; /* m/s */
    data_point_t battery_soc;   /* percent, 0 to 100 */
    data_point_t mppt1_power;   /* W, one point per MPPT */
    data_point_t mppt2_power;   /* W */
    data_point_t mppt3_power;   /* W */
    data_point_t aux_power;     /* W */
    data_point_t gradient;      /* radians */
    data_point_t wind_speed;    /* Longitudinal true wind in m/s; positive is headwind. */
    mppt_telemetry_t mppt[VEHICLE_DATA_MPPT_COUNT]; /* Tracker 1 is index 0. */
    motor_telemetry_t motor;
    bms_telemetry_t bms;
    dcdc_telemetry_t dcdc;
} vehicle_data_t;

/* Clears every point to unhealthy and sets its recency requirement. */
void vehicle_data_init(vehicle_data_t *d);

/* time_ms is when the data arrived, for example sys_canFrame_t.rxTimeMs. */
void vehicle_data_update(data_point_t *p, float value, uint32_t time_ms);

/* Marks the source unhealthy and keeps the old value. The next good update recovers it. */
void vehicle_data_set_error(data_point_t *p);

/* TRUE if the source is healthy and the data is no older than its recency requirement. */
uint8_t data_point_valid(const data_point_t *p, uint32_t now_ms);

/*
 * Single writer, the main loop. Per pass: ingest new data first, then take now_ms
 * once (sys_getTimeMs), then validate and compute.
 */

/* Cruise control: current speed only. */
uint8_t validate_cc_data(const vehicle_data_t *d, uint32_t now_ms);

/* Eligibility is separate from validity. A fresh 10% reading is valid, but
 * power optimization requires SOC strictly above the floor. */
uint8_t vehicle_data_soc_allows_power_opt(const vehicle_data_t *d, uint32_t now_ms);

/* Power optimizer: every point. */
uint8_t validate_po_data(const vehicle_data_t *d, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_DATA_H */
