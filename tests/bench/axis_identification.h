#ifndef AXIS_IDENTIFICATION_H
#define AXIS_IDENTIFICATION_H

#include <stdbool.h>
#include <stdint.h>

#define AXIS_IDENTIFICATION_HALF_CHIPS 63U

typedef enum
{
    AXIS_ID_IDLE,
    AXIS_ID_RUNNING,
    AXIS_ID_COMPLETE,
    AXIS_ID_STOPPED,
    AXIS_ID_INPUT_UNAVAILABLE,
    AXIS_ID_OUTSIDE_START,
    AXIS_ID_TRAVEL_LIMIT,
    AXIS_ID_SPEED_LIMIT,
    AXIS_ID_TIMING_GAP,
    AXIS_ID_INVALID_CONFIG,
    AXIS_ID_NOT_SETTLED,
    AXIS_ID_TORQUE_LIMIT,
    AXIS_ID_FRICTION_SPEED_NOT_TRACKED,
} AxisIdentificationStatus;

typedef struct
{
    float excitation_nm;
    float torque_limit_nm;
    float start_position_rad;
    float travel_limit_rad;
    float start_rate_rad_s;
    float rate_limit_rad_s;
    uint32_t chip_ms;
    uint32_t sample_ms;
} AxisIdentificationConfig;

typedef struct
{
    uint32_t time_ms; /* Host control clock at this row. */
    uint32_t motion_rx_ms; /* Latest motion feedback arrival. */
    uint32_t torque_rx_ms; /* Latest torque feedback arrival. */
    float position_rad; /* Output-shaft angle relative to the fixture zero. */
    float rate_rad_s; /* Output-shaft speed, in the command coordinate. */
    float command_nm; /* Total limited torque, including the holding feedback. */
    float feedback_nm; /* Drive-reported torque, using its configured scale. */
    float excitation_nm; /* Added torque before total clipping. */
} AxisIdentificationSample;

typedef struct
{
    AxisIdentificationStatus status;
    uint32_t count;
    uint32_t start_ms;
    uint32_t last_tick_ms;
    uint32_t last_sample_ms;
    bool request_seen;
} AxisIdentification;

typedef struct
{
    float start_position_rad;
    uint32_t motion_since_ms;
    bool motion_seen;
} AxisBreakaway;

typedef struct
{
    float command_nm;
    float feedback_nm;
    float displacement_rad;
    float rate_rad_s;
} AxisBreakawayResult;

AxisIdentificationStatus axis_breakaway_state_update(AxisBreakaway *state, AxisBreakawayResult *result,
                                                      uint32_t elapsed_ms, float move_sign, float position_rad,
                                                      float rate_rad_s, float feedback_nm, float *command_nm);

/* Supply the fixture's current feedback and explicit run request each control tick. */
bool axis_identification_state_update(AxisIdentification *trial, const AxisIdentificationConfig *config,
                                      bool run, bool feedback_valid, uint32_t now, float position_rad,
                                      float rate_rad_s, float *excitation_nm);

/* Record followed by count publication. Read the buffer after the run stops. */
void axis_identification_record(AxisIdentification *trial, const AxisIdentificationConfig *config,
                                AxisIdentificationSample *samples, uint32_t capacity,
                                const AxisIdentificationSample *sample);

#define AXIS_FRICTION_PLATEAU_MS 2000U
#define AXIS_FRICTION_TOTAL_MS (2U * AXIS_FRICTION_PLATEAU_MS)
#define AXIS_FRICTION_RATE_TOLERANCE_RAD_S 0.02f

typedef struct
{
    float rate_rad_s;
    uint8_t plateau;
    bool record;
} AxisFrictionReference;

/* 以两档单向低速运行，返回目标速度和当前是否处于采样区间。 */
AxisFrictionReference axis_friction_reference(uint32_t elapsed_ms, float direction);

bool axis_friction_plateau_valid(uint32_t samples, uint32_t tracking_samples, float mean_rate_rad_s,
                                 float target_rate_rad_s);

typedef struct
{
    float angle_rad;
    float rate_rad_s;
    float accel_rad_s2;
} AxisTrackingReference;

/* 返回周期性单轴往复轨迹的位置、角速度和角加速度。 */
AxisTrackingReference axis_tracking_reference(float amplitude_rad, float phase_rad, float angular_frequency_rad_s);

#endif
