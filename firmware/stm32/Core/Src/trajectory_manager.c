/* RobotDelta_STM32_FINAL_R2_STABLE_100HZ_2026-10-08 - trajectory manager timing fix */
#include "trajectory_manager.h"
#include "trajectory_protocol.h"
#include "trajectory_buffer.h"
#include "main.h"

#include <stddef.h>

/* =========================================================
 * EXISTING MOTION LAYER FROM main.c
 * =========================================================
 * IMPORTANT:
 * The trajectory manager does NOT generate its own step pulse
 * algorithm.  It uses the already validated Move_To_Angles()
 * motion layer used by the working FK commands.
 * ========================================================= */
extern volatile uint32_t toggle_count_ch1;
extern volatile uint32_t toggle_count_ch2;
extern volatile uint32_t toggle_count_ch3;

extern volatile uint32_t target_pulses_ch1;
extern volatile uint32_t target_pulses_ch2;
extern volatile uint32_t target_pulses_ch3;

extern volatile uint8_t is_running;
extern volatile uint8_t is_homing;
extern volatile uint8_t path_running;
extern volatile uint8_t run_sequence_state;

extern volatile uint16_t base_move_delay;

extern void Move_To_Angles(
    float target_a1,
    float target_a2,
    float target_a3);

/* =========================================================
 * CONFIGURATION
 * ========================================================= */
#define TRAJ_TIMER_HZ            168000000.0f  /* TIM1 clock @ 168 MHz; min delay caps command rate to <=240 RPM */
#define TRAJ_MIN_BASE_DELAY       4200U
#define TRAJ_MAX_BASE_DELAY      60000U
#define TRAJ_DEFAULT_BASE_DELAY 30000U

/* =========================================================
 * INTERNAL STATE
 * ========================================================= */
static TrajectoryManagerStatus_t manager;

static uint32_t playback_start_tick = 0U;
static uint8_t playback_clock_valid = 0U;
static uint8_t sample_applied_valid = 0U;
static uint16_t sample_applied_index = 0U;

/* =========================================================
 * HELPERS
 * ========================================================= */
static uint32_t abs_diff_u32(uint32_t a, uint32_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

static float to_degrees(float value, uint8_t unit)
{
    if (unit == TRAJ_UNIT_RAD)
    {
        return value * 57.29577951308232f;
    }

    return value;
}

static bool load_sample(
    uint16_t index,
    float *q1,
    float *q2,
    float *q3)
{
    const TrajectoryMeta_t *meta;
    const TrajectoryJointSample_t *sample;

    if ((q1 == NULL) || (q2 == NULL) || (q3 == NULL))
    {
        return false;
    }

    meta = TrajectoryBuffer_GetMeta();

    if ((meta == NULL) ||
        (meta->sample_count == 0U) ||
        (index >= meta->sample_count))
    {
        return false;
    }

    sample = TrajectoryBuffer_GetSample(index);

    if (sample == NULL)
    {
        return false;
    }

    *q1 = to_degrees(sample->q1, meta->joint_unit);
    *q2 = to_degrees(sample->q2, meta->joint_unit);
    *q3 = to_degrees(sample->q3, meta->joint_unit);

    return true;
}

static bool at_target(void)
{
    return (
        toggle_count_ch1 == target_pulses_ch1 &&
        toggle_count_ch2 == target_pulses_ch2 &&
        toggle_count_ch3 == target_pulses_ch3);
}

/*
 * Calculate the base delay required so that the largest joint move
 * of the current reference segment approximately occupies one
 * trajectory sample period.
 *
 * Move_To_Angles() itself performs the per-axis synchronization:
 *     delay_i = base_move_delay * max_diff / diff_i
 *
 * Therefore we only need to choose base_move_delay here.
 */
static uint16_t calculate_segment_base_delay(
    float sample_time)
{
    uint32_t p1;
    uint32_t p2;
    uint32_t p3;
    uint32_t diff1;
    uint32_t diff2;
    uint32_t diff3;
    uint32_t max_diff;
    uint32_t available_ticks;
    uint32_t base_delay;

    if (sample_time <= 0.0f)
    {
        sample_time = 0.01f;
    }

    /* Current command-side pulse conversion used by Move_To_Angles(). */
    p1 = (uint32_t)(
        ((30.0f - manager.q2) * 10.0f * 10000.0f) /
        360.0f + 0.5f);

    p2 = (uint32_t)(
        ((30.0f - manager.q3) * 10.0f * 10000.0f) /
        360.0f + 0.5f);

    p3 = (uint32_t)(
        ((30.0f - manager.q1) * 10.0f * 10000.0f) /
        360.0f + 0.5f);

    diff1 = abs_diff_u32(p1, toggle_count_ch1);
    diff2 = abs_diff_u32(p2, toggle_count_ch2);
    diff3 = abs_diff_u32(p3, toggle_count_ch3);

    max_diff = diff1;

    if (diff2 > max_diff)
    {
        max_diff = diff2;
    }

    if (diff3 > max_diff)
    {
        max_diff = diff3;
    }

    if (max_diff == 0U)
    {
        return (uint16_t)TRAJ_DEFAULT_BASE_DELAY;
    }

    available_ticks =
        (uint32_t)(sample_time * TRAJ_TIMER_HZ + 0.5f);

    if (available_ticks == 0U)
    {
        available_ticks = 1U;
    }

    /* One compare interval corresponds to one toggle_count increment. */
    base_delay = available_ticks / max_diff;

    if (base_delay < TRAJ_MIN_BASE_DELAY)
    {
        base_delay = TRAJ_MIN_BASE_DELAY;
    }

    if (base_delay > TRAJ_MAX_BASE_DELAY)
    {
        base_delay = TRAJ_MAX_BASE_DELAY;
    }

    return (uint16_t)base_delay;
}

/*
 * Send one mathematical joint-space reference to the validated
 * Move_To_Angles() layer.
 *
 * MATLAB / trajectory convention:
 *     q1 = theta1
 *     q2 = theta2
 *     q3 = theta3
 *
 * Physical actuator mapping already used by the working FK command:
 *     CH1 <- theta2
 *     CH2 <- theta3
 *     CH3 <- theta1
 *
 * Therefore the only correct call is:
 *     Move_To_Angles(q2, q3, q1)
 */
static void apply_reference(
    float q1,
    float q2,
    float q3,
    float sample_time)
{
    uint16_t saved_base_delay;
    uint16_t segment_base_delay;

    /* Keep the manager as the owner of playback state. */
    manager.q1 = q1;
    manager.q2 = q2;
    manager.q3 = q3;

    /* Legacy path generator must not modify Move_To_Angles() timing. */
    path_running = 0U;
    run_sequence_state = 0U;

    /*
     * Choose the base delay for THIS reference segment.
     * Move_To_Angles() then performs the same proven synchronization
     * logic as the working FK command.
     */
    segment_base_delay =
        calculate_segment_base_delay(sample_time);

    saved_base_delay = base_move_delay;
    base_move_delay = segment_base_delay;

    /*
     * Do not swap MATLAB data before calling this function.
     * The physical mapping is performed here once and consistently.
     */
    Move_To_Angles(q2, q3, q1);

    base_move_delay = saved_base_delay;
}

/* =========================================================
 * PUBLIC API
 * ========================================================= */
void TrajectoryManager_Init(void)
{
    TrajectoryManager_Reset();
}

void TrajectoryManager_Reset(void)
{
    manager.state = TRAJ_PLAYBACK_IDLE;
    manager.index = 0U;
    manager.sample_count = 0U;
    manager.sample_time = 0.0f;
    manager.time_s = 0.0f;
    manager.q1 = 0.0f;
    manager.q2 = 0.0f;
    manager.q3 = 0.0f;

    playback_start_tick = 0U;
    playback_clock_valid = 0U;
    sample_applied_valid = 0U;
    sample_applied_index = 0U;
}

int TrajectoryManager_Start(void)
{
    const TrajectoryMeta_t *meta;
    float q1;
    float q2;
    float q3;

    meta = TrajectoryBuffer_GetMeta();

    if ((meta == NULL) ||
        (meta->sample_count == 0U) ||
        (meta->sample_time <= 0.0f) ||
        (meta->duration <= 0.0f))
    {
        manager.state = TRAJ_PLAYBACK_ERROR;
        return -1;
    }

    if (is_homing != 0U)
    {
        return -2;
    }

    if (TrajectoryManager_IsActive())
    {
        return -3;
    }

    if ((path_running != 0U) ||
        (run_sequence_state != 0U))
    {
        return -4;
    }

    if (!load_sample(0U, &q1, &q2, &q3))
    {
        manager.state = TRAJ_PLAYBACK_ERROR;
        return -5;
    }

    manager.sample_count = meta->sample_count;
    manager.sample_time = meta->sample_time;
    manager.index = 0U;
    manager.time_s = 0.0f;
    manager.q1 = q1;
    manager.q2 = q2;
    manager.q3 = q3;

    sample_applied_index = 0U;
    sample_applied_valid = 1U;
    playback_clock_valid = 0U;

    /*
     * First move to sample 0 using the same proven FK/PTP motion
     * layer.  The trajectory clock starts only after sample 0 is reached.
     */
    manager.state = TRAJ_PLAYBACK_PREPOSITION;

    Move_To_Angles(q2, q3, q1);

    if (at_target())
    {
        playback_start_tick = HAL_GetTick();
        playback_clock_valid = 1U;
        manager.state = TRAJ_PLAYBACK_RUNNING;
    }

    return 0;
}

void TrajectoryManager_Stop(void)
{
    /* Do not implement another timer stop algorithm here.
       Stop the existing command layer by making its targets equal
       to the actual counters. */
    target_pulses_ch1 = toggle_count_ch1;
    target_pulses_ch2 = toggle_count_ch2;
    target_pulses_ch3 = toggle_count_ch3;

    is_running = 0U;
    path_running = 0U;
    run_sequence_state = 0U;

    playback_clock_valid = 0U;
    sample_applied_valid = 0U;

    if (manager.state != TRAJ_PLAYBACK_IDLE)
    {
        manager.state = TRAJ_PLAYBACK_STOPPED;
    }
}

void TrajectoryManager_Update(void)
{
    const TrajectoryMeta_t *meta;
    uint32_t elapsed_ms;
    uint32_t sample_period_ms;
    uint32_t requested_index;
    uint32_t now;
    float q1;
    float q2;
    float q3;

    if (!TrajectoryManager_IsActive())
    {
        return;
    }

    /* -----------------------------------------
     * PREPOSITION
     * ----------------------------------------- */
    if (manager.state == TRAJ_PLAYBACK_PREPOSITION)
    {
        if (at_target())
        {
            playback_start_tick = HAL_GetTick();
            playback_clock_valid = 1U;
            manager.time_s = 0.0f;
            manager.index = 0U;
            manager.state = TRAJ_PLAYBACK_RUNNING;
        }

        return;
    }

    if (manager.state != TRAJ_PLAYBACK_RUNNING)
    {
        return;
    }

    meta = TrajectoryBuffer_GetMeta();

    if ((meta == NULL) ||
        (meta->sample_count == 0U) ||
        (meta->sample_time <= 0.0f) ||
        (meta->duration <= 0.0f))
    {
        manager.state = TRAJ_PLAYBACK_ERROR;
        playback_clock_valid = 0U;
        return;
    }

    if (!playback_clock_valid)
    {
        playback_start_tick = HAL_GetTick();
        playback_clock_valid = 1U;
    }

    now = HAL_GetTick();
    elapsed_ms = now - playback_start_tick;
    manager.time_s = ((float)elapsed_ms) / 1000.0f;

    sample_period_ms =
        (uint32_t)(meta->sample_time * 1000.0f + 0.5f);

    if (sample_period_ms == 0U)
    {
        sample_period_ms = 1U;
    }

    requested_index = elapsed_ms / sample_period_ms;

    if (requested_index >= meta->sample_count)
    {
        requested_index = meta->sample_count - 1U;
    }

    /* -----------------------------------------
     * APPLY NEW REFERENCE SAMPLE
     * ----------------------------------------- */
    if ((!sample_applied_valid) ||
        ((uint16_t)requested_index != sample_applied_index))
    {
        if (!load_sample(
                (uint16_t)requested_index,
                &q1,
                &q2,
                &q3))
        {
            manager.state = TRAJ_PLAYBACK_ERROR;
            playback_clock_valid = 0U;
            return;
        }

        manager.index = (uint16_t)requested_index;
        manager.q1 = q1;
        manager.q2 = q2;
        manager.q3 = q3;

        apply_reference(
            q1,
            q2,
            q3,
            meta->sample_time);

        sample_applied_index = (uint16_t)requested_index;
        sample_applied_valid = 1U;
    }

    /* -----------------------------------------
     * FINISH
     * ----------------------------------------- */
    if ((requested_index >= (meta->sample_count - 1U)) &&
        (elapsed_ms >=
         (uint32_t)(meta->duration * 1000.0f + 0.5f)) &&
        at_target())
    {
        manager.index = meta->sample_count - 1U;
        manager.time_s = meta->duration;
        manager.state = TRAJ_PLAYBACK_FINISHED;
        playback_clock_valid = 0U;
        is_running = 0U;
    }
}

/* =========================================================
 * STATE / STATUS
 * ========================================================= */
bool TrajectoryManager_IsActive(void)
{
    return (
        (manager.state == TRAJ_PLAYBACK_PREPOSITION) ||
        (manager.state == TRAJ_PLAYBACK_RUNNING));
}

bool TrajectoryManager_IsRunning(void)
{
    return (manager.state == TRAJ_PLAYBACK_RUNNING);
}

bool TrajectoryManager_IsFinished(void)
{
    return (manager.state == TRAJ_PLAYBACK_FINISHED);
}

bool TrajectoryManager_IsPrepositioning(void)
{
    return (manager.state == TRAJ_PLAYBACK_PREPOSITION);
}

uint16_t TrajectoryManager_GetIndex(void)
{
    return manager.index;
}

float TrajectoryManager_GetTime(void)
{
    return manager.time_s;
}

TrajectoryPlaybackState_t TrajectoryManager_GetState(void)
{
    return manager.state;
}

const char *TrajectoryManager_GetStateString(void)
{
    switch (manager.state)
    {
        case TRAJ_PLAYBACK_IDLE:
            return "IDLE";

        case TRAJ_PLAYBACK_PREPOSITION:
            return "PREPOSITION";

        case TRAJ_PLAYBACK_RUNNING:
            return "RUNNING";

        case TRAJ_PLAYBACK_FINISHED:
            return "FINISHED";

        case TRAJ_PLAYBACK_STOPPED:
            return "STOPPED";

        case TRAJ_PLAYBACK_ERROR:
            return "ERROR";

        default:
            return "UNKNOWN";
    }
}

void TrajectoryManager_GetReference(
    float *q1,
    float *q2,
    float *q3)
{
    if (q1 != NULL)
    {
        *q1 = manager.q1;
    }

    if (q2 != NULL)
    {
        *q2 = manager.q2;
    }

    if (q3 != NULL)
    {
        *q3 = manager.q3;
    }
}

void TrajectoryManager_GetStatus(
    TrajectoryManagerStatus_t *status)
{
    if (status != NULL)
    {
        *status = manager;
    }
}
