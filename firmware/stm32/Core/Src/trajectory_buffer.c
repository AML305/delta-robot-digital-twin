#include "trajectory_buffer.h"

#include <string.h>
#include <stddef.h>


/* =========================================================
 * TRAJECTORY MEMORY
 * ========================================================= */

static TrajectoryJointSample_t
trajectory_samples[TRAJ_MAX_SAMPLES];


static TrajectoryMeta_t
trajectory_meta;


static uint16_t
trajectory_count = 0U;


static uint32_t
crc32_state = 0xFFFFFFFFUL;


static bool
trajectory_ready = false;


/* =========================================================
 * INTERNAL CRC32 UPDATE
 * ========================================================= */

static uint32_t CRC32_Update(
    uint32_t crc,
    const uint8_t *data,
    uint32_t length)
{
    uint32_t i;
    uint8_t bit;

    if (data == NULL)
    {
        return crc;
    }

    for (i = 0U; i < length; i++)
    {
        crc ^= (uint32_t)data[i];

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc =
                    (crc >> 1U) ^
                    0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc;
}


/* =========================================================
 * LITTLE ENDIAN
 * ========================================================= */

static uint16_t Read_U16_LE(
    const uint8_t *p)
{
    return
        (uint16_t)p[0] |
        ((uint16_t)p[1] << 8U);
}


static float Read_F32_LE(
    const uint8_t *p)
{
    float value = 0.0f;

    memcpy(
        &value,
        p,
        sizeof(float)
    );

    return value;
}


/* =========================================================
 * INIT
 * ========================================================= */

void TrajectoryBuffer_Init(void)
{
    TrajectoryBuffer_Clear();
}


/* =========================================================
 * CLEAR
 * ========================================================= */

void TrajectoryBuffer_Clear(void)
{
    memset(
        &trajectory_meta,
        0,
        sizeof(trajectory_meta)
    );

    trajectory_count = 0U;

    crc32_state =
        0xFFFFFFFFUL;

    trajectory_ready = false;
}


/* =========================================================
 * BEGIN
 * ========================================================= */

int TrajectoryBuffer_Begin(
    const TrajectoryMeta_t *meta)
{
    if (meta == NULL)
    {
        return -1;
    }


    /*
     * At least one sample.
     */

    if (meta->sample_count == 0U)
    {
        return -2;
    }


    /*
     * Protect RAM.
     */

    if (meta->sample_count >
        TRAJ_MAX_SAMPLES)
    {
        return -3;
    }


    /*
     * Supported sample time:
     * 0.5 ms ... 1 s
     */

    if (meta->sample_time < 0.0005f ||
        meta->sample_time > 1.0f)
    {
        return -4;
    }


    if (meta->duration <= 0.0f)
    {
        return -5;
    }


    /*
     * Current trajectory layer accepts
     * degree or radian.
     */

    if (meta->joint_unit != TRAJ_UNIT_DEG &&
        meta->joint_unit != TRAJ_UNIT_RAD)
    {
        return -6;
    }


    if (meta->cartesian_unit !=
        TRAJ_CART_UNIT_MM)
    {
        return -7;
    }


    /*
     * New trajectory replaces old one.
     */

    TrajectoryBuffer_Clear();

    trajectory_meta =
        *meta;


    return 0;
}


/* =========================================================
 * APPEND DATA PACKET
 * ========================================================= */

int TrajectoryBuffer_Append(
    uint16_t sample_start,
    uint16_t sample_count,
    const uint8_t *payload,
    uint16_t payload_length)
{
    uint16_t i;


    if (payload == NULL)
    {
        return -1;
    }


    if (sample_count == 0U ||
        sample_count >
            TRAJ_MAX_SAMPLES_PER_PACKET)
    {
        return -2;
    }


    if (payload_length !=
        (uint16_t)(
            sample_count *
            TRAJ_SAMPLE_BYTES))
    {
        return -3;
    }


    /*
     * Packets MUST arrive continuously:
     *
     * packet 0:
     *   samples 0...15
     *
     * packet 1:
     *   samples 16...31
     */

    if (sample_start !=
        trajectory_count)
    {
        return -4;
    }


    if ((uint32_t)trajectory_count +
        (uint32_t)sample_count >
        (uint32_t)trajectory_meta.sample_count)
    {
        return -5;
    }


    /*
     * Decode each sample explicitly.
     *
     * Do NOT cast payload to struct.
     * This avoids padding/alignment problems.
     */

    for (i = 0U;
         i < sample_count;
         i++)
    {
        const uint8_t *p =
            payload +
            ((uint32_t)i *
             TRAJ_SAMPLE_BYTES);


        trajectory_samples[
            trajectory_count + i
        ].segment_id =
            Read_U16_LE(p);


        trajectory_samples[
            trajectory_count + i
        ].q1 =
            Read_F32_LE(
                p + 2U
            );


        trajectory_samples[
            trajectory_count + i
        ].q2 =
            Read_F32_LE(
                p + 6U
            );


        trajectory_samples[
            trajectory_count + i
        ].q3 =
            Read_F32_LE(
                p + 10U
            );
    }


    /*
     * Global CRC32 is calculated over
     * all DATA payload bytes in order.
     */

    crc32_state =
        CRC32_Update(
            crc32_state,
            payload,
            payload_length
        );


    trajectory_count +=
        sample_count;


    return 0;
}


/* =========================================================
 * FINALIZE
 * ========================================================= */

int TrajectoryBuffer_Finalize(
    uint32_t expected_crc32,
    uint16_t expected_samples)
{
    uint32_t calculated_crc32;


    if (expected_samples !=
        trajectory_count)
    {
        return -1;
    }


    if (expected_samples !=
        trajectory_meta.sample_count)
    {
        return -2;
    }


    calculated_crc32 =
        ~crc32_state;


    if (calculated_crc32 !=
        expected_crc32)
    {
        return -3;
    }


    trajectory_ready = true;


    return 0;
}


/* =========================================================
 * GET COUNT
 * ========================================================= */

uint16_t TrajectoryBuffer_GetCount(void)
{
    return trajectory_count;
}


/* =========================================================
 * GET META
 * ========================================================= */

const TrajectoryMeta_t *
TrajectoryBuffer_GetMeta(void)
{
    return &trajectory_meta;
}


/* =========================================================
 * GET SAMPLE
 * ========================================================= */

const TrajectoryJointSample_t *
TrajectoryBuffer_GetSample(
    uint16_t index)
{
    if (index >= trajectory_count)
    {
        return NULL;
    }

    return
        &trajectory_samples[index];
}


/* =========================================================
 * GET CRC32
 * ========================================================= */

uint32_t TrajectoryBuffer_GetCRC32(void)
{
    return ~crc32_state;
}


/* =========================================================
 * READY
 * ========================================================= */

bool TrajectoryBuffer_IsReady(void)
{
    return trajectory_ready;
}