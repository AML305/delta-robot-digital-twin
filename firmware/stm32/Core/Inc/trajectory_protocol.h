#ifndef TRAJECTORY_PROTOCOL_H
#define TRAJECTORY_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif


/* =========================================================
 * DELTA ROBOT DIGITAL TWIN
 * TRAJECTORY PROTOCOL v1
 * =========================================================
 *
 * UART:
 *   460800 / 8N1 (USART1, PA9 TX / PA10 RX; matches main.c and the ROS 2 bridge)
 *
 * Byte order:
 *   Little-endian
 *
 * Joint unit:
 *   degree
 *
 * Cartesian unit:
 *   mm
 *
 * FRAME:
 *
 *   [SOF 2B]
 *   [HEADER 15B]
 *   [PAYLOAD]
 *   [CRC16 2B]
 *
 * ========================================================= */


/* =========================================================
 * PROTOCOL CONSTANTS
 * ========================================================= */

#define TRAJ_SOF_1                  0xAAU
#define TRAJ_SOF_2                  0x55U

#define TRAJ_PROTOCOL_VERSION       1U


/* =========================================================
 * HEADER SIZE
 *
 * version        1
 * type           1
 * flags          1
 * trajectory_id  4
 * packet_seq     2
 * sample_start   2
 * sample_count   2
 * payload_length 2
 *
 * TOTAL = 15 bytes
 * ========================================================= */

#define TRAJ_HEADER_BYTES           15U


/* =========================================================
 * UART FRAME LIMIT
 *
 * Current ring buffer size:
 *   256 bytes
 *
 * We keep a safe maximum frame of 256 bytes.
 * ========================================================= */

#define TRAJ_FRAME_MAX_BYTES        256U


/* =========================================================
 * TRAJECTORY LIMITS
 * ========================================================= */

#define TRAJ_MAX_SAMPLES            2048U

#define TRAJ_MAX_SAMPLES_PER_PACKET 16U

/*
 * One sample:
 *
 * segment_id = 2 bytes
 * q1         = 4 bytes
 * q2         = 4 bytes
 * q3         = 4 bytes
 *
 * TOTAL = 14 bytes
 */

#define TRAJ_SAMPLE_BYTES           14U


/*
 * 16 samples x 14 bytes
 * = 224 bytes payload
 *
 * Full frame:
 *
 *   2 SOF
 * + 15 header
 * + 224 payload
 * + 2 CRC
 * = 243 bytes
 */

#define TRAJ_MAX_PAYLOAD_BYTES \
    (TRAJ_MAX_SAMPLES_PER_PACKET * TRAJ_SAMPLE_BYTES)


/* =========================================================
 * UNITS
 * ========================================================= */

#define TRAJ_UNIT_DEG               0U
#define TRAJ_UNIT_RAD               1U

#define TRAJ_CART_UNIT_MM           0U


/* =========================================================
 * PACKET TYPES
 * ========================================================= */

#define TRAJ_PKT_BEGIN              0x01U
#define TRAJ_PKT_DATA               0x02U
#define TRAJ_PKT_END                0x03U

#define TRAJ_PKT_ACK                0x80U
#define TRAJ_PKT_READY              0x81U
#define TRAJ_PKT_ERROR              0xFFU


/* =========================================================
 * TRAJECTORY STATES
 * ========================================================= */

typedef enum
{
    TRAJ_STATE_EMPTY = 0U,

    TRAJ_STATE_RECEIVING,

    TRAJ_STATE_READY,

    TRAJ_STATE_RUNNING,

    TRAJ_STATE_FINISHED,

    TRAJ_STATE_ERROR

} TrajectoryState_t;


/* =========================================================
 * ERROR CODES
 * ========================================================= */

typedef enum
{
    TRAJ_ERR_NONE = 0U,

    TRAJ_ERR_BAD_VERSION,

    TRAJ_ERR_BAD_TYPE,

    TRAJ_ERR_BAD_SEQUENCE,

    TRAJ_ERR_BAD_LENGTH,

    TRAJ_ERR_BAD_CRC,

    TRAJ_ERR_BAD_METADATA,

    TRAJ_ERR_SAMPLE_OVERFLOW,

    TRAJ_ERR_BAD_TOTAL_CRC,

    TRAJ_ERR_NOT_READY,

    TRAJ_ERR_BUSY

} TrajectoryError_t;


/* =========================================================
 * TRAJECTORY SAMPLE
 * ========================================================= */

typedef struct
{
    uint16_t segment_id;

    float q1;

    float q2;

    float q3;

} TrajectoryJointSample_t;


/* =========================================================
 * TRAJECTORY METADATA
 * ========================================================= */

typedef struct
{
    uint32_t trajectory_id;

    uint16_t sample_count;

    float sample_time;

    float duration;

    uint8_t joint_unit;

    uint8_t cartesian_unit;

    uint16_t segment_count;

} TrajectoryMeta_t;


/* =========================================================
 * PACKET HEADER
 * ========================================================= */

typedef struct
{
    uint8_t version;

    uint8_t type;

    uint8_t flags;

    uint32_t trajectory_id;

    uint16_t packet_seq;

    uint16_t sample_start;

    uint16_t sample_count;

    uint16_t payload_length;

} TrajectoryPacketHeader_t;


/* =========================================================
 * RUNTIME INFORMATION
 * ========================================================= */

typedef struct
{
    TrajectoryState_t state;

    TrajectoryError_t last_error;

    TrajectoryMeta_t meta;

    uint16_t received_samples;

    uint16_t expected_packet_seq;

} TrajectoryRuntimeInfo_t;


/* =========================================================
 * PROTOCOL API
 * ========================================================= */

void TrajectoryProtocol_Init(void);

void TrajectoryProtocol_Reset(void);

bool TrajectoryProtocol_IsActive(void);

int TrajectoryProtocol_ProcessByte(
    uint8_t byte
);

void TrajectoryProtocol_GetInfo(
    TrajectoryRuntimeInfo_t *info
);


/* =========================================================
 * CRC
 * ========================================================= */

uint16_t TrajectoryProtocol_CRC16(
    const uint8_t *data,
    uint16_t length
);

uint32_t TrajectoryProtocol_CRC32(
    const uint8_t *data,
    uint32_t length
);


#ifdef __cplusplus
}
#endif

#endif /* TRAJECTORY_PROTOCOL_H */