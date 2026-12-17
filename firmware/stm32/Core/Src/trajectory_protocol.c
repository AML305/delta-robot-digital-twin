#include "trajectory_protocol.h"
#include "trajectory_buffer.h"
#include "trajectory_manager.h"
#include "main.h"

#include <string.h>
#include <stddef.h>

/* UART1 transport is owned by main.c and backed by a DMA TX queue. */
extern HAL_StatusTypeDef UART1_Transmit_Queued(
    UART_HandleTypeDef *huart,
    uint8_t *pData,
    uint16_t Size,
    uint32_t Timeout);
#define HAL_UART_Transmit UART1_Transmit_Queued


/* =========================================================
 * RX STATE MACHINE
 * ========================================================= */

typedef enum
{
    RX_WAIT_SOF1 = 0U,

    RX_WAIT_SOF2,

    RX_HEADER,

    RX_PAYLOAD,

    RX_CRC

} TrajectoryRxState_t;


/* =========================================================
 * INTERNAL PARSER STATE
 * ========================================================= */

static TrajectoryRxState_t
rx_state =
    RX_WAIT_SOF1;


static uint8_t
rx_frame[
    TRAJ_FRAME_MAX_BYTES
];


static uint16_t
header_pos = 0U;


static uint16_t
payload_pos = 0U;


static uint16_t
crc_pos = 0U;


static uint16_t
expected_payload_length = 0U;


static bool
binary_active = false;


static uint32_t
last_trajectory_id = 0U;


static uint16_t
expected_data_sequence = 1U;


static TrajectoryRuntimeInfo_t
runtime_info;


/* =========================================================
 * LITTLE-ENDIAN READ
 * ========================================================= */

static uint16_t Read_U16_LE(
    const uint8_t *p)
{
    return
        (uint16_t)p[0] |
        ((uint16_t)p[1] << 8U);
}


static uint32_t Read_U32_LE(
    const uint8_t *p)
{
    return
        (uint32_t)p[0] |
        ((uint32_t)p[1] << 8U) |
        ((uint32_t)p[2] << 16U) |
        ((uint32_t)p[3] << 24U);
}


/* =========================================================
 * LITTLE-ENDIAN WRITE
 * ========================================================= */

static void Write_U16_LE(
    uint8_t *p,
    uint16_t value)
{
    p[0] =
        (uint8_t)(value & 0xFFU);

    p[1] =
        (uint8_t)((value >> 8U) & 0xFFU);
}


static void Write_U32_LE(
    uint8_t *p,
    uint32_t value)
{
    p[0] =
        (uint8_t)(value & 0xFFU);

    p[1] =
        (uint8_t)((value >> 8U) & 0xFFU);

    p[2] =
        (uint8_t)((value >> 16U) & 0xFFU);

    p[3] =
        (uint8_t)((value >> 24U) & 0xFFU);
}


/* =========================================================
 * RESET RX PARSER
 * ========================================================= */

static void Reset_Rx_Parser(void)
{
    rx_state =
        RX_WAIT_SOF1;

    header_pos = 0U;

    payload_pos = 0U;

    crc_pos = 0U;

    expected_payload_length = 0U;

    binary_active = false;
}


/* =========================================================
 * INIT
 * ========================================================= */

void TrajectoryProtocol_Init(void)
{
    TrajectoryBuffer_Init();

    TrajectoryManager_Reset();


    memset(
        &runtime_info,
        0,
        sizeof(runtime_info)
    );


    runtime_info.state =
        TRAJ_STATE_EMPTY;


    runtime_info.last_error =
        TRAJ_ERR_NONE;


    runtime_info.expected_packet_seq =
        1U;


    last_trajectory_id = 0U;

    expected_data_sequence =
        1U;


    Reset_Rx_Parser();
}


/* =========================================================
 * RESET
 * ========================================================= */

void TrajectoryProtocol_Reset(void)
{
    TrajectoryBuffer_Clear();

    TrajectoryManager_Reset();


    runtime_info.state =
        TRAJ_STATE_EMPTY;


    runtime_info.last_error =
        TRAJ_ERR_NONE;


    runtime_info.received_samples =
        0U;


    runtime_info.expected_packet_seq =
        1U;


    expected_data_sequence =
        1U;


    last_trajectory_id =
        0U;


    Reset_Rx_Parser();
}


/* =========================================================
 * IS ACTIVE
 * ========================================================= */

bool TrajectoryProtocol_IsActive(void)
{
    return binary_active;
}


/* =========================================================
 * CRC16
 * ========================================================= */

uint16_t TrajectoryProtocol_CRC16(
    const uint8_t *data,
    uint16_t length)
{
    uint16_t crc =
        0xFFFFU;

    uint16_t i;

    uint8_t bit;


    if (data == NULL)
    {
        return crc;
    }


    for (i = 0U;
         i < length;
         i++)
    {
        crc ^=
            (uint16_t)data[i];


        for (bit = 0U;
             bit < 8U;
             bit++)
        {
            if ((crc & 1U) != 0U)
            {
                crc =
                    (crc >> 1U) ^
                    0xA001U;
            }
            else
            {
                crc >>=
                    1U;
            }
        }
    }


    return crc;
}


/* =========================================================
 * CRC32
 * ========================================================= */

uint32_t TrajectoryProtocol_CRC32(
    const uint8_t *data,
    uint32_t length)
{
    uint32_t crc =
        0xFFFFFFFFUL;

    uint32_t i;

    uint8_t bit;


    if (data == NULL)
    {
        return crc;
    }


    for (i = 0U;
         i < length;
         i++)
    {
        crc ^=
            (uint32_t)data[i];


        for (bit = 0U;
             bit < 8U;
             bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc =
                    (crc >> 1U) ^
                    0xEDB88320UL;
            }
            else
            {
                crc >>=
                    1U;
            }
        }
    }


    return ~crc;
}


/* =========================================================
 * SEND FRAME
 *
 * Header:
 *
 * [0]     version
 * [1]     type
 * [2]     flags
 * [3..6]  trajectory_id
 * [7..8]  packet_seq
 * [9..10] sample_start
 * [11..12] sample_count
 * [13..14] payload_length
 *
 * CRC is calculated over:
 *
 *   header + payload
 *
 * SOF is excluded.
 * ========================================================= */

static void Send_Frame(
    uint8_t type,
    uint32_t trajectory_id,
    uint16_t packet_seq,
    const uint8_t *payload,
    uint16_t payload_length)
{
    uint8_t tx[
        TRAJ_FRAME_MAX_BYTES
    ];


    uint16_t pos = 0U;

    uint16_t crc;


    /*
     * Prevent oversized frame.
     */

    if (payload_length >
        TRAJ_MAX_PAYLOAD_BYTES)
    {
        return;
    }


    /* SOF */

    tx[pos++] =
        TRAJ_SOF_1;

    tx[pos++] =
        TRAJ_SOF_2;


    /* HEADER */

    tx[pos++] =
        TRAJ_PROTOCOL_VERSION;

    tx[pos++] =
        type;

    tx[pos++] =
        0U; /* flags */


    Write_U32_LE(
        &tx[pos],
        trajectory_id
    );

    pos += 4U;


    Write_U16_LE(
        &tx[pos],
        packet_seq
    );

    pos += 2U;


    /*
     * ACK/READY/ERROR do not contain
     * trajectory sample positions.
     */

    Write_U16_LE(
        &tx[pos],
        0U
    );

    pos += 2U;


    Write_U16_LE(
        &tx[pos],
        0U
    );

    pos += 2U;


    Write_U16_LE(
        &tx[pos],
        payload_length
    );

    pos += 2U;


    /* PAYLOAD */

    if (payload_length > 0U &&
        payload != NULL)
    {
        memcpy(
            &tx[pos],
            payload,
            payload_length
        );

        pos +=
            payload_length;
    }


    /*
     * CRC:
     *
     * frame[2 ... header+payload]
     */

    crc =
        TrajectoryProtocol_CRC16(
            &tx[2],
            (uint16_t)(
                TRAJ_HEADER_BYTES +
                payload_length
            )
        );


    Write_U16_LE(
        &tx[pos],
        crc
    );

    pos += 2U;


    /*
     * Transmit response.
     *
     * Small ACK frames are safe to send
     * synchronously.
     */

    HAL_UART_Transmit(
        &huart1,
        tx,
        pos,
        100U
    );
}


/* =========================================================
 * SEND ACK
 * ========================================================= */

static void Send_ACK(
    uint8_t acknowledged_type,
    uint16_t packet_sequence)
{
    uint8_t payload[4];


    payload[0] =
        acknowledged_type;


    Write_U16_LE(
        &payload[1],
        packet_sequence
    );


    payload[3] =
        (uint8_t)
            runtime_info.state;


    Send_Frame(
        TRAJ_PKT_ACK,
        last_trajectory_id,
        packet_sequence,
        payload,
        4U
    );
}


/* =========================================================
 * SEND READY
 * ========================================================= */

static void Send_READY(void)
{
    uint8_t payload[10];

    const TrajectoryMeta_t *meta;


    meta =
        TrajectoryBuffer_GetMeta();


    if (meta == NULL)
    {
        return;
    }


    /*
     * bytes 0..1:
     * sample count
     */

    Write_U16_LE(
        &payload[0],
        meta->sample_count
    );


    /*
     * bytes 2..5:
     * sample time
     */

    memcpy(
        &payload[2],
        &meta->sample_time,
        sizeof(float)
    );


    /*
     * bytes 6..9:
     * calculated CRC32
     */

    Write_U32_LE(
        &payload[6],
        TrajectoryBuffer_GetCRC32()
    );


    Send_Frame(
        TRAJ_PKT_READY,
        last_trajectory_id,
        0U,
        payload,
        10U
    );
}


/* =========================================================
 * SEND ERROR
 * ========================================================= */

static void Send_ERROR(
    TrajectoryError_t error,
    uint16_t packet_sequence)
{
    uint8_t payload[3];


    payload[0] =
        (uint8_t)error;


    Write_U16_LE(
        &payload[1],
        packet_sequence
    );


    runtime_info.last_error =
        error;


    runtime_info.state =
        TRAJ_STATE_ERROR;


    Send_Frame(
        TRAJ_PKT_ERROR,
        last_trajectory_id,
        packet_sequence,
        payload,
        3U
    );
}


/* =========================================================
 * DECODE HEADER
 * ========================================================= */

static void Decode_Header(
    TrajectoryPacketHeader_t *header)
{
    if (header == NULL)
    {
        return;
    }


    header->version =
        rx_frame[0];

    header->type =
        rx_frame[1];

    header->flags =
        rx_frame[2];


    header->trajectory_id =
        Read_U32_LE(
            &rx_frame[3]
        );


    header->packet_seq =
        Read_U16_LE(
            &rx_frame[7]
        );


    header->sample_start =
        Read_U16_LE(
            &rx_frame[9]
        );


    header->sample_count =
        Read_U16_LE(
            &rx_frame[11]
        );


    header->payload_length =
        Read_U16_LE(
            &rx_frame[13]
        );
}


/* =========================================================
 * HANDLE BEGIN
 * ========================================================= */

static int Handle_BEGIN(
    const TrajectoryPacketHeader_t *header)
{
    TrajectoryMeta_t meta;

    const uint8_t *payload =
        &rx_frame[
            TRAJ_HEADER_BYTES
        ];


    /*
     * BEGIN must be sequence 0.
     */

    if (header->packet_seq != 0U)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_SEQUENCE,
            header->packet_seq
        );

        return -1;
    }


    /*
     * BEGIN metadata:
     *
     * sample_count   2
     * sample_time    4
     * duration       4
     * joint_unit     1
     * cartesian_unit 1
     * segment_count  2
     *
     * TOTAL = 14 bytes
     */

    if (header->payload_length != 14U)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_LENGTH,
            header->packet_seq
        );

        return -2;
    }


    /*
     * Do not replace a running trajectory.
     */

    if (TrajectoryManager_IsRunning())
    {
        Send_ERROR(
            TRAJ_ERR_BUSY,
            header->packet_seq
        );

        return -3;
    }


    meta.trajectory_id =
        header->trajectory_id;


    meta.sample_count =
        Read_U16_LE(
            &payload[0]
        );


    /*
     * Because STM32 and MATLAB both use
     * IEEE754 float32 and little-endian,
     * this is decoded explicitly.
     */

    memcpy(
        &meta.sample_time,
        &payload[2],
        sizeof(float)
    );


    memcpy(
        &meta.duration,
        &payload[6],
        sizeof(float)
    );


    meta.joint_unit =
        payload[10];


    meta.cartesian_unit =
        payload[11];


    meta.segment_count =
        Read_U16_LE(
            &payload[12]
        );


    if (TrajectoryBuffer_Begin(
            &meta) != 0)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_METADATA,
            header->packet_seq
        );

        return -4;
    }


    last_trajectory_id =
        header->trajectory_id;


    expected_data_sequence =
        1U;


    runtime_info.state =
        TRAJ_STATE_RECEIVING;


    runtime_info.last_error =
        TRAJ_ERR_NONE;


    runtime_info.meta =
        meta;


    runtime_info.received_samples =
        0U;


    runtime_info.expected_packet_seq =
        expected_data_sequence;


    Send_ACK(
        TRAJ_PKT_BEGIN,
        header->packet_seq
    );


    return 0;
}


/* =========================================================
 * HANDLE DATA
 * ========================================================= */

static int Handle_DATA(
    const TrajectoryPacketHeader_t *header)
{
    const uint8_t *payload =
        &rx_frame[
            TRAJ_HEADER_BYTES
        ];


    int result;


    if (runtime_info.state !=
        TRAJ_STATE_RECEIVING)
    {
        Send_ERROR(
            TRAJ_ERR_NOT_READY,
            header->packet_seq
        );

        return -1;
    }


    if (header->trajectory_id !=
        last_trajectory_id)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_SEQUENCE,
            header->packet_seq
        );

        return -2;
    }


    if (header->packet_seq !=
        expected_data_sequence)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_SEQUENCE,
            header->packet_seq
        );

        return -3;
    }


    if (header->sample_count == 0U ||
        header->sample_count >
            TRAJ_MAX_SAMPLES_PER_PACKET)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_LENGTH,
            header->packet_seq
        );

        return -4;
    }


    if (header->payload_length !=
        (uint16_t)(
            header->sample_count *
            TRAJ_SAMPLE_BYTES))
    {
        Send_ERROR(
            TRAJ_ERR_BAD_LENGTH,
            header->packet_seq
        );

        return -5;
    }


    result =
        TrajectoryBuffer_Append(
            header->sample_start,
            header->sample_count,
            payload,
            header->payload_length
        );


    if (result != 0)
    {
        Send_ERROR(
            TRAJ_ERR_SAMPLE_OVERFLOW,
            header->packet_seq
        );

        return -6;
    }


    runtime_info.received_samples =
        TrajectoryBuffer_GetCount();


    expected_data_sequence++;


    runtime_info.expected_packet_seq =
        expected_data_sequence;


    Send_ACK(
        TRAJ_PKT_DATA,
        header->packet_seq
    );


    return 0;
}


/* =========================================================
 * HANDLE END
 * ========================================================= */

static int Handle_END(
    const TrajectoryPacketHeader_t *header)
{
    const uint8_t *payload =
        &rx_frame[
            TRAJ_HEADER_BYTES
        ];


    uint32_t expected_crc32;

    uint16_t expected_samples;


    if (runtime_info.state !=
        TRAJ_STATE_RECEIVING)
    {
        Send_ERROR(
            TRAJ_ERR_NOT_READY,
            header->packet_seq
        );

        return -1;
    }


    /*
     * END follows the final DATA packet.
     */

    if (header->packet_seq !=
        expected_data_sequence)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_SEQUENCE,
            header->packet_seq
        );

        return -2;
    }


    /*
     * END payload:
     *
     * CRC32       4 bytes
     * sample_count 2 bytes
     *
     * TOTAL = 6 bytes
     */

    if (header->payload_length != 6U)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_LENGTH,
            header->packet_seq
        );

        return -3;
    }


    expected_crc32 =
        Read_U32_LE(
            &payload[0]
        );


    expected_samples =
        Read_U16_LE(
            &payload[4]
        );


    if (TrajectoryBuffer_Finalize(
            expected_crc32,
            expected_samples) != 0)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_TOTAL_CRC,
            header->packet_seq
        );

        return -4;
    }


    runtime_info.state =
        TRAJ_STATE_READY;


    runtime_info.received_samples =
        TrajectoryBuffer_GetCount();


    /*
     * ACK END first.
     */

    Send_ACK(
        TRAJ_PKT_END,
        header->packet_seq
    );


    /*
     * Then READY.
     */

    Send_READY();


    return 0;
}


/* =========================================================
 * HANDLE PACKET
 * ========================================================= */

static int Handle_Packet(
    const TrajectoryPacketHeader_t *header)
{
    if (header == NULL)
    {
        return -1;
    }


    if (header->version !=
        TRAJ_PROTOCOL_VERSION)
    {
        Send_ERROR(
            TRAJ_ERR_BAD_VERSION,
            header->packet_seq
        );

        return -2;
    }


    switch (header->type)
    {
        case TRAJ_PKT_BEGIN:

            return
                Handle_BEGIN(
                    header
                );


        case TRAJ_PKT_DATA:

            return
                Handle_DATA(
                    header
                );


        case TRAJ_PKT_END:

            return
                Handle_END(
                    header
                );


        default:

            Send_ERROR(
                TRAJ_ERR_BAD_TYPE,
                header->packet_seq
            );

            return -3;
    }
}


/* =========================================================
 * PROCESS ONE UART BYTE
 *
 * Return:
 *
 *   0 = ASCII byte, caller should process it
 *
 *   1 = binary protocol consumed it
 *
 * ========================================================= */

int TrajectoryProtocol_ProcessByte(
    uint8_t byte)
{
    /*
     * Idle state:
     *
     * Anything other than AA belongs to
     * the existing ASCII command parser.
     */

    if (!binary_active &&
        rx_state == RX_WAIT_SOF1)
    {
        if (byte != TRAJ_SOF_1)
        {
            return 0;
        }


        binary_active = true;

        rx_state =
            RX_WAIT_SOF2;


        return 1;
    }


    switch (rx_state)
    {
        /* =================================================
         * WAIT SOF 1
         * ================================================= */

        case RX_WAIT_SOF1:

            if (byte ==
                TRAJ_SOF_1)
            {
                binary_active = true;

                rx_state =
                    RX_WAIT_SOF2;
            }

            break;


        /* =================================================
         * WAIT SOF 2
         * ================================================= */

        case RX_WAIT_SOF2:

            if (byte ==
                TRAJ_SOF_2)
            {
                header_pos = 0U;

                rx_state =
                    RX_HEADER;
            }
            else if (
                byte ==
                TRAJ_SOF_1)
            {
                /*
                 * Repeated AA:
                 * newest AA remains SOF1.
                 */

                rx_state =
                    RX_WAIT_SOF2;
            }
            else
            {
                /*
                 * Invalid binary start.
                 */

                Reset_Rx_Parser();
            }

            break;


        /* =================================================
         * HEADER
         * ================================================= */

        case RX_HEADER:

            if (header_pos >=
                TRAJ_HEADER_BYTES)
            {
                Reset_Rx_Parser();

                break;
            }


            rx_frame[
                header_pos
            ] = byte;


            header_pos++;


            if (header_pos ==
                TRAJ_HEADER_BYTES)
            {
                /*
                 * payload_length is bytes 13..14.
                 */

                expected_payload_length =
                    Read_U16_LE(
                        &rx_frame[13]
                    );


                if (expected_payload_length >
                    TRAJ_MAX_PAYLOAD_BYTES)
                {
                    Send_ERROR(
                        TRAJ_ERR_BAD_LENGTH,
                        Read_U16_LE(
                            &rx_frame[7]
                        )
                    );


                    Reset_Rx_Parser();

                    break;
                }


                payload_pos = 0U;

                crc_pos = 0U;


                if (expected_payload_length == 0U)
                {
                    rx_state =
                        RX_CRC;
                }
                else
                {
                    rx_state =
                        RX_PAYLOAD;
                }
            }

            break;


        /* =================================================
         * PAYLOAD
         * ================================================= */

        case RX_PAYLOAD:

            /*
             * +0 ... +payload_length-1
             */

            rx_frame[
                TRAJ_HEADER_BYTES +
                payload_pos
            ] = byte;


            payload_pos++;


            if (payload_pos >=
                expected_payload_length)
            {
                crc_pos = 0U;

                rx_state =
                    RX_CRC;
            }

            break;


        /* =================================================
         * CRC
         * ================================================= */

        case RX_CRC:

            rx_frame[
                TRAJ_HEADER_BYTES +
                expected_payload_length +
                crc_pos
            ] = byte;


            crc_pos++;


            if (crc_pos >= 2U)
            {
                uint16_t received_crc;

                uint16_t calculated_crc;

                TrajectoryPacketHeader_t header;


                /*
                 * Extract received CRC.
                 */

                received_crc =
                    Read_U16_LE(
                        &rx_frame[
                            TRAJ_HEADER_BYTES +
                            expected_payload_length
                        ]
                    );


                /*
                 * Calculate CRC over:
                 *
                 * header + payload
                 *
                 * NOT SOF
                 * NOT CRC
                 */

                calculated_crc =
                    TrajectoryProtocol_CRC16(
                        &rx_frame[0],
                        (uint16_t)(
                            TRAJ_HEADER_BYTES +
                            expected_payload_length
                        )
                    );


                if (received_crc !=
                    calculated_crc)
                {
                    Send_ERROR(
                        TRAJ_ERR_BAD_CRC,
                        Read_U16_LE(
                            &rx_frame[7]
                        )
                    );


                    Reset_Rx_Parser();

                    break;
                }


                /*
                 * Decode valid header.
                 */

                Decode_Header(
                    &header
                );


                /*
                 * Process packet.
                 */

                Handle_Packet(
                    &header
                );


                /*
                 * Ready for next packet.
                 */

                Reset_Rx_Parser();
            }

            break;


        default:

            Reset_Rx_Parser();

            break;
    }


    return 1;
}


/* =========================================================
 * GET RUNTIME INFO
 * ========================================================= */

void TrajectoryProtocol_GetInfo(
    TrajectoryRuntimeInfo_t *info)
{
    if (info == NULL)
    {
        return;
    }


    *info =
        runtime_info;
}