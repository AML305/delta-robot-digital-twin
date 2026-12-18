#ifndef TRAJECTORY_BUFFER_H
#define TRAJECTORY_BUFFER_H

#include "trajectory_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif


void TrajectoryBuffer_Init(void);

void TrajectoryBuffer_Clear(void);


int TrajectoryBuffer_Begin(
    const TrajectoryMeta_t *meta
);


int TrajectoryBuffer_Append(
    uint16_t sample_start,
    uint16_t sample_count,
    const uint8_t *payload,
    uint16_t payload_length
);


int TrajectoryBuffer_Finalize(
    uint32_t expected_crc32,
    uint16_t expected_samples
);


uint16_t TrajectoryBuffer_GetCount(void);

			
const TrajectoryMeta_t *
TrajectoryBuffer_GetMeta(void);


const TrajectoryJointSample_t *
TrajectoryBuffer_GetSample(
    uint16_t index
);


uint32_t TrajectoryBuffer_GetCRC32(void);


bool TrajectoryBuffer_IsReady(void);


#ifdef __cplusplus
}
#endif

#endif /* TRAJECTORY_BUFFER_H */