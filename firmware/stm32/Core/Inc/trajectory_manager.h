#ifndef TRAJECTORY_MANAGER_H
#define TRAJECTORY_MANAGER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    TRAJ_PLAYBACK_IDLE          = 0U,
    TRAJ_PLAYBACK_PREPOSITION   = 1U,
    TRAJ_PLAYBACK_RUNNING       = 2U,
    TRAJ_PLAYBACK_FINISHED      = 3U,
    TRAJ_PLAYBACK_STOPPED       = 4U,
    TRAJ_PLAYBACK_ERROR         = 5U
} TrajectoryPlaybackState_t;

typedef struct
{
    TrajectoryPlaybackState_t state;
    uint16_t index;
    uint16_t sample_count;
    float sample_time;
    float time_s;
    float q1;
    float q2;
    float q3;
} TrajectoryManagerStatus_t;

void TrajectoryManager_Init(void);
void TrajectoryManager_Reset(void);
int TrajectoryManager_Start(void);
void TrajectoryManager_Stop(void);
void TrajectoryManager_Update(void);

bool TrajectoryManager_IsActive(void);
bool TrajectoryManager_IsRunning(void);
bool TrajectoryManager_IsFinished(void);
bool TrajectoryManager_IsPrepositioning(void);

uint16_t TrajectoryManager_GetIndex(void);
float TrajectoryManager_GetTime(void);
TrajectoryPlaybackState_t TrajectoryManager_GetState(void);
const char *TrajectoryManager_GetStateString(void);

void TrajectoryManager_GetReference(float *q1, float *q2, float *q3);
void TrajectoryManager_GetStatus(TrajectoryManagerStatus_t *status);

#ifdef __cplusplus
}
#endif

#endif /* TRAJECTORY_MANAGER_H */
