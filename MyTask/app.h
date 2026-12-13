#ifndef _APP_H_
#define _APP_H_

#include "Task_Init.h"

/* 机构状态机：RS485 下发的命令字就是这些枚举值 */
typedef enum {
    BR_GET_SCORE_IDLE = 0,
    UP_67,
    DOWN_67,
    UP_45,
    DOWN_45,
    PULL_APART_3,
    RETRACT_3,
    TURN_12,
    TURN_BACK_12,
} BR_get_score_state_t;

extern TaskHandle_t Block_Manipulator_Handle;
extern Motor2006Ex_t manipulator[8];
extern float init_rad[8];
extern float climb_rad[8];
extern float turn_rad[8];
extern float turn_init_rad[8];
extern float send_rad[8];
extern volatile float now_deg[8];
extern BR_get_score_state_t BR_get_score_state;
extern int16_t motorCurrentBuf_1[4];
extern int16_t motorCurrentBuf_2[4];

void Block_Manipulator(void *pvParameters);

void climb_down_67(void);
void climb_up_67(void);
void climb_down_45(void);
void climb_up_45(void);
void Pull_apart_3(void);
void Retract_3(void);
void turn_12(void);
void turn_back_12(void);

#endif
