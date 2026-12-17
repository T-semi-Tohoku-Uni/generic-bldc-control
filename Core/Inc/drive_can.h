#ifndef DRIVE_CAN_H
#define DRIVE_CAN_H

#include "main.h"

void FDCAN1_ConfigFilterAndStart(void);
void drive_can_button_task(void);
uint32_t drive_can_get_id(void);
HAL_StatusTypeDef drive_can_send_feedback(float speed_rpm, float iq_a);

#endif
