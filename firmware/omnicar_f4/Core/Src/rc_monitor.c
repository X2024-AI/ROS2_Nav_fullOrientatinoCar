/**
  ******************************************************************************
  * @file    rc_monitor.c
  * @brief   DR16 remote presence detection. See rc_monitor.h.
  ******************************************************************************
  */

#include "rc_monitor.h"
#include "board_config.h"

static volatile uint32_t rc_frame_tick = 0U;
static volatile uint8_t  rc_ever_online = 0U;

void RC_NoteFrame(void)
{
  rc_frame_tick = HAL_GetTick();
  rc_ever_online = 1U;
}

uint8_t RC_IsOnline(void)
{
  if (rc_ever_online == 0U)
  {
    return 0U;
  }
  return ((uint32_t)(HAL_GetTick() - rc_frame_tick) < BOARD_RC_TIMEOUT_MS) ? 1U : 0U;
}

uint8_t RC_EverOnline(void)
{
  return rc_ever_online;
}
