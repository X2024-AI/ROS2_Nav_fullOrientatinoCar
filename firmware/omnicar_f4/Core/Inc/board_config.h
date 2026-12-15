/**
  ******************************************************************************
  * @file    board_config.h
  * @brief   Tunable constants of the omnicar base controller firmware
  *          (RoboMaster Development Board Type C + 4x M3508/C620).
  ******************************************************************************
  */
#ifndef __BOARD_CONFIG_H
#define __BOARD_CONFIG_H

/* ---------------- host link (USB CDC) ---------------- */
/* Period of STATUS frames sent to the NUC [ms] (100 Hz). */
#define BOARD_STATUS_PERIOD_MS        10U
/* A host command older than this is ignored in host mode [ms]. */
#define BOARD_CMD_TIMEOUT_MS          300U
/* After the timeout: hold zero wheel speed (brake) for this long, then coast. */
#define BOARD_BRAKE_HOLD_MS           100U
/* Wheel speed command clamp, in ROTOR rpm (the unit of the C620 feedback and
   of the wire protocol). The M3508 reaches ~9300 rotor rpm without load
   (482 rpm x 19.2 gear ratio), so this only rejects garbage frames. Do NOT
   confuse rotor rpm with output-shaft rpm: a limit of 450 rotor rpm would cap
   the car at ~0.17 m/s. */
#define BOARD_WHEEL_RPM_LIMIT         9000

/* ---------------- remote control (DBUS / DR16) ---------------- */
/* This car has no DR16: the NUC always commands the wheels over USB and the
   remote override is compiled out of the mode logic. Set to 1 ONLY if a DR16
   receiver and transmitter are installed (then: s2 up = host mode, any other
   position = the sticks drive the car). */
#define BOARD_USE_REMOTE          0

/* DR16 frames arrive at ~71 Hz; declare the remote offline after this [ms]. */
#define BOARD_RC_TIMEOUT_MS           300U
/* Identical switch readings needed to accept a mode change (5 ticks ~ 50 ms). */
#define BOARD_MODE_DEBOUNCE_FRAMES    5U
/* Time all wheel targets are forced to zero after every mode change [ms]. */
#define BOARD_MODE_STOP_MS            50U

/* ---------------- CAN motors ---------------- */
/* A motor is reported as lost when no C620 feedback arrives for this [ms]. */
#define BOARD_MOTOR_TIMEOUT_MS        200U

/* ---------------- speed loop PID (identical for the four motors) ----------
 * Same gains as the remote-control firmware. The integral TERM (Ki * integral)
 * is limited to BOARD_SPEED_INTEG_MAX instead of letting the raw integral run
 * away to 30000 counts, and the derivative acts on the measurement so a
 * target step from the host does not kick the current. Both can be changed
 * here without touching pid.c.
 * NOTE: 600 was too low: at a 0.1 m/s target (173 rotor rpm) the peak output
 * was ~1084 counts, below the wheels' breakaway friction on the floor, so the
 * car would not start. 1200 clears breakaway with moderate overshoot.
 */
#define BOARD_SPEED_KP                2.8f
#define BOARD_SPEED_KI                1.0f
#define BOARD_SPEED_KD                2.0f
#define BOARD_SPEED_OUT_MAX           2000.0f
#define BOARD_SPEED_INTEG_MAX         1200.0f

/* ---------------- battery ---------------- */
/* ADC full scale -> battery volts: PF10 divider 200k / 22k, 12 bit, 3.3 V. */
#define BOARD_VBAT_DIVIDER            (222.0f / 22.0f)

/* ---------------- debug ---------------- */
/* 1: all four wheel targets are forced to zero (safe first flash). */
#define BOARD_DEBUG_MOTORS_DISABLE    0

#endif /* __BOARD_CONFIG_H */
