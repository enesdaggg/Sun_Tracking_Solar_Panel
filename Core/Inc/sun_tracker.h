/**
  * @file    sun_tracker.h
  * @brief   Dual-axis light tracking logic. Has no HAL dependency, so it can be
  *          compiled and tested on a PC.
  *
  * Servo positions are TIM2 compare values. TIM2 counts at 3 MHz, so
  * 3 ticks = 1 us of pulse width (4500 ticks = 1.5 ms).
  */
#ifndef SUN_TRACKER_H
#define SUN_TRACKER_H

#include <stdint.h>

/* Largest difference between two sensor pairs, in ADC counts, that does not
   move a servo. Each pair is the sum of two 12-bit readings. */
#define SUN_TRACKER_DEADBAND      240

/* Horizontal servo */
#define SUN_TRACKER_PAN_START     4000
#define SUN_TRACKER_PAN_MIN       1700
#define SUN_TRACKER_PAN_MAX       6810
#define SUN_TRACKER_PAN_STEP      35

/* Vertical servo. These limits were set for the original panel mount; change
   them to match yours. */
#define SUN_TRACKER_TILT_START    6000
#define SUN_TRACKER_TILT_MIN      5500
#define SUN_TRACKER_TILT_MAX      6900
#define SUN_TRACKER_TILT_STEP     75

/* One 12-bit ADC reading per light sensor */
typedef struct
{
  int32_t top_left;
  int32_t top_right;
  int32_t bottom_left;
  int32_t bottom_right;
} SunTracker_Readings;

typedef struct
{
  int32_t pan;
  int32_t tilt;
} SunTracker_Position;

/** @brief Sets both axes to their start position. */
void SunTracker_Init(SunTracker_Position *position);

/** @brief Moves each axis by at most one step, based on one set of readings. */
void SunTracker_Update(SunTracker_Position *position, const SunTracker_Readings *readings);

#endif /* SUN_TRACKER_H */
