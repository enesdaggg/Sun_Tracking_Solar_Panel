/**
  * @file    sun_tracker.c
  * @brief   Dual-axis light tracking logic.
  */
#include "sun_tracker.h"

static int32_t Clamp(int32_t value, int32_t min, int32_t max)
{
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

/* Steps up when difference is above the dead band, down when it is below it. */
static int32_t StepAxis(int32_t position, int32_t difference, int32_t step, int32_t min, int32_t max)
{
  if (difference > SUN_TRACKER_DEADBAND)
  {
    position += step;
  }
  else if (difference < -SUN_TRACKER_DEADBAND)
  {
    position -= step;
  }
  return Clamp(position, min, max);
}

void SunTracker_Init(SunTracker_Position *position)
{
  position->pan = SUN_TRACKER_PAN_START;
  position->tilt = SUN_TRACKER_TILT_START;
}

void SunTracker_Update(SunTracker_Position *position, const SunTracker_Readings *readings)
{
  const int32_t left = readings->top_left + readings->bottom_left;
  const int32_t right = readings->top_right + readings->bottom_right;
  const int32_t top = readings->top_left + readings->top_right;
  const int32_t bottom = readings->bottom_left + readings->bottom_right;

  position->pan = StepAxis(position->pan, left - right, SUN_TRACKER_PAN_STEP,
                           SUN_TRACKER_PAN_MIN, SUN_TRACKER_PAN_MAX);
  position->tilt = StepAxis(position->tilt, bottom - top, SUN_TRACKER_TILT_STEP,
                            SUN_TRACKER_TILT_MIN, SUN_TRACKER_TILT_MAX);
}
