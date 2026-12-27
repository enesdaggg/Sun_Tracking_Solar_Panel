/* Host-side tests for the tracking logic. */
#include <stdio.h>

#include "sun_tracker.h"

static int failures;

#define CHECK_EQ(actual, expected)                                          \
  do                                                                        \
  {                                                                         \
    const long a = (long)(actual);                                          \
    const long e = (long)(expected);                                        \
    if (a != e)                                                             \
    {                                                                       \
      printf("%s:%d: %s = %ld, expected %ld\n", __FILE__, __LINE__,         \
             #actual, a, e);                                                \
      failures++;                                                           \
    }                                                                       \
  } while (0)

static SunTracker_Position UpdateFromStart(SunTracker_Readings readings, int updates)
{
  SunTracker_Position position;
  SunTracker_Init(&position);
  for (int i = 0; i < updates; i++)
  {
    SunTracker_Update(&position, &readings);
  }
  return position;
}

static void TestHoldsInsideDeadband(void)
{
  /* left - right and bottom - top are both exactly the dead band */
  const SunTracker_Readings at_deadband = {1000, 1000, 1240, 1000};
  SunTracker_Position position = UpdateFromStart(at_deadband, 10);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START);

  /* The same in the other direction */
  const SunTracker_Readings at_negative_deadband = {1000, 1240, 1000, 1000};
  position = UpdateFromStart(at_negative_deadband, 10);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START);
}

static void TestStepsJustOutsideDeadband(void)
{
  const SunTracker_Readings left_bottom = {1000, 1000, 1241, 1000};
  SunTracker_Position position = UpdateFromStart(left_bottom, 1);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START + SUN_TRACKER_PAN_STEP);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START + SUN_TRACKER_TILT_STEP);

  const SunTracker_Readings right_top = {1000, 1241, 1000, 1000};
  position = UpdateFromStart(right_top, 1);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START - SUN_TRACKER_PAN_STEP);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START - SUN_TRACKER_TILT_STEP);
}

static void TestAxesAreIndependent(void)
{
  const SunTracker_Readings left_only = {2000, 1000, 2000, 1000};
  SunTracker_Position position = UpdateFromStart(left_only, 1);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START + SUN_TRACKER_PAN_STEP);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START);

  const SunTracker_Readings bottom_only = {1000, 1000, 2000, 2000};
  position = UpdateFromStart(bottom_only, 1);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_START);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_START + SUN_TRACKER_TILT_STEP);
}

static void TestStopsAtLimits(void)
{
  const SunTracker_Readings left_bottom = {2000, 0, 4095, 2000};
  SunTracker_Position position = UpdateFromStart(left_bottom, 1000);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_MAX);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_MAX);

  const SunTracker_Readings right_top = {2000, 4095, 0, 2000};
  position = UpdateFromStart(right_top, 1000);
  CHECK_EQ(position.pan, SUN_TRACKER_PAN_MIN);
  CHECK_EQ(position.tilt, SUN_TRACKER_TILT_MIN);
}

int main(void)
{
  TestHoldsInsideDeadband();
  TestStepsJustOutsideDeadband();
  TestAxesAreIndependent();
  TestStopsAtLimits();

  if (failures != 0)
  {
    printf("%d check(s) failed\n", failures);
    return 1;
  }
  printf("All tests passed\n");
  return 0;
}
