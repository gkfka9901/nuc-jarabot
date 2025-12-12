//
// Created by cobot on 25. 7. 18.
//

#ifndef MOTOR_DATA_HPP
#define MOTOR_DATA_HPP

#define MOTOR_START 0
#define MOTOR_HALF 0.05001        // 0.05 650
#define MOTOR_FIRST 0.1001        // 0.1 950
#define MOTOR_FIRST_HALF 0.15001  // 0.15 1162
#define MOTOR_SECOND 0.2001       // 0.2 1270
#define MOTOR_SECOND_HALF 0.25001 // 0.25 1325
#define MOTOR_THIRD 0.3001        // 0.3 1365
#define MOTOR_THIRD_HALF 0.35001  // 0.35 1396
#define MOTOR_FOURTH 0.4001       // 0.4 1420
#define MOTOR_FOURTH_HALF 0.45001 // 0.45 1438
#define MOTOR_FIFTH 0.5001        // 0.5 1450

#define VEL_COEFFICIENT 20

struct MotorControl
{
  int left_speed;
  int left_dir;

  int right_speed;
  int right_dir;
};

struct EncoderCount
{
  int left_counts;
  int right_counts;
};

struct SpeedMappingSegment
{
  float lower_bound;
  float upper_bound;
  int base_speed;
  float slope;
};

static const SpeedMappingSegment speed_map[] = {{0.0f, MOTOR_HALF, 0, 600.0f},
                                                {MOTOR_HALF, MOTOR_FIRST, 600, 350.0f},
                                                {MOTOR_FIRST, MOTOR_FIRST_HALF, 950, 212.0f},
                                                {MOTOR_FIRST_HALF, MOTOR_SECOND, 1162, 108.0f},
                                                {MOTOR_SECOND, MOTOR_SECOND_HALF, 1270, 55.0f},
                                                {MOTOR_SECOND_HALF, MOTOR_THIRD, 1325, 40.0f},
                                                {MOTOR_THIRD, MOTOR_THIRD_HALF, 1365, 31.0f},
                                                {MOTOR_THIRD_HALF, MOTOR_FOURTH, 1396, 24.0f},
                                                {MOTOR_FOURTH, MOTOR_FOURTH_HALF, 1420, 18.0f},
                                                {MOTOR_FOURTH_HALF, MOTOR_FIFTH, 1438, 12.0f}};

#endif // MOTOR_DATA_HPP
