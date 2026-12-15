#!/usr/bin/env bash

set -e

mkdir -p "$HOME/taxi_bags"

ros2 bag record \
  -o "$HOME/taxi_bags/navigation_$(date +%Y%m%d_%H%M%S)" \
  --topics \
  /wheel_ticks \
  /odom/wheel \
  /imu/data_raw \
  /imu/data_ekf \
  /imu/mag \
  /odometry/filtered \
  /navigation/plan \
  /navigation/cmd_vel \
  /cmd_vel \
  /scan \
  /tf \
  /tf_static \
  /diagnostics