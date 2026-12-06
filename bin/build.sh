#!/bin/bash

. /opt/ros/lyrical/setup.bash
. bin/clean.sh
. bin/set_env.sh
colcon build
. install/setup.bash
