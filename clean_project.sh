#!/bin/bash

script_dir=$(cd "$(dirname "$0")" && pwd)

rm $script_dir/build/ $script_dir/devel/ $script_dir/src/CMakeLists.txt $script_dir/.catkin_workspace -rf