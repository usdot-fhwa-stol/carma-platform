#!/bin/bash

#  Copyright (C) 2025 LEIDOS.
#  Licensed under the Apache License, Version 2.0 (the "License"); you may not
#  use this file except in compliance with the License. You may obtain a copy of
#  the License at
#
#  http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
#  WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
#  License for the specific language governing permissions and limitations under
#  the License.


set -exo pipefail

dir=~
BRANCH=develop  # The script will use this unless the -b flag updates it
while [[ $# -gt 0 ]]; do
      arg="$1"
      case $arg in
            -b|--branch)
                  BRANCH=$2
                  shift
                  shift
            ;;
            -r|--root)
                  dir=$2
                  shift
                  shift
            ;;
      esac
done


# TEMPORARY: the AutonomouStuff apt repo returns 403 Forbidden, which makes
# "apt update" fail. Remove its source until fixed (tracked in CAR-6176).
for f in $(grep -rl "autonomoustuff" /etc/apt/sources.list.d/ 2>/dev/null || true); do
      sudo rm -f "$f"
done
sudo sed -i '/autonomoustuff/d' /etc/apt/sources.list

echo "Installing multiple object tracking dependencies"
sudo ./src/multiple_object_tracking/scripts/install_dependencies.sh


# Install dependencies for v2x-ros-conversion - needs branch to pull correct debian version
echo "Installing cpp_message dependencies"
sudo ./src/v2x-ros-conversion/docker/install_dependencies.sh -b $BRANCH