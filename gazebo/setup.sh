#!/bin/bash
# Make a new copy of ENME480_mrc whose Gazebo arm carries a Robotiq Hand-E instead of the suction cup.
#   bash setup.sh NEW_FOLDER        (needs git and internet; existing copies are not touched)
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [ $# -ne 1 ] || [ -e "$1" ]; then echo "usage: bash setup.sh NEW_FOLDER   (it must not exist yet)"; exit 1; fi

git clone -q https://github.com/MarylandRoboticsCenter/ENME480_mrc.git "$1"
cd "$1"
git checkout -q de7322e579760c14cb230f0cc85510825248446a
git apply "$here/enme480_mrc.patch"

git clone -q https://github.com/macmacal/robotiq_hande_description.git src/robotiq_hande_description
git -C src/robotiq_hande_description checkout -q 5ae8b97068f8a1136d37dd476b72bafc2b1cdfb0
git -C src/robotiq_hande_description apply "$here/robotiq_hande_description.patch"

mkdir src/openloop
cp "$here/hande_adapter.py" "$here/../replay_course.py" "$here/../ur3e_trajectories.json" src/openloop/
touch src/openloop/COLCON_IGNORE
echo "Ready: $PWD"
