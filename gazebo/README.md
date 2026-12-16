# Gazebo world with the Hand-E (optional)

Use this to replay the picks in the course Gazebo world before trying the real arm. It makes a separate copy of
`ENME480_mrc` in which the suction cup is replaced by a Robotiq Hand-E. The cubes, table and arm control nodes are the
course originals. You do not need this folder to run the real arm.

**Do not run this while the real arm's driver is running.** The simulated and real arms use the same topic names, so the
real arm could receive the same commands.

## Set up (once)

On the host, from this folder (needs git and internet):

    bash setup.sh ~/ENME480_hande

## Start the container

Start the course container from `~/ENME480_hande/docker` in the usual way. The course command deletes the container when
you leave it, so build the workspace each time you start it:

    cd ~/enme480_ws
    colcon build --symlink-install
    source install/setup.bash

## Run

Use four terminals in the container, each in `~/enme480_ws` with `install/setup.bash` sourced:

    ros2 launch enme480_gazebo enme480_ur3e_cubes.launch.py        # 1: wait until the arm stands upright
    ros2 launch ur3e_mrc_sim ur3e_enme480.launch.py                # 2
    python3 src/openloop/hande_adapter.py                          # 3: stands in for the real Hand-E node
    python3 src/openloop/replay_course.py src/openloop/ur3e_trajectories.json \
        --traj marked_spot_center --sim-time --max-home-change 2   # 4

`--max-home-change 2` is needed only here, because the simulated arm starts upright, 1.6 rad from home. Never use it on
the real arm. Restart terminals 1 to 3 before each pick, so that the cube is back on its mark.

## What to expect

A pick takes about a minute. The cube should rise about 15 to 18 cm and stay in the gripper. It may tilt or slide in the fingers. Heights vary a
little between runs.

## What setup.sh changes

- `enme480_mrc.patch`: the Hand-E replaces the suction cup, with finger controllers that press with about 20 N; the launch
  file loads it and connects the finger command topic.
- `robotiq_hande_description.patch`: turns off that model's own controller and lets Gazebo find its meshes.

Versions: `ENME480_mrc` de7322e and `macmacal/robotiq_hande_description` 5ae8b97 (Apache-2.0).
