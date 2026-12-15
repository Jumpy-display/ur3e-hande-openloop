# Open-loop cube picks for the UR3e + Robotiq Hand-E

Three precomputed picks, one for each marked cube spot in the ENME480 Gazebo world. Each one opens the gripper, goes
home, makes 3 moves down to the cube, closes, and makes 3 moves up. There is no camera or feedback: the arm plays the
same motion wherever the cube is. **Tested in simulation only. It has not run on a real arm.**

- `ur3e_trajectories.json`: the joint targets, in the course angle convention.
- `replay_course.py`: sends them on `ur3e/command` and `ur3/grip_command`, waiting on `ur3e/position`.
- `gazebo/`: optional. Sets up a copy of the course Gazebo world with a Hand-E, to replay the picks in simulation first.

## Check before using the real arm

1. **Build the Hand-E node.** In `ur3e_mrc/CMakeLists.txt` the `ur3e_mrc_robotiq` lines are commented out, and it needs
   `ur_rtde`. The two source versions have different gripper IP addresses, so use the one for your arm. The fingers move
   when the node starts.
2. **Check open and close.** This must close the fingers (`true` opens them):
   `ros2 topic pub --once /ur3/grip_command std_msgs/msg/Bool "{data: false}"`
3. **Measure flange to fingertip.** The motion assumes 157.6 mm, including an 11 mm coupler. The fingertips pass 9 mm
   above the table at the left spot, so do not run it if yours is more than a few mm longer. The motion also assumes UR's
   default UR3e dimensions, and your arm's own calibration can shift the fingertips slightly. On the first run without a
   cube, check that the open fingers come down centered on the mark.
4. **Use a 40 mm cube**, resting on the table and square to it. Tested at 100 g (the course cube) and 46 g (3D printed).
   Place it within 2 mm of the mark along x (left-right), because the open gripper leaves only 5 mm on each side. Along
   y, 5 mm is fine.
5. **Start near home**, with the gripper empty: the script's first command opens it. In pendant angles, home is 71.0,
   -66.2, 43.9, -67.8, -90.0, -19.0 deg. The script refuses to start if a joint is more than 0.8 rad away, because the
   course node covers any distance in 2 s.

## Run

Start the UR driver, `ur3e_mrc`'s `ur3e_enme480.launch`, and the Hand-E node. Then, in the sourced workspace:

    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center --dry-run   # print only
    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center --step      # Enter before each command
    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center             # full run, about 35 s

Suggested order: center with no cube, `--step` and a low speed slider; center with the cube; left; right last. The
script allows 30 s per move, enough for a 10% slider. The other names are `marked_spot_left` and `marked_spot_right`.

**To stop:** use the e-stop. Ctrl-C only stops later commands, and a move already sent will finish. If a move fails, the
script sends nothing more; restart the course control node before trying again. At the end the gripper is still holding
the cube.

## Results in the course Gazebo world (suction cup replaced by a Hand-E model)

One run per spot in an image built from your `docker/humble-enme480_ur3e.Dockerfile`, with the Gazebo window open and the
gripper closed at the start. 100 g course cube, about 20 N per finger.

| Spot | Cube x, y (m) | Cube lifted | Cube moved before grasp | Lowest fingertip above table |
|---|---|---|---|---|
| Center | 0, 0.403 | 161 mm | 0.4 mm | 22 mm |
| Left | -0.280, 0.403 | 157 mm | 1.6 mm | 9 mm |
| Right | 0.280, 0.403 | 162 mm | 0.0 mm | 17 mm |

Every earlier completed pick at 20 N also held, including one per spot with a 46 g cube. At about 6 N, below the Hand-E's
20-185 N range, right dropped in both tries while left and center held.

**Expect the cube to slide or tilt.** At 20 N it stayed held but slid by up to 26 mm (left), 19 mm (center) and 17 mm
(right) in the fingers, and tilted by 10-45 degrees. Your gripper node asks for the minimum force (`setForce(0.0)`), so
raise it if the cube slips. After home, joint speed peaked at about 0.3 rad/s.

**Not tested:** the real arm and gripper, your C++ arm and gripper nodes (the Gazebo run used the Python `ur3e_mrc_sim`
nodes), and cube placement errors in Gazebo (the limits above come from a MuJoCo model).

## Where the motions come from

A reinforcement-learning policy with an 8-qubit circuit chose each move in simulation. The circuit ran on IonQ's cloud
simulator with its `forte-enterprise-1` noise model, 4,000 shots per move. No quantum hardware was used, and nothing
quantum runs during playback.
