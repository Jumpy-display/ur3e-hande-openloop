import os
import time

commands = [
    'ros2 topic pub --once /ur3/grip_command std_msgs/msg/Bool "{data: true}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.331196, -1.1548, 0.7665, 0.388296, -1.5708, -0.3312], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.419221, -1.023542, 1.0788, 0.133014, -1.47771, -0.443731], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.456273, -1.099013, 1.38015, -0.115889, -1.387767, -0.470662], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.416969, -1.174701, 1.627344, -0.415322, -1.432389, -0.388413], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3/grip_command std_msgs/msg/Bool "{data: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.391684, -1.308985, 1.502723, -0.507904, -1.483287, -0.378851], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.37097, -1.378995, 1.336523, -0.244513, -1.527033, -0.347532], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.365446, -1.429133, 1.359355, -0.219829, -1.606523, -0.324133], v: 1.0, a: 1.0, io_0: false}"'
]

for i, cmd in enumerate(commands, 1):
    print(f"Running command {i}/{len(commands)}...")
    os.system(cmd)
    time.sleep(2)  # Adjust delay so the arm finishes each move before starting the next
