#!/usr/bin/env python3
"""Open and close a Robotiq gripper through port 63352."""

import argparse
import os
import socket
import time

commands = [
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.331196, -1.1548, 0.7665, 0.388296, -1.5708, -0.3312], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.419221, -1.023542, 1.0788, 0.133014, -1.47771, -0.443731], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.456273, -1.099013, 1.38015, -0.115889, -1.387767, -0.470662], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.416969, -1.174701, 1.627344, -0.415322, -1.432389, -0.388413], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.391684, -1.308985, 1.502723, -0.507904, -1.483287, -0.378851], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.37097, -1.378995, 1.336523, -0.244513, -1.527033, -0.347532], v: 1.0, a: 1.0, io_0: false}"',
    'ros2 topic pub --once /ur3e/command ur3e_mrc_msgs/msg/CommandUR3e "{destination: [-0.365446, -1.429133, 1.359355, -0.219829, -1.606523, -0.324133], v: 1.0, a: 1.0, io_0: false}"'
]


def connect(robot_ip):
    connection = socket.create_connection((robot_ip, 63352), timeout=10.0)
    connection.settimeout(10.0)
    return connection


def exchange(connection, command):
    connection.sendall((command + "\n").encode("ascii"))
    reply = connection.recv(1024).strip()
    if not reply:
        raise RuntimeError(f"No reply to {command!r}")
    return reply


def get(connection, name):
    reply = exchange(connection, f"GET {name}").decode("ascii").split()
    if len(reply) != 2 or reply[0] != name:
        raise RuntimeError(f"Unexpected reply: {reply}")
    return int(reply[1])


def set(connection, **values):
    command = "SET" + "".join(f" {name} {value}" for name, value in values.items())
    if exchange(connection, command) != b"ack":
        raise RuntimeError(f"Gripper rejected {command!r}")


def wait_until(connection, condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.05)
    raise TimeoutError("Gripper command timed out")


def move(connection, position):
    set(connection, POS=position, SPE=100, FOR=50, GTO=1)
    wait_until(connection, lambda: get(connection, "PRE") == position)
    wait_until(connection, lambda: get(connection, "OBJ") != 0)
    return get(connection, "OBJ")


def activate(connection):
    if get(connection, "STA") == 3:
        return

    print("Activating gripper")
    set(connection, ACT=0, ATR=0)
    wait_until(connection, lambda: get(connection, "STA") == 0)
    set(connection, ACT=1)
    wait_until(connection, lambda: get(connection, "STA") == 3)


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-ip", required=True)
    options = parser.parse_args(args)

    with connect(options.robot_ip) as connection:
        activate(connection)
        print("Opening gripper")
        move(connection, 0)
        time.sleep(1.0)

        for i, cmd in enumerate(commands, 1):
            print(f"Running command {i}/{len(commands)}...")
            os.system(cmd)
            time.sleep(2)  # Adjust delay so the arm finishes each move before starting the next
            if i == 4:
                print("Closing gripper")
                obj = move(connection, 255)
                print(f"Gripper: OBJ={obj} (2 = closed on an object), finger position POS={get(connection, 'POS')} (255 = fully closed)")
        with open("force_log.txt", "a") as log:
            log.write(f"\n=== {time.ctime()}  gripper OBJ={obj} POS={get(connection, 'POS')} ===\n")
        os.system("ros2 topic echo --once /force_torque_sensor_broadcaster/wrench >> force_log.txt")
        print("Done")


if __name__ == "__main__":
    main()
