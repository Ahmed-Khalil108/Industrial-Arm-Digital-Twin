#!/usr/bin/env python3
"""Integration test exercising CR5InterfaceNode joint, Cartesian, homing, and E-stop commands."""

import time
import rclpy
from cr5_pkg.cr5_interface_node import CR5InterfaceNode


def wait_seconds(node, seconds):
    start = time.time()
    while time.time() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = CR5InterfaceNode()

    print("\n[INIT] Connecting to MoveGroup action server...")
    if not node._move_group_client.wait_for_server(timeout_sec=10.0):
        print("[FAIL] MoveGroup server offline!")
        node.destroy_node()
        rclpy.shutdown()
        return
    print("[PASS] MoveGroup connected.")



    # -------------------------------------------------------------------------
    # TEST 1: Joint Target Execution (Arm 1)
    # -------------------------------------------------------------------------
    print("\n--- TEST 1: Sending Joint Target ---")
    target_joints = [-120.0, -40.0, 0.0, 0.0, 0.0, 0.0]
    print(f"Target: {target_joints}")
    node.send_joint_goal(target_joints)
    # Allow 7 seconds for complete trajectory execution
    wait_seconds(node, 20.0)

    # -------------------------------------------------------------------------
    # TEST 2: Curved Cartesian Move (linear=False)
    # -------------------------------------------------------------------------
    print("\n--- TEST 2: Sending Curved Cartesian Move ---")
    # Coordinates in mm: X=350, Y=0, Z=450 mm (safe height above table)
    print("Moving end-effector to X=350mm, Y=0mm, Z=450mm...")
    node.dispatch_cartesian_target(-350.0, -200.0, 0.0, linear=True, move_by=False)
    wait_seconds(node, 20.0)

    # -------------------------------------------------------------------------
    # TEST 3: Safe Homing
    # -------------------------------------------------------------------------
    print("\n--- TEST 3: Safe Homing ---")
    node.ui_home()
    wait_seconds(node, 20.0)

    # -------------------------------------------------------------------------
    # TEST 4: Controlled Emergency Stop Interruption
    # -------------------------------------------------------------------------
    print("\n--- TEST 4: Emergency Stop Interruption ---")
    print("Dispatching large motion...")
    node.send_joint_goal([45.0, -45.0, 75.0, -30.0, 45.0, 0.0])
    # Let the robot physically begin moving
    wait_seconds(node, 1.5)
    print(">>> CALLING ui_stop() NOW <<<")
    node.ui_stop()
    wait_seconds(node, 15.0)

    # -------------------------------------------------------------------------
    # TEST 5: Table Collision Rejection
    # -------------------------------------------------------------------------
    print("\n--- TEST 5: Table Collision Rejection ---")
    print("Dispatching illegal target: Z=100mm (500mm under table surface)...")
    target_joints = [0,-30,0,30,100,0]
    node.send_joint_goal(target_joints)
    wait_seconds(node, 5.0)

    print("\n[DONE] Test suite finished.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
