#!/usr/bin/env python3
"""
test_mqtt_cr5.py

Standalone MQTT verification client:
- Subscribes to cr5/telemetry/# to log state and execution feedback.
- Sends commands to cr5/cmd/# over MQTT:
    1. Set speed
    2. Elevate to greeting pose
    3. Wave joints 4 & 5
    4. Return to home
"""

import json
import time
import sys
import paho.mqtt.client as mqtt

MQTT_BROKER = "localhost"
MQTT_PORT = 1883

latest_state = {}


def on_connect(client, userdata, flags, rc, *args):
    print(f"[MQTT CLIENT] Connected to Mosquitto broker at {MQTT_BROKER}:{MQTT_PORT}")
    client.subscribe("cr5/telemetry/#")
    print("[MQTT CLIENT] Subscribed to cr5/telemetry/#")


def on_message(client, userdata, msg):
    global latest_state
    topic = msg.topic
    payload = msg.payload.decode("utf-8")

    if topic == "cr5/telemetry/status":
        data = json.loads(payload)
        print(f"  -> [STATUS EVENT]: {data.get('message')}")
    elif topic == "cr5/telemetry/state":
        latest_state = json.loads(payload)


def wait_until_motion_finished(client, timeout_sec=25.0):
    """Monitors telemetry state until is_moving is False."""
    start = time.time()
    time.sleep(1.0)  # Brief delay to allow action dispatch to set is_moving=True
    while time.time() - start < timeout_sec:
        is_moving = latest_state.get("is_moving", False)
        if not is_moving:
            return True
        time.sleep(0.5)
    print("  [WARN] Motion timeout reached.")
    return False


def main():
    try:
        from paho.mqtt.enums import CallbackAPIVersion
        client = mqtt.Client(CallbackAPIVersion.VERSION2, client_id="cr5_test_tester")
    except (ImportError, AttributeError):
        client = mqtt.Client(client_id="cr5_test_tester")

    client.on_connect = on_connect
    client.on_message = on_message

    try:
        client.connect(MQTT_BROKER, MQTT_PORT, 60)
    except Exception as e:
        print(f"[ERROR] Could not connect to Mosquitto at {MQTT_BROKER}:{MQTT_PORT} - {str(e)}")
        sys.exit(1)

    client.loop_start()
    time.sleep(1.0)

    print("\n==================================================")
    print(">>> 1. Setting Robot Speed to 60%")
    print("==================================================")
    client.publish("cr5/cmd/speed", json.dumps({"speed": 60.0}))
    time.sleep(1.0)

    print("\n==================================================")
    print(">>> 2. Dispatching Joint Goal: Elevate to Ready Pose")
    print("==================================================")
    ready_pose = [0.0, -30.0, 80.0, 0.0, 45.0, 0.0]
    client.publish("cr5/cmd/joint_goal", json.dumps({"joints": ready_pose}))
    wait_until_motion_finished(client, timeout_sec=15.0)

    print("\n==================================================")
    print(">>> 3. Dispatching Wave Motion (Joints 4 & 5)")
    print("==================================================")
    wave_left = [0.0, -30.0, 80.0, -25.0, 30.0, 0.0]
    wave_right = [0.0, -30.0, 80.0, 25.0, 60.0, 0.0]

    print("--- Wave Left ---")
    client.publish("cr5/cmd/joint_goal", json.dumps({"joints": wave_left}))
    wait_until_motion_finished(client, timeout_sec=10.0)

    print("--- Wave Right ---")
    client.publish("cr5/cmd/joint_goal", json.dumps({"joints": wave_right}))
    wait_until_motion_finished(client, timeout_sec=10.0)

    print("\n==================================================")
    print(">>> 4. Returning Robot to Home [0, 0, 0, 0, 0, 0]")
    print("==================================================")
    client.publish("cr5/cmd/home", json.dumps({}))
    wait_until_motion_finished(client, timeout_sec=15.0)

    print("\n[COMPLETE] All MQTT commands executed successfully.")
    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
