import rsk
import time
import numpy as np
import json
import random
from rsk import constants as rsk_constants

DT = 1/30  # 30 FPS

target = {
    "target_id": 0,
    "x" : 0, 
    "y" : 0, 
    "theta" : 0,
    "sleep" : 0
}
duration = 200  # [s]

with rsk.Client(host="192.168.100.1") as client:
    robot = client.blue1

    # Placing the robot in initial position
    robot.goto((target["x"], target["y"], target["theta"]))
    time.sleep(4)

    # Callback to record states
    states = []
    t_start = time.monotonic()

    def get_state(client, dt):
        state = {"timestamp": time.monotonic() - t_start,
                "robot_pose": list(robot.pose),
                "ball_position": list(client.ball)}
        states.append(state)

    client.on_update = get_state

    # Main loop to move the robot between targets
    t = 0
    i = 0
    sleep = 0
    commands = []
    while t < duration:
        if np.linalg.norm(np.array(robot.pose) - np.array((target["x"], target["y"], target["theta"]))) < 0.05:
            if(sleep >= target["sleep"]):
                target = {
                    "target_id": target["target_id"]+1,
                    "x": (random.random()-0.5)*rsk_constants.field_length, #x
                    "y": (random.random()-0.5)*rsk_constants.field_width,  #y
                    "theta": (random.random()-0.5)*np.pi, #theta
                    "sleep": random.random()*1.5 # sleep time after moving
                }
                sleep = 0
            else:
                sleep += DT
        
        arrived, orders = robot.goto_compute_order((target["x"], target["y"], target["theta"]))
        robot.control(*orders)
        commands.append({"timestamp": time.monotonic() - t_start,
                        "target": target,
                        "orders": orders})
        
        t += DT
        while time.monotonic() - t_start < t:
            time.sleep(1e-3)


    robot.control(0, 0, 0)

    # Save recorded data
    with open("data.json", "w") as f:
        json.dump({"states": states, "commands": commands}, f, indent=4)
    print("Data saved to data.json")