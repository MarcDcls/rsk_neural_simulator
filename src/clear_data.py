import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from .utils import frame ,frame_inv, frame_transform

MEMORY_WINDOW = 3 
FUTUR_WINDOW = 2 

dimensions = ['x', 'y', 'theta']

def find_double(commands):
    idx_to_remove= []
    for k in range(1,len(commands)):
        if all(commands[k]['orders'][dim] == commands[k-1]['orders'][dim] for dim in range(len(dimensions))):
            idx_to_remove.append(k)
    return idx_to_remove

def cleaner_data(datas_fichier_in):

    datas_fichier_in = Path(datas_fichier_in)
    with open(datas_fichier_in, 'r', encoding='utf-8') as fichier:
        datas = json.load(fichier)

    doubles = find_double(datas['commands'])
    for idx in sorted(doubles, reverse=True):
        del datas['commands'][idx]

    datas_outW = []
    datas_outR = []

    positions = ['previous_position', 'position', 'next_position']

    orderW = []
    for k in range(len(datas['commands'])): #preparation des orders dans le repère monde
        targetR = [datas['commands'][k]['orders'][j]/1.5 for j in range(len(datas['commands'][k]['orders']))]
        targetW = [datas['commands'][k]['target'][dim] for dim in dimensions]

        T_robot_target = frame(targetR)
        T_target_robot = frame_inv(T_robot_target)
        T_world_target = frame(targetW)
        T_world_robot =  T_world_target @ T_target_robot

        orderW.append(frame_transform(T_world_robot, targetR[:2]).tolist() + [targetR[2]])

    for k in range(1,len(datas['commands'])-1): #repere monde

        current_data = {'delta_t_prev': 0, 'delta_t_next': 0, 'previous_position': [], 'position': [], 'next_position': [], 'order': []}
        for i, dim in enumerate(dimensions):
            current_data['delta_t_next'] = datas['commands'][k+1]['timestamp'] - datas['commands'][k]['timestamp']
            current_data['delta_t_prev'] = datas['commands'][k]['timestamp'] - datas['commands'][k-1]['timestamp']
            current_data['previous_position'].append(datas['commands'][k-1]['target'][dim] - orderW[k-1][i])
            current_data['position'].append(datas['commands'][k]['target'][dim] - orderW[k][i])
            current_data['next_position'].append(datas['commands'][k+1]['target'][dim] - orderW[k+1][i])
            current_data['order'].append(orderW[k][i])
        datas_outW.append(current_data)
        
    for k in range(len(datas_outW)): #repere robot
        current_data = datas_outW[k].copy()
        
        previous_positionW, positionW, next_positionW = (datas_outW[k][n] for n in ['previous_position','position', 'next_position'])
        print(f"positionW : {positionW}")

        T_world_robot = frame(positionW)
        T_robot_world = frame_inv(T_world_robot)
        
        current_data['previous_position'] = frame_transform(T_robot_world, previous_positionW[:2]).tolist() + [previous_positionW[2] - positionW[2]] 
        current_data['position'] = frame_transform(T_robot_world, positionW[:2]).tolist() + [positionW[2] - positionW[2]]
        current_data['next_position'] = frame_transform(T_robot_world, next_positionW[:2]).tolist() + [next_positionW[2] - positionW[2]]

        datas_outR.append(current_data)

    print(f"datas_outR[0] : {datas_outR[2000]}")

    datas_fichier_outR = "data_cleanR.json"
    with open(datas_fichier_outR, 'w', encoding='utf-8') as fichier:
        json.dump(datas_outR, fichier, indent=2)
        
    datas_fichier_outW = "data_cleanW.json"
    with open(datas_fichier_outW, 'w', encoding='utf-8') as fichier:
        json.dump(datas_outW, fichier, indent=2)


if __name__ == "__main__":
    json_file = "data.json"
    print(f"Traitement : {json_file}")
    cleaner_data(json_file)
