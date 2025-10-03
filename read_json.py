import os
import json
import numpy as np

def degrees_to_radians(degrees_list):
    radians_list = []
    for degrees in degrees_list:
        if degrees <= 180.0:
            radians = np.radians(degrees)
        else:
            radians = np.radians(degrees - 360.0)
        radians_list.append(radians)
    return np.array(radians_list)

input_folder = '/home/wxyluna/Downloads/'
all_angles = []

for filename in os.listdir(input_folder):
    filepath = os.path.join(input_folder, filename)

    if not os.path.isfile(filepath) or not filepath.endswith(".json"):
        continue

    with open(filepath, 'r') as f:
        data = json.load(f)

    # Locate the "actuators" section
    actuators_section = next((section for section in data if section.get("title") == "actuators"), None)
    if actuators_section is None:
        print(f"No 'actuators' section found in {filepath}")
        continue

    data_entries = actuators_section.get("data", [])

    # Find index of "position" header row
    position_index = next(
        (i for i, item in enumerate(data_entries) if item.get("isHeaderRow") and item.get("title") == "position"),
        None
    )

    if position_index is not None and position_index + 8 <= len(data_entries):
        angle_values = []
        for j in range(position_index + 1, position_index + 8):
            val_str = data_entries[j]["value"]
            deg_str = val_str.replace(" °", "")
            degrees = float(deg_str)
            angle_values.append(degrees)

        rad_array = degrees_to_radians(angle_values)
        all_angles.append(rad_array)
        print(f"Extracted radians from {filename}: {rad_array}")

if all_angles:
    all_angles_np = np.vstack(all_angles)
    print("Final numpy array shape:", all_angles_np.shape)
    np.save("/media/wxyluna/data/May2_Kinova_config/kinova_sample_config.npy", all_angles_np)
else:
    print("No valid JSON data found.")