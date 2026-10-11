import os

yaml_files = [
    "/home/adhithyan/tank_ai_ws/src/tracker/config/tracker.yaml",
    "/home/adhithyan/tank_ai_ws/src/target_database/config/target_database.yaml",
    "/home/adhithyan/tank_ai_ws/src/mission_manager/config/mission_manager.yaml",
    "/home/adhithyan/tank_ai_ws/src/search/config/search.yaml",
    "/home/adhithyan/tank_ai_ws/src/follow_controller/config/follow_controller.yaml",
    "/home/adhithyan/tank_ai_ws/src/navigation_controller/config/navigation_controller.yaml",
    "/home/adhithyan/tank_ai_ws/src/px4_interface/config/px4.yaml",
    "/home/adhithyan/tank_ai_ws/src/detector/config/detector.yaml"
]

for file_path in yaml_files:
    if not os.path.exists(file_path):
        print(f"File not found: {file_path}")
        continue
        
    with open(file_path, 'r') as f:
        lines = f.readlines()
        
    new_lines = []
    modified = False
    for line in lines:
        new_lines.append(line)
        if "ros__parameters:" in line:
            # Check if use_sim_time is already there
            # We look ahead a few lines
            already_exists = False
            for check_line in lines[len(new_lines):len(new_lines)+2]:
                if "use_sim_time" in check_line:
                    already_exists = True
                    break
            if not already_exists:
                # Add use_sim_time: true with matching indent
                indent = len(line) - len(line.lstrip())
                new_lines.append(" " * (indent + 2) + "use_sim_time: true\n")
                modified = True
                
    if modified:
        with open(file_path, 'w') as f:
            f.writelines(new_lines)
        print(f"Successfully added use_sim_time to {file_path}")
    else:
        print(f"use_sim_time already exists or not needed in {file_path}")
