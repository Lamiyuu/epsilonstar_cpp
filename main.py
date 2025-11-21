# main.py
import time
import numpy as np
from robot import AutonomousVehicle
from grid_map import MAPS
from planner_epsilon_star_plus import ExploratoryTuringMachine

# --- Cài đặt Mô phỏng ---
GRID_SIZE = (50, 50)
MAX_LEVEL = 3
B_MAX = 50
SIMULATION_SPEED_S = 0.01 
MAX_STEPS = 50000 

# --- CẬP NHẬT VỊ TRÍ ---
START_LOC = (0, 0) # Bắt đầu TẠI trạm sạc
CHARGING_STATION_LOC = (0, 0) # Trạm sạc ở (0, 0)
# ---------------------

GROUND_TRUTH_ENV = np.zeros(GRID_SIZE)
# (Thêm vật cản nếu cần)
GROUND_TRUTH_ENV[10:40, 20:25] = 1 

if __name__ == "__main__":
    print(f"--- BẮT ĐẦU MÔ PHỎNG E-STAR+ (Trạm sạc tại {CHARGING_STATION_LOC}) ---")
    
    # 1. Khởi tạo (Truyền vị trí trạm sạc vào)
    robot = AutonomousVehicle(start_loc=START_LOC, charging_station_loc=CHARGING_STATION_LOC)
    maps = MAPS(grid_size=GRID_SIZE, B_max=B_MAX, max_level=MAX_LEVEL)
    etm = ExploratoryTuringMachine(robot=robot, maps=maps)
    
    # 2. Vòng lặp mô phỏng
    log_step_count = 0 
    sim_step_count = 0
    
    while etm.state != 'FN' and sim_step_count < MAX_STEPS:
        
        prev_loc = robot.current_loc
        prev_state = etm.state
        
        etm.run_step(ground_truth_env=GROUND_TRUTH_ENV) 
        
        next_state = etm.state
        sim_step_count += 1
        
        # --- Cập nhật logic in log ---
        
        # Chỉ in khi có thay đổi trạng thái hoặc 50 bước một lần
        if prev_state != next_state or sim_step_count % 50 == 0:
            energy_percent = (robot.current_energy / robot.max_energy) * 100
            log_line = f"Bước {log_step_count: <5} | Vị trí: {str(prev_loc): <10} | {prev_state: <10} -> {next_state: <10} | Năng lượng: {energy_percent:.1f}%"
            
            is_local_min = (prev_state.startswith('CP') and 
                            next_state.startswith('CP') and 
                            int(next_state[2:]) > int(prev_state[2:]))
            if is_local_min:
                log_line += " *** MỞ RỘNG BẢN ĐỒ ***"
                
            print(log_line)
            log_step_count += 1
        
        time.sleep(SIMULATION_SPEED_S)
        
    # --- Kết thúc mô phỏng ---
    if etm.state == 'FN':
        print(f"\n--- KẾT THÚC MÔ PHỎNG (Hoàn thành bao phủ) ---")
    else:
        print(f"\n--- KẾT THÚC MÔ PHỎNG (Đạt giới hạn {MAX_STEPS} bước ETM) ---")