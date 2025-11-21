# robot.py
import time
from typing import Tuple, List

class AutonomousVehicle:
    """ Đại diện cho Xe tự hành (AV). """
    def __init__(self, start_loc: Tuple[int, int], charging_station_loc: Tuple[int, int]):
        self.current_loc = start_loc
        self.charging_station_loc = charging_station_loc
        self.max_energy = 1000.0 # Năng lượng tối đa (E_0)
        self.current_energy = self.max_energy
        
        # Mô hình tiêu thụ năng lượng
        self.energy_cost_move = 5.0 # Năng lượng cho 1 ô Advance/Retreat
        self.energy_cost_task = 10.0 # Năng lượng cho 1 ô Coverage
        
        self.obstacle_sensor_range = 3
        self.task_sensor_radius = 1
        self.is_tasking = False
        self.task_start_time = 0

    def get_location(self) -> Tuple[int, int]:
        return self.current_loc

    def scan_obstacles(self, ground_truth_env) -> List[Tuple[int, int]]:
        # (Logic quét... không đổi)
        obstacle_locations = [] 
        return obstacle_locations

    def get_task_status(self) -> str:
        if not self.is_tasking:
            return 'ic'
        if (time.time() - self.task_start_time) > 0.5:
            self.is_tasking = False
            return 'cm'
        else:
            return 'ic'
            
    def recharge(self):
        # (Tắt tiếng print để log gọn gàng)
        # print(f"AV: Đã sạc đầy tại {self.charging_station_loc}.")
        self.current_energy = self.max_energy

    def execute_command(self, command: str, waypoint: Tuple[int, int] = None):
        """ 
        (ĐÃ SỬA) Robot chỉ thực thi, không tính toán năng lượng.
        """
        if command == 'mv':
            self.current_loc = waypoint 
            
        elif command == 'tk':
            if not self.is_tasking:
                self.is_tasking = True
                self.task_start_time = time.time()
            
        elif command == 'id':
            pass
            
        elif command == 'sp':
            pass