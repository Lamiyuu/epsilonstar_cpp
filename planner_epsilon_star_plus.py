# algorithm.py
from grid_map import MAPS
from robot import AutonomousVehicle
from typing import Tuple, Set, List
import heapq
class ExploratoryTuringMachine:
    """ 
    Triển khai ETM (Bộ não/Giám sát).
    Nó sở hữu MAPS và điều khiển Robot.
    """
    def __init__(self, robot: AutonomousVehicle, maps: MAPS):
        self.robot = robot
        self.maps = maps
        self.charging_station_loc = robot.charging_station_loc # Lấy từ robot
        self.current_path = [] # Dùng để lưu trữ đường đi (Retreat/Advance)
        self.state = 'ST'
        self.current_waypoint_wp = None  # wp
        self.max_level = maps.max_level
    def _heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """ Tính toán heuristic (Manhattan distance) cho A*. """
        (r1, c1) = a
        (r2, c2) = b
        return abs(r1 - r2) + abs(c1 - c2)

    def _get_neighbors(self, node: Tuple[int, int], obstacles: set) -> List[Tuple[int, int]]:
        """ Lấy các ô lân cận hợp lệ (không phải vật cản, trong ranh giới). """
        neighbors = []
        (r, c) = node
        for dr, dc in [(0, 1), (0, -1), (1, 0), (-1, 0)]: # 4 hướng
            nr, nc = r + dr, c + dc
            
            # Kiểm tra ranh giới
            if 0 <= nr < self.maps.rows and 0 <= nc < self.maps.cols:
                # Kiểm tra vật cản
                if (nr, nc) not in obstacles:
                    neighbors.append((nr, nc))
        return neighbors

    def _reconstruct_path(self, came_from: dict, current: Tuple[int, int]) -> List[Tuple[int, int]]:
        """ Tái tạo đường đi từ dict 'came_from' của A*. """
        total_path = [current]
        while current in came_from:
            current = came_from[current]
            total_path.append(current)
        return total_path[::-1] # Đảo ngược để có thứ tự từ start -> end
    def _update_maps_from_sensors(self, current_loc: Tuple[int, int], obstacle_locs: List[Tuple[int, int]]):
        """ 
        Cập nhật trạng thái 'O' (Obstacle) và 'F' (Forbidden) cho MAPS 
        dựa trên thông tin cảm biến mới. 
        """
        for r, c in obstacle_locs:
            # Cập nhật vật cản
            self.maps.update_cell_state_l0(r, c, 'O')
            
            # Cập nhật vùng cấm 'F' xung quanh vật cản (vùng đệm 1 ô)
            for dr in range(-1, 2): # -1, 0, 1
                for dc in range(-1, 2): # -1, 0, 1
                    if dr == 0 and dc == 0:
                        continue 
                    
                    fr, fc = r + dr, c + dc
                    cell = self.maps.get_cell_l0(fr, fc)
                    if cell and cell.symbolic_state != 'O':
                         self.maps.update_cell_state_l0(fr, fc, 'F')
    def _calculate_shortest_path(self, start: Tuple[int, int], end: Tuple[int, int]) -> List[Tuple[int, int]]:
        """
        Triển khai thuật toán A* để tìm đường đi ngắn nhất.
        Sử dụng MAPS ở l=0 để xác định vật cản.
        """
        
        # 1. Tạo bản đồ vật cản từ MAPS
        # A* chỉ có thể đi qua các ô 'E' (Đã khám phá) và 'U' (Chưa khám phá)
        # (Nó cũng phải được phép đi qua 'start' và 'end' ngay cả khi chúng là 'U')
        obstacles = set()
        grid_l0 = self.maps.levels[0]
        for r in range(self.maps.rows):
            for c in range(self.maps.cols):
                state = grid_l0[r][c].symbolic_state
                # Chỉ coi 'O' (Obstacle) và 'F' (Forbidden) là tường
                if state == 'O' or state == 'F':
                    obstacles.add((r, c))
                    
        # 2. Khởi tạo các cấu trúc dữ liệu A*
        
        # Hàng đợi ưu tiên (Priority Queue) chứa: (f_score, node)
        open_set = [] 
        heapq.heappush(open_set, (self._heuristic(start, end), start))
        
        # closed_set (đã ghé thăm) để tránh xử lý lại
        closed_set = set()
        
        # 'came_from' để tái tạo đường đi
        came_from = {}
        
        # g_score: chi phí thực tế từ start đến node
        g_score = { (r,c): float('inf') for r in range(self.maps.rows) for c in range(self.maps.cols) }
        g_score[start] = 0
        
        # f_score: g_score + heuristic (ước tính tổng chi phí)
        f_score = { (r,c): float('inf') for r in range(self.maps.rows) for c in range(self.maps.cols) }
        f_score[start] = self._heuristic(start, end)
        
        # 3. Chạy vòng lặp A*
        while open_set:
            # Lấy node có f_score thấp nhất từ hàng đợi
            current_f, current = heapq.heappop(open_set)
            
            # Nếu đã đến đích
            if current == end:
                path = self._reconstruct_path(came_from, current)
                return path[1:] # Trả về đường đi, BỎ QUA ô 'start' (vì robot đã ở đó)

            # Nếu đã xử lý node này rồi, bỏ qua
            if current in closed_set:
                continue
            closed_set.add(current)

            # 4. Kiểm tra các lân cận
            for neighbor in self._get_neighbors(current, obstacles):
                
                # Chi phí di chuyển từ current -> neighbor luôn là 1
                tentative_g_score = g_score[current] + 1
                
                # Nếu tìm thấy đường đi tốt hơn đến lân cận
                if tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self._heuristic(neighbor, end)
                    
                    # Thêm lân cận vào hàng đợi để xử lý
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
                    
        # 5. Nếu không tìm thấy đường đi (bị chặn hoàn toàn)
        print(f"A*: Không tìm thấy đường đi từ {start} đến {end}!")
        return [] 

    def _get_path_energy_cost(self, path: List[Tuple[int, int]], is_coverage_path: bool) -> float:
        """ Tính chi phí năng lượng cho một đường đi (path)[cite: 730]. """
        if not path:
            return 0
            
        distance = len(path) # Số ô di chuyển
        
        if is_coverage_path:
            # Đường đi bao phủ tốn gấp đôi năng lượng
            return distance * self.robot.energy_cost_task
        else:
            # Đường đi Advance/Retreat
            return distance * self.robot.energy_cost_move
    def _update_maps_from_sensors(self, current_loc: Tuple[int, int], obstacle_locs: List[Tuple[int, int]]):
        for r, c in obstacle_locs:
            self.maps.update_cell_state_l0(r, c, 'O')
            for dr in range(-1, 2):
                for dc in range(-1, 2):
                    if dr == 0 and dc == 0: continue
                    fr, fc = r + dr, c + dc
                    cell = self.maps.get_cell_l0(fr, fc)
                    if cell and cell.symbolic_state != 'O':
                         self.maps.update_cell_state_l0(fr, fc, 'F')

    # --- HÀM RUN_STEP ĐÃ SỬA LỖI ---
    def run_step(self, ground_truth_env=None):
        """ 
        Thực thi một bước của vòng lặp ETM (Hình 4) 
        VỚI LOGIC KIỂM TRA NĂNG LƯỢNG (EPSILON*+) ĐÃ SỬA.
        """
        
        current_loc_lambda = self.robot.get_location()
        
        # --- 1. XỬ LÝ CÁC TRẠNG THÁI NĂNG LƯỢNG (ƯU TIÊN) ---
        # (Logic này xử lý robot KHI ĐANG VỀ NHÀ hoặc ĐANG TIẾN LÊN)
        
        if self.state == 'RETREATING':
            if current_loc_lambda == self.charging_station_loc:
                self.state = 'RECHARGING'
                self.current_path = []
                return # Hoàn thành việc về, bước sau sẽ là RECHARGING

            if not self.current_path:
                self.current_path = self._calculate_shortest_path(current_loc_lambda, self.charging_station_loc)
            
            if self.current_path:
                next_step = self.current_path.pop(0)
                energy_cost = self.robot.energy_cost_move
                
                if self.robot.current_energy >= energy_cost:
                    self.robot.current_energy -= energy_cost
                    self.robot.execute_command('mv', next_step)
                else:
                    # LỖI KHÔNG THỂ PHỤC HỒI: Hết năng lượng khi đang về nhà
                    self.robot.current_energy = 0
                    print(f"LỖI ETM: Hết năng lượng tại {current_loc_lambda} khi đang RETREATING.")
                    # Robot bị kẹt
            return

        if self.state == 'RECHARGING':
            self.robot.recharge()
            new_start_point = self._find_new_advance_target()
            if not new_start_point:
                self.state = 'FN'
                self.robot.execute_command('sp')
                return
            self.current_path = self._calculate_shortest_path(self.charging_station_loc, new_start_point)
            self.state = 'ADVANCING'
            return

        if self.state == 'ADVANCING':
            if not self.current_path:
                self.state = 'CP0'
            else:
                next_step = self.current_path.pop(0)
                energy_cost = self.robot.energy_cost_move
                if self.robot.current_energy >= energy_cost:
                    self.robot.current_energy -= energy_cost
                    self.robot.execute_command('mv', next_step)
                else:
                    self.robot.current_energy = 0
                    print(f"LỖI ETM: Hết năng lượng tại {current_loc_lambda} khi đang ADVANCING.")
            return

        # --- 2. KIỂM TRA NĂNG LƯỢNG BẮT BUỘC (PHẦN SỬA LỖI) ---
        # (Chỉ kiểm tra nếu đang ở trạng thái bao phủ: ST, CP, WT)
        
        # 2a. Tính toán chi phí về nhà TỪ ĐÂY
        path_retreat = self._calculate_shortest_path(current_loc_lambda, self.charging_station_loc)
        energy_to_retreat = self._get_path_energy_cost(path_retreat, is_coverage_path=False)
        
        # 2b. KIỂM TRA KHẨN CẤP (Urgent Check)
        # Năng lượng hiện tại có đủ ĐỂ VỀ NHÀ không?
        if self.robot.current_energy <= energy_to_retreat:
            # VÍ DỤ: Cần 20.0 để về nhà, chỉ còn 19.0.
            print(f"ETM: Năng lượng SÁT NÚT ({self.robot.current_energy:.1f}). Cần {energy_to_retreat:.1f} để về. Bắt đầu RETREATING NGAY LẬP TỨC.")
            self.state = 'RETREATING'
            self.current_path = path_retreat # Tái sử dụng đường đi
            self.robot.execute_command('id')
            return # Dừng, bước sau sẽ là 'RETREATING'

        # --- 3. XỬ LÝ CÁC TRẠNG THÁI BAO PHỦ (Nếu Năng lượng > Đường về) ---
        
        # Chỉ lấy cảm biến và cập nhật map nếu chúng ta an toàn
        obstacle_locs_ol = self.robot.scan_obstacles(ground_truth_env)
        task_status_ts = self.robot.get_task_status()
        self._update_maps_from_sensors(current_loc_lambda, obstacle_locs_ol)
        
        if self.state == 'ST':
            self.state = 'CP0'
            self.robot.execute_command('id')

        elif self.state.startswith('CP'):
            current_level = int(self.state[2:])
            waypoint_candidates_wp = self._compute_waypoint(current_loc_lambda, current_level)
            
            if not waypoint_candidates_wp:
                if current_level < self.max_level:
                    self.state = f'CP{current_level + 1}'
                else:
                    self.state = 'FN'
                self.robot.execute_command('id')
                return
                
            best_wp = self._select_best_waypoint(waypoint_candidates_wp, current_loc_lambda)

            # 2c. KIỂM TRA TIÊU CHUẨN (Standard Check)
            # Năng lượng có đủ CHO BƯỚC TIẾP THEO + VỀ NHÀ không?
            
            is_tasking_step = (len(waypoint_candidates_wp) == 1 and best_wp == current_loc_lambda)
            
            if is_tasking_step:
                energy_for_next_step = self.robot.energy_cost_task
            else:
                # Chi phí để 'move' trong chế độ bao phủ
                energy_for_next_step = self.robot.energy_cost_task 

            if self.robot.current_energy < (energy_for_next_step + energy_to_retreat):
                # VÍ DỤ: Cần 1.0 (task) + 20.0 (về) = 21.0. Chỉ còn 20.5.
                print(f"ETM: Năng lượng thấp ({self.robot.current_energy:.1f}). Cần {energy_for_next_step + energy_to_retreat:.1f} cho bước tiếp. Bỏ qua và RETREATING.")
                self.state = 'RETREATING'
                self.current_path = path_retreat
                self.robot.execute_command('id')
                return

            # --- 4. THỰC THI (Nếu qua được cả 2 kiểm tra) ---
            if is_tasking_step:
                # Quyết định: TASK
                self.state = 'WT'
                self.robot.execute_command('tk')
            else:
                # Quyết định: MOVE
                self.robot.current_energy -= energy_for_next_step # Trừ năng lượng 'move'
                if current_level > 0: self.state = 'CP0'
                self.robot.execute_command('mv', best_wp)
        
        elif self.state == 'WT':
            if task_status_ts == 'cm':
                # Task hoàn thành. Trừ năng lượng cho toàn bộ task.
                self.robot.current_energy -= self.robot.energy_cost_task
                self.maps.update_cell_state_l0(current_loc_lambda[0], current_loc_lambda[1], 'E')
                self.state = 'CP0'
                self.robot.execute_command('id')
            else:
                # Vẫn đang task ('ic').
                # (Không trừ năng lượng, vì đã được kiểm tra ở Khối 2)
                self.robot.execute_command('tk')
        
        elif self.state == 'FN':
            self.robot.execute_command('sp')

    def _compute_waypoint(self, loc: Tuple[int, int], level: int) -> Set[Tuple[int, int]]:
        """
        Triển khai Thuật toán 1 (Algorithm 1) để tìm waypoint.
        Sử dụng hàm get_neighborhood_potentials của MAPS.
        """
        # Xác định kích thước vùng lân cận (ví dụ: 3x3)
        NEIGHBORHOOD_SIZE = 3
        
        # 1. GỌI HÀM MỚI: Lấy tiềm năng của các ô lân cận
        # [cite: 214, 283, 316, 355]
        potentials_list = self.maps.get_neighborhood_potentials(
            level, 
            loc, 
            NEIGHBORHOOD_SIZE
        )
        
        # 2. Lọc ra các ứng cử viên hợp lệ (tiềm năng > 0)
        # Tiềm năng > 0 có nghĩa là ô đó 'Unexplored' [cite: 319, 323, 356]
        candidates = [(pot, coords) for (pot, coords) in potentials_list if pot > 0]
        
        # 3. Nếu không có ứng cử viên (BỊ KẸT - LOCAL EXTREMUM)
        if not candidates:
            # Thuật toán 1 (Dòng 11 hoặc 17): wp = 0
            # [cite: 283, 358]
            return set() # Trả về set rỗng để báo hiệu bị kẹt

        # 4. Tìm ứng cử viên tốt nhất (tiềm năng cao nhất - argmax)
        # [cite: 257, 356]
        best_potential, best_coords = max(candidates, key=lambda item: item[0])
        
        # --- 5. Logic xử lý dựa trên Cấp độ ---
        
        if level == 0:
            # === LOGIC CP^0 ===
            
            # TODO: Cần triển khai logic phức tạp của CP^0 ở đây:
            # 1. Kiểm tra "Directly Reachable" (Thuật toán chưa có) [cite: 320]
            # 2. Kiểm tra ô hiện tại (lambda) có phải 'U' không [cite: 329]
            # 3. Kiểm tra ô trên/dưới (up/down) cho back-and-forth [cite: 331-334]
            # 4. Quyết định "Task" (wp=lambda) [cite: 337] hay "Move" (wp=best_coords)
            
            # Triển khai đơn giản: Luôn di chuyển đến ô tốt nhất
            return {best_coords} 

        else:
            # === LOGIC CP^l (l > 0) ===
            # (Thuật toán 1, Dòng 16)
            # 'best_coords' lúc này là tọa độ THÔ (ví dụ: (2, 1) ở l=1)
            # Robot cần tọa độ TINH (l=0)
            
            # Cần hàm I(.) để "chọn ngẫu nhiên một ô l=0 chưa khám phá 
            # bên trong ô thô" 
            l0_waypoint = self._find_unexplored_cell_in_coarse_cell(level, best_coords)
            
            if l0_waypoint:
                return {l0_waypoint}
            else:
                # Không tìm thấy (ô thô này vừa bị khám phá hết)
                return set()

    def _find_unexplored_cell_in_coarse_cell(self, level: int, coarse_coords: Tuple[int, int]) -> Tuple[int, int]:
        """
        Triển khai hàm I(.) (Algorithm 1, Dòng 16).
        Tìm một ô l=0 ở trạng thái 'U' (Unexplored) bất kỳ 
        nằm bên trong ô thô (coarse_coords) ở cấp 'level'.
        """
        try:
            target_grid = self.maps.levels[level]
            coarse_cell = target_grid[coarse_coords[0]][coarse_coords[1]]
        except (IndexError, TypeError):
            return None # Không tìm thấy ô thô

        # Quét (đệ quy) các con của ô thô này để tìm ô l=0 'U'
        q = list(coarse_cell.children)
        while q:
            cell = q.pop()
            
            if cell.level == 0:
                if cell.symbolic_state == 'U':
                    # Tìm thấy! Trả về tọa độ l=0 của nó
                    return (cell.r, cell.c) 
            elif cell.level > 0:
                # Tối ưu hóa: chỉ tìm nếu ô con vẫn còn tiềm năng (> 0)
                if cell.potential > 0: 
                    q.extend(cell.children)
                    
        return None # Không tìm thấy ô 'U' nào

    def _select_best_waypoint(self, candidates: Set[Tuple[int, int]], loc: Tuple[int, int]) -> Tuple[int, int]:
        """ 
        Chọn waypoint tốt nhất từ tập ứng viên 'wp' dựa trên chi phí (Eq. 5).
        Phiên bản đơn giản: Chọn ô l=0 gần nhất.
        """
        min_dist_sq = float('inf')
        best_wp = None
        
        for (r, c) in candidates:
            dist_sq = ((r - loc[0])**2 + (c - loc[1])**2)
            if dist_sq < min_dist_sq:
                min_dist_sq = dist_sq
                best_wp = (r, c)
                
        return best_wp
    
    # (Bên trong lớp ExploratoryTuringMachine)
    def _find_new_advance_target(self) -> Tuple[int, int]:
        """
        Tìm điểm bắt đầu bao phủ mới sau khi sạc.
        Tìm ô 'U' (Unexplored) gần trạm sạc nhất.
        """
        print("ETM: Đang tìm điểm bao phủ mới...")
        # Cách đơn giản: Quét toàn bộ l=0 để tìm ô 'U' gần nhất
        min_dist_sq = float('inf')
        best_target = None
        
        grid_l0 = self.maps.levels[0]
        for r in range(self.maps.rows):
            for c in range(self.maps.cols):
                cell = grid_l0[r][c]
                if cell.symbolic_state == 'U':
                    dist_sq = (r - self.charging_station_loc[0])**2 + (c - self.charging_station_loc[1])**2
                    if dist_sq < min_dist_sq:
                        min_dist_sq = dist_sq
                        best_target = (r, c)
                        
        # Cách phức tạp hơn (như bài báo): 
        # Dùng CP^l để tìm ô thô có tiềm năng cao[cite: 745],
        # rồi tìm ô l=0 gần nhất BÊN TRONG ô thô đó.
        
        return best_target