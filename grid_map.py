# grid_map.py
import numpy as np
from typing import List, Tuple
import math
# --- Lớp 0 (l=0): Ô tinh (epsilon-cell) ---
class Cell_L0:
    """ Đại diện cho một ô epsilon-cell ở cấp độ l=0[cite: 144]. """
    def __init__(self, r: int, c: int, exogenous_potential_B: float):
        self.r = r
        self.c = c
        self.level = 0
        self.symbolic_state = 'U'  # U, E, O, F [cite: 153]
        self.exogenous_potential_B = exogenous_potential_B  # B_alpha^0 [cite: 162]
        self.potential = exogenous_potential_B  # Epsilon_alpha^0(k) [cite: 154]

    def set_state(self, new_state: str):
        """ Cập nhật trạng thái ký hiệu và tiềm năng động của ô. """
        if self.symbolic_state == new_state:
            return
            
        self.symbolic_state = new_state
        self.update_potential()

    def update_potential(self):
        """ 
        Cập nhật tiềm năng của ô này dựa trên trạng thái ký hiệu.
        Thực thi theo Phương trình (2)[cite: 155].
        """
        if self.symbolic_state == 'O' or self.symbolic_state == 'F':
            self.potential = -1  # [cite: 159]
        elif self.symbolic_state == 'E':
            self.potential = 0  # [cite: 161]
        elif self.symbolic_state == 'U':
            self.potential = self.exogenous_potential_B  # [cite: 162]

# --- Cấp cao (l > 0): Ô thô (Coarse-cell) ---
class Cell_Ll:
    """ 
    Đại diện cho một ô thô ở cấp độ l > 0[cite: 151].
    Ô này chứa tham chiếu đến các ô con của nó (children).
    """
    def __init__(self, level: int, r: int, c: int, children: List):
        self.level = level
        self.r = r 
        self.c = c 
        self.children = children  # Danh sách các ô (Cell_L0 hoặc Cell_Ll) ở cấp dưới
        
        # Các giá trị tính toán
        self.total_l0_cells = self._count_l0_descendants()
        self.mean_exogenous_potential_B_bar = self._calculate_B_bar()
        self.probability_unexplored_p_U = 1.0
        self.potential = self.mean_exogenous_potential_B_bar  # Epsilon_alpha^l(k)

    def _count_l0_descendants(self) -> int:
        """ Đếm (đệ quy) tổng số ô l=0 mà ô này bao phủ. """
        count = 0
        if self.level == 1:
            return len(self.children)
        else:
            for child in self.children:
                count += child.total_l0_cells
        return count

    def _calculate_B_bar(self) -> float:
        """
        Tính tiềm năng ngoại sinh trung bình (B_bar) [cite: 205] một lần lúc khởi tạo.
        Đi xuống (đệ quy) đến các ô l=0.
        """
        total_B = 0
        q = list(self.children)
        while q:
            cell = q.pop()
            if cell.level == 0: # Giả định cell cấp 1 trỏ đến cell cấp 0
                total_B += cell.exogenous_potential_B
            else: # Nếu là cell cấp > 1, thêm con của nó vào hàng đợi
                q.extend(cell.children)
        return total_B / self.total_l0_cells if self.total_l0_cells > 0 else 0

    def update_potential(self):
        """
        Cập nhật tiềm năng của ô thô này[cite: 203].
        Đây là logic cốt lõi của MAPS đa cấp.
        """
        # 1. Tính toán p_U(k) (tỷ lệ/xác suất chưa khám phá) [cite: 205, 206]
        unexplored_count = 0
        q = list(self.children)
        while q:
            cell = q.pop()
            if hasattr(cell, 'level') and cell.level == 0: # Giả định cell cấp 1 trỏ đến cell cấp 0
                if cell.symbolic_state == 'U':
                    unexplored_count += 1
            elif hasattr(cell, 'level') and cell.level > 0: # Nếu là cell cấp > 1
                q.extend(cell.children)
            elif cell.__class__.__name__ == 'Cell_L0': # Nếu cấp 1 trỏ trực tiếp đến L0
                if cell.symbolic_state == 'U':
                    unexplored_count += 1

        self.probability_unexplored_p_U = unexplored_count / self.total_l0_cells if self.total_l0_cells > 0 else 0
        
        # 2. Áp dụng Phương trình (3) [cite: 204]
        self.potential = self.probability_unexplored_p_U * self.mean_exogenous_potential_B_bar

# --- Quản lý chính của MAPS ---
class MAPS:
    """ 
    Lớp quản lý toàn bộ hệ thống phân cấp MAPS (cuộn băng của ETM)[cite: 72].
    """
    def __init__(self, grid_size: Tuple[int, int], B_max: int, max_level: int):
        self.rows, self.cols = grid_size
        self.B_max = B_max
        self.max_level = max_level  # L 
        
        # self.levels[0] là 2D array của Cell_L0
        # self.levels[l] là 2D array của Cell_Ll (cho l > 0)
        self.levels = []
        
        self._build_level_0()
        self._build_higher_levels()

    def _build_level_0(self):
        """ Xây dựng cấp độ 0 (l=0) với trường tiềm năng B [cite: 152, 162-164]. """
        level_0_grid = [[None for _ in range(self.cols)] for _ in range(self.rows)]
        for r in range(self.rows):
            for c in range(self.cols):
                # Thiết kế B: Giảm dần từ trái (B_max) sang phải (1)
                # Đây là thiết kế đơn giản, có thể thay đổi
                potential_B = self.B_max - c 
                level_0_grid[r][c] = Cell_L0(r, c, potential_B)
        self.levels.append(level_0_grid)

    def _build_higher_levels(self):
        """ 
        Xây dựng các cấp cao hơn (l=1 đến L) bằng cách chia đệ quy (tương tự Quadtree).
        Đây là một ví dụ đơn giản hóa (chia 2x2).
        """
        print(f"Đang xây dựng các cấp độ từ 1 đến {self.max_level}...")
        prev_level_grid = self.levels[0] # Bắt đầu từ cấp 0

        for l in range(1, self.max_level + 1):
            prev_rows = len(prev_level_grid)
            prev_cols = len(prev_level_grid[0])
            
            # Tính kích thước lưới mới, làm tròn lên
            new_rows = math.ceil(prev_rows / 2)
            new_cols = math.ceil(prev_cols / 2)
            
            new_level_grid = [[None for _ in range(new_cols)] for _ in range(new_rows)]
            
            for r in range(new_rows):
                for c in range(new_cols):
                    children = []
                    # Thu thập 4 ô con (2x2) từ cấp trước đó
                    for dr in range(2): # (dr = 0, 1)
                        for dc in range(2): # (dc = 0, 1)
                            child_r = r * 2 + dr
                            child_c = c * 2 + dc
                            
                            # Kiểm tra xem ô con này có nằm trong ranh giới của cấp trước không
                            if child_r < prev_rows and child_c < prev_cols:
                                children.append(prev_level_grid[child_r][child_c])
                    
                    # Tạo ô thô mới ở cấp 'l' với các ô con đã thu thập
                    new_level_grid[r][c] = Cell_Ll(level=l, r=r, c=c, children=children)
            
            # Thêm lưới cấp mới vào danh sách và chuẩn bị cho vòng lặp tiếp theo
            self.levels.append(new_level_grid)
            prev_level_grid = new_level_grid # Lưới mới này là "cấp trước" cho cấp tiếp theo
        
        print(f"Đã xây dựng xong {len(self.levels) - 1} cấp độ thô.")

    def get_cell_l0(self, r: int, c: int) -> Cell_L0:
        """ Lấy ô ở cấp 0. """
        if 0 <= r < self.rows and 0 <= c < self.cols:
            return self.levels[0][r][c]
        return None

    def get_coarse_cell_at(self, level: int, r_l0: int, c_l0: int) -> Cell_Ll:
        """ 
        Tìm ô thô ở 'level' (l > 0) chứa ô (r_l0, c_l0) của cấp 0. 
        """
        # Cấp 0 không phải là "coarse" (thô), và cấp phải tồn tại
        if level < 1 or level >= len(self.levels):
            return None
            
        # Yếu tố nhóm 2x2 cho mỗi cấp
        # Cấp 1: chia cho 2^1 = 2
        # Cấp 2: chia cho 2^2 = 4
        # Cấp 3: chia cho 2^3 = 8
        grouping_factor = 2 ** level
        
        # Dùng phép chia lấy nguyên (//) để tìm tọa độ ở cấp thô
        r_l = r_l0 // grouping_factor
        c_l = c_l0 // grouping_factor
        
        # Lấy lưới mục tiêu và kiểm tra ranh giới
        target_grid = self.levels[level]
        num_rows_l = len(target_grid)
        num_cols_l = len(target_grid[0])
        
        if 0 <= r_l < num_rows_l and 0 <= c_l < num_cols_l:
            return target_grid[r_l][c_l]
        
        return None

    def update_cell_state_l0(self, r: int, c: int, new_state: str):
        """ 
        Cập nhật trạng thái của một ô l=0 và kích hoạt cập nhật "sủi bọt" (bubble-up)
        lên các cấp cao hơn[cite: 366, 367].
        """
        cell_l0 = self.get_cell_l0(r, c)
        if cell_l0:
            cell_l0.set_state(new_state) # Cập nhật tiềm năng E^0 [cite: 155]
            
            # Kích hoạt cập nhật sủi bọt (bubble-up)
            for l in range(1, self.max_level + 1):
                coarse_cell = self.get_coarse_cell_at(l, r, c)
                if coarse_cell:
                    coarse_cell.update_potential() # Cập nhật E^l [cite: 203]

    def get_neighborhood_potentials(self, level: int, center_loc_l0: Tuple[int, int], size: int) -> List[Tuple[float, Tuple[int, int]]]:
        """ 
        Lấy tiềm năng của các ô lân cận N^l(lambda). 
        'size' là kích thước của vùng lân cận (ví dụ: 3 cho 3x3, 5 cho 5x5).
        Trả về danh sách: [(potential_1, (r, c)), (potential_2, (r, c)), ...]
        """
        potentials = []
        
        # Kích thước lân cận (ví dụ: 3, 5, 7) nên là số lẻ để có tâm rõ ràng
        if size % 2 == 0:
            print(f"Cảnh báo: Kích thước lân cận {size} là số chẵn. Tăng lên {size + 1}.")
            size += 1
            
        # Bán kính, ví dụ: size=3 -> radius=1; size=5 -> radius=2
        radius = (size - 1) // 2
        
        # --- TRƯỜNG HỢP 1: Đọc ở Cấp 0 (l=0) ---
        if level == 0:
            center_r, center_c = center_loc_l0
            
            # Quét qua vùng lân cận (ví dụ: từ -1 đến +1 nếu radius=1)
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    r, c = center_r + dr, center_c + dc
                    
                    # Dùng get_cell_l0 để vừa lấy ô vừa kiểm tra ranh giới
                    cell = self.get_cell_l0(r, c)
                    if cell:
                        # Thêm (tiềm năng, tọa độ) vào danh sách
                        potentials.append((cell.potential, (r, c)))
                        
        # --- TRƯỜNG HỢP 2: Đọc ở Cấp Cao (l > 0) ---
        else:
            # 1. Tìm tọa độ (r_l, c_l) của ô thô trung tâm
            center_coarse_cell = self.get_coarse_cell_at(level, center_loc_l0[0], center_loc_l0[1])
            
            # Nếu robot ở vị trí không ánh xạ được lên cấp 'level' (không nên xảy ra)
            if not center_coarse_cell:
                return [] 
                
            center_r_l, center_c_l = center_coarse_cell.r, center_coarse_cell.c
            
            # Lấy lưới mục tiêu (ví dụ: self.levels[1] hoặc self.levels[2])
            try:
                target_grid = self.levels[level]
                num_rows_l = len(target_grid)
                num_cols_l = len(target_grid[0])
            except IndexError:
                return [] # Cấp độ 'level' không tồn tại

            # 2. Quét lân cận xung quanh ô thô trung tâm
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    r_l, c_l = center_r_l + dr, center_c_l + dc
                    
                    # Kiểm tra ranh giới của lưới cấp thô 'level'
                    if 0 <= r_l < num_rows_l and 0 <= c_l < num_cols_l:
                        cell = target_grid[r_l][c_l]
                        # Thêm (tiềm năng, tọa độ cấp thô) vào danh sách
                        potentials.append((cell.potential, (r_l, c_l)))

        return potentials