import pygame
import heapq
import time
from collections import deque
import random

# Initialize Pygame
pygame.init()

# Constants
WIDTH, HEIGHT = 900, 700
GRID_SIZE = 25
CELL_SIZE = 25
INFO_HEIGHT = 100

# Colors
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
RED = (255, 0, 0)
GREEN = (0, 255, 0)
BLUE = (0, 0, 255)
YELLOW = (255, 255, 0)
PURPLE = (128, 0, 128)
ORANGE = (255, 165, 0)
CYAN = (0, 255, 255)
GRAY = (128, 128, 128)
LIGHT_GRAY = (200, 200, 200)

class Node:
    def __init__(self, row, col):
        self.row = row
        self.col = col
        self.g = float('inf')  # Cost from start
        self.h = 0  # Heuristic
        self.f = float('inf')  # Total cost
        self.parent = None
        
    def __lt__(self, other):
        return self.f < other.f

class MazeSolver:
    def __init__(self):
        self.screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption("Maze Solver - BFS, Dijkstra, A*")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.Font(None, 24)
        self.small_font = pygame.font.Font(None, 20)
        
        self.grid = []
        self.start = (1, 1)
        self.end = (GRID_SIZE - 2, GRID_SIZE - 2)
        self.algorithm = "A*"
        self.speed = 50
        self.running = True
        self.solving = False
        
        self.explored = set()
        self.path = []
        self.time_taken = 0
        self.nodes_explored = 0
        
        self.generate_maze_dfs()
        
    def generate_empty_maze(self):
        """Generate empty maze with borders"""
        self.grid = [[0 for _ in range(GRID_SIZE)] for _ in range(GRID_SIZE)]
        for i in range(GRID_SIZE):
            self.grid[0][i] = 1
            self.grid[GRID_SIZE-1][i] = 1
            self.grid[i][0] = 1
            self.grid[i][GRID_SIZE-1] = 1
    
    def generate_random_maze(self):
        """Generate random maze with obstacles"""
        self.generate_empty_maze()
        for i in range(1, GRID_SIZE-1):
            for j in range(1, GRID_SIZE-1):
                if (i, j) != self.start and (i, j) != self.end:
                    if random.random() < 0.3:  # 30% walls
                        self.grid[i][j] = 1
    
    def generate_maze_dfs(self):
        """Generate maze using DFS algorithm"""
        self.grid = [[1 for _ in range(GRID_SIZE)] for _ in range(GRID_SIZE)]
        
        def carve(row, col):
            self.grid[row][col] = 0
            dirs = [(0, 2), (2, 0), (0, -2), (-2, 0)]
            random.shuffle(dirs)
            
            for dr, dc in dirs:
                new_row, new_col = row + dr, col + dc
                if 0 < new_row < GRID_SIZE-1 and 0 < new_col < GRID_SIZE-1:
                    if self.grid[new_row][new_col] == 1:
                        self.grid[row + dr//2][col + dc//2] = 0
                        carve(new_row, new_col)
        
        carve(1, 1)
        self.grid[self.start[0]][self.start[1]] = 0
        self.grid[self.end[0]][self.end[1]] = 0
    
    def generate_spiral_maze(self):
        """Generate spiral pattern maze"""
        self.generate_empty_maze()
        for i in range(3, GRID_SIZE-3, 2):
            for j in range(3, GRID_SIZE-3):
                if j < GRID_SIZE-4:
                    self.grid[i][j] = 1
            for j in range(3, GRID_SIZE-3):
                if j > 3:
                    self.grid[i+1][j] = 1
    
    def reset_solver(self):
        """Reset solving state"""
        self.explored = set()
        self.path = []
        self.time_taken = 0
        self.nodes_explored = 0
        self.solving = False
    
    def heuristic(self, node, goal):
        """Manhattan distance heuristic for A*"""
        return abs(node[0] - goal[0]) + abs(node[1] - goal[1])
    
    def get_neighbors(self, node):
        """Get valid neighbors for a node"""
        neighbors = []
        directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]
        
        for dr, dc in directions:
            new_row, new_col = node[0] + dr, node[1] + dc
            if (0 <= new_row < GRID_SIZE and 0 <= new_col < GRID_SIZE and 
                self.grid[new_row][new_col] == 0):
                neighbors.append((new_row, new_col))
        return neighbors
    
    def reconstruct_path(self, came_from, current):
        """Reconstruct path from start to end"""
        path = []
        while current in came_from:
            path.append(current)
            current = came_from[current]
        path.reverse()
        return path
    
    def bfs(self):
        """Breadth-First Search algorithm"""
        start_time = time.time()
        queue = deque([self.start])
        came_from = {}
        visited = {self.start}
        
        while queue and self.running:
            self.handle_events()
            current = queue.popleft()
            self.explored.add(current)
            self.nodes_explored += 1
            
            if current == self.end:
                self.path = self.reconstruct_path(came_from, current)
                self.time_taken = time.time() - start_time
                return True
            
            for neighbor in self.get_neighbors(current):
                if neighbor not in visited:
                    visited.add(neighbor)
                    came_from[neighbor] = current
                    queue.append(neighbor)
            
            self.draw()
            pygame.time.delay(1000 // self.speed)
        
        self.time_taken = time.time() - start_time
        return False
    
    def dijkstra(self):
        """Dijkstra's algorithm"""
        start_time = time.time()
        pq = [(0, self.start)]
        came_from = {}
        cost_so_far = {self.start: 0}
        
        while pq and self.running:
            self.handle_events()
            current_cost, current = heapq.heappop(pq)
            self.explored.add(current)
            self.nodes_explored += 1
            
            if current == self.end:
                self.path = self.reconstruct_path(came_from, current)
                self.time_taken = time.time() - start_time
                return True
            
            for neighbor in self.get_neighbors(current):
                new_cost = cost_so_far[current] + 1
                if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                    cost_so_far[neighbor] = new_cost
                    came_from[neighbor] = current
                    heapq.heappush(pq, (new_cost, neighbor))
            
            self.draw()
            pygame.time.delay(1000 // self.speed)
        
        self.time_taken = time.time() - start_time
        return False
    
    def astar(self):
        """A* algorithm"""
        start_time = time.time()
        pq = [(0, self.start)]
        came_from = {}
        g_score = {self.start: 0}
        f_score = {self.start: self.heuristic(self.start, self.end)}
        
        while pq and self.running:
            self.handle_events()
            _, current = heapq.heappop(pq)
            
            if current in self.explored:
                continue
                
            self.explored.add(current)
            self.nodes_explored += 1
            
            if current == self.end:
                self.path = self.reconstruct_path(came_from, current)
                self.time_taken = time.time() - start_time
                return True
            
            for neighbor in self.get_neighbors(current):
                tentative_g = g_score[current] + 1
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, self.end)
                    heapq.heappush(pq, (f_score[neighbor], neighbor))
            
            self.draw()
            pygame.time.delay(1000 // self.speed)
        
        self.time_taken = time.time() - start_time
        return False
    
    def solve(self):
        """Solve maze with selected algorithm"""
        self.reset_solver()
        self.solving = True
        
        if self.algorithm == "BFS":
            self.bfs()
        elif self.algorithm == "Dijkstra":
            self.dijkstra()
        elif self.algorithm == "A*":
            self.astar()
        
        self.solving = False
    
    def draw_button(self, text, x, y, w, h, color, text_color=BLACK):
        """Draw a button"""
        pygame.draw.rect(self.screen, color, (x, y, w, h))
        pygame.draw.rect(self.screen, BLACK, (x, y, w, h), 2)
        text_surface = self.small_font.render(text, True, text_color)
        text_rect = text_surface.get_rect(center=(x + w//2, y + h//2))
        self.screen.blit(text_surface, text_rect)
        return pygame.Rect(x, y, w, h)
    
    def draw(self):
        """Draw the maze and UI"""
        self.screen.fill(WHITE)
        
        # Draw grid
        for i in range(GRID_SIZE):
            for j in range(GRID_SIZE):
                x = j * CELL_SIZE
                y = i * CELL_SIZE + INFO_HEIGHT
                
                if self.grid[i][j] == 1:
                    pygame.draw.rect(self.screen, BLACK, (x, y, CELL_SIZE, CELL_SIZE))
                elif (i, j) == self.start:
                    pygame.draw.rect(self.screen, GREEN, (x, y, CELL_SIZE, CELL_SIZE))
                elif (i, j) == self.end:
                    pygame.draw.rect(self.screen, RED, (x, y, CELL_SIZE, CELL_SIZE))
                elif (i, j) in self.path:
                    pygame.draw.rect(self.screen, YELLOW, (x, y, CELL_SIZE, CELL_SIZE))
                elif (i, j) in self.explored:
                    pygame.draw.rect(self.screen, CYAN, (x, y, CELL_SIZE, CELL_SIZE))
                
                pygame.draw.rect(self.screen, GRAY, (x, y, CELL_SIZE, CELL_SIZE), 1)
        
        # Draw UI
        y_offset = 10
        
        # Title
        title = self.font.render("Maze Solver Visualization", True, BLACK)
        self.screen.blit(title, (10, y_offset))
        
        # Algorithm buttons
        btn_y = y_offset + 30
        self.bfs_btn = self.draw_button("BFS", 10, btn_y, 70, 30, 
                                         LIGHT_GRAY if self.algorithm != "BFS" else ORANGE)
        self.dijkstra_btn = self.draw_button("Dijkstra", 90, btn_y, 80, 30,
                                              LIGHT_GRAY if self.algorithm != "Dijkstra" else ORANGE)
        self.astar_btn = self.draw_button("A*", 180, btn_y, 70, 30,
                                          LIGHT_GRAY if self.algorithm != "A*" else ORANGE)
        
        # Control buttons
        self.solve_btn = self.draw_button("Solve", 260, btn_y, 70, 30, GREEN)
        self.reset_btn = self.draw_button("Reset", 340, btn_y, 70, 30, LIGHT_GRAY)
        
        # Speed controls
        self.speed_down_btn = self.draw_button("-", 420, btn_y, 30, 30, LIGHT_GRAY)
        speed_text = f"{self.speed}"
        self.draw_button(speed_text, 455, btn_y, 50, 30, WHITE)
        self.speed_up_btn = self.draw_button("+", 510, btn_y, 30, 30, LIGHT_GRAY)
        
        # Maze generation buttons
        self.empty_btn = self.draw_button("Empty", 550, btn_y, 70, 30, LIGHT_GRAY)
        self.random_btn = self.draw_button("Random", 630, btn_y, 80, 30, LIGHT_GRAY)
        self.dfs_btn = self.draw_button("DFS Maze", 720, btn_y, 80, 30, LIGHT_GRAY)
        self.spiral_btn = self.draw_button("Spiral", 810, btn_y, 70, 30, LIGHT_GRAY)
        
        # Stats
        stats_y = btn_y + 35
        stats_text = [
            f"Algorithm: {self.algorithm}",
            f"Nodes Explored: {self.nodes_explored}",
            f"Path Length: {len(self.path)}",
            f"Time: {self.time_taken:.4f}s"
        ]
        
        for i, text in enumerate(stats_text):
            stat_surface = self.small_font.render(text, True, BLACK)
            self.screen.blit(stat_surface, (10 + i * 220, stats_y))
        
        pygame.display.flip()
    
    def handle_events(self):
        """Handle pygame events"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.MOUSEBUTTONDOWN and not self.solving:
                pos = pygame.mouse.get_pos()
                
                # Algorithm selection
                if self.bfs_btn.collidepoint(pos):
                    self.algorithm = "BFS"
                    self.reset_solver()
                elif self.dijkstra_btn.collidepoint(pos):
                    self.algorithm = "Dijkstra"
                    self.reset_solver()
                elif self.astar_btn.collidepoint(pos):
                    self.algorithm = "A*"
                    self.reset_solver()
                
                # Control buttons
                elif self.solve_btn.collidepoint(pos):
                    self.solve()
                elif self.reset_btn.collidepoint(pos):
                    self.reset_solver()
                
                # Speed control
                elif self.speed_down_btn.collidepoint(pos):
                    self.speed = max(10, self.speed - 10)
                elif self.speed_up_btn.collidepoint(pos):
                    self.speed = min(200, self.speed + 10)
                
                # Maze generation
                elif self.empty_btn.collidepoint(pos):
                    self.generate_empty_maze()
                    self.reset_solver()
                elif self.random_btn.collidepoint(pos):
                    self.generate_random_maze()
                    self.reset_solver()
                elif self.dfs_btn.collidepoint(pos):
                    self.generate_maze_dfs()
                    self.reset_solver()
                elif self.spiral_btn.collidepoint(pos):
                    self.generate_spiral_maze()
                    self.reset_solver()
    
    def run(self):
        """Main game loop"""
        while self.running:
            self.handle_events()
            self.draw()
            self.clock.tick(60)
        
        pygame.quit()

if __name__ == "__main__":
    solver = MazeSolver()
    solver.run()