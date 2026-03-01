import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.widgets import Button, RadioButtons
import numpy as np
import time
import heapq
import math

# ==================== HEURISTICS ====================
def manhattan(a, b): return abs(a[0]-b[0]) + abs(a[1]-b[1])
def euclidean(a, b): return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)
def chebyshev(a, b): return max(abs(a[0]-b[0]), abs(a[1]-b[1]))

# ==================== SEARCH ALGORITHMS ====================
class GreedyBestFirst:
    def __init__(self, grid, start, goal, heuristic=manhattan):
        self.grid = grid
        self.goal = goal
        self.heuristic = heuristic
        self.rows, self.cols = len(grid), len(grid[0])
        self.frontier = [(heuristic(start, goal), start)]
        self.frontier_set = {start}
        self.explored = set()
        self.parent = {start: None}
        self.found = False
        self.path = []
        self.nodes = 0
        # 8 directions allowed
        self.dirs = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    
    def step(self):
        if self.found or not self.frontier: return False
        _, current = heapq.heappop(self.frontier)
        self.frontier_set.discard(current)
        if current in self.explored: return True
        self.explored.add(current)
        self.nodes += 1
        if current == self.goal:
            self.found = True
            self._reconstruct()
            return False
        for dx, dy in self.dirs:
            nr, nc = current[0]+dx, current[1]+dy
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                nb = (nr, nc)
                if self.grid[nr][nc] != -1 and nb not in self.explored and nb not in self.frontier_set:
                    heapq.heappush(self.frontier, (self.heuristic(nb, self.goal), nb))
                    self.frontier_set.add(nb)
                    self.parent[nb] = current
        return True
    
    def _reconstruct(self):
        curr = self.goal
        while curr:
            self.path.append(curr)
            curr = self.parent.get(curr)
        self.path.reverse()
    
    def get_state(self):
        return {'frontier': list(self.frontier_set), 'explored': list(self.explored),
                'path': self.path if self.found else [], 'nodes': self.nodes}

class AStar:
    def __init__(self, grid, start, goal, heuristic=manhattan):
        self.grid = grid
        self.goal = goal
        self.heuristic = heuristic
        self.rows, self.cols = len(grid), len(grid[0])
        self.frontier = [(heuristic(start, goal), start)]
        self.frontier_set = {start}
        self.explored = set()
        self.parent = {start: None}
        self.g = {start: 0}
        self.found = False
        self.path = []
        self.nodes = 0
        self.dirs = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    
    def step(self):
        if self.found or not self.frontier: return False
        _, current = heapq.heappop(self.frontier)
        self.frontier_set.discard(current)
        if current in self.explored: return True
        self.explored.add(current)
        self.nodes += 1
        if current == self.goal:
            self.found = True
            self._reconstruct()
            return False
        for dx, dy in self.dirs:
            nr, nc = current[0]+dx, current[1]+dy
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                nb = (nr, nc)
                if self.grid[nr][nc] != -1:
                    cost = self.g[current] + (1.414 if dx and dy else 1.0)
                    if nb not in self.g or cost < self.g[nb]:
                        self.parent[nb] = current
                        self.g[nb] = cost
                        f = cost + self.heuristic(nb, self.goal)
                        if nb not in self.frontier_set:
                            heapq.heappush(self.frontier, (f, nb))
                            self.frontier_set.add(nb)
        return True
    
    def _reconstruct(self):
        curr = self.goal
        while curr:
            self.path.append(curr)
            curr = self.parent.get(curr)
        self.path.reverse()
    
    def get_state(self):
        return {'frontier': list(self.frontier_set), 'explored': list(self.explored),
                'path': self.path if self.found else [], 'nodes': self.nodes}

# ==================== AGENT ====================
class DynamicAgent:
    def __init__(self, grid, start, goal, algo_class, heur):
        self.grid = grid
        self.start = start
        self.goal = goal
        self.pos = start
        self.search = algo_class(grid, start, goal, heur)
        self.path = []
        self.idx = 0
        self.nodes = 0
        self.replans = 0
        self.found = False
        self.start_time = None
    
    def step(self):
        if self.found: return False
        if not self.path or self.idx >= len(self.path):
            if not self.search.found:
                if not self.search.step() and not self.search.found:
                    return False
                return True
        if self.search.found and not self.path:
            self.path = self.search.path
            self.idx = 1
            self.nodes += self.search.nodes
        if self.idx < len(self.path):
            nxt = self.path[self.idx]
            if self.grid[nxt[0]][nxt[1]] == -1:
                self._replan()
                return True
            self.pos = nxt
            self.idx += 1
            if self.pos == self.goal:
                self.found = True
                return False
        return True
    
    def _replan(self):
        self.replans += 1
        self.search = self.search.__class__(self.grid, self.pos, self.goal, self.search.heuristic)
        self.path = []
        self.idx = 0
    
    def add_obstacle(self, pos):
        if pos != self.pos and pos != self.goal:
            self.grid[pos[0]][pos[1]] = -1
            if self.path and self.idx < len(self.path):
                for i in range(self.idx, len(self.path)):
                    if self.path[i] == pos:
                        self._replan()
                        break
    
    def start_episode(self):
        self.start_time = time.time()
        self.found = False
        self.pos = self.start
        self.search = self.search.__class__(self.grid, self.start, self.goal, self.search.heuristic)
        self.path = []
        self.idx = 0
        self.nodes = 0
        self.replans = 0
    
    def get_state(self):
        if self.found: return self.search.get_state()
        s = self.search.get_state()
        return {'frontier': s['frontier'], 'explored': s['explored'],
                'path': self.path, 'pos': self.pos, 'nodes': self.nodes + s['nodes'],
                'replans': self.replans}

# ==================== VISUALIZER ====================
class Visualizer:
    def __init__(self):
        # Simple config
        self.rows, self.cols = 10, 10
        self.start = (1, 1)
        self.goal = (8, 8)
        self.density = 0.2
        self.delay = 0.3  # Increased delay for slower animation
        
        # Timer for obstacles (2 seconds)
        self.last_obs = time.time()
        self.obs_interval = 2.0
        
        # Simple colors
        self.colors = {
            'empty': 'white', 'wall': 'black', 'start': 'pink',
            'goal': 'lightgreen', 'frontier': 'yellow',
            'explored': 'lightblue', 'path': 'red', 'agent': 'magenta'
        }
        
        # Algorithms
        self.algorithms = {'Greedy': GreedyBestFirst, 'A*': AStar}
        self.heuristics = {'Manhattan': manhattan, 'Euclidean': euclidean, 'Chebyshev': chebyshev}
        self.current_algo = 'A*'
        self.current_heur = 'Manhattan'
        
        self.grid = self._make_grid()
        self.agent = None
        self.running = False
        self.dynamic = False
        self.paused = False
        
        self._setup_gui()
        self._draw()
    
    def _make_grid(self):
        g = [[0]*self.cols for _ in range(self.rows)]
        for r in range(self.rows):
            for c in range(self.cols):
                if (r,c) not in [self.start, self.goal] and np.random.random() < self.density:
                    g[r][c] = -1
        return g
    
    def _setup_gui(self):
        self.fig, self.ax = plt.subplots(figsize=(12, 8))
        self.fig.patch.set_facecolor('#2E2E2E')
        self.ax.set_position([0.05, 0.1, 0.5, 0.8])
        
        # Algorithm selection - White background, black text
        ax_algo = plt.axes([0.65, 0.8, 0.25, 0.1])
        ax_algo.set_facecolor('white')
        self.radio_algo = RadioButtons(ax_algo, tuple(self.algorithms.keys()))
        for l in self.radio_algo.labels: 
            l.set_color('black')
            l.set_fontweight('bold')
            l.set_fontsize(10)
        # Fix for different matplotlib versions - try to set circle colors if they exist
        try:
            for c in self.radio_algo.circles:
                c.set_facecolor('black')
        except AttributeError:
            # If circles attribute doesn't exist, just pass
            pass
        self.radio_algo.on_clicked(lambda l: setattr(self, 'current_algo', l) or self._update_status(f'Algo: {l}'))
        
        # Heuristic selection - White background, black text
        ax_heur = plt.axes([0.65, 0.65, 0.25, 0.1])
        ax_heur.set_facecolor('white')
        self.radio_heur = RadioButtons(ax_heur, tuple(self.heuristics.keys()))
        for l in self.radio_heur.labels: 
            l.set_color('black')
            l.set_fontweight('bold')
            l.set_fontsize(10)
        # Fix for different matplotlib versions
        try:
            for c in self.radio_heur.circles:
                c.set_facecolor('black')
        except AttributeError:
            pass
        self.radio_heur.on_clicked(lambda l: setattr(self, 'current_heur', l) or self._update_status(f'Heuristic: {l}'))
        
        # Buttons with white background and black text
        def make_button(x, y, text, color, callback):
            ax = plt.axes([x, y, 0.12, 0.05])
            ax.set_facecolor('white')  # White background
            btn = Button(ax, text)
            btn.on_clicked(callback)
            btn.label.set_color('black')  # Black text
            btn.label.set_fontweight('bold')
            btn.label.set_fontsize(10)
            return btn
        
        self.btn_start = make_button(0.65, 0.5, 'START', '#FF1493', self._start)
        self.btn_reset = make_button(0.78, 0.5, 'RESET', '#00FF00', self._reset)
        self.btn_random = make_button(0.65, 0.42, 'RANDOM', '#4169E1', self._random)
        self.btn_clear = make_button(0.78, 0.42, 'CLEAR', '#FFA500', self._clear)
        self.btn_dynamic = make_button(0.65, 0.34, 'DYNAMIC OFF', '#555555', self._toggle_dynamic)
        self.btn_pause = make_button(0.78, 0.34, 'PAUSE', '#FFA500', self._toggle_pause)
        self.btn_best = make_button(0.65, 0.26, 'BEST', '#228B22', self._best)
        self.btn_worst = make_button(0.78, 0.26, 'WORST', '#DC143C', self._worst)
        
        # Simple metrics
        self.status = self.fig.text(0.65, 0.15, 'Ready', color='white', fontsize=10, fontweight='bold')
        self.metrics = self.fig.text(0.65, 0.1, 'Nodes: 0 | Replans: 0', color='#00FF00', fontsize=10, fontweight='bold')
        
        # Legend
        legend = [mpatches.Patch(color=c, label=l) for l,c in [
            ('Start','pink'), ('Goal','lightgreen'), ('Wall','black'),
            ('Frontier','yellow'), ('Visited','lightblue'), ('Path','red'), ('Agent','magenta')]]
        self.ax.legend(handles=legend, loc='upper left', bbox_to_anchor=(1.4,1), 
                      facecolor='#404040', labelcolor='white', fontsize=9)
        
        self.fig.canvas.mpl_connect('button_press_event', self._click)
    
    def _update_status(self, msg):
        self.status.set_text(msg)
        self.fig.canvas.draw()
    
    def _start(self, e):
        if not self.running:
            self.running = True
            self.paused = False
            self.btn_pause.label.set_text('PAUSE')
            algo = self.algorithms[self.current_algo]
            heur = self.heuristics[self.current_heur]
            self.agent = DynamicAgent(self.grid, self.start, self.goal, algo, heur)
            self.agent.start_episode()
            self._update_status(f'Running {self.current_algo}...')
            self._run()
    
    def _reset(self, e):
        self.running = False
        self.agent = None
        self.dynamic = False
        self.btn_dynamic.label.set_text('DYNAMIC OFF')
        self._draw()
        self._update_status('Reset')
    
    def _random(self, e):
        self.running = False
        self.agent = None
        self.grid = self._make_grid()
        self._draw()
        self._update_status('New map')
    
    def _clear(self, e):
        self.running = False
        self.agent = None
        for r in range(self.rows):
            for c in range(self.cols):
                if (r,c) not in [self.start, self.goal]:
                    self.grid[r][c] = 0
        self._draw()
        self._update_status('Cleared')
    
    def _toggle_dynamic(self, e):
        self.dynamic = not self.dynamic
        if self.dynamic:
            self.btn_dynamic.label.set_text('DYNAMIC ON (2s)')
            self.last_obs = time.time()
            self._update_status('Dynamic ON - 2s interval')
        else:
            self.btn_dynamic.label.set_text('DYNAMIC OFF')
            self._update_status('Dynamic OFF')
    
    def _toggle_pause(self, e):
        if self.running:
            self.paused = not self.paused
            if self.paused:
                self.btn_pause.label.set_text('RESUME')
                self._update_status('Paused')
            else:
                self.btn_pause.label.set_text('PAUSE')
                self._update_status('Resumed')
                self._run()
    
    def _best(self, e):
        self.running = False
        self.agent = None
        self.grid = [[0]*self.cols for _ in range(self.rows)]
        r,c = self.start
        while r <= self.goal[0] and c <= self.goal[1]:
            if 0<=r<self.rows and 0<=c<self.cols: self.grid[r][c]=0
            r+=1; c+=1
        self._draw()
        self._update_status('Best case')
    
    def _worst(self, e):
        self.running = False
        self.agent = None
        self.grid = [[-1]*self.cols for _ in range(self.rows)]
        path = []
        r,c = self.start
        for i in range(c, self.goal[1]+1):
            if i<self.cols: path.append((r,i))
        for i in range(r+1, self.goal[0]+1):
            if i<self.rows: path.append((i,self.goal[1]))
        for rp,cp in path:
            if 0<=rp<self.rows and 0<=cp<self.cols: self.grid[rp][cp]=0
        self._draw()
        self._update_status('Worst case')
    
    def _click(self, e):
        if e.inaxes != self.ax or self.running: return
        col, row = int(round(e.xdata)), int(round(e.ydata))
        if 0<=row<self.rows and 0<=col<self.cols and (row,col) not in [self.start, self.goal]:
            self.grid[row][col] = -1 if self.grid[row][col]==0 else 0
            self._draw()
    
    def _draw(self, state=None):
        self.ax.clear()
        self.ax.set_xlim(-0.5, self.cols-0.5)
        self.ax.set_ylim(-0.5, self.rows-0.5)
        self.ax.set_xticks([]); self.ax.set_yticks([])
        
        frontier = state['frontier'] if state and 'frontier' in state else []
        explored = state['explored'] if state and 'explored' in state else []
        path = state['path'] if state and 'path' in state else []
        pos = state['pos'] if state and 'pos' in state else None
        
        for r in range(self.rows):
            for c in range(self.cols):
                color = self.colors['empty']
                if (r,c) == self.start: color = self.colors['start']
                elif (r,c) == self.goal: color = self.colors['goal']
                elif self.grid[r][c] == -1: color = self.colors['wall']
                elif pos and (r,c) == pos: color = self.colors['agent']
                elif (r,c) in path: color = self.colors['path']
                elif (r,c) in frontier: color = self.colors['frontier']
                elif (r,c) in explored: color = self.colors['explored']
                self.ax.add_patch(plt.Rectangle((c-0.5,r-0.5),1,1, facecolor=color, edgecolor='gray'))
        
        self.ax.text(self.start[1], self.start[0], 'S', ha='center', va='center', color='white', fontweight='bold')
        self.ax.text(self.goal[1], self.goal[0], 'G', ha='center', va='center', color='white', fontweight='bold')
        if pos: self.ax.text(pos[1], pos[0], 'A', ha='center', va='center', color='white', fontweight='bold')
        
        self.fig.canvas.draw()
        plt.pause(0.01)
    
    def _run(self):
        if not self.running or self.paused: return
        if not self.agent: return
        
        cont = self.agent.step()
        
        # Spawn obstacle every 2 seconds
        if self.dynamic and not self.agent.found:
            now = time.time()
            if now - self.last_obs >= self.obs_interval:
                for _ in range(20):
                    r,c = np.random.randint(0,self.rows), np.random.randint(0,self.cols)
                    if (r,c) not in [self.agent.pos, self.goal] and self.grid[r][c]==0:
                        self.grid[r][c] = -1
                        self.agent.add_obstacle((r,c))
                        self.last_obs = now
                        self._update_status(f'Obstacle at ({r},{c})')
                        break
        
        state = self.agent.get_state()
        self._draw(state)
        self.metrics.set_text(f'Nodes: {state["nodes"]} | Replans: {state.get("replans",0)}')
        
        if cont and self.running:
            plt.pause(self.delay)  # Using the delay variable
            self._run()
        else:
            if self.agent.found:
                self._update_status(f'Goal! Replans: {self.agent.replans}')
            else:
                self._update_status('No path')
            self.running = False

# ==================== RUN ====================
if __name__ == "__main__":
    print("Dynamic Pathfinding (8 directions, obstacles every 2s)")
    print("Delay set to 0.3s between steps for slower animation")
    Visualizer()
    plt.show()