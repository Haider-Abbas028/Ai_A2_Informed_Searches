# Ai_A2_Informed_Searches
# Dynamic Pathfinding Agent - Project Summary Report

## Project Overview
This project implements a **Dynamic Pathfinding Agent** that navigates through a grid-based environment with the ability to handle dynamically appearing obstacles. The agent uses informed search algorithms to find paths and automatically recalculates when obstacles block its current route.

## What I've Implemented

### 1. **Environment & Grid System**
- **10x10 grid** with interactive wall placement (click to toggle walls)
- **Fixed start (S) and goal (G) positions** that remain constant
- **Random map generation** with adjustable obstacle density (20% default)
- **Best/Worst case scenarios** for algorithm testing:
  - Best case: Clear diagonal path from start to goal
  - Worst case: Complex maze with winding paths and dead ends

### 2. **Search Algorithms Implemented**

#### A. **Greedy Best-First Search**
- Uses only heuristic function `f(n) = h(n)`
- **Fast but not optimal** - may find suboptimal paths
- Prioritizes nodes that appear closer to the goal
- Good for scenarios where speed matters more than optimality

#### B. **A* Search**
- Uses combined function `f(n) = g(n) + h(n)`
- **Optimal and complete** - guaranteed to find shortest path
- Considers both actual cost from start and heuristic to goal
- More computationally expensive but produces better paths

### 3. **Heuristic Functions**

| Heuristic | Formula | Best Used For |
|-----------|---------|---------------|
| **Manhattan** | \|x1-x2\| + \|y1-y2\| | Grid with only 4-direction movement |
| **Euclidean** | √[(x1-x2)² + (y1-y2)²] | Continuous space, diagonal allowed |
| **Chebyshev** | max(\|x1-x2\|, \|y1-y2\|) | 8-direction movement (like chess king) |

### 4. **Movement System**
- **All 8 directions allowed** (up, down, left, right + 4 diagonals)
- **Realistic movement costs**:
  - Straight moves: cost = 1.0
  - Diagonal moves: cost = 1.414 (√2)
- Path cost calculation accounts for diagonal movement

### 5. **Dynamic Obstacle System**
- **Timer-based spawning**: One new obstacle every 2 seconds
- **Smart detection**: Only recalculates if obstacle blocks current path
- **Re-planning**: Agent recalculates from current position, not from start
- **Metrics tracking**: Counts number of re-plans during navigation

### 6. **Visualization Features**
- **Color-coded grid**:
  - White: Empty cells
  - Black: Walls/obstacles
  - Pink: Start position
  - Light Green: Goal position
  - Yellow: Frontier nodes (to be explored)
  - Light Blue: Explored/visited nodes
  - Red: Final path
  - Magenta: Current agent position
  
- **Real-time metrics**:
  - Nodes visited counter
  - Re-plans counter
  - Algorithm and heuristic in use
  - Status messages

### 7. **Interactive Controls**
- **Algorithm selection** (Greedy vs A*)
- **Heuristic selection** (Manhattan, Euclidean, Chebyshev)
- **Control buttons**: START, RESET, RANDOM, CLEAR, DYNAMIC, PAUSE, BEST, WORST
- **Click to toggle walls** during idle state
- **Animation speed control** (0.3s delay between steps)

## Key Learning Outcomes

### 1. **Search Algorithms Deep Dive**
- **Greedy Best-First** can get stuck in local optima but explores quickly
- **A*** consistently finds optimal paths but explores more nodes
- Heuristic choice significantly impacts search efficiency
- Diagonal movement requires different heuristic considerations

### 2. **Dynamic Re-planning Challenges**
- Detecting path blockages in real-time
- Efficient re-planning without resetting entire search
- Balancing performance with accuracy
- Handling multiple obstacle spawns

### 3. **Heuristic Impact Analysis**

| Heuristic | Greedy Performance | A* Performance |
|-----------|-------------------|----------------|
| Manhattan | Fast, may take detours | Optimal, good for 4-direction |
| Euclidean | Reasonable, diagonal-friendly | Optimal, better with diagonals |
| Chebyshev | Very fast with diagonals | Optimal, best for 8-direction |

### 4. **GUI Development Lessons**
- **Matplotlib for interactive applications**
- Event handling for buttons and mouse clicks
- Real-time visualization updates
- Color psychology for clear information display
- Layout management for complex interfaces

### 5. **Code Optimization Techniques**
- Using **priority queues** (heapq) for efficient frontier management
- **Set data structures** for O(1) lookups
- **Modular class design** for easy algorithm switching
- **Try-except blocks** for cross-version compatibility

### 6. **Practical Problem-Solving**
- Real-world navigation requires adaptability
- Optimal paths may need recalculation when environment changes
- Trade-off between exploration speed and path optimality
- User interface matters for understanding algorithm behavior

## Technical Achievements

### 1. **Algorithm Implementation**
- Successfully implemented both informed search algorithms
- Integrated three different heuristic functions
- Made all 8 directions available for movement
- Proper cost calculation for diagonal movement

### 2. **Dynamic System**
- Timer-based obstacle spawning (every 2 seconds)
- Intelligent re-planning only when necessary
- Real-time path recalculation
- Performance metrics tracking

### 3. **User Interface**
- Clean, intuitive control panel
- High-contrast colors for accessibility
- Real-time feedback through status messages
- Interactive grid editing
- Cross-version compatibility fix

### 4. **Error Handling**
- Graceful handling of different matplotlib versions
- Input validation for numeric fields
- Proper exception handling throughout

## Comparison: Greedy vs A*

| Aspect | Greedy Best-First | A* |
|--------|-------------------|-----|
| **Optimality** | ❌ Not guaranteed | ✅ Always optimal |
| **Speed** | ✅ Faster | ❌ Slower |
| **Memory Usage** | ✅ Lower | ❌ Higher |
| **Heuristic Use** | Only h(n) | g(n) + h(n) |
| **Best For** | Quick estimates | Precise navigation |

## Comparison: Heuristic Functions

| Aspect | Manhattan | Euclidean | Chebyshev |
|--------|-----------|-----------|-----------|
| **4-direction Grid** | ✅ Best | ⚠️ OK | ❌ Overestimates |
| **8-direction Grid** | ⚠️ OK | ✅ Good | ✅ Best |
| **Computation** | ✅ Fastest | ❌ Slowest | ✅ Fast |
| **Diagonal Handling** | ❌ Poor | ✅ Good | ✅ Perfect |

## Conclusion

This project successfully demonstrates:
1. **Informed search algorithms** in dynamic environments
2. **Real-time path re-planning** capabilities
3. **Interactive visualization** of search processes
4. **Practical trade-offs** between different algorithms and heuristics

The agent can navigate through changing environments, detect obstacles, and intelligently recalculate paths - mimicking real-world navigation scenarios where the environment is not static.

**Key Takeaway**: No single algorithm is perfect for all situations. Greedy search is faster but may fail, while A* is reliable but slower. The choice depends on whether you need speed or guaranteed optimality. Similarly, heuristic choice should match the movement model of your environment.
