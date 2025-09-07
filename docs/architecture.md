# RoboFest — Exploration & Mapping Architecture

This document explains the architecture, algorithm choices, and ideation for our **Path Discovery & Mapping Team**.

---

## 🎯 Responsibilities
- **Exploration algorithms**:  
  - Line-based (Left-hand rule)  
  - Wall-based (Flood Fill with 2D occupancy grid)  
- **Path Logging**: Save moves (L, R, S, Back) for analysis.  
- **Mapping**: Build either a graph of junctions or a 2D grid map.  
- **Incremental Updates**: Update maps as maze is explored.  
- **Visualisation**: ASCII visualiser for CLI, and later, web/GUI representation.  

---

## 🏗️ System Architecture


---

## 🔍 Algorithms

### 1. Line-Based (Left-Hand Rule)
- Idea: Always keep left hand touching a wall → ensures full exploration in a simply-connected maze.  
- We log each move (`L`, `R`, `S`, `B`).  
- From the log, we build a **junction graph**.  

### 2. Wall-Based (Flood Fill + A*)
- The maze is stored as a **2D array**:  
  - `1` = free path  
  - `0` = wall  
- Flood Fill (BFS) computes **distances from goal**.  
- A* (or Dijkstra) finds the **shortest path**.  
- Path is drawn on the grid with `S` (start), `G` (goal), `o` (path).  

---

## 🔮 Next Steps
- Export maps as **JSON** and make a **React or p5.js frontend** for visualization.  
- Add reinforcement learning (Q-learning) to improve decision making.  
- Port code to microcontroller C++ for physical robot use.  
