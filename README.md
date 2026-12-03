# Syntecxhub_Maze_Solver_AStar
Syntecxhub AI Internship – Project 1: Maze Solver using A* Search.

## Features
- Maze/grid with start (`S`), goal (`G`), walls (`#`); each open cell is a graph node
- A* search with Manhattan or Euclidean heuristic
- Returns the shortest path and handles unreachable goals
- Console visualisation (`o` = explored, `*` = path) and optional matplotlib plot

## Run
```bash
python maze_solver.py                              # demo mazes
python maze_solver.py maze.txt --heuristic euclidean --plot
```
Python 3.8+. `matplotlib` is only needed for `--plot`.
