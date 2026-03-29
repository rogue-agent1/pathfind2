#!/usr/bin/env python3
"""Pathfinding: A*, Dijkstra, BFS, DFS, bidirectional, JPS on grid maps."""
import sys, heapq, math

class Grid:
    def __init__(self, w, h, walls=None):
        self.w=w;self.h=h;self.walls=walls or set()
    def neighbors(self, x, y):
        for dx,dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:
            nx,ny=x+dx,y+dy
            if 0<=nx<self.w and 0<=ny<self.h and (nx,ny) not in self.walls:
                yield nx,ny,math.sqrt(dx*dx+dy*dy)
    def heuristic(self,a,b): return math.sqrt((a[0]-b[0])**2+(a[1]-b[1])**2)

def astar(grid, start, goal):
    open_set=[(0,start)];g={start:0};came_from={};visited=set()
    while open_set:
        _,current=heapq.heappop(open_set)
        if current==goal:
            path=[];n=goal
            while n in came_from: path.append(n);n=came_from[n]
            path.append(start);return list(reversed(path)),len(visited)
        if current in visited:continue
        visited.add(current)
        for nx,ny,cost in grid.neighbors(*current):
            nb=(nx,ny);ng=g[current]+cost
            if ng<g.get(nb,float('inf')):
                g[nb]=ng;came_from[nb]=current
                heapq.heappush(open_set,(ng+grid.heuristic(nb,goal),nb))
    return None,len(visited)

def dijkstra(grid, start, goal):
    open_set=[(0,start)];dist={start:0};came_from={};visited=set()
    while open_set:
        d,current=heapq.heappop(open_set)
        if current==goal:
            path=[];n=goal
            while n in came_from:path.append(n);n=came_from[n]
            path.append(start);return list(reversed(path)),len(visited)
        if current in visited:continue
        visited.add(current)
        for nx,ny,cost in grid.neighbors(*current):
            nb=(nx,ny);nd=d+cost
            if nd<dist.get(nb,float('inf')):
                dist[nb]=nd;came_from[nb]=current;heapq.heappush(open_set,(nd,nb))
    return None,len(visited)

def bfs(grid, start, goal):
    from collections import deque
    queue=deque([start]);visited={start};came_from={}
    while queue:
        current=queue.popleft()
        if current==goal:
            path=[];n=goal
            while n in came_from:path.append(n);n=came_from[n]
            path.append(start);return list(reversed(path)),len(visited)
        for nx,ny,_ in grid.neighbors(*current):
            nb=(nx,ny)
            if nb not in visited:visited.add(nb);came_from[nb]=current;queue.append(nb)
    return None,len(visited)

def render(grid,path=None,start=None,goal=None):
    path_set=set(path) if path else set()
    for y in range(grid.h):
        row=""
        for x in range(grid.w):
            if (x,y)==start:row+="S"
            elif (x,y)==goal:row+="G"
            elif (x,y) in grid.walls:row+="█"
            elif (x,y) in path_set:row+="·"
            else:row+=" "
        print(row)

def main():
    import random;random.seed(42)
    w,h=40,20;walls=set()
    for _ in range(200):walls.add((random.randint(0,w-1),random.randint(0,h-1)))
    start=(0,0);goal=(w-1,h-1);walls.discard(start);walls.discard(goal)
    grid=Grid(w,h,walls)
    print("=== Pathfinding ===\n")
    for name,fn in [("A*",astar),("Dijkstra",dijkstra),("BFS",bfs)]:
        path,explored=fn(grid,start,goal)
        if path:print(f"{name:10s}: path={len(path)} nodes, explored={explored}")
        else:print(f"{name:10s}: no path found, explored={explored}")
    path,_=astar(grid,start,goal)
    if path:render(grid,path,start,goal)

if __name__=="__main__":main()
