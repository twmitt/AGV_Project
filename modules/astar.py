from heapq import heappop, heappush
from itertools import count
import csv
from pathlib import Path


def astar_plan(grid, start, goal, output_csv=None):
    """4-neighbor A*. grid[y][x]: 0 free, nonzero blocked. Return [(x,y),...], or []."""
    if not grid or not grid[0]:
        return []
    height, width = len(grid), len(grid[0])
    if any(len(row) != width for row in grid):
        raise ValueError("grid must be rectangular")
    def valid(p):
        x, y = p
        return 0 <= x < width and 0 <= y < height and grid[y][x] == 0
    if not valid(start) or not valid(goal):
        return []
    serial = count()
    frontier = [(abs(start[0]-goal[0])+abs(start[1]-goal[1]), 0, next(serial), start)]
    cost, parent = {start: 0}, {start: None}
    while frontier:
        _, g, _, cur = heappop(frontier)
        if g != cost.get(cur):
            continue
        if cur == goal:
            path=[]
            while cur is not None:
                path.append(cur); cur=parent[cur]
            path.reverse()
            if output_csv:
                path_file=Path(output_csv); path_file.parent.mkdir(parents=True, exist_ok=True)
                with path_file.open('w', newline='', encoding='utf-8') as f:
                    w=csv.writer(f); w.writerow(['step','x','y']); w.writerows((i,x,y) for i,(x,y) in enumerate(path))
            return path
        x,y=cur
        for nxt in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
            if valid(nxt) and g+1 < cost.get(nxt, float('inf')):
                cost[nxt]=g+1; parent[nxt]=cur
                h=abs(nxt[0]-goal[0])+abs(nxt[1]-goal[1])
                heappush(frontier,(g+1+h,g+1,next(serial),nxt))
    return []

if __name__ == '__main__':
    grid=[[0]*20 for _ in range(20)]
    for y in range(3,16): grid[y][9]=1
    grid[10][9]=0
    p=astar_plan(grid,(1,1),(18,18),Path(__file__).parents[1]/'outputs'/'path.csv')
    print(f'path cells: {len(p)}; saved outputs/path.csv')
