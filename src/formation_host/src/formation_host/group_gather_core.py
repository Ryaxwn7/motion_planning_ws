"""Deterministic grouping and separated grid travel-time center selection."""
import heapq
import itertools
import math
import time
import numpy as np
from scipy.ndimage import distance_transform_edt


def partition(points, mode, sizes, count):
    points = np.asarray(points, dtype=float)
    n = len(points)
    if not np.isfinite(points).all() or n < 1:
        raise ValueError('Invalid robot positions')
    if mode == 'fixed_sizes':
        if n > 10: raise ValueError('Exact fixed-size grouping supports at most 10 robots')
        if not sizes or any(int(s) != s or s < 1 for s in sizes) or sum(sizes) != n:
            raise ValueError('group_sizes must be positive integers summing to robot count')
        best = [float('inf'), None]
        def visit(rest, groups, cost):
            if not rest:
                if cost < best[0]: best[:] = [cost, groups]
                return
            for subset in itertools.combinations(rest, sizes[len(groups)]):
                p = points[list(subset)]
                value = float(((p-p.mean(axis=0))**2).sum())
                if cost+value <= best[0]:
                    visit(tuple(i for i in rest if i not in subset), groups+[list(subset)], cost+value)
        visit(tuple(range(n)), [], 0.)
        return best[1]
    if mode != 'kmeans' or not 1 <= count <= n:
        raise ValueError('Use fixed_sizes or kmeans with 1 <= group_count <= robot count')
    centers = [points[0].copy()]
    for _ in range(1, count):
        distances = np.min([((points-c)**2).sum(axis=1) for c in centers], axis=0)
        centers.append(points[int(np.argmax(distances))].copy())
    centers = np.array(centers)
    previous = None
    for _ in range(100):
        labels = ((points[:, None]-centers)**2).sum(axis=2).argmin(axis=1)
        # Deterministically repair empty clusters, including coincident positions.
        for k in range(count):
            if not np.any(labels == k):
                eligible = [i for i in range(n) if np.sum(labels == labels[i]) > 1]
                donor = max(eligible, key=lambda i: (float(((points[i]-centers[labels[i]])**2).sum()), -i))
                labels[donor] = k
        if previous is not None and np.array_equal(previous, labels): break
        previous = labels.copy()
        centers = np.array([points[labels == k].mean(axis=0) for k in range(count)])
    return [np.where(labels == k)[0].tolist() for k in range(count)]


def separated_centers(grid, resolution, starts, groups, robot_radius, region_radius,
                      separation, speed, mission='fastest', timeout=20.):
    """Exact joint minimum over grid cells using 8-neighbor travel costs.

    Unknown/occupied cells are blocked. No diagonal corner cutting. Centers must
    have region clearance. Timeout fails without returning a partial solution.
    """
    if resolution <= 0 or speed <= 0 or robot_radius <= 0 or region_radius < robot_radius or separation <= 0:
        raise ValueError('Invalid geometry or speed')
    deadline = time.monotonic()+timeout
    def check():
        if time.monotonic() > deadline: raise ValueError('Center search timed out; no tasks dispatched')
    free = (grid >= 0) & (grid < 65)
    clearance = (distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]-math.sqrt(.5))*resolution
    traversable = free & (clearance > robot_radius)
    h,w = grid.shape
    fields = []
    for x,y in starts:
        check()
        if not (0 <= x < w and 0 <= y < h and traversable[y,x]):
            raise ValueError('Robot start is outside inflated free space')
        d = np.full((h,w), np.inf); d[y,x]=0.; queue=[(0.,x,y)]
        while queue:
            cost,x,y=heapq.heappop(queue)
            if cost != d[y,x]: continue
            if len(queue) % 256 == 0: check()
            for dx,dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:
                xx,yy=x+dx,y+dy
                if not (0 <= xx < w and 0 <= yy < h and traversable[yy,xx]): continue
                if dx and dy and not (traversable[y,xx] and traversable[yy,x]): continue
                val=cost+math.hypot(dx,dy)*resolution/speed
                if val < d[yy,xx]: d[yy,xx]=val; heapq.heappush(queue,(val,xx,yy))
        fields.append(d)
    if mission not in ('fastest','energy'): raise ValueError('mission must be fastest or energy')
    candidates=[]
    for group in groups:
        stack=np.array([fields[i] for i in group])
        costs=stack.max(axis=0) if mission=='fastest' else stack.mean(axis=0)
        valid=np.isfinite(costs) & (clearance > region_radius)
        yy,xx=np.where(valid)
        order=np.argsort(costs[yy,xx],kind='stable')
        if not len(order): raise ValueError('No reachable center with region clearance')
        candidates.append([(float(costs[yy[i],xx[i]]),int(xx[i]),int(yy[i])) for i in order])
    best=[float('inf'),None]
    lower=[sum(c[0][0] for c in candidates[k:]) for k in range(len(groups))]+[0.]
    def visit(k,chosen,total):
        check()
        if k==len(groups): best[:]=[total,list(chosen)]; return
        for cost,x,y in candidates[k]:
            check()
            if total+cost+lower[k+1] >= best[0]: break
            if all(math.hypot(x-a,y-b)*resolution >= separation for _,a,b in chosen):
                visit(k+1,chosen+[(cost,x,y)],total+cost)
    visit(0,[],0.)
    if best[1] is None: raise ValueError('No centers satisfy minimum separation')
    return best[1]
