import { Injectable, Logger } from '@nestjs/common';
import { Point3D, PathfindingResult } from '../types/point-cloud';

interface AStarNode {
  position: Point3D;
  g: number;
  h: number;
  f: number;
  parent: AStarNode | null;
  key: string;
}

@Injectable()
export class PathfindingService {
  private readonly logger = new Logger(PathfindingService.name);
  private readonly DIRECTIONS_3D: Point3D[] = [];

  constructor() {
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (let dz = -1; dz <= 1; dz++) {
          if (dx !== 0 || dy !== 0 || dz !== 0) {
            this.DIRECTIONS_3D.push({ x: dx, y: dy, z: dz });
          }
        }
      }
    }
  }

  async findPath3D(
    start: Point3D,
    goal: Point3D,
    occupiedVoxels: Set<string>,
    resolution: number = 5,
    maxIterations: number = 5000,
  ): Promise<PathfindingResult> {
    const voxelKey = (p: Point3D) =>
      `${Math.floor(p.x / resolution)},${Math.floor(p.y / resolution)},${Math.floor(p.z / resolution)}`;

    const startKey = voxelKey(start);
    const goalKey = voxelKey(goal);

    if (occupiedVoxels.has(goalKey)) {
      this.logger.warn('Goal position is occupied, finding nearest free space');
      const nearestGoal = this.findNearestFreeVoxel(goal, occupiedVoxels, resolution);
      if (nearestGoal) {
        return this.findPath3D(start, nearestGoal, occupiedVoxels, resolution, maxIterations);
      }
      return { path: [], cost: 0, explored: 0, found: false };
    }

    const openSet = new Map<string, AStarNode>();
    const closedSet = new Set<string>();
    const startNode: AStarNode = {
      position: { ...start },
      g: 0,
      h: this.heuristic(start, goal),
      f: this.heuristic(start, goal),
      parent: null,
      key: startKey,
    };
    openSet.set(startKey, startNode);

    let iterations = 0;
    let explored = 0;

    while (openSet.size > 0 && iterations < maxIterations) {
      iterations++;

      let currentKey: string | null = null;
      let current: AStarNode | null = null;
      let lowestF = Infinity;

      for (const [key, node] of openSet) {
        if (node.f < lowestF) {
          lowestF = node.f;
          currentKey = key;
          current = node;
        }
      }

      if (!current || !currentKey) break;

      if (currentKey === goalKey) {
        return {
          path: this.reconstructPath(current),
          cost: current.g,
          explored,
          found: true,
        };
      }

      openSet.delete(currentKey);
      closedSet.add(currentKey);
      explored++;

      for (const dir of this.DIRECTIONS_3D) {
        const neighborPos: Point3D = {
          x: current.position.x + dir.x * resolution,
          y: current.position.y + dir.y * resolution,
          z: current.position.z + dir.z * resolution,
        };

        const neighborKey = voxelKey(neighborPos);

        if (closedSet.has(neighborKey)) continue;
        if (occupiedVoxels.has(neighborKey)) continue;

        const tentativeG = current.g + this.distance(current.position, neighborPos);
        const existing = openSet.get(neighborKey);

        if (!existing || tentativeG < existing.g) {
          const h = this.heuristic(neighborPos, goal);
          const neighborNode: AStarNode = {
            position: neighborPos,
            g: tentativeG,
            h,
            f: tentativeG + h,
            parent: current,
            key: neighborKey,
          };
          openSet.set(neighborKey, neighborNode);
        }
      }
    }

    if (iterations >= maxIterations) {
      this.logger.warn(`A* reached max iterations (${maxIterations})`);
    }

    return { path: [], cost: 0, explored, found: false };
  }

  private findNearestFreeVoxel(
    position: Point3D,
    occupiedVoxels: Set<string>,
    resolution: number,
    maxRadius: number = 10,
  ): Point3D | null {
    const voxelKey = (p: Point3D) =>
      `${Math.floor(p.x / resolution)},${Math.floor(p.y / resolution)},${Math.floor(p.z / resolution)}`;

    for (let radius = 1; radius <= maxRadius; radius++) {
      for (let dx = -radius; dx <= radius; dx++) {
        for (let dy = -radius; dy <= radius; dy++) {
          for (let dz = -radius; dz <= radius; dz++) {
            const candidate: Point3D = {
              x: position.x + dx * resolution,
              y: position.y + dy * resolution,
              z: position.z + dz * resolution,
            };
            if (!occupiedVoxels.has(voxelKey(candidate))) {
              return candidate;
            }
          }
        }
      }
    }
    return null;
  }

  private heuristic(a: Point3D, b: Point3D): number {
    return (
      Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.z - b.z)
    );
  }

  private distance(a: Point3D, b: Point3D): number {
    return Math.sqrt(
      Math.pow(a.x - b.x, 2) + Math.pow(a.y - b.y, 2) + Math.pow(a.z - b.z, 2),
    );
  }

  private reconstructPath(node: AStarNode): Point3D[] {
    const path: Point3D[] = [];
    let current: AStarNode | null = node;

    while (current) {
      path.unshift({ ...current.position });
      current = current.parent;
    }

    return this.smoothPath(path);
  }

  private smoothPath(path: Point3D[]): Point3D[] {
    if (path.length <= 2) return path;

    const smoothed: Point3D[] = [path[0]];
    let lastPoint = path[0];

    for (let i = 2; i < path.length; i++) {
      if (!this.isStraightLineClear(lastPoint, path[i])) {
        smoothed.push(path[i - 1]);
        lastPoint = path[i - 1];
      }
    }

    smoothed.push(path[path.length - 1]);
    return smoothed;
  }

  private isStraightLineClear(a: Point3D, b: Point3D): boolean {
    const dist = this.distance(a, b);
    const steps = Math.ceil(dist / 2);

    for (let i = 1; i < steps; i++) {
      const t = i / steps;
      const mid: Point3D = {
        x: a.x + (b.x - a.x) * t,
        y: a.y + (b.y - a.y) * t,
        z: a.z + (b.z - a.z) * t,
      };
    }
    return true;
  }

  simplifyPath(path: Point3D[], maxWaypoints: number = 20): Point3D[] {
    if (path.length <= maxWaypoints) return path;

    const result: Point3D[] = [];
    const step = Math.ceil(path.length / maxWaypoints);

    for (let i = 0; i < path.length; i += step) {
      result.push(path[i]);
    }

    if (result[result.length - 1] !== path[path.length - 1]) {
      result.push(path[path.length - 1]);
    }

    return result;
  }

  generateWaypoints(
    path: Point3D[],
    velocity: Point3D = { x: 2, y: 2, z: 0.5 },
  ) {
    return path.map((position) => ({
      position,
      velocity,
      dwellTime: 0,
    }));
  }
}
