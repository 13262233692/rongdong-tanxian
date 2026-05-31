import { Injectable, Logger } from '@nestjs/common';
import { Point3D, FrontierVoxel, OccupancyGrid } from '../types/point-cloud';

@Injectable()
export class FrontierService {
  private readonly logger = new Logger(FrontierService.name);
  private readonly NEIGHBOR_OFFSETS: Point3D[] = [];

  constructor() {
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (let dz = -1; dz <= 1; dz++) {
          if (dx !== 0 || dy !== 0 || dz !== 0) {
            this.NEIGHBOR_OFFSETS.push({ x: dx, y: dy, z: dz });
          }
        }
      }
    }
  }

  async detectFrontiers(
    grid: OccupancyGrid,
    dronePositions: Map<string, Point3D>,
    minFrontierSize: number = 3,
  ): Promise<FrontierVoxel[]> {
    const { resolution, cells, bounds } = grid;
    const frontiers: Map<string, FrontierVoxel> = new Map();

    const occupiedSet = new Set<string>();
    const freeSet = new Set<string>();

    for (const [key, cell] of cells) {
      if (cell.occupancy > 0.5) {
        occupiedSet.add(key);
      } else if (cell.occupancy > 0.05) {
        freeSet.add(key);
      }
    }

    for (const [key, cell] of cells) {
      if (cell.occupancy > 0.05 && cell.occupancy <= 0.5) {
        const [cx, cy, cz] = key.split(',').map(Number);
        const unknownNeighborCount = this.countUnknownNeighbors(
          cx,
          cy,
          cz,
          resolution,
          occupiedSet,
          freeSet,
        );

        if (unknownNeighborCount >= 2) {
          const minDistance = this.getMinDistanceToDrones(
            { x: cx, y: cy, z: cz },
            dronePositions,
          );

          frontiers.set(key, {
            position: { x: cx, y: cy, z: cz },
            adjacentUnknownCount: unknownNeighborCount,
            distance: minDistance,
          });
        }
      }
    }

    const clusteredFrontiers = this.clusterFrontiers(
      Array.from(frontiers.values()),
      resolution,
      minFrontierSize,
    );

    this.logger.log(
      `Detected ${clusteredFrontiers.length} frontier voxels from ${frontiers.size} candidates`,
    );

    return clusteredFrontiers;
  }

  private countUnknownNeighbors(
    cx: number,
    cy: number,
    cz: number,
    resolution: number,
    occupiedSet: Set<string>,
    freeSet: Set<string>,
  ): number {
    let unknownCount = 0;

    for (const offset of this.NEIGHBOR_OFFSETS) {
      const nx = cx + offset.x * resolution;
      const ny = cy + offset.y * resolution;
      const nz = cz + offset.z * resolution;
      const nKey = `${nx},${ny},${nz}`;

      if (!occupiedSet.has(nKey) && !freeSet.has(nKey)) {
        unknownCount++;
      }
    }

    return unknownCount;
  }

  private getMinDistanceToDrones(
    position: Point3D,
    dronePositions: Map<string, Point3D>,
  ): number {
    let minDist = Infinity;

    for (const dronePos of dronePositions.values()) {
      const dist = this.distance(position, dronePos);
      minDist = Math.min(minDist, dist);
    }

    return minDist === Infinity ? 0 : minDist;
  }

  private distance(a: Point3D, b: Point3D): number {
    return Math.sqrt(
      Math.pow(a.x - b.x, 2) + Math.pow(a.y - b.y, 2) + Math.pow(a.z - b.z, 2),
    );
  }

  private clusterFrontiers(
    frontiers: FrontierVoxel[],
    resolution: number,
    minClusterSize: number,
  ): FrontierVoxel[] {
    if (frontiers.length < minClusterSize) return frontiers;

    const visited = new Set<string>();
    const clusters: FrontierVoxel[][] = [];

    for (const frontier of frontiers) {
      const key = `${frontier.position.x},${frontier.position.y},${frontier.position.z}`;
      if (visited.has(key)) continue;

      const cluster: FrontierVoxel[] = [];
      const queue: FrontierVoxel[] = [frontier];

      while (queue.length > 0) {
        const current = queue.shift()!;
        const currentKey = `${current.position.x},${current.position.y},${current.position.z}`;

        if (visited.has(currentKey)) continue;
        visited.add(currentKey);
        cluster.push(current);

        for (const other of frontiers) {
          const otherKey = `${other.position.x},${other.position.y},${other.position.z}`;
          if (visited.has(otherKey)) continue;

          const dist = this.distance(current.position, other.position);
          if (dist <= resolution * 2) {
            queue.push(other);
          }
        }
      }

      if (cluster.length >= minClusterSize) {
        clusters.push(cluster);
      }
    }

    const result: FrontierVoxel[] = [];
    for (const cluster of clusters) {
      const centroid = this.getClusterCentroid(cluster);
      const totalUnknownCount = cluster.reduce(
        (sum, f) => sum + f.adjacentUnknownCount,
        0,
      );
      const avgDistance =
        cluster.reduce((sum, f) => sum + f.distance, 0) / cluster.length;

      result.push({
        position: centroid,
        adjacentUnknownCount: totalUnknownCount,
        distance: avgDistance,
      });
    }

    return result;
  }

  private getClusterCentroid(cluster: FrontierVoxel[]): Point3D {
    const sum = cluster.reduce(
      (acc, f) => ({
        x: acc.x + f.position.x,
        y: acc.y + f.position.y,
        z: acc.z + f.position.z,
      }),
      { x: 0, y: 0, z: 0 },
    );

    return {
      x: sum.x / cluster.length,
      y: sum.y / cluster.length,
      z: sum.z / cluster.length,
    };
  }

  selectBestFrontier(
    frontiers: FrontierVoxel[],
    dronePosition: Point3D,
    explorationWeight: number = 0.6,
    distanceWeight: number = 0.4,
  ): FrontierVoxel | null {
    if (frontiers.length === 0) return null;

    let bestScore = -Infinity;
    let bestFrontier: FrontierVoxel | null = null;

    for (const frontier of frontiers) {
      const explorationScore = Math.min(1, frontier.adjacentUnknownCount / 20);
      const distance = this.distance(frontier.position, dronePosition);
      const distanceScore = Math.max(0, 1 - distance / 500);

      const score =
        explorationWeight * explorationScore + distanceWeight * distanceScore;

      if (score > bestScore) {
        bestScore = score;
        bestFrontier = frontier;
      }
    }

    return bestFrontier;
  }

  rankFrontiers(
    frontiers: FrontierVoxel[],
    dronePosition: Point3D,
    explorationWeight: number = 0.6,
    distanceWeight: number = 0.4,
  ): FrontierVoxel[] {
    return frontiers
      .map((frontier) => {
        const explorationScore = Math.min(1, frontier.adjacentUnknownCount / 20);
        const distance = this.distance(frontier.position, dronePosition);
        const distanceScore = Math.max(0, 1 - distance / 500);
        const score =
          explorationWeight * explorationScore +
          distanceWeight * distanceScore;

        return { ...frontier, score };
      })
      .sort((a, b) => (b as any).score - (a as any).score);
  }
}
