import { Injectable, Logger, OnModuleDestroy } from '@nestjs/common';
import { Point3D, OctreeNode, FusionStats, OccupancyGrid, VoxelCell } from '../types/point-cloud';
import { Mutex, AsyncQueue } from '../utils/mutex';

interface InsertTask {
  points: Point3D[];
  resolve: () => void;
  reject: (error: Error) => void;
}

@Injectable()
export class OctreeService implements OnModuleDestroy {
  private root: OctreeNode | null = null;
  private maxDepth: number = parseInt(process.env.OCTREE_MAX_DEPTH || '10');
  private minPointsPerNode: number = parseInt(process.env.OCTREE_MIN_POINTS || '10');
  private totalPoints: number = 0;
  private totalSlices: number = 0;
  private readonly logger = new Logger(OctreeService.name);

  private readonly writeMutex = new Mutex();
  private readonly readMutex = new Mutex();
  private readonly insertQueue: AsyncQueue<InsertTask>;
  private processingQueue = false;
  private queueProcessorPromise: Promise<void> | null = null;

  private readonly MAX_RETRIES = 3;
  private readonly QUEUE_BATCH_SIZE = 5;

  constructor() {
    this.initializeRoot();
    this.insertQueue = new AsyncQueue<InsertTask>();
    this.startQueueProcessor();
  }

  onModuleDestroy() {
    this.insertQueue.close();
    if (this.queueProcessorPromise) {
      this.queueProcessorPromise.catch((err) => {
        this.logger.error('Queue processor error during shutdown:', err);
      });
    }
  }

  private initializeRoot() {
    const size = 10000;
    this.root = this.createNode(-size, size, -size, size, -size, size, 0);
    this.totalPoints = 0;
    this.totalSlices = 0;
  }

  private startQueueProcessor() {
    this.processingQueue = true;
    this.queueProcessorPromise = this.processQueue();
  }

  private async processQueue() {
    while (this.processingQueue) {
      try {
        const batch: InsertTask[] = [];
        
        const firstTask = await this.insertQueue.pop();
        if (!firstTask) {
          break;
        }
        batch.push(firstTask);

        while (batch.length < this.QUEUE_BATCH_SIZE && !this.insertQueue.isEmpty()) {
          const nextTask = await this.insertQueue.pop();
          if (nextTask) {
            batch.push(nextTask);
          } else {
            break;
          }
        }

        if (batch.length > 0) {
          await this.processBatch(batch);
        }
      } catch (error) {
        this.logger.error('Error processing insert queue:', error);
      }
    }
  }

  private async processBatch(batch: InsertTask[]) {
    for (let attempt = 0; attempt < this.MAX_RETRIES; attempt++) {
      try {
        await this.writeMutex.runExclusive(() => {
          let pointsInserted = 0;
          
          for (const task of batch) {
            this.insertPointsInternal(task.points);
            pointsInserted += task.points.length;
          }
          
          this.totalSlices += batch.length;
          
          this.logger.debug(
            `Processed batch of ${batch.length} slices, ${pointsInserted} points inserted, ` +
            `queue size: ${this.insertQueue.size()}`
          );
        });

        for (const task of batch) {
          task.resolve();
        }
        return;
      } catch (error) {
        this.logger.warn(
          `Batch insert failed (attempt ${attempt + 1}/${this.MAX_RETRIES}):`,
          error
        );
        
        if (attempt === this.MAX_RETRIES - 1) {
          for (const task of batch) {
            task.reject(error as Error);
          }
          return;
        }
        
        await this.delay(100 * (attempt + 1));
      }
    }
  }

  private delay(ms: number): Promise<void> {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  private createNode(
    minX: number,
    maxX: number,
    minY: number,
    maxY: number,
    minZ: number,
    maxZ: number,
    depth: number,
  ): OctreeNode {
    return {
      minX,
      maxX,
      minY,
      maxY,
      minZ,
      maxZ,
      depth,
      points: [],
      children: null,
    };
  }

  private containsPoint(node: OctreeNode, point: Point3D): boolean {
    return (
      point.x >= node.minX &&
      point.x <= node.maxX &&
      point.y >= node.minY &&
      point.y <= node.maxY &&
      point.z >= node.minZ &&
      point.z <= node.maxZ
    );
  }

  private subdivideNode(node: OctreeNode) {
    if (!node || node.children !== null) {
      return;
    }

    const midX = (node.minX + node.maxX) / 2;
    const midY = (node.minY + node.maxY) / 2;
    const midZ = (node.minZ + node.maxZ) / 2;
    const newDepth = node.depth + 1;

    const newChildren: OctreeNode[] = [
      this.createNode(node.minX, midX, node.minY, midY, node.minZ, midZ, newDepth),
      this.createNode(midX, node.maxX, node.minY, midY, node.minZ, midZ, newDepth),
      this.createNode(node.minX, midX, midY, node.maxY, node.minZ, midZ, newDepth),
      this.createNode(midX, node.maxX, midY, node.maxY, node.minZ, midZ, newDepth),
      this.createNode(node.minX, midX, node.minY, midY, midZ, node.maxZ, newDepth),
      this.createNode(midX, node.maxX, node.minY, midY, midZ, node.maxZ, newDepth),
      this.createNode(node.minX, midX, midY, node.maxY, midZ, node.maxZ, newDepth),
      this.createNode(midX, node.maxX, midY, node.maxY, midZ, node.maxZ, newDepth),
    ];

    const pointsToRedistribute = [...node.points];

    node.children = newChildren;
    node.points = [];

    for (const point of pointsToRedistribute) {
      const inserted = this.tryInsertIntoChildren(node, point);
      if (!inserted) {
        this.logger.warn(
          `Point (${point.x}, ${point.y}, ${point.z}) could not be placed in any child node, ` +
          `node bounds: [${node.minX},${node.maxX}], [${node.minY},${node.maxY}], [${node.minZ},${node.maxZ}]`
        );
      }
    }
  }

  private tryInsertIntoChildren(node: OctreeNode, point: Point3D): boolean {
    if (!node.children) {
      return false;
    }

    for (const child of node.children) {
      if (this.containsPoint(child, point)) {
        this.insertPointUnsafe(child, point);
        return true;
      }
    }
    return false;
  }

  private insertIntoChildren(node: OctreeNode, point: Point3D): boolean {
    return this.tryInsertIntoChildren(node, point);
  }

  private insertPointUnsafe(node: OctreeNode, point: Point3D) {
    if (!node) {
      throw new Error('Cannot insert into null node');
    }

    if (node.children !== null) {
      if (!this.insertIntoChildren(node, point)) {
        this.logger.warn(
          `Point (${point.x}, ${point.y}, ${point.z}) not found in any child, ` +
          `adding to current node's points array`
        );
        if (node.points) {
          node.points.push(point);
        }
      }
      return;
    }

    if (!node.points) {
      node.points = [];
    }

    node.points.push(point);

    if (
      node.points.length > this.minPointsPerNode &&
      node.depth < this.maxDepth
    ) {
      try {
        this.subdivideNode(node);
      } catch (error) {
        this.logger.error('Error during node subdivision:', error);
      }
    }
  }

  private insertPoint(node: OctreeNode, point: Point3D) {
    this.insertPointUnsafe(node, point);
  }

  private insertPointsInternal(points: Point3D[]) {
    if (!this.root) {
      this.initializeRoot();
    }

    if (!this.root) {
      throw new Error('Octree root is null after initialization');
    }

    let inserted = 0;
    for (const point of points) {
      if (this.containsPoint(this.root, point)) {
        try {
          this.insertPoint(this.root, point);
          this.totalPoints++;
          inserted++;
        } catch (error) {
          this.logger.error(
            `Failed to insert point (${point.x}, ${point.y}, ${point.z}):`,
            error
          );
        }
      }
    }

    if (inserted < points.length) {
      this.logger.debug(
        `Inserted ${inserted}/${points.length} points, ` +
        `${points.length - inserted} points were outside root bounds`
      );
    }
  }

  async insert(points: Point3D[]): Promise<void> {
    return new Promise((resolve, reject) => {
      this.insertQueue.push({
        points,
        resolve,
        reject,
      });
    });
  }

  async insertSync(points: Point3D[]): Promise<void> {
    for (let attempt = 0; attempt < this.MAX_RETRIES; attempt++) {
      try {
        await this.writeMutex.runExclusive(() => {
          this.insertPointsInternal(points);
        });
        return;
      } catch (error) {
        this.logger.warn(
          `Sync insert failed (attempt ${attempt + 1}/${this.MAX_RETRIES}):`,
          error
        );
        
        if (attempt === this.MAX_RETRIES - 1) {
          throw error;
        }
        
        await this.delay(100 * (attempt + 1));
      }
    }
  }

  async getAllPoints(): Promise<Point3D[]> {
    return this.readMutex.runExclusive(() => {
      const points: Point3D[] = [];
      this.collectPoints(this.root, points);
      return points;
    });
  }

  private collectPoints(node: OctreeNode | null, points: Point3D[]) {
    if (!node) return;

    if (node.points && node.points.length > 0) {
      points.push(...node.points);
    }

    if (node.children) {
      for (const child of node.children) {
        this.collectPoints(child, points);
      }
    }
  }

  async getStats(): Promise<FusionStats> {
    return this.readMutex.runExclusive(async () => {
      const bounds = await this.getBoundsInternal();
      return {
        totalPoints: this.totalPoints,
        totalSlices: this.totalSlices,
        activeDrones: 0,
        octreeDepth: this.getTreeDepthInternal(),
        bounds,
      };
    });
  }

  private getBoundsInternal(): FusionStats['bounds'] {
    if (!this.root) {
      return { minX: 0, maxX: 0, minY: 0, maxY: 0, minZ: 0, maxZ: 0 };
    }

    const allPoints: Point3D[] = [];
    this.collectPoints(this.root, allPoints);
    
    if (allPoints.length === 0) {
      return { minX: 0, maxX: 0, minY: 0, maxY: 0, minZ: 0, maxZ: 0 };
    }

    let minX = Infinity,
      maxX = -Infinity,
      minY = Infinity,
      maxY = -Infinity,
      minZ = Infinity,
      maxZ = -Infinity;

    for (const p of allPoints) {
      minX = Math.min(minX, p.x);
      maxX = Math.max(maxX, p.x);
      minY = Math.min(minY, p.y);
      maxY = Math.max(maxY, p.y);
      minZ = Math.min(minZ, p.z);
      maxZ = Math.max(maxZ, p.z);
    }

    return { minX, maxX, minY, maxY, minZ, maxZ };
  }

  private getTreeDepthInternal(): number {
    return this.getNodeDepth(this.root);
  }

  private getNodeDepth(node: OctreeNode | null): number {
    if (!node) return 0;
    if (!node.children) return node.depth + 1;

    let maxDepth = 0;
    for (const child of node.children) {
      maxDepth = Math.max(maxDepth, this.getNodeDepth(child));
    }
    return maxDepth;
  }

  async reset(): Promise<void> {
    await this.writeMutex.runExclusive(() => {
      this.logger.log('Resetting octree...');
      this.initializeRoot();
      this.logger.log('Octree reset complete');
    });
  }

  async exportPLY(): Promise<string> {
    const points = await this.getAllPoints();
    
    let header = `ply
format ascii 1.0
element vertex ${points.length}
property float x
property float y
property float z
end_header
`;

    const body = points
      .map((p) => `${p.x.toFixed(3)} ${p.y.toFixed(3)} ${p.z.toFixed(3)}`)
      .join('\n');
    
    return header + body;
  }

  async exportJSON(): Promise<string> {
    const [points, stats] = await Promise.all([
      this.getAllPoints(),
      this.getStats(),
    ]);

    return JSON.stringify(
      {
        points,
        stats,
      },
      null,
      2
    );
  }

  getQueueSize(): number {
    return this.insertQueue.size();
  }

  async buildOccupancyGrid(resolution: number = 5): Promise<OccupancyGrid> {
    return this.readMutex.runExclusive(() => {
      const cells = new Map<string, VoxelCell>();
      const points: Point3D[] = [];
      this.collectPoints(this.root, points);

      const bounds = this.getBoundsInternal();

      const pointMap = new Map<string, number>();
      for (const p of points) {
        const key = this.voxelKey(p, resolution);
        pointMap.set(key, (pointMap.get(key) || 0) + 1);
      }

      const maxPointsPerVoxel = Math.max(1, ...Array.from(pointMap.values()));

      for (const [key, count] of pointMap) {
        const [x, y, z] = key.split(',').map(Number);
        cells.set(key, {
          x,
          y,
          z,
          occupancy: Math.min(1, count / maxPointsPerVoxel),
        });
      }

      return {
        resolution,
        cells,
        bounds,
      };
    });
  }

  private voxelKey(p: Point3D, resolution: number): string {
    const vx = Math.floor(p.x / resolution) * resolution;
    const vy = Math.floor(p.y / resolution) * resolution;
    const vz = Math.floor(p.z / resolution) * resolution;
    return `${vx},${vy},${vz}`;
  }

  async getOccupiedVoxels(resolution: number = 5): Promise<Point3D[]> {
    const grid = await this.buildOccupancyGrid(resolution);
    return Array.from(grid.cells.values())
      .filter((c) => c.occupancy > 0.3)
      .map((c) => ({ x: c.x, y: c.y, z: c.z }));
  }
}
