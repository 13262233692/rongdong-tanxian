import { Injectable, Logger, OnModuleInit, OnModuleDestroy } from '@nestjs/common';
import { EventEmitter2, OnEvent } from '@nestjs/event-emitter';
import { v4 as uuidv4 } from 'uuid';
import {
  Point3D,
  DroneStatus,
  DeadEndDetection,
  ReplanTrajectory,
  FlightWaypoint,
  ReplanReason,
} from '../types/point-cloud';
import { OctreeService } from './octree.service';
import { PathfindingService } from './pathfinding.service';
import { FrontierService } from './frontier.service';

interface DroneHistory {
  droneId: string;
  positions: Point3D[];
  timestamps: number[];
  sliceCounts: number[];
  lastFrontierTarget: Point3D | null;
}

@Injectable()
export class ReplannerService implements OnModuleInit, OnModuleDestroy {
  private readonly logger = new Logger(ReplannerService.name);
  private readonly droneHistories = new Map<string, DroneHistory>();
  private readonly replanCount = new Map<string, number>();
  private checkInterval: NodeJS.Timeout | null = null;

  private readonly HISTORY_WINDOW = 30;
  private readonly STUCK_DISTANCE_THRESHOLD = 15;
  private readonly STUCK_TIME_THRESHOLD = 30000;
  private readonly LOW_EXPLORATION_THRESHOLD = 5;
  private readonly CHECK_INTERVAL = 5000;

  constructor(
    private eventEmitter: EventEmitter2,
    private octreeService: OctreeService,
    private pathfindingService: PathfindingService,
    private frontierService: FrontierService,
  ) {}

  onModuleInit() {
    this.startDeadEndDetection();
  }

  onModuleDestroy() {
    if (this.checkInterval) {
      clearInterval(this.checkInterval);
    }
  }

  private startDeadEndDetection() {
    this.checkInterval = setInterval(() => {
      this.checkForStuckDrones().catch((err) => {
        this.logger.error('Error checking for stuck drones:', err);
      });
    }, this.CHECK_INTERVAL);
  }

  @OnEvent('drone.status')
  handleDroneStatus(status: DroneStatus) {
    this.updateDroneHistory(status);
  }

  @OnEvent('pointcloud.received')
  handlePointCloudReceived(payload: { droneId: string; slice: any }) {
    const history = this.droneHistories.get(payload.droneId);
    if (history && history.sliceCounts.length > 0) {
      history.sliceCounts[history.sliceCounts.length - 1]++;
    }
  }

  private updateDroneHistory(status: DroneStatus) {
    let history = this.droneHistories.get(status.droneId);

    if (!history) {
      history = {
        droneId: status.droneId,
        positions: [],
        timestamps: [],
        sliceCounts: [],
        lastFrontierTarget: null,
      };
      this.droneHistories.set(status.droneId, history);
    }

    history.positions.push({ ...status.position });
    history.timestamps.push(Date.now());
    history.sliceCounts.push(0);

    if (history.positions.length > this.HISTORY_WINDOW) {
      history.positions.shift();
      history.timestamps.shift();
      history.sliceCounts.shift();
    }
  }

  async checkForStuckDrones(): Promise<DeadEndDetection[]> {
    const results: DeadEndDetection[] = [];
    const droneStatuses = this.getDroneStatusesFromHistories();

    for (const [droneId, history] of this.droneHistories) {
      const detection = this.detectDeadEnd(droneId, history);
      if (detection.isStuck) {
        this.logger.warn(
          `Drone ${droneId} detected as stuck: ${detection.reason}`,
        );

        try {
          const trajectory = await this.replanPathForDrone(
            droneId,
            history,
            droneStatuses,
          );

          if (trajectory) {
            this.eventEmitter.emit('trajectory.replanned', trajectory);
            detection.reason = `${detection.reason}, replanned successfully`;
          } else {
            detection.reason = `${detection.reason}, no valid path found`;
          }
        } catch (error) {
          this.logger.error(`Failed to replan for drone ${droneId}:`, error);
          detection.reason = `${detection.reason}, replan failed`;
        }

        results.push(detection);
      }
    }

    return results;
  }

  private detectDeadEnd(droneId: string, history: DroneHistory): DeadEndDetection {
    const now = Date.now();

    if (history.positions.length < 5) {
      return {
        droneId,
        isStuck: false,
        reason: 'Insufficient history',
        positionHistory: history.positions,
        explorationRate: 0,
        timestamp: now,
      };
    }

    const earliestIdx = 0;
    const latestIdx = history.positions.length - 1;

    const totalDistance = this.calculateTotalDistance(history.positions);
    const netDistance = this.distance(
      history.positions[earliestIdx],
      history.positions[latestIdx],
    );

    const timeElapsed = now - history.timestamps[earliestIdx];
    const totalSlices = history.sliceCounts.reduce((a, b) => a + b, 0);
    const explorationRate = timeElapsed > 0 ? totalSlices / (timeElapsed / 1000) : 0;

    if (
      netDistance < this.STUCK_DISTANCE_THRESHOLD &&
      timeElapsed > this.STUCK_TIME_THRESHOLD
    ) {
      return {
        droneId,
        isStuck: true,
        reason: `Minimal movement in area (${netDistance.toFixed(1)}m in ${(timeElapsed / 1000).toFixed(0)}s)`,
        positionHistory: [...history.positions],
        explorationRate,
        timestamp: now,
      };
    }

    if (
      explorationRate < this.LOW_EXPLORATION_THRESHOLD &&
      timeElapsed > this.STUCK_TIME_THRESHOLD
    ) {
      return {
        droneId,
        isStuck: true,
        reason: `Low exploration rate (${explorationRate.toFixed(1)} slices/s)`,
        positionHistory: [...history.positions],
        explorationRate,
        timestamp: now,
      };
    }

    if (totalDistance > 0 && netDistance / totalDistance < 0.1) {
      return {
        droneId,
        isStuck: true,
        reason: `Circular movement pattern`,
        positionHistory: [...history.positions],
        explorationRate,
        timestamp: now,
      };
    }

    return {
      droneId,
      isStuck: false,
      reason: 'Normal operation',
      positionHistory: history.positions,
      explorationRate,
      timestamp: now,
    };
  }

  private async replanPathForDrone(
    droneId: string,
    history: DroneHistory,
    droneStatuses: Map<string, Point3D>,
  ): Promise<ReplanTrajectory | null> {
    const currentPosition =
      history.positions[history.positions.length - 1] || { x: 0, y: 0, z: 50 };

    const resolution = 5;
    const grid = await this.octreeService.buildOccupancyGrid(resolution);

    const occupiedSet = new Set<string>();
    for (const [key, cell] of grid.cells) {
      if (cell.occupancy > 0.3) {
        occupiedSet.add(key);
      }
    }

    const frontiers = await this.frontierService.detectFrontiers(
      grid,
      droneStatuses,
    );

    if (frontiers.length === 0) {
      this.logger.warn(`No frontiers found for drone ${droneId}`);
      return null;
    }

    const rankedFrontiers = this.frontierService.rankFrontiers(
      frontiers,
      currentPosition,
    );

    const voxelKey = (p: Point3D) =>
      `${Math.floor(p.x / resolution)},${Math.floor(p.y / resolution)},${Math.floor(p.z / resolution)}`;

    let bestFrontier = null;
    let bestPath: Point3D[] = [];

    for (const frontier of rankedFrontiers.slice(0, 10)) {
      const targetKey = voxelKey(frontier.position);
      if (!occupiedSet.has(targetKey)) {
        const pathResult = await this.pathfindingService.findPath3D(
          currentPosition,
          frontier.position,
          occupiedSet,
          resolution,
        );

        if (pathResult.found && pathResult.path.length > 0) {
          bestFrontier = frontier;
          bestPath = pathResult.path;
          break;
        }
      }
    }

    if (!bestFrontier || bestPath.length === 0) {
      this.logger.warn(`No valid path found for drone ${droneId}`);
      return null;
    }

    const simplifiedPath = this.pathfindingService.simplifyPath(bestPath, 15);
    const waypoints = this.pathfindingService.generateWaypoints(simplifiedPath);

    const count = (this.replanCount.get(droneId) || 0) + 1;
    this.replanCount.set(droneId, count);

    const trajectory: ReplanTrajectory = {
      droneId,
      trajectoryId: uuidv4(),
      waypoints,
      reason: ReplanReason.DEAD_END,
      timestamp: Date.now(),
      frontierTarget: bestFrontier.position,
    };

    history.lastFrontierTarget = bestFrontier.position;

    this.logger.log(
      `Replanned trajectory for drone ${droneId}: ${simplifiedPath.length} waypoints to frontier at (${bestFrontier.position.x.toFixed(1)}, ${bestFrontier.position.y.toFixed(1)}, ${bestFrontier.position.z.toFixed(1)})`,
    );

    return trajectory;
  }

  private calculateTotalDistance(positions: Point3D[]): number {
    let total = 0;
    for (let i = 1; i < positions.length; i++) {
      total += this.distance(positions[i - 1], positions[i]);
    }
    return total;
  }

  private distance(a: Point3D, b: Point3D): number {
    return Math.sqrt(
      Math.pow(a.x - b.x, 2) + Math.pow(a.y - b.y, 2) + Math.pow(a.z - b.z, 2),
    );
  }

  private getDroneStatusesFromHistories(): Map<string, Point3D> {
    const result = new Map<string, Point3D>();
    for (const [droneId, history] of this.droneHistories) {
      if (history.positions.length > 0) {
        result.set(droneId, history.positions[history.positions.length - 1]);
      }
    }
    return result;
  }

  getReplanCount(droneId: string): number {
    return this.replanCount.get(droneId) || 0;
  }

  getDroneHistory(droneId: string): DroneHistory | undefined {
    return this.droneHistories.get(droneId);
  }

  async manualReplan(droneId: string): Promise<ReplanTrajectory | null> {
    const history = this.droneHistories.get(droneId);
    if (!history) {
      this.logger.warn(`No history for drone ${droneId}`);
      return null;
    }

    const droneStatuses = this.getDroneStatusesFromHistories();
    return this.replanPathForDrone(droneId, history, droneStatuses);
  }

  async getFrontiers(): Promise<any[]> {
    const resolution = 5;
    const grid = await this.octreeService.buildOccupancyGrid(resolution);
    const droneStatuses = this.getDroneStatusesFromHistories();
    const frontiers = await this.frontierService.detectFrontiers(
      grid,
      droneStatuses,
    );

    return frontiers.map((f) => ({
      position: f.position,
      adjacentUnknownCount: f.adjacentUnknownCount,
      distance: f.distance,
    }));
  }
}
