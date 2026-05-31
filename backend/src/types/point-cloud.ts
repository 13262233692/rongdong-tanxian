export interface Point3D {
  x: number;
  y: number;
  z: number;
}

export interface PointCloudSlice {
  droneId: string;
  timestamp: number;
  sliceId: string;
  points: Point3D[];
  bounds: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    minZ: number;
    maxZ: number;
  };
  position: Point3D;
}

export interface DroneStatus {
  droneId: string;
  connected: boolean;
  lastSeen: number;
  position: Point3D;
  slicesSent: number;
  velocity: Point3D;
  isStuck: boolean;
  replanCount: number;
}

export interface FusionStats {
  totalPoints: number;
  totalSlices: number;
  activeDrones: number;
  octreeDepth: number;
  bounds: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    minZ: number;
    maxZ: number;
  };
}

export interface OctreeNode {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  minZ: number;
  maxZ: number;
  depth: number;
  points: Point3D[];
  children: OctreeNode[] | null;
}

export interface VoxelCell {
  x: number;
  y: number;
  z: number;
  occupancy: number;
}

export interface OccupancyGrid {
  resolution: number;
  cells: Map<string, VoxelCell>;
  bounds: {
    minX: number;
    maxX: number;
    minY: number;
    maxY: number;
    minZ: number;
    maxZ: number;
  };
}

export interface FrontierVoxel {
  position: Point3D;
  adjacentUnknownCount: number;
  distance: number;
}

export interface FlightWaypoint {
  position: Point3D;
  velocity: Point3D;
  dwellTime: number;
}

export interface ReplanTrajectory {
  droneId: string;
  trajectoryId: string;
  waypoints: FlightWaypoint[];
  reason: ReplanReason;
  timestamp: number;
  frontierTarget: Point3D;
}

export enum ReplanReason {
  DEAD_END = 'DEAD_END',
  LOW_EXPLORATION_RATE = 'LOW_EXPLORATION_RATE',
  MANUAL = 'MANUAL',
}

export interface DeadEndDetection {
  droneId: string;
  isStuck: boolean;
  reason: string;
  positionHistory: Point3D[];
  explorationRate: number;
  timestamp: number;
}

export interface AStarNode {
  position: Point3D;
  g: number;
  h: number;
  f: number;
  parent: AStarNode | null;
}

export interface PathfindingResult {
  path: Point3D[];
  cost: number;
  explored: number;
  found: boolean;
}
