import { Controller, Get, Header, Res, Post, HttpException, HttpStatus, Param, Body } from '@nestjs/common';
import { Response } from 'express';
import { OctreeService } from '../services/octree.service';
import { MqttService } from '../services/mqtt.service';
import { ReplannerService } from '../services/replanner.service';
import { PathfindingService } from '../services/pathfinding.service';
import { Point3D } from '../types/point-cloud';

@Controller('api/pointcloud')
export class PointCloudController {
  constructor(
    private octreeService: OctreeService,
    private mqttService: MqttService,
    private replannerService: ReplannerService,
    private pathfindingService: PathfindingService,
  ) {}

  @Get('stats')
  async getStats() {
    try {
      const stats = await this.octreeService.getStats();
      stats.activeDrones = this.mqttService.getActiveDroneCount();
      return stats;
    } catch (error) {
      throw new HttpException(
        'Failed to get stats',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Get('drones')
  getDrones() {
    return this.mqttService.getDroneStatuses();
  }

  @Get('mqtt-stats')
  getMqttStats() {
    return this.mqttService.getStats();
  }

  @Get('queue-stats')
  getQueueStats() {
    return {
      mqttQueueSize: this.mqttService.getQueueSize(),
      octreeQueueSize: this.octreeService.getQueueSize(),
    };
  }

  @Get('frontiers')
  async getFrontiers() {
    try {
      return await this.replannerService.getFrontiers();
    } catch (error) {
      throw new HttpException(
        'Failed to get frontiers',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Post('replan/:droneId')
  async manualReplan(@Param('droneId') droneId: string) {
    try {
      const trajectory = await this.replannerService.manualReplan(droneId);
      if (!trajectory) {
        throw new HttpException(
          'Failed to generate trajectory',
          HttpStatus.NOT_FOUND
        );
      }
      return trajectory;
    } catch (error) {
      if (error instanceof HttpException) {
        throw error;
      }
      throw new HttpException(
        'Failed to replan',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Post('path')
  async findPath(
    @Body() body: { start: Point3D; goal: Point3D; resolution?: number }
  ) {
    try {
      const resolution = body.resolution || 5;
      const occupiedVoxels = await this.octreeService.getOccupiedVoxels(resolution);
      const occupiedSet = new Set(
        occupiedVoxels.map((p) => `${p.x},${p.y},${p.z}`)
      );

      const result = await this.pathfindingService.findPath3D(
        body.start,
        body.goal,
        occupiedSet,
        resolution
      );

      return result;
    } catch (error) {
      throw new HttpException(
        'Failed to find path',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Get('deadend-check')
  async checkDeadEnds() {
    try {
      return await this.replannerService.checkForStuckDrones();
    } catch (error) {
      throw new HttpException(
        'Failed to check dead ends',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Get('download/ply')
  @Header('Content-Type', 'application/octet-stream')
  @Header('Content-Disposition', 'attachment; filename="pointcloud.ply"')
  async downloadPLY(@Res() res: Response) {
    try {
      const plyData = await this.octreeService.exportPLY();
      res.send(plyData);
    } catch (error) {
      throw new HttpException(
        'Failed to export PLY',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Get('download/json')
  @Header('Content-Type', 'application/json')
  @Header('Content-Disposition', 'attachment; filename="pointcloud.json"')
  async downloadJSON(@Res() res: Response) {
    try {
      const jsonData = await this.octreeService.exportJSON();
      res.send(jsonData);
    } catch (error) {
      throw new HttpException(
        'Failed to export JSON',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Get('preview')
  async getPreview() {
    try {
      const points = await this.octreeService.getAllPoints();
      const sampleRate = Math.max(1, Math.floor(points.length / 10000));
      const sampledPoints = points.filter((_, i) => i % sampleRate === 0);
      return {
        points: sampledPoints,
        totalPoints: points.length,
        sampleRate,
      };
    } catch (error) {
      throw new HttpException(
        'Failed to get preview',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }

  @Post('reset')
  async reset() {
    try {
      await this.octreeService.reset();
      return { success: true, message: 'Point cloud data reset successfully' };
    } catch (error) {
      throw new HttpException(
        'Failed to reset',
        HttpStatus.INTERNAL_SERVER_ERROR
      );
    }
  }
}
