import {
  WebSocketGateway,
  WebSocketServer,
  OnGatewayInit,
  OnGatewayConnection,
  OnGatewayDisconnect,
} from '@nestjs/websockets';
import { Server, Socket } from 'socket.io';
import { Injectable, Logger } from '@nestjs/common';
import { OnEvent } from '@nestjs/event-emitter';
import { OctreeService } from '../services/octree.service';
import { MqttService } from '../services/mqtt.service';

@Injectable()
@WebSocketGateway({
  cors: {
    origin: '*',
  },
  namespace: 'monitor',
})
export class MonitorGateway
  implements OnGatewayInit, OnGatewayConnection, OnGatewayDisconnect
{
  @WebSocketServer() server: Server;
  private readonly logger = new Logger(MonitorGateway.name);
  private broadcastInterval: NodeJS.Timeout | null = null;

  constructor(
    private octreeService: OctreeService,
    private mqttService: MqttService,
  ) {}

  afterInit(server: Server) {
    this.logger.log('Monitor WebSocket Gateway initialized');
    this.startStatsBroadcast();
  }

  handleConnection(client: Socket) {
    this.logger.log(`Client connected: ${client.id}`);
    this.sendStatsUpdate().catch((err) => {
      this.logger.error('Error sending initial stats:', err);
    });
  }

  handleDisconnect(client: Socket) {
    this.logger.log(`Client disconnected: ${client.id}`);
  }

  private startStatsBroadcast() {
    this.broadcastInterval = setInterval(() => {
      this.sendStatsUpdate().catch((err) => {
        this.logger.error('Error broadcasting stats:', err);
      });
    }, 1000);
  }

  private async sendStatsUpdate() {
    try {
      const stats = await this.octreeService.getStats();
      const drones = this.mqttService.getDroneStatuses();
      stats.activeDrones = this.mqttService.getActiveDroneCount();

      const mqttStats = this.mqttService.getStats();

      this.server.emit('stats.update', {
        stats,
        drones,
        mqttStats,
        timestamp: Date.now(),
      });
    } catch (error) {
      this.logger.error('Error in sendStatsUpdate:', error);
    }
  }

  @OnEvent('pointcloud.received')
  handlePointCloudReceived(payload: any) {
    this.server.emit('pointcloud.received', payload);
  }

  @OnEvent('drone.status')
  handleDroneStatus(status: any) {
    this.server.emit('drone.status', status);
  }

  @OnEvent('drone.disconnected')
  handleDroneDisconnected(status: any) {
    this.server.emit('drone.disconnected', status);
  }

  @OnEvent('pointcloud.failed')
  handlePointCloudFailed(payload: any) {
    this.server.emit('pointcloud.failed', payload);
    this.logger.warn(
      `Point cloud failed from drone ${payload.droneId}: ${payload.error?.message}`
    );
  }

  @OnEvent('trajectory.replanned')
  handleTrajectoryReplanned(trajectory: any) {
    this.server.emit('trajectory.replanned', trajectory);
    this.logger.log(
      `Trajectory replanned for drone ${trajectory.droneId}: ${trajectory.waypoints.length} waypoints`
    );
  }
}
