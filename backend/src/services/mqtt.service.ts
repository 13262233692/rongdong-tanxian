import { Injectable, OnModuleInit, OnModuleDestroy, Logger } from '@nestjs/common';
import { EventEmitter2, OnEvent } from '@nestjs/event-emitter';
import * as mqtt from 'mqtt';
import { PointCloudSlice, DroneStatus, ReplanTrajectory } from '../types/point-cloud';
import { OctreeService } from './octree.service';
import { AsyncQueue } from '../utils/mutex';

interface PointCloudTask {
  droneId: string;
  payload: PointCloudSlice;
  retryCount: number;
}

@Injectable()
export class MqttService implements OnModuleInit, OnModuleDestroy {
  private client: mqtt.MqttClient;
  private readonly logger = new Logger(MqttService.name);
  private droneStatuses = new Map<string, DroneStatus>();
  
  private readonly insertQueue: AsyncQueue<PointCloudTask>;
  private readonly MAX_RETRIES = 5;
  private processingQueue = false;
  private queueProcessorPromise: Promise<void> | null = null;

  private readonly stats = {
    totalMessages: 0,
    totalErrors: 0,
    totalRetries: 0,
    lastMessageTime: 0,
  };

  constructor(
    private eventEmitter: EventEmitter2,
    private octreeService: OctreeService,
  ) {
    this.insertQueue = new AsyncQueue<PointCloudTask>();
  }

  @OnEvent('trajectory.replanned')
  handleTrajectoryReplanned(trajectory: ReplanTrajectory) {
    this.publishTrajectory(trajectory);
  }

  publishTrajectory(trajectory: ReplanTrajectory) {
    const topic = `drone/${trajectory.droneId}/trajectory`;
    this.client.publish(topic, JSON.stringify(trajectory), { qos: 1 });
    this.logger.log(
      `Published replanned trajectory for drone ${trajectory.droneId}: ${trajectory.waypoints.length} waypoints`,
    );
  }

  async manualReplan(droneId: string): Promise<ReplanTrajectory | null> {
    return null;
  }

  onModuleInit() {
    this.connect();
    this.startQueueProcessor();
  }

  onModuleDestroy() {
    this.processingQueue = false;
    this.insertQueue.close();
    
    if (this.queueProcessorPromise) {
      this.queueProcessorPromise.catch((err) => {
        this.logger.error('Queue processor error during shutdown:', err);
      });
    }
    
    if (this.client) {
      this.client.end();
    }
  }

  private connect() {
    const mqttUrl = process.env.MQTT_URL || 'mqtt://localhost:1883';
    this.logger.log(`Connecting to MQTT broker at ${mqttUrl}`);

    this.client = mqtt.connect(mqttUrl, {
      clientId: `backend-${Date.now()}`,
      clean: true,
      connectTimeout: 4000,
      reconnectPeriod: 1000,
    });

    this.client.on('connect', () => {
      this.logger.log('Connected to MQTT broker');
      this.subscribeToTopics();
    });

    this.client.on('error', (err) => {
      this.logger.error('MQTT connection error:', err);
    });

    this.client.on('reconnect', () => {
      this.logger.warn('Reconnecting to MQTT broker...');
    });

    this.client.on('message', (topic, message) => {
      this.handleMessage(topic, message);
    });
  }

  private subscribeToTopics() {
    const topics = [
      'drone/+/pointcloud',
      'drone/+/status',
      'drone/+/disconnect',
    ];

    topics.forEach((topic) => {
      this.client.subscribe(topic, (err) => {
        if (err) {
          this.logger.error(`Failed to subscribe to ${topic}:`, err);
        } else {
          this.logger.log(`Subscribed to ${topic}`);
        }
      });
    });
  }

  private handleMessage(topic: string, message: Buffer) {
    this.stats.totalMessages++;
    this.stats.lastMessageTime = Date.now();

    try {
      const topicParts = topic.split('/');
      const droneId = topicParts[1];
      const messageType = topicParts[2];

      const payload = JSON.parse(message.toString());

      switch (messageType) {
        case 'pointcloud':
          this.handlePointCloud(droneId, payload);
          break;
        case 'status':
          this.handleDroneStatus(droneId, payload);
          break;
        case 'disconnect':
          this.handleDroneDisconnect(droneId);
          break;
      }
    } catch (err) {
      this.stats.totalErrors++;
      this.logger.error('Error handling MQTT message:', err);
    }
  }

  private handlePointCloud(droneId: string, payload: PointCloudSlice) {
    this.logger.debug(
      `Received point cloud slice from ${droneId}: ${payload.points.length} points`
    );

    const task: PointCloudTask = {
      droneId,
      payload,
      retryCount: 0,
    };

    this.insertQueue.push(task);

    const status = this.droneStatuses.get(droneId);
    if (status) {
      status.lastSeen = Date.now();
      status.slicesSent++;
      status.position = payload.position;
    }

    this.eventEmitter.emit('pointcloud.received', {
      droneId,
      slice: payload,
    });
  }

  private startQueueProcessor() {
    this.processingQueue = true;
    this.queueProcessorPromise = this.processQueue();
  }

  private async processQueue() {
    while (this.processingQueue) {
      try {
        const task = await this.insertQueue.pop();
        
        if (!task) {
          break;
        }

        await this.processTask(task);
      } catch (error) {
        this.logger.error('Error in queue processor:', error);
        await this.delay(1000);
      }
    }
  }

  private async processTask(task: PointCloudTask) {
    try {
      await this.octreeService.insert(task.payload.points);
      
      if (task.retryCount > 0) {
        this.logger.debug(
          `Successfully processed task from ${task.droneId} after ${task.retryCount} retries`
        );
      }
    } catch (error) {
      this.logger.error(
        `Failed to insert point cloud from ${task.droneId} (attempt ${task.retryCount + 1}):`,
        error
      );

      if (task.retryCount < this.MAX_RETRIES) {
        task.retryCount++;
        this.stats.totalRetries++;
        
        const delayMs = Math.min(1000 * Math.pow(2, task.retryCount), 10000);
        
        setTimeout(() => {
          this.insertQueue.push(task);
        }, delayMs);
        
        this.logger.debug(
          `Queued retry ${task.retryCount}/${this.MAX_RETRIES} for ${task.droneId} after ${delayMs}ms`
        );
      } else {
        this.stats.totalErrors++;
        this.logger.error(
          `Max retries (${this.MAX_RETRIES}) exceeded for point cloud from ${task.droneId}, dropping`
        );
        
        this.eventEmitter.emit('pointcloud.failed', {
          droneId: task.droneId,
          error: error,
          slice: task.payload,
        });
      }
    }
  }

  private delay(ms: number): Promise<void> {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  private handleDroneStatus(droneId: string, payload: any) {
    this.logger.debug(`Received status from ${droneId}`);

    const existing = this.droneStatuses.get(droneId);
    const status: DroneStatus = {
      droneId,
      connected: true,
      lastSeen: Date.now(),
      position: payload.position || { x: 0, y: 0, z: 0 },
      velocity: payload.velocity || { x: 0, y: 0, z: 0 },
      slicesSent: existing?.slicesSent || 0,
      isStuck: payload.isStuck || false,
      replanCount: payload.replanCount || existing?.replanCount || 0,
    };

    this.droneStatuses.set(droneId, status);

    this.eventEmitter.emit('drone.status', status);
  }

  private handleDroneDisconnect(droneId: string) {
    this.logger.log(`Drone ${droneId} disconnected`);

    const status = this.droneStatuses.get(droneId);
    if (status) {
      status.connected = false;
      this.eventEmitter.emit('drone.disconnected', status);
    }
  }

  getDroneStatuses(): DroneStatus[] {
    return Array.from(this.droneStatuses.values());
  }

  getActiveDroneCount(): number {
    return Array.from(this.droneStatuses.values()).filter((s) => s.connected)
      .length;
  }

  getQueueSize(): number {
    return this.insertQueue.size();
  }

  getStats() {
    return {
      ...this.stats,
      queueSize: this.insertQueue.size(),
      octreeQueueSize: this.octreeService.getQueueSize(),
      activeDrones: this.getActiveDroneCount(),
    };
  }
}
