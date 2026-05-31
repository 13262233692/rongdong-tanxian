import { Module } from '@nestjs/common';
import { EventEmitterModule } from '@nestjs/event-emitter';
import { OctreeService } from './services/octree.service';
import { MqttService } from './services/mqtt.service';
import { PathfindingService } from './services/pathfinding.service';
import { FrontierService } from './services/frontier.service';
import { ReplannerService } from './services/replanner.service';
import { PointCloudController } from './controllers/pointcloud.controller';
import { MonitorGateway } from './gateways/monitor.gateway';

@Module({
  imports: [
    EventEmitterModule.forRoot({
      wildcard: false,
      delimiter: '.',
      newListener: false,
      removeListener: false,
      maxListeners: 20,
      verboseMemoryLeak: false,
      ignoreErrors: false,
    }),
  ],
  controllers: [PointCloudController],
  providers: [
    OctreeService,
    MqttService,
    PathfindingService,
    FrontierService,
    ReplannerService,
    MonitorGateway,
  ],
})
export class AppModule {}
