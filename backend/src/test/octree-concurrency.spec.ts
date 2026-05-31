import { Test, TestingModule } from '@nestjs/testing';
import { OctreeService } from '../services/octree.service';
import { Point3D } from '../types/point-cloud';

describe('OctreeService Concurrency Tests', () => {
  let service: OctreeService;

  beforeAll(async () => {
    const module: TestingModule = await Test.createTestingModule({
      providers: [OctreeService],
    }).compile();

    service = module.get<OctreeService>(OctreeService);
  });

  afterAll(async () => {
    service.onModuleDestroy();
  });

  beforeEach(async () => {
    await service.reset();
  });

  const generateRandomPoints = (count: number, centerX = 0, centerY = 0, centerZ = 0): Point3D[] => {
    const points: Point3D[] = [];
    for (let i = 0; i < count; i++) {
      points.push({
        x: centerX + (Math.random() - 0.5) * 100,
        y: centerY + (Math.random() - 0.5) * 100,
        z: centerZ + (Math.random() - 0.5) * 100,
      });
    }
    return points;
  };

  describe('Concurrent Insert Tests', () => {
    it('should handle 10 concurrent inserts without race conditions', async () => {
      const concurrentCount = 10;
      const pointsPerBatch = 500;

      const insertPromises: Promise<void>[] = [];
      for (let i = 0; i < concurrentCount; i++) {
        const points = generateRandomPoints(pointsPerBatch, i * 50, i * 50, 0);
        insertPromises.push(service.insert(points));
      }

      await Promise.all(insertPromises);

      await new Promise((resolve) => setTimeout(resolve, 1000));

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(concurrentCount * pointsPerBatch);
      expect(stats.totalSlices).toBe(concurrentCount);
    }, 10000);

    it('should handle 50 concurrent inserts with overlapping regions', async () => {
      const concurrentCount = 50;
      const pointsPerBatch = 200;

      const insertPromises: Promise<void>[] = [];
      for (let i = 0; i < concurrentCount; i++) {
        const points = generateRandomPoints(pointsPerBatch);
        insertPromises.push(service.insert(points));
      }

      await Promise.all(insertPromises);

      await new Promise((resolve) => setTimeout(resolve, 2000));

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(concurrentCount * pointsPerBatch);
      expect(stats.totalSlices).toBe(concurrentCount);
    }, 15000);

    it('should handle burst traffic pattern', async () => {
      const bursts = 5;
      const concurrentPerBurst = 20;
      const pointsPerBatch = 300;

      for (let burst = 0; burst < bursts; burst++) {
        const insertPromises: Promise<void>[] = [];
        for (let i = 0; i < concurrentPerBurst; i++) {
          const points = generateRandomPoints(pointsPerBatch, burst * 30, burst * 30, 0);
          insertPromises.push(service.insert(points));
        }
        await Promise.all(insertPromises);
        await new Promise((resolve) => setTimeout(resolve, 100));
      }

      await new Promise((resolve) => setTimeout(resolve, 2000));

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(bursts * concurrentPerBurst * pointsPerBatch);
      expect(stats.totalSlices).toBe(bursts * concurrentPerBurst);
    }, 20000);

    it('should not throw null reference errors during concurrent subdivisions', async () => {
      const concurrentCount = 100;
      const pointsPerBatch = 100;

      const insertPromises: Promise<void>[] = [];
      
      for (let i = 0; i < concurrentCount; i++) {
        const points = generateRandomPoints(pointsPerBatch);
        insertPromises.push(service.insert(points));
      }

      let errors = 0;
      const results = await Promise.allSettled(insertPromises);
      for (const result of results) {
        if (result.status === 'rejected') {
          errors++;
          console.error('Insert failed:', result.reason);
        }
      }

      expect(errors).toBe(0);

      await new Promise((resolve) => setTimeout(resolve, 3000));

      const allPoints = await service.getAllPoints();
      expect(allPoints.length).toBe(concurrentCount * pointsPerBatch);
    }, 30000);

    it('should maintain data integrity after concurrent inserts', async () => {
      const concurrentCount = 30;
      const pointsPerBatch = 250;

      const allInsertedPoints: Point3D[] = [];
      const insertPromises: Promise<void>[] = [];

      for (let i = 0; i < concurrentCount; i++) {
        const points = generateRandomPoints(pointsPerBatch, i * 20, 0, 0);
        allInsertedPoints.push(...points);
        insertPromises.push(service.insert(points));
      }

      await Promise.all(insertPromises);
      await new Promise((resolve) => setTimeout(resolve, 2000));

      const storedPoints = await service.getAllPoints();
      expect(storedPoints.length).toBe(allInsertedPoints.length);

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(allInsertedPoints.length);
    }, 15000);
  });

  describe('Read/Write Concurrent Tests', () => {
    it('should handle concurrent reads and writes safely', async () => {
      const writeCount = 20;
      const readCount = 50;

      const writePromises: Promise<void>[] = [];
      const readPromises: Promise<any>[] = [];

      for (let i = 0; i < writeCount; i++) {
        const points = generateRandomPoints(200, i * 10, 0, 0);
        writePromises.push(service.insert(points));
      }

      for (let i = 0; i < readCount; i++) {
        readPromises.push(
          new Promise(async (resolve) => {
            try {
              const result = await service.getStats();
              resolve({ success: true, result });
            } catch (error) {
              resolve({ success: false, error });
            }
          })
        );
      }

      await Promise.all([...writePromises, ...readPromises]);

      const results = await Promise.all(readPromises);
      const failedReads = results.filter((r: any) => !r.success);
      expect(failedReads.length).toBe(0);
    }, 10000);

    it('should handle concurrent getAllPoints during writes', async () => {
      const writePromises: Promise<void>[] = [];
      
      for (let i = 0; i < 30; i++) {
        const points = generateRandomPoints(150);
        writePromises.push(service.insert(points));
      }

      const readPromises: Promise<number>[] = [];
      for (let i = 0; i < 20; i++) {
        readPromises.push(
          new Promise(async (resolve) => {
            try {
              const points = await service.getAllPoints();
              resolve(points.length);
            } catch (error) {
              console.error('Read failed:', error);
              resolve(-1);
            }
          })
        );
      }

      await Promise.all([...writePromises, ...readPromises]);
      
      const results = await Promise.all(readPromises);
      expect(results.every((r) => r >= 0)).toBe(true);
    }, 15000);
  });

  describe('Reset Concurrent Tests', () => {
    it('should handle reset during concurrent inserts gracefully', async () => {
      const insertPromises: Promise<void>[] = [];
      
      for (let i = 0; i < 20; i++) {
        const points = generateRandomPoints(200);
        insertPromises.push(service.insert(points));
      }

      setTimeout(async () => {
        try {
          await service.reset();
        } catch (error) {
          console.error('Reset during inserts failed:', error);
        }
      }, 100);

      await Promise.allSettled(insertPromises);
      await new Promise((resolve) => setTimeout(resolve, 500));

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(0);
      expect(stats.totalSlices).toBe(0);
    }, 10000);
  });

  describe('Data Consistency Tests', () => {
    it('should not lose data during high concurrency', async () => {
      const totalBatches = 100;
      const pointsPerBatch = 100;
      const expectedTotal = totalBatches * pointsPerBatch;

      const insertPromises: Promise<void>[] = [];
      
      for (let i = 0; i < totalBatches; i++) {
        const points = generateRandomPoints(pointsPerBatch);
        insertPromises.push(service.insert(points));
      }

      await Promise.all(insertPromises);
      await new Promise((resolve) => setTimeout(resolve, 3000));

      const stats = await service.getStats();
      expect(stats.totalPoints).toBe(expectedTotal);
      expect(stats.totalSlices).toBe(totalBatches);

      const allPoints = await service.getAllPoints();
      expect(allPoints.length).toBe(expectedTotal);
    }, 30000);
  });
});
