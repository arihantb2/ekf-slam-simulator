import { EKFSLAM, normalizeAngle } from './ekf-slam';

export interface Landmark {
  id: number;
  x: number;
  y: number;
}

export class Simulation {
  trueX: number = 0;
  trueY: number = 0;
  trueTheta: number = 0;

  odomX: number = 0;
  odomY: number = 0;
  odomTheta: number = 0;

  trueTrajectory: {x: number, y: number}[] = [];
  odomTrajectory: {x: number, y: number}[] = [];
  ekfTrajectory: {x: number, y: number}[] = [];

  landmarks: Landmark[] = [];
  ekf: EKFSLAM;

  sensorRange: number = 8;
  sensorFov: number = Math.PI;

  odomTimer: number = 0;
  sensorTimer: number = 0;
  odomFrequency: number = 60; // Hz
  sensorFrequency: number = 5; // Hz

  constructor(landmarkConfig: string = 'random_sparse') {
    this.ekf = new EKFSLAM();
    this.generateLandmarks(landmarkConfig);
  }

  generateLandmarks(config: string = 'random_sparse') {
    this.landmarks = [];
    
    if (config === 'line') {
      const xs = [-6, -2, 2, 6];
      for (let i = 0; i < xs.length; i++) {
        this.landmarks.push({ id: i, x: xs[i], y: 0 });
      }
    } else if (config === 'square') {
      const pts = [
        {x: -6, y: -6}, {x: 6, y: -6},
        {x: 6, y: 6}, {x: -6, y: 6}
      ];
      for (let i = 0; i < pts.length; i++) {
        this.landmarks.push({ id: i, x: pts[i].x, y: pts[i].y });
      }
    } else if (config === 'circle') {
      const num = 8;
      const radius = 7;
      for (let i = 0; i < num; i++) {
        const angle = (i / num) * 2 * Math.PI;
        this.landmarks.push({ id: i, x: radius * Math.cos(angle), y: radius * Math.sin(angle) });
      }
    } else if (config === 'random_dense') {
      const numLandmarks = 20;
      const minDistance = 2.0;
      const maxAttempts = 100;

      for (let i = 0; i < numLandmarks; i++) {
        let x = 0, y = 0, valid = false, attempts = 0;
        while (!valid && attempts < maxAttempts) {
          x = (Math.random() - 0.5) * 20;
          y = (Math.random() - 0.5) * 20;
          valid = true;
          for (const lm of this.landmarks) {
            const dx = x - lm.x;
            const dy = y - lm.y;
            if (Math.sqrt(dx * dx + dy * dy) < minDistance) {
              valid = false;
              break;
            }
          }
          attempts++;
        }
        this.landmarks.push({ id: i, x, y });
      }
    } else {
      // random_sparse (default)
      const numLandmarks = 7;
      const minDistance = 5.0;
      const maxAttempts = 100;

      for (let i = 0; i < numLandmarks; i++) {
        let x = 0, y = 0, valid = false, attempts = 0;
        while (!valid && attempts < maxAttempts) {
          x = (Math.random() - 0.5) * 20;
          y = (Math.random() - 0.5) * 20;
          valid = true;
          for (const lm of this.landmarks) {
            const dx = x - lm.x;
            const dy = y - lm.y;
            if (Math.sqrt(dx * dx + dy * dy) < minDistance) {
              valid = false;
              break;
            }
          }
          attempts++;
        }
        this.landmarks.push({ id: i, x, y });
      }
    }
  }

  randn(mean: number, stdDev: number): number {
    const u1 = Math.random();
    const u2 = Math.random();
    const z0 = Math.sqrt(-2.0 * Math.log(u1 + 1e-9)) * Math.cos(2.0 * Math.PI * u2);
    return z0 * stdDev + mean;
  }

  setPose(x: number, y: number, theta: number = 0) {
    this.trueX = x;
    this.trueY = y;
    this.trueTheta = theta;
    
    this.odomX = x;
    this.odomY = y;
    this.odomTheta = theta;
    
    // Reset EKF completely to clear old landmarks and covariances
    this.ekf = new EKFSLAM();
    this.ekf.mu.set(0, 0, x);
    this.ekf.mu.set(1, 0, y);
    this.ekf.mu.set(2, 0, theta);
    
    this.trueTrajectory = [{x, y}];
    this.odomTrajectory = [{x, y}];
    this.ekfTrajectory = [{x, y}];

    this.odomTimer = 0;
    this.sensorTimer = 0;
  }

  step(v: number, w: number, dt: number) {
    // 1. Move true robot (continuous)
    if (Math.abs(w) < 1e-5) {
      this.trueX += v * Math.cos(this.trueTheta) * dt;
      this.trueY += v * Math.sin(this.trueTheta) * dt;
      this.trueTheta += w * dt;
    } else {
      this.trueX += -(v / w) * Math.sin(this.trueTheta) + (v / w) * Math.sin(this.trueTheta + w * dt);
      this.trueY += (v / w) * Math.cos(this.trueTheta) - (v / w) * Math.cos(this.trueTheta + w * dt);
      this.trueTheta += w * dt;
    }
    this.trueTheta = normalizeAngle(this.trueTheta);
    
    this.trueTrajectory.push({x: this.trueX, y: this.trueY});
    if (this.trueTrajectory.length > 200) this.trueTrajectory.shift();

    this.odomTimer += dt;
    this.sensorTimer += dt;

    let measurements: any[] | null = null;

    // 2. Odometry and Predict Step (runs at odomFrequency)
    while (this.odomTimer >= 1.0 / this.odomFrequency) {
      const odomDt = 1.0 / this.odomFrequency;
      this.odomTimer -= odomDt;

      const v_noisy = v + this.randn(0, Math.sqrt(this.ekf.alpha[0] * v * v + this.ekf.alpha[1] * w * w));
      const w_noisy = w + this.randn(0, Math.sqrt(this.ekf.alpha[2] * v * v + this.ekf.alpha[3] * w * w));

      if (Math.abs(w_noisy) < 1e-5) {
        this.odomX += v_noisy * Math.cos(this.odomTheta) * odomDt;
        this.odomY += v_noisy * Math.sin(this.odomTheta) * odomDt;
        this.odomTheta += w_noisy * odomDt;
      } else {
        this.odomX += -(v_noisy / w_noisy) * Math.sin(this.odomTheta) + (v_noisy / w_noisy) * Math.sin(this.odomTheta + w_noisy * odomDt);
        this.odomY += (v_noisy / w_noisy) * Math.cos(this.odomTheta) - (v_noisy / w_noisy) * Math.cos(this.odomTheta + w_noisy * odomDt);
        this.odomTheta += w_noisy * odomDt;
      }
      this.odomTheta = normalizeAngle(this.odomTheta);
      
      this.odomTrajectory.push({x: this.odomX, y: this.odomY});
      if (this.odomTrajectory.length > 200) this.odomTrajectory.shift();

      // The EKF only has access to the noisy wheel encoder readings (odometry), not the perfect commands
      this.ekf.predict(v_noisy, w_noisy, odomDt);
      
      this.ekfTrajectory.push({x: this.ekf.mu.get(0, 0), y: this.ekf.mu.get(1, 0)});
      if (this.ekfTrajectory.length > 200) this.ekfTrajectory.shift();
    }

    // 3. Sensor and Update Step (runs at sensorFrequency)
    let anyMeasurements = false;
    while (this.sensorTimer >= 1.0 / this.sensorFrequency) {
      const sensorDt = 1.0 / this.sensorFrequency;
      this.sensorTimer -= sensorDt;
      measurements = [];

      for (const lm of this.landmarks) {
        const dx = lm.x - this.trueX;
        const dy = lm.y - this.trueY;
        const range = Math.sqrt(dx * dx + dy * dy);
        const bearing = normalizeAngle(Math.atan2(dy, dx) - this.trueTheta);

        if (range <= this.sensorRange && Math.abs(bearing) <= this.sensorFov / 2) {
          const range_noisy = range + this.randn(0, Math.sqrt(this.ekf.Q.get(0, 0)));
          const bearing_noisy = bearing + this.randn(0, Math.sqrt(this.ekf.Q.get(1, 1)));
          measurements.push({
            id: lm.id,
            range: range_noisy,
            bearing: normalizeAngle(bearing_noisy)
          });
        }
      }

      if (measurements.length > 0) {
        this.ekf.update(measurements);
        anyMeasurements = true;
      }
    }

    if (anyMeasurements && this.ekfTrajectory.length > 0) {
      this.ekfTrajectory[this.ekfTrajectory.length - 1] = {x: this.ekf.mu.get(0, 0), y: this.ekf.mu.get(1, 0)};
    }

    return measurements;
  }
}
