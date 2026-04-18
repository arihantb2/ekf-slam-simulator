import { Matrix } from './matrix';

// Normalize angle to [-pi, pi]
export function normalizeAngle(angle: number): number {
  while (angle > Math.PI) angle -= 2 * Math.PI;
  while (angle < -Math.PI) angle += 2 * Math.PI;
  return angle;
}

export class EKFSLAM {
  mu: Matrix;
  sigma: Matrix;
  landmarkIds: number[];

  // Noise parameters
  alpha: number[]; // [v_noise_from_v, v_noise_from_w, w_noise_from_v, w_noise_from_w]
  Q: Matrix; // Measurement noise [range_var, bearing_var]

  constructor() {
    this.mu = new Matrix(3, 1, [[0], [0], [0]]);
    this.sigma = new Matrix(3, 3);
    this.landmarkIds = [];
    this.alpha = [0.01, 0.01, 0.01, 0.01];
    this.Q = new Matrix(2, 2, [[0.1, 0], [0, 0.05]]);
  }

  predict(v: number, w: number, dt: number) {
    const theta = this.mu.get(2, 0);

    // Update state (only robot pose)
    let dx, dy, dtheta;
    if (Math.abs(w) < 1e-5) {
      dx = v * Math.cos(theta) * dt;
      dy = v * Math.sin(theta) * dt;
      dtheta = w * dt;
    } else {
      dx = -(v / w) * Math.sin(theta) + (v / w) * Math.sin(theta + w * dt);
      dy = (v / w) * Math.cos(theta) - (v / w) * Math.cos(theta + w * dt);
      dtheta = w * dt;
    }

    this.mu.set(0, 0, this.mu.get(0, 0) + dx);
    this.mu.set(1, 0, this.mu.get(1, 0) + dy);
    this.mu.set(2, 0, normalizeAngle(this.mu.get(2, 0) + dtheta));

    // Jacobian Gx (3x3)
    const Gx = Matrix.eye(3);
    if (Math.abs(w) < 1e-5) {
      Gx.set(0, 2, -v * Math.sin(theta) * dt);
      Gx.set(1, 2, v * Math.cos(theta) * dt);
    } else {
      Gx.set(0, 2, -(v / w) * Math.cos(theta) + (v / w) * Math.cos(theta + w * dt));
      Gx.set(1, 2, -(v / w) * Math.sin(theta) + (v / w) * Math.sin(theta + w * dt));
    }

    // Control noise covariance Mt
    const Mt = new Matrix(2, 2, [
      [this.alpha[0] * v * v + this.alpha[1] * w * w, 0],
      [0, this.alpha[2] * v * v + this.alpha[3] * w * w]
    ]);

    // Jacobian Vt (3x2)
    const Vt = new Matrix(3, 2);
    if (Math.abs(w) < 1e-5) {
      Vt.set(0, 0, Math.cos(theta) * dt);
      // BUG FIX: Applied L'Hopital's rule for w -> 0 limit
      Vt.set(0, 1, -0.5 * v * Math.sin(theta) * dt * dt); 
      Vt.set(1, 0, Math.sin(theta) * dt);
      // BUG FIX: Applied L'Hopital's rule for w -> 0 limit
      Vt.set(1, 1, 0.5 * v * Math.cos(theta) * dt * dt);  
      Vt.set(2, 1, dt);
    } else {
      Vt.set(0, 0, (-Math.sin(theta) + Math.sin(theta + w * dt)) / w);
      Vt.set(0, 1, v * (Math.sin(theta) - Math.sin(theta + w * dt)) / (w * w) + v * Math.cos(theta + w * dt) * dt / w);
      Vt.set(1, 0, (Math.cos(theta) - Math.cos(theta + w * dt)) / w);
      Vt.set(1, 1, -v * (Math.cos(theta) - Math.cos(theta + w * dt)) / (w * w) + v * Math.sin(theta + w * dt) * dt / w);
      Vt.set(2, 1, dt);
    }

    const Rt = Vt.mul(Mt).mul(Vt.transpose());

    // Expand Gx to full state size Gt
    const n = this.mu.rows;
    const Gt = Matrix.eye(n);
    Gt.setBlock(0, 0, Gx);

    // Expand Rt to full state size
    const Rt_full = Matrix.zeros(n, n);
    Rt_full.setBlock(0, 0, Rt);

    // Update covariance
    this.sigma = Gt.mul(this.sigma).mul(Gt.transpose()).add(Rt_full);
  }

  update(measurements: { id: number, range: number, bearing: number }[]) {
    for (const z of measurements) {
      let landmarkIdx = this.landmarkIds.indexOf(z.id);

      if (landmarkIdx === -1) {
        // New landmark initialization
        this.landmarkIds.push(z.id);
        landmarkIdx = this.landmarkIds.length - 1;
        const n = this.mu.rows;

        const rx = this.mu.get(0, 0);
        const ry = this.mu.get(1, 0);
        const rtheta = this.mu.get(2, 0);
        const lx = rx + z.range * Math.cos(z.bearing + rtheta);
        const ly = ry + z.range * Math.sin(z.bearing + rtheta);

        // Expand mu
        const newMu = new Matrix(n + 2, 1);
        newMu.setBlock(0, 0, this.mu);
        newMu.set(n, 0, lx);
        newMu.set(n + 1, 0, ly);
        this.mu = newMu;

        // Jacobians for initialization
        const Gr = new Matrix(2, 3, [
          [1, 0, -z.range * Math.sin(z.bearing + rtheta)],
          [0, 1, z.range * Math.cos(z.bearing + rtheta)]
        ]);

        const Gz = new Matrix(2, 2, [
          [Math.cos(z.bearing + rtheta), -z.range * Math.sin(z.bearing + rtheta)],
          [Math.sin(z.bearing + rtheta), z.range * Math.cos(z.bearing + rtheta)]
        ]);

        // Robot covariance (top-left 3x3)
        const Sigma_RR = new Matrix(3, 3);
        for (let i = 0; i < 3; i++) {
          for (let j = 0; j < 3; j++) {
            Sigma_RR.set(i, j, this.sigma.get(i, j));
          }
        }

        // New landmark covariance
        const Sigma_LL = Gr.mul(Sigma_RR).mul(Gr.transpose()).add(Gz.mul(this.Q).mul(Gz.transpose()));

        // Cross covariances
        const Gx = Matrix.zeros(2, n);
        Gx.setBlock(0, 0, Gr);
        const Sigma_LX = Gx.mul(this.sigma);
        const Sigma_XL = Sigma_LX.transpose();

        // Expand sigma
        const newSigma = Matrix.zeros(n + 2, n + 2);
        newSigma.setBlock(0, 0, this.sigma);
        newSigma.setBlock(n, n, Sigma_LL);
        newSigma.setBlock(0, n, Sigma_XL);
        newSigma.setBlock(n, 0, Sigma_LX);
        
        this.sigma = newSigma;

        // BUG FIX: Prevent double-counting the measurement. 
        // We used this measurement to initialize the state; we cannot update on it.
        continue; 
      }

      // Measurement update
      const rx = this.mu.get(0, 0);
      const ry = this.mu.get(1, 0);
      const rtheta = this.mu.get(2, 0);
      const lx = this.mu.get(3 + 2 * landmarkIdx, 0);
      const ly = this.mu.get(3 + 2 * landmarkIdx + 1, 0);

      const q = Math.pow(lx - rx, 2) + Math.pow(ly - ry, 2);
      const sqrt_q = Math.sqrt(q);

      // Expected measurement
      const z_hat = new Matrix(2, 1, [
        [sqrt_q],
        [normalizeAngle(Math.atan2(ly - ry, lx - rx) - rtheta)]
      ]);

      // Jacobian Ht
      const n = this.mu.rows;
      const Ht = Matrix.zeros(2, n);
      Ht.set(0, 0, -(lx - rx) / sqrt_q);
      Ht.set(0, 1, -(ly - ry) / sqrt_q);
      Ht.set(0, 2, 0);
      Ht.set(1, 0, (ly - ry) / q);
      Ht.set(1, 1, -(lx - rx) / q);
      Ht.set(1, 2, -1);

      Ht.set(0, 3 + 2 * landmarkIdx, (lx - rx) / sqrt_q);
      Ht.set(0, 3 + 2 * landmarkIdx + 1, (ly - ry) / sqrt_q);
      Ht.set(1, 3 + 2 * landmarkIdx, -(ly - ry) / q);
      Ht.set(1, 3 + 2 * landmarkIdx + 1, (lx - rx) / q);

      // Kalman gain K = Sigma * Ht^T * (Ht * Sigma * Ht^T + Q)^-1
      const Ht_T = Ht.transpose();
      const S = Ht.mul(this.sigma).mul(Ht_T).add(this.Q);
      const K = this.sigma.mul(Ht_T).mul(S.inverse());

      // Innovation
      const z_obs = new Matrix(2, 1, [[z.range], [z.bearing]]);
      const diff = z_obs.sub(z_hat);
      diff.set(1, 0, normalizeAngle(diff.get(1, 0)));

      // Update state
      this.mu = this.mu.add(K.mul(diff));
      this.mu.set(2, 0, normalizeAngle(this.mu.get(2, 0)));

      // Update covariance
      const I = Matrix.eye(n);
      this.sigma = I.sub(K.mul(Ht)).mul(this.sigma);
    }
  }
}