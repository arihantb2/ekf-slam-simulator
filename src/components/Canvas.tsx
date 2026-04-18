import React, { useEffect, useRef } from 'react';
import { Simulation } from '../lib/simulation';

interface CanvasProps {
  sim: Simulation;
  measurements: any[];
  width: number;
  height: number;
  scale: number;
  renderTrigger: number;
  onCanvasClick?: (x: number, y: number) => void;
}

export function Canvas({ sim, measurements, width, height, scale, renderTrigger, onCanvasClick }: CanvasProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    // Clear canvas
    ctx.clearRect(0, 0, width, height);

    // Transform to center and scale
    ctx.save();
    ctx.translate(width / 2, height / 2);
    ctx.scale(scale, -scale); // Invert Y axis for standard math coordinates

    // Helper to draw robot
    const drawRobot = (x: number, y: number, theta: number, color: string, fill: boolean = false) => {
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(theta);
      ctx.beginPath();
      ctx.moveTo(0.5, 0);
      ctx.lineTo(-0.3, 0.3);
      ctx.lineTo(-0.3, -0.3);
      ctx.closePath();
      if (fill) {
        ctx.fillStyle = color;
        ctx.fill();
      } else {
        ctx.strokeStyle = color;
        ctx.lineWidth = 2 / scale;
        ctx.stroke();
      }
      ctx.restore();
    };

    // Helper to draw ellipse
    const drawEllipse = (x: number, y: number, cov: number[][], strokeColor: string, fillColor: string) => {
      // Calculate eigenvalues and eigenvectors for 2x2 covariance matrix
      const a = cov[0][0];
      const b = cov[0][1];
      const c = cov[1][0];
      const d = cov[1][1];

      const trace = a + d;
      const det = a * d - b * c;
      const inner = Math.max(0, trace * trace / 4 - det);
      const l1 = trace / 2 + Math.sqrt(inner);
      const l2 = trace / 2 - Math.sqrt(inner);

      let theta = 0;
      if (b !== 0) {
        theta = Math.atan2(l1 - a, b);
      } else if (a < d) {
        theta = Math.PI / 2;
      }

      // 95% confidence interval (chi-square 2 DOF) -> scale by sqrt(5.991)
      const scaleFactor = Math.sqrt(5.991);
      const r1 = Math.max(0.001, Math.sqrt(Math.max(0, l1)) * scaleFactor);
      const r2 = Math.max(0.001, Math.sqrt(Math.max(0, l2)) * scaleFactor);

      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(theta);
      ctx.beginPath();
      ctx.ellipse(0, 0, r1, r2, 0, 0, 2 * Math.PI);
      ctx.fillStyle = fillColor;
      ctx.fill();
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 1 / scale;
      ctx.stroke();
      ctx.restore();
    };

    // Draw FOV (Observable Space)
    ctx.fillStyle = 'rgba(0, 0, 0, 0.05)';
    ctx.strokeStyle = 'rgba(0, 0, 0, 0.15)';
    ctx.beginPath();
    ctx.moveTo(sim.trueX, sim.trueY);
    ctx.arc(sim.trueX, sim.trueY, sim.sensorRange, sim.trueTheta - sim.sensorFov / 2, sim.trueTheta + sim.sensorFov / 2);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Draw Trajectories
    const drawTrajectory = (traj: {x: number, y: number}[], color: string) => {
      if (traj.length < 2) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = 2 / scale;
      ctx.beginPath();
      ctx.moveTo(traj[0].x, traj[0].y);
      for (let i = 1; i < traj.length; i++) {
        ctx.lineTo(traj[i].x, traj[i].y);
      }
      ctx.stroke();
    };

    drawTrajectory(sim.trueTrajectory, 'rgba(31, 78, 140, 0.5)');
    drawTrajectory(sim.odomTrajectory, 'rgba(107, 114, 128, 0.5)');
    drawTrajectory(sim.ekfTrajectory, 'rgba(217, 119, 6, 0.5)');

    // Draw True Landmarks (Dark Blue Dots)
    ctx.fillStyle = '#1f4e8c';
    for (const lm of sim.landmarks) {
      ctx.beginPath();
      ctx.arc(lm.x, lm.y, 0.15, 0, 2 * Math.PI);
      ctx.fill();
    }

    // Draw Sensor Rays
    ctx.strokeStyle = 'rgba(2, 132, 199, 0.4)';
    ctx.lineWidth = 1 / scale;
    for (const m of measurements) {
      const lm = sim.landmarks.find(l => l.id === m.id);
      if (lm) {
        ctx.beginPath();
        ctx.moveTo(sim.trueX, sim.trueY);
        ctx.lineTo(lm.x, lm.y);
        ctx.stroke();
      }
    }

    // Draw EKF Landmarks (Sky Blue Circles + Ellipses)
    for (let i = 0; i < sim.ekf.landmarkIds.length; i++) {
      const lx = sim.ekf.mu.get(3 + 2 * i, 0);
      const ly = sim.ekf.mu.get(3 + 2 * i + 1, 0);

      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = 2 / scale;
      ctx.beginPath();
      ctx.arc(lx, ly, 0.2, 0, 2 * Math.PI);
      ctx.stroke();

      const cov = [
        [sim.ekf.sigma.get(3 + 2 * i, 3 + 2 * i), sim.ekf.sigma.get(3 + 2 * i, 3 + 2 * i + 1)],
        [sim.ekf.sigma.get(3 + 2 * i + 1, 3 + 2 * i), sim.ekf.sigma.get(3 + 2 * i + 1, 3 + 2 * i + 1)]
      ];
      drawEllipse(lx, ly, cov, '#0284c7', 'rgba(2, 132, 199, 0.15)');
    }

    // Draw Odometry Robot (Gray)
    drawRobot(sim.odomX, sim.odomY, sim.odomTheta, '#6b7280', false);

    // Draw EKF Robot (Amber + Ellipse)
    const ekfX = sim.ekf.mu.get(0, 0);
    const ekfY = sim.ekf.mu.get(1, 0);
    const ekfTheta = sim.ekf.mu.get(2, 0);
    drawRobot(ekfX, ekfY, ekfTheta, '#d97706', false);
    const robotCov = [
      [sim.ekf.sigma.get(0, 0), sim.ekf.sigma.get(0, 1)],
      [sim.ekf.sigma.get(1, 0), sim.ekf.sigma.get(1, 1)]
    ];
    drawEllipse(ekfX, ekfY, robotCov, '#d97706', 'rgba(217, 119, 6, 0.15)');

    // Draw True Robot (Dark Blue, filled)
    drawRobot(sim.trueX, sim.trueY, sim.trueTheta, '#1f4e8c', true);

    ctx.restore();
  }, [sim, measurements, width, height, scale, renderTrigger]);

  const handleCanvasClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!onCanvasClick) return;
    const canvas = canvasRef.current;
    if (!canvas) return;

    const rect = canvas.getBoundingClientRect();
    const clickX = e.clientX - rect.left;
    const clickY = e.clientY - rect.top;

    const x = (clickX - width / 2) / scale;
    const y = -(clickY - height / 2) / scale;

    onCanvasClick(x, y);
  };

  return (
    <canvas
      ref={canvasRef}
      width={width}
      height={height}
      className={`bg-transparent ${onCanvasClick ? 'cursor-crosshair' : ''}`}
      onClick={handleCanvasClick}
    />
  );
}
