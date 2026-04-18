/**
 * @license
 * SPDX-License-Identifier: Apache-2.0
 */

import React, { useState, useEffect, useRef, useCallback } from 'react';
import { Simulation } from './lib/simulation';
import { Canvas } from './components/Canvas';
import { Play, Pause, RotateCcw, ArrowUp, ArrowDown, ArrowLeft, ArrowRight } from 'lucide-react';

export default function App() {
  const [sim, setSim] = useState(() => new Simulation('random_sparse'));
  const [measurementsState, setMeasurementsState] = useState<{data: any[], time: number}>({data: [], time: 0});
  const [isRunning, setIsRunning] = useState(false);
  const [landmarkConfig, setLandmarkConfig] = useState('random_sparse');

  // Controls
  const [v, setV] = useState(0);
  const [w, setW] = useState(0);

  // Noise parameters
  const [odomNoise, setOdomNoise] = useState(0.05);
  const [measNoiseRange, setMeasNoiseRange] = useState(0.1);
  const [measNoiseBearing, setMeasNoiseBearing] = useState(0.05);

  // Frequencies
  const [odomFrequency, setOdomFrequency] = useState(60);
  const [sensorFrequency, setSensorFrequency] = useState(5);

  // Sensor Parameters
  const [sensorRange, setSensorRange] = useState(8);
  const [sensorFov, setSensorFov] = useState(180);

  // Force render state
  const [renderTrigger, setRenderTrigger] = useState(0);

  const requestRef = useRef<number>();
  const lastTimeRef = useRef<number>();

  const updateSim = useCallback((time: number) => {
    if (lastTimeRef.current != undefined) {
      const dt = (time - lastTimeRef.current) / 1000;
      // Cap dt to avoid huge jumps if tab is inactive
      const safeDt = Math.min(dt, 0.1);

      setSim(prevSim => {
        // Update noise parameters with small epsilon to prevent singular matrices
        prevSim.ekf.alpha = [odomNoise + 1e-6, odomNoise + 1e-6, odomNoise + 1e-6, odomNoise + 1e-6];
        prevSim.ekf.Q.set(0, 0, measNoiseRange * measNoiseRange + 1e-6);
        prevSim.ekf.Q.set(1, 1, measNoiseBearing * measNoiseBearing + 1e-6);

        prevSim.odomFrequency = odomFrequency;
        prevSim.sensorFrequency = sensorFrequency;
        prevSim.sensorRange = sensorRange;
        prevSim.sensorFov = (sensorFov * Math.PI) / 180;

        const meas = prevSim.step(v, w, safeDt);
        if (meas !== null) {
          setMeasurementsState({ data: meas, time });
        } else {
          setMeasurementsState(prev => {
            if (prev.data.length > 0 && time - prev.time > 100) {
              return { data: [], time: prev.time };
            }
            return prev;
          });
        }
        return prevSim;
      });

      // Force a re-render every frame so we see odometry updates between sensor updates
      setRenderTrigger(prev => prev + 1);
    }
    lastTimeRef.current = time;
    if (isRunning) {
      requestRef.current = requestAnimationFrame(updateSim);
    }
  }, [isRunning, v, w, odomNoise, measNoiseRange, measNoiseBearing, odomFrequency, sensorFrequency, sensorRange, sensorFov]);

  useEffect(() => {
    if (isRunning) {
      requestRef.current = requestAnimationFrame(updateSim);
    } else {
      lastTimeRef.current = undefined;
      if (requestRef.current) cancelAnimationFrame(requestRef.current);
    }
    return () => {
      if (requestRef.current) cancelAnimationFrame(requestRef.current);
    };
  }, [isRunning, updateSim]);

  // Keyboard controls
  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'ArrowUp' || e.key === 'w') setV(2);
      if (e.key === 'ArrowDown' || e.key === 's') setV(-2);
      if (e.key === 'ArrowLeft' || e.key === 'a') setW(1);
      if (e.key === 'ArrowRight' || e.key === 'd') setW(-1);
    };
    const handleKeyUp = (e: KeyboardEvent) => {
      if (e.key === 'ArrowUp' || e.key === 'w' || e.key === 'ArrowDown' || e.key === 's') setV(0);
      if (e.key === 'ArrowLeft' || e.key === 'a' || e.key === 'ArrowRight' || e.key === 'd') setW(0);
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
    };
  }, []);

  const handleReset = () => {
    setSim(new Simulation(landmarkConfig));
    setMeasurementsState({data: [], time: 0});
    setV(0);
    setW(0);
  };

  const handleCanvasClick = (x: number, y: number) => {
    if (!isRunning) {
      setSim(prevSim => {
        prevSim.setPose(x, y, 0);
        return prevSim;
      });
      setRenderTrigger(prev => prev + 1);
      setMeasurementsState({data: [], time: 0});
    }
  };

  // Reset simulation when landmark config changes
  useEffect(() => {
    handleReset();
  }, [landmarkConfig]);

  return (
    <div className="w-screen h-screen bg-[#ffffff] text-[#24292f] font-sans grid grid-cols-[320px_1fr] grid-rows-[60px_1fr_200px] overflow-hidden">
      <header className="col-span-full border-b border-[#d0d7de] flex items-center px-6 justify-between bg-[#f6f8fa]">
        <div className="font-extrabold text-[1.2rem] tracking-[1px] text-[#d97706]">SLAM-LAB // EKF</div>
        <div className="flex gap-[15px] items-center">
          <span className={`text-[10px] px-2 py-0.5 rounded-[10px] uppercase font-bold ${isRunning ? 'bg-[#2da44e] text-white' : 'bg-gray-300 text-gray-700'}`}>
            {isRunning ? 'Simulating' : 'Paused'}
          </span>
        </div>
      </header>

      <aside className="border-r border-[#d0d7de] bg-[#f6f8fa] p-5 flex flex-col gap-5 overflow-y-auto">
        {/* Playback Controls */}
        <div className="flex flex-col gap-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Simulation</div>
          <div className="flex gap-2">
            <button
              onClick={() => setIsRunning(!isRunning)}
              className="flex-1 flex items-center justify-center gap-2 py-1.5 px-3 rounded bg-[#e0e4e8] hover:bg-[#cdd0d4] text-sm transition-colors"
            >
              {isRunning ? <Pause size={14} /> : <Play size={14} />}
              {isRunning ? 'Pause' : 'Start'}
            </button>
            <button
              onClick={handleReset}
              className="flex items-center justify-center p-1.5 rounded bg-[#e0e4e8] hover:bg-[#cdd0d4] transition-colors"
              title="Reset Simulation"
            >
              <RotateCcw size={14} />
            </button>
          </div>
        </div>

        {/* Manual Control */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Robot Control</div>
          <div className="grid grid-cols-3 gap-1 max-w-[120px] mx-auto">
            <div />
            <button
              onMouseDown={() => setV(2)} onMouseUp={() => setV(0)} onMouseLeave={() => setV(0)}
              className="p-2 bg-[#e0e4e8] rounded flex justify-center items-center hover:bg-[#cdd0d4] active:bg-[#bcc0c6] transition-colors"
            ><ArrowUp size={16} /></button>
            <div />
            <button
              onMouseDown={() => setW(1)} onMouseUp={() => setW(0)} onMouseLeave={() => setW(0)}
              className="p-2 bg-[#e0e4e8] rounded flex justify-center items-center hover:bg-[#cdd0d4] active:bg-[#bcc0c6] transition-colors"
            ><ArrowLeft size={16} /></button>
            <button
              onMouseDown={() => setV(-2)} onMouseUp={() => setV(0)} onMouseLeave={() => setV(0)}
              className="p-2 bg-[#e0e4e8] rounded flex justify-center items-center hover:bg-[#cdd0d4] active:bg-[#bcc0c6] transition-colors"
            ><ArrowDown size={16} /></button>
            <button
              onMouseDown={() => setW(-1)} onMouseUp={() => setW(0)} onMouseLeave={() => setW(0)}
              className="p-2 bg-[#e0e4e8] rounded flex justify-center items-center hover:bg-[#cdd0d4] active:bg-[#bcc0c6] transition-colors"
            ><ArrowRight size={16} /></button>
          </div>
          <p className="text-[10px] text-center text-[#57606a] mt-1">Use WASD or Arrow keys</p>
        </div>

        {/* Environment Config */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Environment</div>
          <div className="flex justify-between items-center text-xs">
            <span>Landmarks</span>
            <select
              value={landmarkConfig}
              onChange={(e) => setLandmarkConfig(e.target.value)}
              className="bg-[#ffffff] border border-[#d0d7de] text-[#24292f] text-xs rounded px-2 py-1 outline-none focus:border-[#d97706]"
            >
              <option value="random_sparse">Random (Sparse)</option>
              <option value="random_dense">Random (Dense)</option>
              <option value="line">Line</option>
              <option value="square">Square</option>
              <option value="circle">Circle</option>
            </select>
          </div>
        </div>

        {/* Update Rates */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Update Rates</div>
          <div className="flex justify-between text-xs"><span>Odometry Rate</span><span>{odomFrequency} Hz</span></div>
          <input type="range" min="1" max="100" step="1" value={odomFrequency} onChange={(e) => setOdomFrequency(parseInt(e.target.value))} className="w-full accent-[#d97706]" />

          <div className="flex justify-between text-xs mt-2"><span>Sensor Rate</span><span>{sensorFrequency} Hz</span></div>
          <input type="range" min="1" max="100" step="1" value={sensorFrequency} onChange={(e) => setSensorFrequency(parseInt(e.target.value))} className="w-full accent-[#d97706]" />
        </div>

        {/* Sensor Config */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Sensor Config</div>
          <div className="flex justify-between text-xs"><span>Range</span><span>{sensorRange.toFixed(1)} m</span></div>
          <input type="range" min="1" max="30" step="0.5" value={sensorRange} onChange={(e) => setSensorRange(parseFloat(e.target.value))} className="w-full accent-[#d97706]" />

          <div className="flex justify-between text-xs mt-2"><span>Field of View</span><span>{sensorFov}°</span></div>
          <input type="range" min="10" max="360" step="5" value={sensorFov} onChange={(e) => setSensorFov(parseInt(e.target.value))} className="w-full accent-[#d97706]" />
        </div>

        {/* Noise Parameters */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Noise Models</div>
          <div className="flex justify-between text-xs"><span>Odometry Σ</span><span>{odomNoise.toFixed(2)} σ</span></div>
          <input type="range" min="0" max="0.5" step="0.01" value={odomNoise} onChange={(e) => setOdomNoise(parseFloat(e.target.value))} className="w-full accent-[#d97706]" />

          <div className="flex justify-between text-xs mt-2"><span>Measurement Range Σ</span><span>{measNoiseRange.toFixed(2)} σ</span></div>
          <input type="range" min="0" max="0.5" step="0.01" value={measNoiseRange} onChange={(e) => setMeasNoiseRange(parseFloat(e.target.value))} className="w-full accent-[#d97706]" />

          <div className="flex justify-between text-xs mt-2"><span>Measurement Bearing Σ</span><span>{measNoiseBearing.toFixed(2)} σ</span></div>
          <input type="range" min="0" max="0.5" step="0.01" value={measNoiseBearing} onChange={(e) => setMeasNoiseBearing(parseFloat(e.target.value))} className="w-full accent-[#d97706]" />
        </div>

        {/* State Display */}
        <div className="flex flex-col gap-2 mt-2">
          <div className="text-[11px] uppercase text-[#57606a] tracking-[1px] mb-3 border-l-2 border-[#d97706] pl-2">Estimated State (μ)</div>
          <table className="w-full font-mono text-[11px] border-collapse">
            <tbody>
              <tr><th className="p-1.5 border border-[#d0d7de] text-left font-normal text-[#57606a]">x</th><td className="p-1.5 border border-[#d0d7de]">{sim.ekf.mu.get(0, 0).toFixed(2)}</td></tr>
              <tr><th className="p-1.5 border border-[#d0d7de] text-left font-normal text-[#57606a]">y</th><td className="p-1.5 border border-[#d0d7de]">{sim.ekf.mu.get(1, 0).toFixed(2)}</td></tr>
              <tr><th className="p-1.5 border border-[#d0d7de] text-left font-normal text-[#57606a]">θ</th><td className="p-1.5 border border-[#d0d7de]">{(sim.ekf.mu.get(2, 0) * 180 / Math.PI).toFixed(1)}°</td></tr>
              <tr><th className="p-1.5 border border-[#d0d7de] text-left font-normal text-[#57606a]">Tracked</th><td className="p-1.5 border border-[#d0d7de]">{sim.ekf.landmarkIds.length} / {sim.landmarks.length}</td></tr>
            </tbody>
          </table>
        </div>
      </aside>

      <main className="relative flex items-center justify-center overflow-hidden" style={{ backgroundImage: 'radial-gradient(circle at 1px 1px, rgba(0,0,0,0.06) 1px, transparent 0)', backgroundSize: '40px 40px' }}>
        <Canvas
          sim={sim}
          measurements={measurementsState.data}
          width={1200}
          height={800}
          scale={20}
          renderTrigger={renderTrigger}
          onCanvasClick={!isRunning ? handleCanvasClick : undefined}
        />
        {!isRunning && (
          <div className="absolute top-4 left-4 text-[#57606a] text-xs pointer-events-none bg-[#ffffff]/90 px-3 py-1.5 rounded border border-[#d0d7de]">
            Click anywhere on the canvas to set the starting position.
          </div>
        )}
      </main>

      <footer className="col-span-full border-t border-[#d0d7de] bg-[#f6f8fa] grid grid-cols-3 p-5 gap-6">
        <div>
          <span className="block text-[#57606a] font-sans text-[11px] mb-2 font-bold">[1] PREDICT STEP</span>
          <div className="bg-[#eef2f5] p-[15px] rounded-[6px] font-mono text-[13px] leading-[1.5] text-[#1a7f37] border border-[#d0d7de]">
            μ̄ₜ = g(uₜ, μₜ₋₁)<br/>
            Σ̄ₜ = GₜΣₜ₋₁Gₜᵀ + Rₜ
          </div>
          <p className="mt-[10px] text-[12px] text-[#57606a] leading-[1.4]">Propagates the state estimate and uncertainty forward based on the motion model.</p>
        </div>
        <div>
          <span className="block text-[#57606a] font-sans text-[11px] mb-2 font-bold">[2] UPDATE STEP</span>
          <div className="bg-[#eef2f5] p-[15px] rounded-[6px] font-mono text-[13px] leading-[1.5] text-[#1a7f37] border border-[#d0d7de]">
            Kₜ = Σ̄ₜHₜᵀ(HₜΣ̄ₜHₜᵀ + Qₜ)⁻¹<br/>
            μₜ = μ̄ₜ + Kₜ(zₜ - h(μ̄ₜ))
          </div>
          <p className="mt-[10px] text-[12px] text-[#57606a] leading-[1.4]">Calculates Kalman Gain to weigh the predicted state against noisy measurements.</p>
        </div>
        <div>
          <h4 className="text-[14px] mb-[10px] text-[#d97706]">Interactive Guide</h4>
          <p className="text-[12px] text-[#57606a] leading-[1.4] mb-2">Watch how <b>Σ (Uncertainty)</b> grows while the robot moves without landmarks, and shrinks immediately upon sighting a known landmark <b>L</b>.</p>
          <div className="text-[12px] text-[#57606a] leading-[1.4] mt-2 space-y-1">
            <div className="flex items-center gap-2"><div className="w-2 h-2 bg-[#1f4e8c]"></div> True Robot Pose &amp; Trajectory</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 bg-[#6b7280]"></div> Odometry Pose &amp; Trajectory</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 bg-[#d97706]"></div> EKF Estimated Pose &amp; Trajectory</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 rounded-full bg-[#1f4e8c]"></div> True Landmark</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 rounded-full border-2 border-[#0284c7]"></div> EKF Estimated Landmark</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 border-2 border-[#0284c7] rounded-full bg-[rgba(2,132,199,0.15)]"></div> Uncertainty Ellipse (95%)</div>
            <div className="flex items-center gap-2"><div className="w-2 h-2 border border-[rgba(0,0,0,0.2)] bg-[rgba(0,0,0,0.05)]" style={{ borderRadius: '100% 100% 0 0' }}></div> Sensor FOV (Observable Space)</div>
          </div>
        </div>
      </footer>
    </div>
  );
}
