import { useCallback, useRef, useState } from 'react';

import {
  CalibrationPosition,
  CalibrationSample,
  ERROR_THRESHOLD_PERCENT,
  GRAVITY,
  MAX_SAMPLES,
  SAMPLE_INTERVAL_MS,
  targetVector,
} from '@/services/calibration';

export type CaptureStatus = 'idle' | 'capturing' | 'complete';

const INITIAL_NOISE_MIN = 1.5;
const INITIAL_NOISE_MAX = 3.0;
const NOISE_DECAY = 0.85;
const JITTER = 0.04;

function randomInitialNoise(): [number, number, number] {
  return [0, 0, 0].map(() => {
    const magnitude = INITIAL_NOISE_MIN + Math.random() * (INITIAL_NOISE_MAX - INITIAL_NOISE_MIN);
    return Math.random() < 0.5 ? magnitude : -magnitude;
  }) as [number, number, number];
}

export function useCalibrationCapture(position: CalibrationPosition) {
  const [status, setStatus] = useState<CaptureStatus>('idle');
  const [samples, setSamples] = useState<CalibrationSample[]>([]);
  const [reading, setReading] = useState<[number, number, number]>([0, 0, 0]);
  const noiseRef = useRef<[number, number, number]>([0, 0, 0]);
  const intervalRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const startRef = useRef(0);

  const begin = useCallback(() => {
    const target = targetVector(position);
    noiseRef.current = randomInitialNoise();
    startRef.current = Date.now();
    setSamples([]);
    setStatus('capturing');

    let count = 0;
    intervalRef.current = setInterval(() => {
      count += 1;
      noiseRef.current = noiseRef.current.map((n) => n * NOISE_DECAY) as [number, number, number];
      const nextReading = target.map(
        (t, i) => t + noiseRef.current[i] + (Math.random() - 0.5) * JITTER
      ) as [number, number, number];
      const errorSquared = nextReading.reduce((sum, v, i) => sum + (v - target[i]) ** 2, 0);
      const errorPercent = (Math.sqrt(errorSquared) / GRAVITY) * 100;

      setReading(nextReading);
      setSamples((prev) => [...prev, { t: Date.now() - startRef.current, reading: nextReading, errorPercent }]);

      if (errorPercent <= ERROR_THRESHOLD_PERCENT || count >= MAX_SAMPLES) {
        if (intervalRef.current) clearInterval(intervalRef.current);
        intervalRef.current = null;
        setStatus('complete');
      }
    }, SAMPLE_INTERVAL_MS);
  }, [position]);

  return { status, samples, reading, begin };
}
