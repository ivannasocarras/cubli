export type Axis = 'x' | 'y' | 'z';

export type CalibrationPosition = {
  id: string;
  axis: Axis;
  sign: 1 | -1;
  instructions: string;
};

export const GRAVITY = 9.81;
export const ERROR_THRESHOLD_PERCENT = 0.5;
export const MAX_SAMPLES = 50;
export const SAMPLE_INTERVAL_MS = 150;

export const CALIBRATION_POSITIONS: CalibrationPosition[] = [
  { id: '+X', axis: 'x', sign: 1, instructions: 'Place the cube so the +X face points straight up.' },
  { id: '-X', axis: 'x', sign: -1, instructions: 'Place the cube so the -X face points straight up.' },
  { id: '+Y', axis: 'y', sign: 1, instructions: 'Place the cube so the +Y face points straight up.' },
  { id: '-Y', axis: 'y', sign: -1, instructions: 'Place the cube so the -Y face points straight up.' },
  { id: '+Z', axis: 'z', sign: 1, instructions: 'Place the cube so the +Z face points straight up.' },
  { id: '-Z', axis: 'z', sign: -1, instructions: 'Place the cube so the -Z face points straight up.' },
];

export function targetVector(position: CalibrationPosition): [number, number, number] {
  const vector: [number, number, number] = [0, 0, 0];
  const index = position.axis === 'x' ? 0 : position.axis === 'y' ? 1 : 2;
  vector[index] = position.sign * GRAVITY;
  return vector;
}

export type CalibrationSample = {
  t: number;
  reading: [number, number, number];
  errorPercent: number;
};

export type PositionResult = {
  positionId: string;
  target: [number, number, number];
  measured: [number, number, number];
  errorPercent: number;
  sampleCount: number;
  durationMs: number;
};

export type CalibrationReport = {
  completedAt: string;
  positions: PositionResult[];
  overallErrorPercent: number;
};
