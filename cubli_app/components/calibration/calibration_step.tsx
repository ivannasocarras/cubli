import { useEffect } from 'react';
import { ScrollView, StyleSheet } from 'react-native';

import { ErrorChart } from './error_chart';
import { LiveReadings } from './live_readings';
import { PositionPrompt } from './position_prompt';
import { Spacing } from '@/constants/globals';
import { useCalibrationCapture } from '@/hooks/use-calibration-capture';
import { CalibrationPosition, PositionResult, targetVector } from '@/services/calibration';

const COMPLETE_DELAY_MS = 1100;

export function CalibrationStep({
  position,
  onComplete,
}: {
  position: CalibrationPosition;
  onComplete: (result: PositionResult) => void;
}) {
  const { status, samples, reading, begin } = useCalibrationCapture(position);

  useEffect(() => {
    if (status !== 'complete') return;
    const last = samples[samples.length - 1];
    const timer = setTimeout(() => {
      onComplete({
        positionId: position.id,
        target: targetVector(position),
        measured: reading,
        errorPercent: last?.errorPercent ?? 0,
        sampleCount: samples.length,
        durationMs: last?.t ?? 0,
      });
    }, COMPLETE_DELAY_MS);
    return () => clearTimeout(timer);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [status]);

  return (
    <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
      <PositionPrompt position={position} status={status} onBegin={begin} />
      {status !== 'idle' && (
        <>
          <LiveReadings reading={reading} errorPercent={samples[samples.length - 1]?.errorPercent ?? 100} />
          <ErrorChart samples={samples} />
        </>
      )}
    </ScrollView>
  );
}

const styles = StyleSheet.create({
  content: {
    gap: Spacing.lg,
    padding: Spacing.lg,
  },
});
