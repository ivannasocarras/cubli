import { useRouter } from 'expo-router';
import { useState } from 'react';
import { StyleSheet, View } from 'react-native';
import { SafeAreaView } from 'react-native-safe-area-context';

import { CalibrationHeader } from '@/components/calibration/calibration_header';
import { CalibrationStep } from '@/components/calibration/calibration_step';
import { CalibrationSummary } from '@/components/calibration/calibration_summary';
import { Colors } from '@/constants/globals';
import { useCalibration } from '@/hooks/use-calibration';
import { CALIBRATION_POSITIONS, CalibrationReport, PositionResult } from '@/services/calibration';

export default function CalibrationScreen() {
  const router = useRouter();
  const { saveReport } = useCalibration();
  const [stepIndex, setStepIndex] = useState(0);
  const [results, setResults] = useState<PositionResult[]>([]);

  const position = CALIBRATION_POSITIONS[stepIndex];
  const finished = results.length === CALIBRATION_POSITIONS.length;

  const handleStepComplete = (result: PositionResult) => {
    const next = [...results, result];
    setResults(next);

    if (next.length === CALIBRATION_POSITIONS.length) {
      const report: CalibrationReport = {
        completedAt: new Date().toISOString(),
        positions: next,
        overallErrorPercent: next.reduce((sum, r) => sum + r.errorPercent, 0) / next.length,
      };
      saveReport(report);
    } else {
      setStepIndex((i) => i + 1);
    }
  };

  return (
    <SafeAreaView style={styles.safeArea} edges={['top']}>
      {!finished && (
        <CalibrationHeader
          stepIndex={stepIndex}
          total={CALIBRATION_POSITIONS.length}
          onCancel={() => router.back()}
        />
      )}
      <View style={styles.body}>
        {finished ? (
          <CalibrationSummary
            results={results}
            onViewReport={() => router.push('/calibration-report')}
            onDone={() => router.replace('/sensor')}
          />
        ) : (
          <CalibrationStep key={position.id} position={position} onComplete={handleStepComplete} />
        )}
      </View>
    </SafeAreaView>
  );
}

const styles = StyleSheet.create({
  safeArea: {
    flex: 1,
    backgroundColor: Colors.background,
  },
  body: {
    flex: 1,
  },
});
