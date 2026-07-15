import { useRouter } from 'expo-router';
import { useState } from 'react';
import { StyleSheet, View } from 'react-native';

import { CalibrateButton } from './calibrate_button';
import { ViewReportButton } from './view_report_button';
import { ConfirmDialog } from '@/components/ui/confirm-dialog';
import { Spacing } from '@/constants/globals';
import { useCalibration } from '@/hooks/use-calibration';

export function CalibrationActions() {
  const router = useRouter();
  const { report } = useCalibration();
  const [confirmVisible, setConfirmVisible] = useState(false);

  const startCalibration = () => router.push('/calibration');

  const handleCalibratePress = () => {
    if (report) {
      setConfirmVisible(true);
    } else {
      startCalibration();
    }
  };

  return (
    <View style={styles.stack}>
      <CalibrateButton onPress={handleCalibratePress} />
      <ViewReportButton disabled={!report} onPress={() => router.push('/calibration-report')} />

      <ConfirmDialog
        visible={confirmVisible}
        title="Delete previous calibration?"
        message="Previous calibration will be deleted, continue?"
        confirmLabel="Yes"
        cancelLabel="No"
        onConfirm={() => {
          setConfirmVisible(false);
          startCalibration();
        }}
        onCancel={() => setConfirmVisible(false)}
      />
    </View>
  );
}

const styles = StyleSheet.create({
  stack: {
    gap: Spacing.sm,
  },
});
