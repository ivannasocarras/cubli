import { ScreenContainer } from '@/components/screen-container';
import { BatteryStatus } from '@/components/sensor/battery_status';
import { CalibrationActions } from '@/components/sensor/calibration_actions';
import { CubeVisualizer } from '@/components/sensor/cube_visualizer';
import { HistoryChart } from '@/components/sensor/history_chart';
import { ReactionWheels } from '@/components/sensor/reaction_wheels';
import { TelemetryGrid } from '@/components/sensor/telemetry_grid';
import { Spacing } from '@/constants/globals';
import { ScrollView, StyleSheet } from 'react-native';

export default function SensorScreen() {
  return (
    <ScreenContainer>
      <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
        <CubeVisualizer />
        <TelemetryGrid />
        <HistoryChart />
        <ReactionWheels />
        <BatteryStatus />
        <CalibrationActions />
      </ScrollView>
    </ScreenContainer>
  );
}

const styles = StyleSheet.create({
  content: {
    gap: Spacing.lg,
    paddingBottom: Spacing.xl,
  },
});
