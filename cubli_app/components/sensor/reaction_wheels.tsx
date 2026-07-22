import { StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';
import { MotorTelemetry } from '@/services/telemetry';

const MAX_RPM = 5000;

// Below this speed the wheel is reported as stopped rather than
// flickering between CW/CCW on encoder noise.
const STOPPED_RPM_THRESHOLD = 5;

const RAD_TO_DEG = 180 / Math.PI;

export function ReactionWheels() {
  const { telemetry } = useConnection();

  const motors: { label: string; data: MotorTelemetry | null }[] = [
    { label: 'Motor X', data: telemetry?.motors.x ?? null },
    { label: 'Motor Y', data: telemetry?.motors.y ?? null },
    { label: 'Motor Z', data: telemetry?.motors.z ?? null },
  ];

  return (
    <View style={styles.card}>
      <Text style={styles.title}>REACTION WHEELS</Text>
      {motors.map(({ label, data }) => (
        <MotorRow key={label} label={label} data={data} />
      ))}
    </View>
  );
}

function directionLabel(rpm: number): string {
  if (Math.abs(rpm) < STOPPED_RPM_THRESHOLD) return 'STOPPED';
  return rpm > 0 ? 'CW ↻' : 'CCW ↺';
}

function formatDegrees(radians: number): string {
  return `${(radians * RAD_TO_DEG).toFixed(1)}°`;
}

function MotorRow({ label, data }: { label: string; data: MotorTelemetry | null }) {
  const rpm = data?.rpm ?? 0;
  const fraction = Math.max(-1, Math.min(1, rpm / MAX_RPM));

  return (
    <View style={styles.row}>
      <View style={styles.rowHeader}>
        <Text style={styles.label}>{label}</Text>
        <Text style={styles.value}>
          {data ? `${Math.round(Math.abs(rpm))} RPM ${directionLabel(rpm)}` : '—'}
        </Text>
      </View>
      <View style={styles.rowHeader}>
        <Text style={styles.detail}>
          {data ? `Target ${formatDegrees(data.targetAngle)}` : 'Target —'}
        </Text>
        <Text style={styles.detail}>
          {data ? `Current ${formatDegrees(data.currentAngle)}` : 'Current —'}
        </Text>
      </View>
      <View style={styles.track}>
        <View style={styles.trackCenter} />
        <View
          style={[
            styles.fill,
            fraction >= 0 ? styles.fillRight : styles.fillLeft,
            { width: `${Math.abs(fraction) * 50}%` },
          ]}
        />
      </View>
    </View>
  );
}

const styles = StyleSheet.create({
  card: {
    padding: Spacing.md,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
    gap: Spacing.md,
  },
  title: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  row: {
    gap: Spacing.xs,
  },
  rowHeader: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  label: {
    color: Colors.primary,
    fontSize: FontSizes.sm,
    fontWeight: '600',
  },
  value: {
    color: Colors.primary,
    fontSize: FontSizes.sm,
    fontWeight: '600',
  },
  detail: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '600',
  },
  track: {
    height: 2,
    borderRadius: 1,
    backgroundColor: Colors.border,
    position: 'relative',
  },
  trackCenter: {
    position: 'absolute',
    left: '50%',
    top: -3,
    width: 2,
    height: 8,
    marginLeft: -1,
    borderRadius: 1,
    backgroundColor: Colors.textSecondary,
  },
  fill: {
    position: 'absolute',
    top: 0,
    height: 2,
    backgroundColor: Colors.primary,
  },
  fillRight: {
    left: '50%',
  },
  fillLeft: {
    right: '50%',
  },
});
