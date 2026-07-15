import { StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

const MOTORS = ['Motor A', 'Motor B', 'Motor C'];
const MAX_RPM = 5000;

export function ReactionWheels() {
  return (
    <View style={styles.card}>
      <Text style={styles.title}>REACTION WHEELS</Text>
      {MOTORS.map((label) => (
        <MotorRow key={label} label={label} rpm={0} />
      ))}
    </View>
  );
}

function MotorRow({ label, rpm }: { label: string; rpm: number }) {
  const fraction = Math.max(-1, Math.min(1, rpm / MAX_RPM));

  return (
    <View style={styles.row}>
      <View style={styles.rowHeader}>
        <Text style={styles.label}>{label}</Text>
        <Text style={styles.value}>{rpm} RPM</Text>
      </View>
      <View style={styles.track}>
        <View style={styles.trackCenter} />
        <View style={[styles.fill, fraction >= 0 ? styles.fillRight : styles.fillLeft, { width: `${Math.abs(fraction) * 50}%` }]} />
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
