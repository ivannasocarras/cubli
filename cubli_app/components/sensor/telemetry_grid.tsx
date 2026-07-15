import { StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

export function TelemetryGrid() {
  const { telemetry } = useConnection();
  const angularVelocity = telemetry?.angularVelocity ?? { x: 0, y: 0, z: 0 };

  return (
    <View style={styles.card}>
      <Text style={styles.title}>ANGULAR VELOCITY (rad/s)</Text>
      <View style={styles.statRow}>
        <Stat label="ωX" value={angularVelocity.x.toFixed(3)} color={Colors.primary} />
        <Stat label="ωY" value={angularVelocity.y.toFixed(3)} color={Colors.success} />
        <Stat label="ωZ" value={angularVelocity.z.toFixed(3)} color={Colors.accentOrange} />
      </View>
    </View>
  );
}

function Stat({ label, value, color }: { label: string; value: string; color: string }) {
  return (
    <View style={styles.stat}>
      <Text style={styles.statLabel}>{label}</Text>
      <Text style={[styles.statValue, { color }]}>{value}</Text>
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
  statRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: Spacing.sm,
  },
  stat: {
    flexGrow: 1,
    flexBasis: '30%',
    alignItems: 'center',
    gap: Spacing.xs,
    paddingVertical: Spacing.sm,
    borderRadius: Radii.md,
    backgroundColor: Colors.background,
  },
  statLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  statValue: {
    fontSize: FontSizes.lg,
    fontWeight: '700',
  },
});
