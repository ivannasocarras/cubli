import { StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { ERROR_THRESHOLD_PERCENT } from '@/services/calibration';

export function LiveReadings({
  reading,
  errorPercent,
}: {
  reading: [number, number, number];
  errorPercent: number;
}) {
  const converged = errorPercent <= ERROR_THRESHOLD_PERCENT;
  const errorColor = converged ? Colors.success : errorPercent > 15 ? Colors.danger : Colors.accentOrange;

  return (
    <View style={styles.card}>
      <View style={styles.header}>
        <Text style={styles.title}>LIVE READING (m/s²)</Text>
        <View style={[styles.errorBadge, { borderColor: `${errorColor}66`, backgroundColor: `${errorColor}14` }]}>
          <Text style={[styles.errorText, { color: errorColor }]}>{errorPercent.toFixed(1)}% ERROR</Text>
        </View>
      </View>
      <View style={styles.statRow}>
        <Stat label="X" value={reading[0]} color={Colors.primary} />
        <Stat label="Y" value={reading[1]} color={Colors.success} />
        <Stat label="Z" value={reading[2]} color={Colors.accentOrange} />
      </View>
    </View>
  );
}

function Stat({ label, value, color }: { label: string; value: number; color: string }) {
  return (
    <View style={styles.stat}>
      <Text style={styles.statLabel}>{label}</Text>
      <Text style={[styles.statValue, { color }]}>{value.toFixed(2)}</Text>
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
  header: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  title: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  errorBadge: {
    paddingHorizontal: Spacing.sm,
    paddingVertical: 4,
    borderRadius: Radii.lg,
    borderWidth: 1,
  },
  errorText: {
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  statRow: {
    flexDirection: 'row',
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
