import { Ionicons } from '@expo/vector-icons';
import { Pressable, ScrollView, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { ERROR_THRESHOLD_PERCENT, PositionResult } from '@/services/calibration';

export function CalibrationSummary({
  results,
  onViewReport,
  onDone,
}: {
  results: PositionResult[];
  onViewReport: () => void;
  onDone: () => void;
}) {
  const overall = results.reduce((sum, r) => sum + r.errorPercent, 0) / results.length;

  return (
    <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
      <View style={styles.headerCard}>
        <Ionicons name="checkmark-circle" size={40} color={Colors.success} />
        <Text style={styles.headerTitle}>CALIBRATION COMPLETE</Text>
        <Text style={styles.headerSubtitle}>Average error {overall.toFixed(2)}%</Text>
      </View>

      <View style={styles.card}>
        {results.map((r) => (
          <View key={r.positionId} style={styles.row}>
            <Text style={styles.rowLabel}>{r.positionId}</Text>
            <Text
              style={[
                styles.rowValue,
                { color: r.errorPercent <= ERROR_THRESHOLD_PERCENT ? Colors.success : Colors.accentOrange },
              ]}>
              {r.errorPercent.toFixed(2)}% error
            </Text>
          </View>
        ))}
      </View>

      <Pressable
        onPress={onViewReport}
        style={({ pressed }) => [styles.secondaryButton, pressed && styles.secondaryPressed]}>
        <Ionicons name="document-text-outline" size={18} color={Colors.textPrimary} />
        <Text style={styles.secondaryLabel}>VIEW FULL REPORT</Text>
      </Pressable>

      <Pressable onPress={onDone} style={({ pressed }) => [styles.primaryButton, pressed && styles.primaryPressed]}>
        <Text style={styles.primaryLabel}>DONE</Text>
      </Pressable>
    </ScrollView>
  );
}

const styles = StyleSheet.create({
  content: {
    gap: Spacing.lg,
    padding: Spacing.lg,
  },
  headerCard: {
    alignItems: 'center',
    gap: Spacing.xs,
    padding: Spacing.xl,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: `${Colors.success}55`,
    backgroundColor: `${Colors.success}14`,
  },
  headerTitle: {
    color: Colors.textPrimary,
    fontSize: FontSizes.lg,
    fontWeight: '800',
    letterSpacing: 1,
  },
  headerSubtitle: {
    color: Colors.textSecondary,
    fontSize: FontSizes.sm,
  },
  card: {
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  row: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    paddingHorizontal: Spacing.md,
    paddingVertical: Spacing.sm,
    borderBottomWidth: 1,
    borderBottomColor: Colors.border,
  },
  rowLabel: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
  },
  rowValue: {
    fontSize: FontSizes.sm,
    fontWeight: '700',
  },
  secondaryButton: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: Spacing.sm,
    paddingVertical: Spacing.md,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  secondaryPressed: {
    backgroundColor: Colors.surface,
  },
  secondaryLabel: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  primaryButton: {
    alignItems: 'center',
    justifyContent: 'center',
    paddingVertical: Spacing.md,
    borderRadius: Radii.md,
    backgroundColor: Colors.primary,
  },
  primaryPressed: {
    opacity: 0.85,
  },
  primaryLabel: {
    color: Colors.background,
    fontSize: FontSizes.md,
    fontWeight: '800',
    letterSpacing: 0.5,
  },
});
