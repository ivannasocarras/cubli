import { Ionicons } from '@expo/vector-icons';
import { useRouter } from 'expo-router';
import { Pressable, ScrollView, StyleSheet, Text, View } from 'react-native';
import { SafeAreaView } from 'react-native-safe-area-context';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useCalibration } from '@/hooks/use-calibration';
import { ERROR_THRESHOLD_PERCENT } from '@/services/calibration';

export default function CalibrationReportScreen() {
  const router = useRouter();
  const { report } = useCalibration();

  return (
    <SafeAreaView style={styles.safeArea} edges={['top']}>
      <View style={styles.header}>
        <Pressable onPress={() => router.back()} hitSlop={10} style={styles.backButton}>
          <Ionicons name="chevron-back" size={22} color={Colors.textPrimary} />
        </Pressable>
        <Text style={styles.title}>CALIBRATION REPORT</Text>
        <View style={styles.backButton} />
      </View>

      <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
        {!report ? (
          <View style={styles.emptyCard}>
            <Ionicons name="document-text-outline" size={32} color={Colors.textSecondary} />
            <Text style={styles.emptyText}>No calibration saved yet.</Text>
          </View>
        ) : (
          <>
            <View style={styles.summaryCard}>
              <Text style={styles.summaryLabel}>OVERALL ERROR</Text>
              <Text
                style={[
                  styles.summaryValue,
                  {
                    color:
                      report.overallErrorPercent <= ERROR_THRESHOLD_PERCENT ? Colors.success : Colors.accentOrange,
                  },
                ]}>
                {report.overallErrorPercent.toFixed(2)}%
              </Text>
              <Text style={styles.summaryDate}>{new Date(report.completedAt).toLocaleString()}</Text>
            </View>

            <View style={styles.card}>
              {report.positions.map((r) => (
                <View key={r.positionId} style={styles.row}>
                  <Text style={styles.rowLabel}>{r.positionId}</Text>
                  <View style={styles.rowRight}>
                    <Text style={styles.rowMeasured}>[{r.measured.map((v) => v.toFixed(2)).join(', ')}]</Text>
                    <Text
                      style={[
                        styles.rowError,
                        { color: r.errorPercent <= ERROR_THRESHOLD_PERCENT ? Colors.success : Colors.accentOrange },
                      ]}>
                      {r.errorPercent.toFixed(2)}%
                    </Text>
                  </View>
                </View>
              ))}
            </View>
          </>
        )}
      </ScrollView>
    </SafeAreaView>
  );
}

const styles = StyleSheet.create({
  safeArea: {
    flex: 1,
    backgroundColor: Colors.background,
  },
  header: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    paddingHorizontal: Spacing.lg,
    paddingVertical: Spacing.md,
    backgroundColor: Colors.surface,
    borderBottomWidth: 1,
    borderBottomColor: Colors.border,
  },
  backButton: {
    width: 28,
    height: 28,
    alignItems: 'center',
    justifyContent: 'center',
  },
  title: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
    letterSpacing: 1,
  },
  content: {
    gap: Spacing.lg,
    padding: Spacing.lg,
  },
  emptyCard: {
    alignItems: 'center',
    gap: Spacing.sm,
    padding: Spacing.xl,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  emptyText: {
    color: Colors.textSecondary,
    fontSize: FontSizes.sm,
  },
  summaryCard: {
    alignItems: 'center',
    gap: Spacing.xs,
    padding: Spacing.xl,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  summaryLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  summaryValue: {
    fontSize: 32,
    fontWeight: '800',
  },
  summaryDate: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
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
  rowRight: {
    alignItems: 'flex-end',
    gap: 2,
  },
  rowMeasured: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
  rowError: {
    fontSize: FontSizes.sm,
    fontWeight: '700',
  },
});
