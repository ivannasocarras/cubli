import { StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';
import {
  BATTERY_CELLS,
  BATTERY_EMPTY_V,
  BATTERY_FULL_V,
  BATTERY_RECHARGE_V,
  batteryFraction,
  hasBatteryReading,
} from '@/services/battery';

// Where the recharge threshold sits along the gauge, so the marker
// line lines up with the same scale the fill uses.
const RECHARGE_FRACTION = batteryFraction(BATTERY_RECHARGE_V);

export function BatteryStatus() {
  const { telemetry } = useConnection();
  const volts = telemetry?.batteryVoltage ?? 0;

  const hasReading = hasBatteryReading(volts);
  const fraction = hasReading ? batteryFraction(volts) : 0;
  const low = hasReading && volts < BATTERY_RECHARGE_V;
  const barColor = low ? Colors.danger : Colors.success;

  return (
    <View style={styles.card}>
      <View style={styles.header}>
        <Text style={styles.title}>BATTERY ({BATTERY_CELLS}S)</Text>
        <Text style={[styles.value, low && styles.valueLow]}>
          {hasReading ? `${volts.toFixed(2)} V · ${Math.round(fraction * 100)}%` : '—'}
        </Text>
      </View>

      <View style={styles.detailRow}>
        <Detail label="PER CELL" value={hasReading ? `${(volts / BATTERY_CELLS).toFixed(2)} V` : '—'} />
        <Detail label="RECHARGE AT" value={`${BATTERY_RECHARGE_V.toFixed(1)} V`} />
        <Detail label="FULL" value={`${BATTERY_FULL_V.toFixed(1)} V`} />
      </View>

      <View style={styles.track}>
        <View style={[styles.fill, { width: `${fraction * 100}%`, backgroundColor: barColor }]} />
        {/* Recharge threshold marker: when the fill drops back to this
            line, it's time to charge. */}
        <View style={[styles.thresholdLine, { left: `${RECHARGE_FRACTION * 100}%` }]} />
      </View>

      <View style={styles.scaleRow}>
        <Text style={styles.scaleLabel}>{BATTERY_EMPTY_V.toFixed(1)} V</Text>
        <Text style={[styles.scaleLabel, styles.thresholdLabel]}>
          ▲ recharge {BATTERY_RECHARGE_V.toFixed(1)} V
        </Text>
        <Text style={styles.scaleLabel}>{BATTERY_FULL_V.toFixed(1)} V</Text>
      </View>

      {low && (
        <Text style={styles.warning}>LOW BATTERY — recharge before running the motors</Text>
      )}
    </View>
  );
}

function Detail({ label, value }: { label: string; value: string }) {
  return (
    <View style={styles.detail}>
      <Text style={styles.detailLabel}>{label}</Text>
      <Text style={styles.detailValue}>{value}</Text>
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
    gap: Spacing.sm,
  },
  header: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  title: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  value: {
    color: Colors.textPrimary,
    fontSize: FontSizes.sm,
    fontWeight: '700',
  },
  valueLow: {
    color: Colors.danger,
  },
  detailRow: {
    flexDirection: 'row',
    gap: Spacing.sm,
  },
  detail: {
    flex: 1,
    alignItems: 'center',
    gap: 2,
    paddingVertical: Spacing.sm,
    borderRadius: Radii.md,
    backgroundColor: Colors.background,
  },
  detailLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  detailValue: {
    color: Colors.textPrimary,
    fontSize: FontSizes.sm,
    fontWeight: '700',
  },
  track: {
    height: 8,
    borderRadius: 4,
    backgroundColor: Colors.background,
    overflow: 'hidden',
    position: 'relative',
  },
  fill: {
    height: 8,
    borderRadius: 4,
  },
  thresholdLine: {
    position: 'absolute',
    top: 0,
    width: 2,
    height: 8,
    marginLeft: -1,
    backgroundColor: Colors.accentOrange,
  },
  scaleRow: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  scaleLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
  thresholdLabel: {
    color: Colors.accentOrange,
    fontWeight: '600',
  },
  warning: {
    color: Colors.danger,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
});
