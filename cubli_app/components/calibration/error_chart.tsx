import { StyleSheet, Text, View } from 'react-native';
import Svg, { Line, Polyline } from 'react-native-svg';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { CalibrationSample, ERROR_THRESHOLD_PERCENT } from '@/services/calibration';

const WIDTH = 320;
const HEIGHT = 110;
const PAD = 10;

export function ErrorChart({ samples }: { samples: CalibrationSample[] }) {
  const maxError = Math.max(8, ...samples.map((s) => s.errorPercent));
  const points = samples
    .map((s, i) => {
      const x = samples.length > 1 ? (i / (samples.length - 1)) * (WIDTH - PAD * 2) + PAD : PAD;
      const y = HEIGHT - PAD - (Math.min(s.errorPercent, maxError) / maxError) * (HEIGHT - PAD * 2);
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
  const thresholdY = HEIGHT - PAD - (ERROR_THRESHOLD_PERCENT / maxError) * (HEIGHT - PAD * 2);

  return (
    <View style={styles.card}>
      <Text style={styles.title}>CONVERGENCE</Text>
      <Svg width="100%" height={HEIGHT} viewBox={`0 0 ${WIDTH} ${HEIGHT}`}>
        <Line
          x1={PAD}
          y1={thresholdY}
          x2={WIDTH - PAD}
          y2={thresholdY}
          stroke={Colors.success}
          strokeDasharray="4,4"
          strokeWidth={1}
        />
        {samples.length > 1 && <Polyline points={points} fill="none" stroke={Colors.primary} strokeWidth={2} />}
      </Svg>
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
  title: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
});
