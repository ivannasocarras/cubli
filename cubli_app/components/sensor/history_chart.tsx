import { useEffect, useState } from 'react';
import { StyleSheet, Text, View } from 'react-native';
import Svg, { Line, Polyline } from 'react-native-svg';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

// Rolling window of angular velocity samples. Telemetry arrives at
// ~30 Hz, so 2s is ~60 points per axis - cheap enough to re-render
// as plain polylines on every packet.
const WINDOW_MS = 2000;
const CHART_HEIGHT = 150;

// The SVG stretches to the card width via a fixed viewBox instead of
// measuring the container - onLayout never fires on react-native-web,
// and preserveAspectRatio="none" + nonScalingStroke keeps lines crisp
// at any stretch. Labels live outside the SVG so they don't distort.
const VIEWBOX_WIDTH = 1000;

// Same axis colors as TelemetryGrid - color follows the axis
// everywhere in the app.
const AXES = [
  { key: 'x', label: 'ωX', color: Colors.primary },
  { key: 'y', label: 'ωY', color: Colors.success },
  { key: 'z', label: 'ωZ', color: Colors.accentOrange },
] as const;

type Sample = { t: number; x: number; y: number; z: number };

// Smallest y-range so idle sensor noise doesn't zoom into a jagged
// full-height scribble.
const MIN_RANGE_RADS = 0.5;

// Rounds up to a 1-2-5 progression (0.5, 1, 2, 5, 10, ...) so the
// axis limits stay readable while auto-scaling.
function niceCeil(value: number): number {
  const exponent = Math.floor(Math.log10(value));
  const base = Math.pow(10, exponent);
  for (const step of [1, 2, 5, 10]) {
    if (value <= step * base) return step * base;
  }
  return 10 * base;
}

export function HistoryChart() {
  const { telemetry } = useConnection();
  const [samples, setSamples] = useState<Sample[]>([]);

  useEffect(() => {
    if (!telemetry) {
      setSamples([]);
      return;
    }
    const now = Date.now();
    const { x, y, z } = telemetry.angularVelocity;
    setSamples((prev) => [...prev.filter((s) => s.t >= now - WINDOW_MS), { t: now, x, y, z }]);
  }, [telemetry]);

  // Symmetric range around zero: spinning one way should look like the
  // mirror of spinning the other way.
  const peak = samples.reduce(
    (max, s) => Math.max(max, Math.abs(s.x), Math.abs(s.y), Math.abs(s.z)),
    MIN_RANGE_RADS
  );
  const yMax = niceCeil(peak);

  const latest = samples.length > 0 ? samples[samples.length - 1].t : 0;
  const toX = (t: number) => VIEWBOX_WIDTH * (1 - (latest - t) / WINDOW_MS);
  const toY = (v: number) => (CHART_HEIGHT / 2) * (1 - v / yMax);

  return (
    <View style={styles.card}>
      <View style={styles.header}>
        <Text style={styles.title}>ANGULAR VELOCITY · LAST 2S</Text>
        <View style={styles.legend}>
          {AXES.map((axis) => (
            <View key={axis.key} style={styles.legendItem}>
              <View style={[styles.legendChip, { backgroundColor: axis.color }]} />
              <Text style={styles.legendLabel}>{axis.label}</Text>
            </View>
          ))}
        </View>
      </View>

      <View style={styles.plot}>
        <Svg
          width="100%"
          height={CHART_HEIGHT}
          viewBox={`0 0 ${VIEWBOX_WIDTH} ${CHART_HEIGHT}`}
          preserveAspectRatio="none">
          {[yMax, 0, -yMax].map((level) => (
            <Line
              key={level}
              x1={0}
              y1={toY(level)}
              x2={VIEWBOX_WIDTH}
              y2={toY(level)}
              stroke={Colors.border}
              strokeWidth={1}
              strokeDasharray={level === 0 ? undefined : '3 5'}
              vectorEffect="nonScalingStroke"
            />
          ))}

          {samples.length > 1 &&
            AXES.map((axis) => (
              <Polyline
                key={axis.key}
                points={samples.map((s) => `${toX(s.t)},${toY(s[axis.key])}`).join(' ')}
                fill="none"
                stroke={axis.color}
                strokeWidth={2}
                strokeLinejoin="round"
                strokeLinecap="round"
                vectorEffect="nonScalingStroke"
              />
            ))}
        </Svg>

        <Text style={[styles.yLabel, styles.yLabelTop]}>{`+${yMax}`}</Text>
        <Text style={[styles.yLabel, styles.yLabelBottom]}>{`-${yMax}`}</Text>

        {samples.length < 2 && (
          <View style={styles.emptyOverlay} pointerEvents="none">
            <Text style={styles.emptyText}>Connect to the cube to stream data</Text>
          </View>
        )}
      </View>

      <View style={styles.xLabels}>
        <Text style={styles.xLabel}>-2s</Text>
        <Text style={styles.xLabel}>-1s</Text>
        <Text style={styles.xLabel}>now</Text>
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
    gap: Spacing.sm,
  },
  header: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    flexWrap: 'wrap',
    gap: Spacing.xs,
  },
  title: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  legend: {
    flexDirection: 'row',
    gap: Spacing.sm,
  },
  legendItem: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.xs,
  },
  legendChip: {
    width: 8,
    height: 8,
    borderRadius: 2,
  },
  legendLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
  },
  plot: {
    height: CHART_HEIGHT,
    borderRadius: Radii.sm,
    overflow: 'hidden',
  },
  yLabel: {
    position: 'absolute',
    left: Spacing.xs,
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
  yLabelTop: {
    top: Spacing.xs,
  },
  yLabelBottom: {
    bottom: Spacing.xs,
  },
  emptyOverlay: {
    ...StyleSheet.absoluteFillObject,
    alignItems: 'center',
    justifyContent: 'center',
  },
  emptyText: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
  xLabels: {
    flexDirection: 'row',
    justifyContent: 'space-between',
  },
  xLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
});
