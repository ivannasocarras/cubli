import { useState } from 'react';
import { DimensionValue, Pressable, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

// NOTE: this card previously ran a requestAnimationFrame loop computing
// a spinning 3D wireframe cube that was never actually rendered - a
// 60 fps state update re-rendering the card for nothing, which cost
// real JS-thread headroom in Expo Go. If the 3D cube visual comes back,
// reintroduce the geometry from git history but drive it with an
// Animated/worklet value, not per-frame setState.

const RAD_TO_DEG = 180 / Math.PI;

function formatDegrees(radians: number): string {
  return `${(radians * RAD_TO_DEG).toFixed(1)}°`;
}

function formatQuatComponent(value: number): string {
  return `${value >= 0 ? '+' : ''}${value.toFixed(4)}`;
}

type Mode = 'euler' | 'quaternion';

export function CubeVisualizer() {
  const { telemetry } = useConnection();
  const [mode, setMode] = useState<Mode>('euler');

  return (
    <View style={styles.card}>
      <View style={styles.header}>
        <Text style={styles.title}>ORIENTATION</Text>
        <View style={styles.toggle}>
          <Pressable
            onPress={() => setMode('euler')}
            style={[styles.toggleButton, mode === 'euler' && styles.toggleButtonActive]}>
            <Text style={[styles.toggleLabel, mode === 'euler' && styles.toggleLabelActive]}>Euler (Deg)</Text>
          </Pressable>
          <Pressable
            onPress={() => setMode('quaternion')}
            style={[styles.toggleButton, mode === 'quaternion' && styles.toggleButtonActive]}>
            <Text style={[styles.toggleLabel, mode === 'quaternion' && styles.toggleLabelActive]}>Quaternion</Text>
          </Pressable>
        </View>
      </View>

      {mode === 'euler' ? (
        <View style={styles.statRow}>
          <Stat label="PITCH" value={formatDegrees(telemetry?.euler.pitch ?? 0)} color={Colors.primary} basis="30%" />
          <Stat label="ROLL" value={formatDegrees(telemetry?.euler.roll ?? 0)} color={Colors.success} basis="30%" />
          <Stat label="YAW" value={formatDegrees(telemetry?.euler.yaw ?? 0)} color={Colors.accentOrange} basis="30%" />
        </View>
      ) : (
        // Two explicit rows (W,X / Y,Z) - a single wrapping row splits
        // unevenly (3 + 1) once gaps eat into the percentage basis.
        <View style={styles.statColumn}>
          <View style={styles.statRow}>
            <Stat label="W" value={formatQuatComponent(telemetry?.quaternion.w ?? 0)} color={Colors.textPrimary} basis="46%" />
            <Stat label="X" value={formatQuatComponent(telemetry?.quaternion.x ?? 0)} color={Colors.primary} basis="46%" />
          </View>
          <View style={styles.statRow}>
            <Stat label="Y" value={formatQuatComponent(telemetry?.quaternion.y ?? 0)} color={Colors.success} basis="46%" />
            <Stat label="Z" value={formatQuatComponent(telemetry?.quaternion.z ?? 0)} color={Colors.accentOrange} basis="46%" />
          </View>
        </View>
      )}
    </View>
  );
}

function Stat({
  label,
  value,
  color,
  basis,
}: {
  label: string;
  value: string;
  color: string;
  basis: DimensionValue;
}) {
  return (
    // flexBasis sets even proportions; flexGrow (in styles.stat) lets
    // the tiles absorb the leftover width so the row fills edge to edge.
    <View style={[styles.stat, { flexBasis: basis }]}>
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
  toggle: {
    flexDirection: 'row',
    backgroundColor: Colors.background,
    borderRadius: Radii.lg,
    padding: 2,
    gap: 2,
  },
  toggleButton: {
    paddingHorizontal: Spacing.sm,
    paddingVertical: 6,
    borderRadius: Radii.lg,
  },
  toggleButtonActive: {
    backgroundColor: `${Colors.primary}22`,
  },
  toggleLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '600',
  },
  toggleLabelActive: {
    color: Colors.primary,
  },
  statColumn: {
    gap: Spacing.sm,
  },
  statRow: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: Spacing.sm,
  },
  stat: {
    flexGrow: 1,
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
