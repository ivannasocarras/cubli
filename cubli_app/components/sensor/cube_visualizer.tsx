import { useEffect, useRef, useState } from 'react';
import { DimensionValue, Pressable, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

const RAD_TO_DEG = 180 / Math.PI;

function formatDegrees(radians: number): string {
  return `${(radians * RAD_TO_DEG).toFixed(1)}°`;
}

function formatQuatComponent(value: number): string {
  return `${value >= 0 ? '+' : ''}${value.toFixed(4)}`;
}

type Mode = 'euler' | 'quaternion';
type Vec3 = [number, number, number];

const VIEW_SIZE = 240;
const SCALE = 52;
const FOCAL = 4;
const TILT_X = -0.45;
const SPIN_SPEED = 0.5;

const VERTICES: Vec3[] = [
  [-1, -1, -1],
  [1, -1, -1],
  [1, 1, -1],
  [-1, 1, -1],
  [-1, -1, 1],
  [1, -1, 1],
  [1, 1, 1],
  [-1, 1, 1],
];

const EDGES: [number, number][] = [
  [0, 1], [1, 2], [2, 3], [3, 0],
  [4, 5], [5, 6], [6, 7], [7, 4],
  [0, 4], [1, 5], [2, 6], [3, 7],
];

const FACES: { vertices: number[]; color: string }[] = [
  { vertices: [0, 1, 2, 3], color: '#f43f5e' },
  { vertices: [4, 5, 6, 7], color: '#34d399' },
  { vertices: [0, 1, 5, 4], color: '#facc15' },
  { vertices: [3, 2, 6, 7], color: '#22d3ee' },
  { vertices: [0, 3, 7, 4], color: '#a78bfa' },
  { vertices: [1, 2, 6, 5], color: '#fb923c' },
];

function rotateAroundAxis([x, y, z]: Vec3, axis: Vec3, a: number): Vec3 {
  const cos = Math.cos(a);
  const sin = Math.sin(a);
  const dot = x * axis[0] + y * axis[1] + z * axis[2];
  const crossX = axis[1] * z - axis[2] * y;
  const crossY = axis[2] * x - axis[0] * z;
  const crossZ = axis[0] * y - axis[1] * x;
  return [
    x * cos + crossX * sin + axis[0] * dot * (1 - cos),
    y * cos + crossY * sin + axis[1] * dot * (1 - cos),
    z * cos + crossZ * sin + axis[2] * dot * (1 - cos),
  ];
}

function rotateX([x, y, z]: Vec3, a: number): Vec3 {
  const cos = Math.cos(a);
  const sin = Math.sin(a);
  return [x, y * cos - z * sin, y * sin + z * cos];
}

function rotateY([x, y, z]: Vec3, a: number): Vec3 {
  const cos = Math.cos(a);
  const sin = Math.sin(a);
  return [x * cos + z * sin, y, -x * sin + z * cos];
}

// Tilts the cube so the body diagonal through vertices 0 and 6 points straight up,
// i.e. vertex 0 rests on the "table" like a Cubli balancing on one corner.
const STAND_ON_CORNER_AXIS: Vec3 = [-1 / Math.SQRT2, 0, 1 / Math.SQRT2];
const STAND_ON_CORNER_ANGLE = Math.acos(1 / Math.sqrt(3));

function project([x, y, z]: Vec3): [number, number] {
  const depthScale = FOCAL / (FOCAL + z);
  return [x * depthScale * SCALE + VIEW_SIZE / 2, -y * depthScale * SCALE + VIEW_SIZE / 2];
}

export function CubeVisualizer() {
  const { telemetry } = useConnection();
  const [mode, setMode] = useState<Mode>('euler');
  const [angle, setAngle] = useState(0);
  const frameRef = useRef<number | null>(null);

  useEffect(() => {
    let last = Date.now();
    const tick = () => {
      const now = Date.now();
      const dt = (now - last) / 1000;
      last = now;
      setAngle((a) => a + dt * SPIN_SPEED);
      frameRef.current = requestAnimationFrame(tick);
    };
    frameRef.current = requestAnimationFrame(tick);
    return () => {
      if (frameRef.current) cancelAnimationFrame(frameRef.current);
    };
  }, []);

  const cameraSpace = VERTICES.map((v) => {
    const standing = rotateAroundAxis(v, STAND_ON_CORNER_AXIS, STAND_ON_CORNER_ANGLE);
    const spun = rotateY(standing, angle);
    return rotateX(spun, TILT_X);
  });
  const points2d = cameraSpace.map(project);
  const sortedFaces = [...FACES].sort((faceA, faceB) => {
    const avgZ = (face: { vertices: number[] }) =>
      face.vertices.reduce((sum, i) => sum + cameraSpace[i][2], 0) / face.vertices.length;
    return avgZ(faceB) - avgZ(faceA);
  });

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
        <View style={styles.statRow}>
          <Stat label="W" value={formatQuatComponent(telemetry?.quaternion.w ?? 0)} color={Colors.textPrimary} basis="46%" />
          <Stat label="X" value={formatQuatComponent(telemetry?.quaternion.x ?? 0)} color={Colors.primary} basis="46%" />
          <Stat label="Y" value={formatQuatComponent(telemetry?.quaternion.y ?? 0)} color={Colors.success} basis="46%" />
          <Stat label="Z" value={formatQuatComponent(telemetry?.quaternion.z ?? 0)} color={Colors.accentOrange} basis="46%" />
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
    <View style={[styles.stat, { flexBasis: basis, maxWidth: basis }]}>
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
