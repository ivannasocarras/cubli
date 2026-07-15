import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text, View } from 'react-native';

import { CaptureStatus } from '@/hooks/use-calibration-capture';
import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { CalibrationPosition } from '@/services/calibration';

const AXIS_COLOR: Record<CalibrationPosition['axis'], string> = {
  x: Colors.primary,
  y: Colors.success,
  z: Colors.accentOrange,
};

const STATUS_TEXT: Record<CaptureStatus, string> = {
  idle: 'Ready when you are.',
  capturing: 'CAPTURING — hold the cube still...',
  complete: 'POSITION CALIBRATED',
};

export function PositionPrompt({
  position,
  status,
  onBegin,
}: {
  position: CalibrationPosition;
  status: CaptureStatus;
  onBegin: () => void;
}) {
  const color = AXIS_COLOR[position.axis];

  return (
    <View style={styles.card}>
      <View style={[styles.iconWrap, { borderColor: `${color}66`, backgroundColor: `${color}14` }]}>
        <Ionicons name={position.sign > 0 ? 'arrow-up-outline' : 'arrow-down-outline'} size={32} color={color} />
      </View>
      <Text style={[styles.positionLabel, { color }]}>{position.id}</Text>
      <Text style={styles.instructions}>{position.instructions}</Text>

      {status === 'idle' ? (
        <Pressable
          onPress={onBegin}
          style={({ pressed }) => [styles.beginButton, pressed && styles.beginButtonPressed]}>
          <Ionicons name="play" size={16} color={Colors.background} />
          <Text style={styles.beginLabel}>BEGIN CALIBRATION</Text>
        </Pressable>
      ) : (
        <View style={styles.statusRow}>
          {status === 'complete' ? (
            <Ionicons name="checkmark-circle" size={16} color={Colors.success} />
          ) : (
            <View style={styles.pulseDot} />
          )}
          <Text style={[styles.statusText, status === 'complete' && styles.statusTextComplete]}>
            {STATUS_TEXT[status]}
          </Text>
        </View>
      )}
    </View>
  );
}

const styles = StyleSheet.create({
  card: {
    alignItems: 'center',
    gap: Spacing.sm,
    padding: Spacing.lg,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  iconWrap: {
    width: 64,
    height: 64,
    borderRadius: 32,
    borderWidth: 1,
    alignItems: 'center',
    justifyContent: 'center',
  },
  positionLabel: {
    fontSize: 28,
    fontWeight: '800',
    letterSpacing: 1,
  },
  instructions: {
    color: Colors.textSecondary,
    fontSize: FontSizes.sm,
    textAlign: 'center',
  },
  beginButton: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.sm,
    marginTop: Spacing.sm,
    paddingHorizontal: Spacing.xl,
    paddingVertical: Spacing.md,
    borderRadius: Radii.md,
    backgroundColor: Colors.primary,
  },
  beginButtonPressed: {
    opacity: 0.85,
  },
  beginLabel: {
    color: Colors.background,
    fontSize: FontSizes.md,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  statusRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.sm,
    marginTop: Spacing.sm,
  },
  pulseDot: {
    width: 8,
    height: 8,
    borderRadius: 4,
    backgroundColor: Colors.accentOrange,
  },
  statusText: {
    color: Colors.accentOrange,
    fontSize: FontSizes.sm,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  statusTextComplete: {
    color: Colors.success,
  },
});
