import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export function ManeuverGrid({
  enabled,
  onJump,
  onRotate,
}: {
  enabled: boolean;
  onJump?: () => void;
  onRotate?: (direction: 'cw' | 'ccw') => void;
}) {
  return (
    <View style={{ gap: Spacing.sm }}>
      <Text style={styles.sectionLabel}>MANEUVERS</Text>

      <Pressable
        disabled={!enabled}
        onPress={onJump}
        style={[styles.card, !enabled && styles.cardDisabled]}>
        <View style={styles.cardHeader}>
          <Ionicons name="arrow-up-outline" size={18} color={enabled ? Colors.textPrimary : Colors.textSecondary} />
          <Text style={[styles.cardLabel, !enabled && styles.cardLabelDisabled]}>JUMP</Text>
        </View>
        <Text style={styles.cardSubtitle}>You really be having a lot of faith in me</Text>
      </Pressable>

      <View style={[styles.card, !enabled && styles.cardDisabled]}>
        <View style={styles.cardHeader}>
          <Ionicons name="reload-outline" size={18} color={enabled ? Colors.textPrimary : Colors.textSecondary} />
          <Text style={[styles.cardLabel, !enabled && styles.cardLabelDisabled]}>ROTATE</Text>
        </View>
        <Text style={styles.cardSubtitle}>...</Text>

        <View style={styles.rotateRow}>
          <Pressable
            disabled={!enabled}
            onPress={() => onRotate?.('cw')}
            style={[styles.rotateButton, enabled && styles.rotateButtonActive]}>
            <Ionicons name="refresh-outline" size={14} color={enabled ? Colors.primary : Colors.textSecondary} />
            <Text style={[styles.rotateButtonLabel, enabled && styles.rotateButtonLabelActive]}>CLOCKWISE</Text>
          </Pressable>
          <Pressable
            disabled={!enabled}
            onPress={() => onRotate?.('ccw')}
            style={[styles.rotateButton, enabled && styles.rotateButtonActive]}>
            <Ionicons name="refresh-outline" size={14} color={enabled ? Colors.primary : Colors.textSecondary} />
            <Text style={[styles.rotateButtonLabel, enabled && styles.rotateButtonLabelActive]}>COUNTER-CW</Text>
          </Pressable>
        </View>
      </View>
    </View>
  );
}

const styles = StyleSheet.create({
  sectionLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  card: {
    gap: Spacing.xs,
    padding: Spacing.md,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  cardDisabled: {
    opacity: 0.6,
  },
  cardHeader: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.sm,
  },
  cardLabel: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  cardLabelDisabled: {
    color: Colors.textSecondary,
  },
  cardSubtitle: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
  rotateRow: {
    flexDirection: 'row',
    gap: Spacing.sm,
    marginTop: Spacing.xs,
  },
  rotateButton: {
    flex: 1,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: Spacing.xs,
    paddingVertical: Spacing.sm,
    borderRadius: Radii.sm,
    borderWidth: 1,
    borderColor: Colors.border,
  },
  rotateButtonActive: {
    borderColor: `${Colors.primary}55`,
  },
  rotateButtonLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  rotateButtonLabelActive: {
    color: Colors.primary,
  },
});
