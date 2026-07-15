import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export function ViewReportButton({ onPress, disabled }: { onPress?: () => void; disabled?: boolean }) {
  return (
    <Pressable
      onPress={disabled ? undefined : onPress}
      style={({ pressed }) => [styles.button, disabled && styles.disabled, pressed && !disabled && styles.pressed]}>
      <Ionicons name="document-text-outline" size={18} color={disabled ? Colors.textSecondary : Colors.textPrimary} />
      <Text style={[styles.label, disabled && styles.labelDisabled]}>VIEW CALIBRATION REPORT</Text>
    </Pressable>
  );
}

const styles = StyleSheet.create({
  button: {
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
  disabled: {
    opacity: 0.5,
  },
  pressed: {
    backgroundColor: Colors.surface,
  },
  label: {
    color: Colors.textPrimary,
    fontSize: FontSizes.sm,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  labelDisabled: {
    color: Colors.textSecondary,
  },
});
