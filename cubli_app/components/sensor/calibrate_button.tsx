import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export function CalibrateButton({ onPress }: { onPress?: () => void }) {
  return (
    <Pressable
      onPress={onPress}
      style={({ pressed }) => [styles.button, pressed && styles.pressed]}>
      <Ionicons name="sync-outline" size={18} color={Colors.primary} />
      <Text style={styles.label}>CALIBRATE</Text>
    </Pressable>
  );
}

const styles = StyleSheet.create({
  button: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'center',
    gap: Spacing.sm,
    paddingVertical: Spacing.lg,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: `${Colors.primary}66`,
    backgroundColor: `${Colors.primary}14`,
  },
  pressed: {
    backgroundColor: `${Colors.primary}26`,
  },
  label: {
    color: Colors.primary,
    fontSize: FontSizes.lg,
    fontWeight: '700',
    letterSpacing: 1,
  },
});
