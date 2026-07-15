import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export function EmergencyStopButton({ onPress }: { onPress?: () => void }) {
  return (
    <Pressable
      onPress={onPress}
      style={({ pressed }) => [styles.button, pressed && styles.pressed]}>
      <Ionicons name="square-outline" size={18} color={Colors.danger} />
      <Text style={styles.label}>EMERGENCY STOP</Text>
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
    borderColor: `${Colors.danger}66`,
    backgroundColor: `${Colors.danger}14`,
  },
  pressed: {
    backgroundColor: `${Colors.danger}26`,
  },
  label: {
    color: Colors.danger,
    fontSize: FontSizes.lg,
    fontWeight: '700',
    letterSpacing: 1,
  },
});
