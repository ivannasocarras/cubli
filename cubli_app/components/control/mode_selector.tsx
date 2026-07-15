import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export type BalanceMode = 'corner' | 'edge' | 'flat' | 'idle';

const MODES: { key: BalanceMode; label: string; subtitle: string; icon: keyof typeof Ionicons.glyphMap }[] = [
  { key: 'corner', label: 'CORNER', subtitle: 'Hope and Prayers', icon: 'triangle-outline' },
  { key: 'edge', label: 'EDGE', subtitle: 'One day', icon: 'remove-outline' },
  { key: 'flat', label: 'FLAT', subtitle: 'Technically this is the same as idle but it looked better w/ 4', icon: 'square-outline' },
  { key: 'idle', label: 'IDLE', subtitle: 'Nothing to see here', icon: 'pause-circle-outline' },
];

export function ModeSelector({
  selected,
  onSelect,
}: {
  selected: BalanceMode;
  onSelect: (mode: BalanceMode) => void;
}) {
  return (
    <View>
      <Text style={styles.sectionLabel}>BALANCE MODE</Text>
      <View style={styles.grid}>
        {MODES.map((mode) => {
          const active = mode.key === selected;
          return (
            <Pressable
              key={mode.key}
              onPress={() => onSelect(mode.key)}
              style={[styles.card, active && styles.cardActive]}>
              <Ionicons name={mode.icon} size={20} color={active ? Colors.primary : Colors.textSecondary} />
              <Text style={[styles.cardLabel, active && styles.cardLabelActive]}>{mode.label}</Text>
              <Text style={styles.cardSubtitle}>{mode.subtitle}</Text>
            </Pressable>
          );
        })}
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
    marginBottom: Spacing.sm,
  },
  grid: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    gap: Spacing.sm,
  },
  card: {
    flexBasis: '48%',
    flexGrow: 1,
    gap: Spacing.xs,
    padding: Spacing.md,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
  cardActive: {
    borderColor: Colors.borderActive,
    backgroundColor: `${Colors.primary}14`,
  },
  cardLabel: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  cardLabelActive: {
    color: Colors.primary,
  },
  cardSubtitle: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
});
