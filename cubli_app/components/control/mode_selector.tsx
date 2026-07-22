import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export type BalanceMode = 'corner' | 'edge' | 'balance' | 'idle';

// SELF-BALANCE and EDGE are NOT the same mode at different stages - they are
// two different control problems, and only the first is a balancing problem:
//
//   SELF-BALANCE  assisted start. You hand-place the cube on its edge and the
//                 LQR holds it there. Continuous small corrections; this is
//                 what balance_task/balance_control implement today.
//   EDGE          unassisted start ("jump-up"). The cube lies flat, spins a
//                 wheel up to store angular momentum, then brakes it hard so
//                 the reaction impulse rotates it onto its edge - and hands
//                 over to the balance controller at the top. Momentum storage
//                 plus a braking impulse, not linear control.
//   CORNER        the same two problems again in 3 axes at once.
//
// Only SELF-BALANCE is wired to firmware (MODE=BALANCE). IDLE is not
// cosmetic: it disarms the motor interlock so the wheels physically cannot
// spin - see motor_set_armed() in the firmware.
const MODES: { key: BalanceMode; label: string; subtitle: string; icon: keyof typeof Ionicons.glyphMap }[] = [
  { key: 'corner', label: 'CORNER', subtitle: 'Hope and Prayers', icon: 'triangle-outline' },
  { key: 'edge', label: 'EDGE', subtitle: 'Jump up onto an edge unaided — not built yet', icon: 'trending-up-outline' },
  { key: 'balance', label: 'SELF-BALANCE', subtitle: 'Hand-place it on an edge and it holds', icon: 'git-compare-outline' },
  { key: 'idle', label: 'IDLE', subtitle: 'Motors disarmed — cannot spin', icon: 'pause-circle-outline' },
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
