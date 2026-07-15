import { useState } from 'react';
import { ScrollView, StyleSheet, Text, View } from 'react-native';

import { EmergencyStopButton } from '@/components/control/emergency_stop_button';
import { ManeuverGrid } from '@/components/control/maneuver_grid';
import { BalanceMode, ModeSelector } from '@/components/control/mode_selector';
import { ScreenContainer } from '@/components/screen-container';
import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

const STATE_LABEL: Record<BalanceMode, string> = {
  corner: 'BALANCING — CORNER',
  edge: 'BALANCING — EDGE',
  flat: 'IDLE — RESTING FLAT',
  idle: 'IDLE — MOTORS OFF',
};

export default function ControlScreen() {
  const [mode, setMode] = useState<BalanceMode>('idle');
  const { status } = useConnection();
  const connected = status === 'connected';

  return (
    <ScreenContainer>
      <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
        <View
          style={!connected && styles.disabled}
          pointerEvents={connected ? 'auto' : 'none'}>
          <View style={styles.content}>
            <EmergencyStopButton onPress={() => setMode('idle')} />

            <ModeSelector selected={mode} onSelect={setMode} />

            <ManeuverGrid enabled={connected && mode === 'corner'} />

            <View style={styles.stateCard}>
              <Text style={styles.stateLabel}>CURRENT STATE</Text>
              <View style={styles.stateRow}>
                <View style={styles.stateDot} />
                <Text style={styles.stateValue}>{STATE_LABEL[mode]}</Text>
              </View>
            </View>
          </View>
        </View>
      </ScrollView>
    </ScreenContainer>
  );
}

const styles = StyleSheet.create({
  content: {
    gap: Spacing.lg,
    paddingBottom: Spacing.xl,
  },
  disabled: {
    opacity: 0.4,
  },
  stateCard: {
    padding: Spacing.md,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
    gap: Spacing.xs,
  },
  stateLabel: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 1,
  },
  stateRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.sm,
  },
  stateDot: {
    width: 6,
    height: 6,
    borderRadius: 3,
    backgroundColor: Colors.primary,
  },
  stateValue: {
    color: Colors.textPrimary,
    fontSize: FontSizes.md,
    fontWeight: '700',
  },
});
