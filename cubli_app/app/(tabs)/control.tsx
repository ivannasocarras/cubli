import { useState } from 'react';
import { ScrollView, StyleSheet, Text, View } from 'react-native';

import { EmergencyStopButton } from '@/components/control/emergency_stop_button';
import { ManeuverGrid } from '@/components/control/maneuver_grid';
import { BalanceMode, ModeSelector } from '@/components/control/mode_selector';
import { ScreenContainer } from '@/components/screen-container';
import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { useConnection } from '@/hooks/use-connection';

const STATE_LABEL: Record<BalanceMode, string> = {
  corner: 'CORNER — JUMP-UP + BALANCE',
  edge: 'EDGE — JUMP-UP + BALANCE',
  balance: 'SELF-BALANCING — ASSISTED START',
  idle: 'IDLE — MOTORS DISARMED',
};

// Only these reach the firmware; the rest are still UI placeholders. Anything
// that isn't a running mode is commanded as IDLE, so selecting an unimplemented
// mode disarms rather than leaving the wheels live.
const MODE_COMMAND: Record<BalanceMode, string> = {
  corner: 'MODE=IDLE',
  edge: 'MODE=IDLE',
  balance: 'MODE=BALANCE',
  idle: 'MODE=IDLE',
};

export default function ControlScreen() {
  const [mode, setMode] = useState<BalanceMode>('idle');
  const [commandError, setCommandError] = useState<string | null>(null);
  const { status, sendCommand } = useConnection();
  const connected = status === 'connected';

  // Never let the UI claim a mode the cube didn't accept: only move the
  // selection once the command is actually away.
  const selectMode = (next: BalanceMode) => {
    if (sendCommand(MODE_COMMAND[next])) {
      setMode(next);
      setCommandError(null);
    } else {
      setCommandError('Command not delivered — the cube may be on BLE (telemetry only) or the link dropped.');
    }
  };

  return (
    <ScreenContainer>
      <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
        <View
          style={!connected && styles.disabled}
          pointerEvents={connected ? 'auto' : 'none'}>
          <View style={styles.content}>
            {/* E-stop always commands IDLE, and drops the UI to idle even if
                the send fails - showing a live mode after a failed stop would
                be the most dangerous thing this screen could do. */}
            <EmergencyStopButton
              onPress={() => {
                sendCommand(MODE_COMMAND.idle);
                setMode('idle');
              }}
            />

            <ModeSelector selected={mode} onSelect={selectMode} />

            <ManeuverGrid enabled={connected && mode === 'corner'} />

            <View style={styles.stateCard}>
              <Text style={styles.stateLabel}>CURRENT STATE</Text>
              <View style={styles.stateRow}>
                <View style={styles.stateDot} />
                <Text style={styles.stateValue}>{STATE_LABEL[mode]}</Text>
              </View>
              {commandError && <Text style={styles.stateError}>{commandError}</Text>}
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
  stateError: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
  },
});
