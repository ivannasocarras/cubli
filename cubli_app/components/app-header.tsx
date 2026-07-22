import { Ionicons } from '@expo/vector-icons';
import { useEffect, useRef } from 'react';
import { Animated, Pressable, StyleSheet, Text, TextInput, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { BLE_AVAILABLE, Transport, useConnection } from '@/hooks/use-connection';
import {
  BATTERY_RECHARGE_V,
  batteryFraction,
  batteryIconName,
  hasBatteryReading,
} from '@/services/battery';

const STATUS_COLOR: Record<string, string> = {
  connected: Colors.success,
  connecting: Colors.accentOrange,
  disconnected: Colors.danger,
};

const TRANSPORT_LABEL: Record<Transport, string> = {
  ble: 'BLUETOOTH',
  wifi: 'WIFI',
};

// Blinking connection indicator next to the CUBLI title: green when
// connected, red when disconnected (orange during the brief connecting
// window, matching the pill).
function BlinkingDot({ color }: { color: string }) {
  const opacity = useRef(new Animated.Value(1)).current;

  useEffect(() => {
    const loop = Animated.loop(
      Animated.sequence([
        Animated.timing(opacity, { toValue: 0.15, duration: 600, useNativeDriver: true }),
        Animated.timing(opacity, { toValue: 1, duration: 600, useNativeDriver: true }),
      ])
    );
    loop.start();
    return () => loop.stop();
  }, [opacity]);

  return <Animated.View style={[styles.titleDot, { backgroundColor: color, opacity }]} />;
}

// The single header pill: shows DISCONNECTED / CONNECTING as before,
// but once connected it becomes the battery readout (icon + volts + %).
// Stays pressable either way - tap to connect or disconnect.
function StatusPill() {
  const { status, connect, disconnect, telemetry } = useConnection();

  const handlePress = () => {
    if (status === 'disconnected') connect();
    if (status === 'connected') disconnect();
  };

  let color = STATUS_COLOR[status];
  let content;

  if (status === 'connected') {
    const volts = telemetry?.batteryVoltage ?? 0;
    if (hasBatteryReading(volts)) {
      const fraction = batteryFraction(volts);
      if (volts < BATTERY_RECHARGE_V) color = Colors.danger;
      content = (
        <>
          <Ionicons name={batteryIconName(fraction)} size={14} color={color} />
          <Text style={[styles.badgeText, { color }]}>
            {volts.toFixed(1)}V · {Math.round(fraction * 100)}%
          </Text>
        </>
      );
    } else {
      // Connected but no plausible voltage yet (first sample pending,
      // or the sense divider isn't wired).
      content = (
        <>
          <Ionicons name="battery-half" size={14} color={color} />
          <Text style={[styles.badgeText, { color }]}>—</Text>
        </>
      );
    }
  } else {
    content = (
      <>
        <View style={[styles.dot, { backgroundColor: color }]} />
        <Text style={[styles.badgeText, { color }]}>
          {status === 'connecting' ? 'CONNECTING' : 'DISCONNECTED'}
        </Text>
      </>
    );
  }

  return (
    <Pressable
      onPress={handlePress}
      disabled={status === 'connecting'}
      style={[styles.badge, { backgroundColor: `${color}22`, borderColor: `${color}55` }]}>
      {content}
    </Pressable>
  );
}

export function AppHeader() {
  const { status, error, transport, setTransport, host, setHost } = useConnection();

  return (
    <View style={styles.container}>
      <View style={styles.row}>
        <View style={styles.left}>
          <View style={styles.logo}>
            <Ionicons name="triangle" size={18} color={Colors.primary} />
          </View>
          <View>
            <View style={styles.titleRow}>
              <Text style={styles.title}>CUBLI</Text>
              <BlinkingDot color={STATUS_COLOR[status]} />
            </View>
            <Text style={styles.subtitle}>BY IVANNA AND GUNNAR</Text>
          </View>
        </View>

        <StatusPill />
      </View>

      {status === 'disconnected' && (
        <View style={styles.transportRow}>
          {/* In Expo Go / web only WiFi can work, so hide the toggle
              entirely rather than offer a Bluetooth option that
              always fails. */}
          {BLE_AVAILABLE &&
            (['ble', 'wifi'] as Transport[]).map((option) => (
              <Pressable
                key={option}
                onPress={() => setTransport(option)}
                style={[styles.transportChip, transport === option && styles.transportChipActive]}>
                <Ionicons
                  name={option === 'ble' ? 'bluetooth' : 'wifi'}
                  size={12}
                  color={transport === option ? Colors.primary : Colors.textSecondary}
                />
                <Text
                  style={[
                    styles.transportChipText,
                    transport === option && styles.transportChipTextActive,
                  ]}>
                  {TRANSPORT_LABEL[option]}
                </Text>
              </Pressable>
            ))}
          {transport === 'wifi' && (
            <TextInput
              value={host}
              onChangeText={setHost}
              placeholder="cubli.local or IP"
              placeholderTextColor={Colors.textSecondary}
              autoCapitalize="none"
              autoCorrect={false}
              keyboardType="url"
              style={styles.hostInput}
            />
          )}
        </View>
      )}

      {status === 'disconnected' && error && (
        <Text style={styles.errorText} numberOfLines={1}>
          {error}
        </Text>
      )}
    </View>
  );
}

const styles = StyleSheet.create({
  container: {
    gap: Spacing.sm,
    paddingHorizontal: Spacing.lg,
    paddingVertical: Spacing.md,
    backgroundColor: Colors.surface,
    borderBottomWidth: 1,
    borderBottomColor: Colors.border,
  },
  row: {
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
  },
  left: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.sm,
  },
  logo: {
    width: 34,
    height: 34,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.borderActive,
    alignItems: 'center',
    justifyContent: 'center',
    backgroundColor: `${Colors.primary}11`,
  },
  titleRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.xs,
  },
  title: {
    color: Colors.textPrimary,
    fontSize: FontSizes.lg,
    fontWeight: '700',
    letterSpacing: 1,
  },
  titleDot: {
    width: 8,
    height: 8,
    borderRadius: 4,
  },
  subtitle: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    letterSpacing: 1,
  },
  badge: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.xs,
    paddingHorizontal: Spacing.sm,
    paddingVertical: 6,
    borderRadius: Radii.lg,
    borderWidth: 1,
  },
  dot: {
    width: 6,
    height: 6,
    borderRadius: 3,
  },
  badgeText: {
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  errorText: {
    color: Colors.danger,
    fontSize: FontSizes.xs,
  },
  transportRow: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.xs,
  },
  transportChip: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: Spacing.xs,
    paddingHorizontal: Spacing.sm,
    paddingVertical: 4,
    borderRadius: Radii.lg,
    borderWidth: 1,
    borderColor: Colors.border,
  },
  transportChipActive: {
    borderColor: Colors.borderActive,
    backgroundColor: `${Colors.primary}11`,
  },
  transportChipText: {
    color: Colors.textSecondary,
    fontSize: FontSizes.xs,
    fontWeight: '700',
    letterSpacing: 0.5,
  },
  transportChipTextActive: {
    color: Colors.primary,
  },
  hostInput: {
    flex: 1,
    color: Colors.textPrimary,
    fontSize: FontSizes.xs,
    paddingHorizontal: Spacing.sm,
    paddingVertical: 4,
    borderRadius: Radii.lg,
    borderWidth: 1,
    borderColor: Colors.border,
  },
});
