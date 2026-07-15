import { Ionicons } from '@expo/vector-icons';
import { Pressable, StyleSheet, Text, TextInput, View } from 'react-native';

import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';
import { BLE_AVAILABLE, Transport, useConnection } from '@/hooks/use-connection';

const STATUS_LABEL: Record<string, string> = {
  connected: 'CONNECTED',
  connecting: 'CONNECTING',
  disconnected: 'DISCONNECTED',
};

const STATUS_COLOR: Record<string, string> = {
  connected: Colors.success,
  connecting: Colors.accentOrange,
  disconnected: Colors.danger,
};

const TRANSPORT_LABEL: Record<Transport, string> = {
  ble: 'BLUETOOTH',
  wifi: 'WIFI',
};

export function AppHeader() {
  const { status, error, connect, disconnect, transport, setTransport, host, setHost } =
    useConnection();
  const statusColor = STATUS_COLOR[status];

  const handlePress = () => {
    if (status === 'disconnected') connect();
    if (status === 'connected') disconnect();
  };

  return (
    <View style={styles.container}>
      <View style={styles.row}>
        <View style={styles.left}>
          <View style={styles.logo}>
            <Ionicons name="triangle" size={18} color={Colors.primary} />
          </View>
          <View>
            <Text style={styles.title}>CUBLI</Text>
            <Text style={styles.subtitle}>BY IVANNA AND GUNNAR</Text>
          </View>
        </View>

        <Pressable
          onPress={handlePress}
          disabled={status === 'connecting'}
          style={[styles.badge, { backgroundColor: `${statusColor}22`, borderColor: `${statusColor}55` }]}>
          <View style={[styles.dot, { backgroundColor: statusColor }]} />
          <Text style={[styles.badgeText, { color: statusColor }]}>{STATUS_LABEL[status]}</Text>
        </Pressable>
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
    gap: Spacing.xs,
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
  title: {
    color: Colors.textPrimary,
    fontSize: FontSizes.lg,
    fontWeight: '700',
    letterSpacing: 1,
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
