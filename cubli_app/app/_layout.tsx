import { DarkTheme, ThemeProvider } from '@react-navigation/native';
import { Stack } from 'expo-router';
import { StatusBar } from 'expo-status-bar';
import 'react-native-reanimated';

import { CalibrationProvider } from '@/hooks/use-calibration';
import { ConnectionProvider } from '@/hooks/use-connection';

export const unstable_settings = {
  anchor: '(tabs)',
};

export default function RootLayout() {
  return (
    <ConnectionProvider>
      <CalibrationProvider>
        <ThemeProvider value={DarkTheme}>
          <Stack>
            <Stack.Screen name="(tabs)" options={{ headerShown: false }} />
            <Stack.Screen name="calibration" options={{ headerShown: false }} />
            <Stack.Screen name="calibration-report" options={{ headerShown: false }} />
          </Stack>
          <StatusBar style="light" />
        </ThemeProvider>
      </CalibrationProvider>
    </ConnectionProvider>
  );
}
