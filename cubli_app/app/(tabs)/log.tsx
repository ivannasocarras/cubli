import { Image } from 'expo-image';
import { ScrollView, StyleSheet, Text, View } from 'react-native';

import { ScreenContainer } from '@/components/screen-container';
import { Colors, FontSizes, Radii, Spacing } from '@/constants/globals';

export default function LogScreen() {
  return (
    <ScreenContainer>
      <ScrollView contentContainerStyle={styles.content} showsVerticalScrollIndicator={false}>
        <Text style={styles.message}>
          I&apos;m not done yet 
        </Text>

        <View style={styles.gifWrap}>
          <Image
            source={require('../../components/animal_gifs/brushbuddy.gif')}
            style={styles.gif}
            contentFit="cover"
          />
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
  message: {
    color: Colors.textSecondary,
    fontSize: FontSizes.md,
    fontWeight: '600',
    textAlign: 'center',
  },
  gifWrap: {
    alignItems: 'center',
  },
  gif: {
    width: '70%',
    aspectRatio: 1,
    borderRadius: Radii.md,
    borderWidth: 1,
    borderColor: Colors.border,
    backgroundColor: Colors.card,
  },
});
