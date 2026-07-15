# Folder Structure:

cubli_app/
├── app/                  # Expo Router (Handles tab structure/navigation)
│   ├── _layout.tsx       # Configures the global tab bar navigation
│   ├── index.tsx         # The main entry (Redirects to /sensor or is the Sensor screen)
│   ├── sensor.tsx        # Entry page for Sensor tab
│   ├── control.tsx       # Entry page for Control tab
│   ├── lqr.tsx           # Entry page for LQR tab
│   └── log.tsx           # Entry page for Log tab
│
├── components/           # Your actual feature modules (Layouts & UI)
│   ├── sensor/           # SENSOR TAB FEATURE MODULE
│   │   ├── CubeVisualizer.tsx   # 3D Canvas / Wireframe element
│   │   ├── TelemetryGrid.tsx    # Box layout for Pitch/Roll/Yaw & angular velocity
│   │   └── HistoryChart.tsx     # The 2-second live data line graph
│   │
│   ├── control/          # CONTROL TAB FEATURE MODULE
│   │   ├── EstopButton.tsx      # Huge emergency stop interface
│   │   ├── ModeSelector.tsx     # Corner / Edge / Flat / Idle grids
│   │   └── ManeuverGrid.tsx     # Clockwise / CCW / Slow / Fast selectors
│   │
│   ├── lqr/              # LQR TAB FEATURE MODULE
│   │   ├── MatrixSliders.tsx    # Q and R weight slider elements
│   │   └── SyncActions.tsx      # Reset and Upload button layouts
│   │
│   └── log/              # LOG TAB FEATURE MODULE
│       ├── LogRow.tsx           # Individual terminal row (INFO, WARN, ERROR)
│       └── LogFilters.tsx       # Filtering toggle buttons
│
└── services/             # Background Logic (Non-UI code)
    ├── telemetryStream.ts # WebSocket / MQTT connection code to talk to Cubli
    └── lqrCalculator.ts   # Client-side configuration parsing


# Welcome to your Expo app 👋

This is an [Expo](https://expo.dev) project created with [`create-expo-app`](https://www.npmjs.com/package/create-expo-app).

## Get started

1. Install dependencies

   ```bash
   npm install
   ```

2. Start the app

   ```bash
   npx expo start
   ```

In the output, you'll find options to open the app in a

- [development build](https://docs.expo.dev/develop/development-builds/introduction/)
- [Android emulator](https://docs.expo.dev/workflow/android-studio-emulator/)
- [iOS simulator](https://docs.expo.dev/workflow/ios-simulator/)
- [Expo Go](https://expo.dev/go), a limited sandbox for trying out app development with Expo

You can start developing by editing the files inside the **app** directory. This project uses [file-based routing](https://docs.expo.dev/router/introduction).

## Get a fresh project

When you're ready, run:

```bash
npm run reset-project
```

This command will move the starter code to the **app-example** directory and create a blank **app** directory where you can start developing.

## Learn more

To learn more about developing your project with Expo, look at the following resources:

- [Expo documentation](https://docs.expo.dev/): Learn fundamentals, or go into advanced topics with our [guides](https://docs.expo.dev/guides).
- [Learn Expo tutorial](https://docs.expo.dev/tutorial/introduction/): Follow a step-by-step tutorial where you'll create a project that runs on Android, iOS, and the web.

## Join the community

Join our community of developers creating universal apps.

- [Expo on GitHub](https://github.com/expo/expo): View our open source platform and contribute.
- [Discord community](https://chat.expo.dev): Chat with Expo users and ask questions.
