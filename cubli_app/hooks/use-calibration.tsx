import React, { createContext, useCallback, useContext, useState } from 'react';

import { CalibrationReport } from '@/services/calibration';

type CalibrationContextValue = {
  report: CalibrationReport | null;
  saveReport: (report: CalibrationReport) => void;
  clearReport: () => void;
};

const CalibrationContext = createContext<CalibrationContextValue | undefined>(undefined);

export function CalibrationProvider({ children }: { children: React.ReactNode }) {
  const [report, setReport] = useState<CalibrationReport | null>(null);

  const saveReport = useCallback((next: CalibrationReport) => {
    setReport(next);
  }, []);

  const clearReport = useCallback(() => {
    setReport(null);
  }, []);

  return (
    <CalibrationContext.Provider value={{ report, saveReport, clearReport }}>
      {children}
    </CalibrationContext.Provider>
  );
}

export function useCalibration() {
  const context = useContext(CalibrationContext);
  if (!context) {
    throw new Error('useCalibration must be used within a CalibrationProvider');
  }
  return context;
}
