#pragma once

// Auto-generated from stock selfdrive/controls/lib/events.py via generate_events_hpp.py
// Contains ALL 94 stock openpilot EventName definitions with exact ET masks, priorities,
// AlertStatus, AlertSize, VisualAlert, AudibleAlert, duration, and creation_delay.

#include <array>
#include <cstdint>

#include "alert_manager.hpp"

namespace lp {

namespace et {
inline constexpr uint32_t kEnable = 1u << 0;
inline constexpr uint32_t kPreEnable = 1u << 1;
inline constexpr uint32_t kOverrideLateral = 1u << 2;
inline constexpr uint32_t kOverrideLongitudinal = 1u << 3;
inline constexpr uint32_t kNoEntry = 1u << 4;
inline constexpr uint32_t kSoftDisable = 1u << 5;
inline constexpr uint32_t kImmediateDisable = 1u << 6;
inline constexpr uint32_t kUserDisable = 1u << 7;
inline constexpr uint32_t kPermanent = 1u << 8;
inline constexpr uint32_t kWarning = 1u << 9;
}  // namespace et

inline constexpr size_t kNumStockEvents = 94;

enum class StockEventName : uint8_t {
  StockFcw = 0,
  JoystickDebug = 1,
  ControlsInitializing = 2,
  Startup = 3,
  StartupMaster = 4,
  StartupNoControl = 5,
  StartupNoCar = 6,
  StartupNoFw = 7,
  DashcamMode = 8,
  InvalidLkasSetting = 9,
  CruiseMismatch = 10,
  CarUnrecognized = 11,
  StockAeb = 12,
  Fcw = 13,
  Ldw = 14,
  VehicleModelInvalid = 15,
  SteerTempUnavailableSilent = 16,
  PreDriverDistracted = 17,
  PromptDriverDistracted = 18,
  DriverDistracted = 19,
  PreDriverUnresponsive = 20,
  PromptDriverUnresponsive = 21,
  DriverUnresponsive = 22,
  ManualRestart = 23,
  ResumeRequired = 24,
  BelowSteerSpeed = 25,
  PreLaneChangeLeft = 26,
  PreLaneChangeRight = 27,
  LaneChangeBlocked = 28,
  LaneChange = 29,
  SteerSaturated = 30,
  FanMalfunction = 31,
  CameraMalfunction = 32,
  CameraFrameRate = 33,
  GpsMalfunction = 34,
  LocalizerMalfunction = 35,
  PcmEnable = 36,
  ButtonEnable = 37,
  PcmDisable = 38,
  ButtonCancel = 39,
  BrakeHold = 40,
  ParkBrake = 41,
  PedalPressed = 42,
  PreEnableStandstill = 43,
  GasPressedOverride = 44,
  SteerOverride = 45,
  WrongCarMode = 46,
  ResumeBlocked = 47,
  WrongCruiseMode = 48,
  SteerTempUnavailable = 49,
  SteerTimeLimit = 50,
  OutOfSpace = 51,
  BelowEngageSpeed = 52,
  SensorDataInvalid = 53,
  NoGps = 54,
  SoundsUnavailable = 55,
  TooDistracted = 56,
  Overheat = 57,
  WrongGear = 58,
  CalibrationInvalid = 59,
  CalibrationIncomplete = 60,
  CalibrationRecalibrating = 61,
  DoorOpen = 62,
  SeatbeltNotLatched = 63,
  EspDisabled = 64,
  LowBattery = 65,
  CommIssue = 66,
  CommIssueAvgFreq = 67,
  ControlsdLagging = 68,
  ProcessNotRunning = 69,
  RadarFault = 70,
  ModeldLagging = 71,
  PosenetInvalid = 72,
  DeviceFalling = 73,
  LowMemory = 74,
  HighCpuUsage = 75,
  AccFaulted = 76,
  ControlsMismatch = 77,
  RoadCameraError = 78,
  WideRoadCameraError = 79,
  DriverCameraError = 80,
  UsbError = 81,
  CanError = 82,
  CanBusMissing = 83,
  SteerUnavailable = 84,
  ReverseGear = 85,
  CruiseDisabled = 86,
  PlannerError = 87,
  RelayMalfunction = 88,
  SpeedTooLow = 89,
  SpeedTooHigh = 90,
  LowSpeedLockout = 91,
  LkasDisabled = 92,
  VehicleSensorsInvalid = 93,
  Count = 94
};

struct StockEventSpec {
  const char* name;
  uint32_t et_mask;
  const char* text1;
  const char* text2;
  AlertStatus status;
  AlertSize size;
  AlertPriority priority;
  VisualAlert visual_alert;
  AudibleAlert audible_alert;
  int64_t duration_frames;
  int64_t creation_delay_frames;
  double alert_rate;
};

inline constexpr std::array<StockEventSpec, kNumStockEvents> kStockEventSpecs = {{
    {"stockFcw", 0u, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"joystickDebug", et::kWarning | et::kPermanent, "Joystick Mode", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"controlsInitializing", et::kNoEntry, "openpilot Unavailable", "System Initializing", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"startup", et::kPermanent, "Be ready to take over at any time", "Always keep hands on wheel and eyes on road", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 500, 0, 0.00},
    {"startupMaster", et::kPermanent, "Startup Master", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"startupNoControl", et::kPermanent | et::kNoEntry, "Dashcam mode", "Always keep hands on wheel and eyes on road", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 500, 0, 0.00},
    {"startupNoCar", et::kPermanent, "Dashcam mode for unsupported car", "Always keep hands on wheel and eyes on road", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 500, 0, 0.00},
    {"startupNoFw", et::kPermanent, "Car Unrecognized", "Check comma power connections", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 500, 0, 0.00},
    {"dashcamMode", et::kPermanent, "Dashcam Mode", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"invalidLkasSetting", et::kPermanent, "Stock LKAS is on", "Turn off stock LKAS to engage", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"cruiseMismatch", 0u, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"carUnrecognized", et::kPermanent, "Dashcam Mode", "Car Unrecognized", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"stockAeb", et::kPermanent | et::kNoEntry, "BRAKE!", "Stock AEB: Risk of Collision", AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest, VisualAlert::Fcw, AudibleAlert::None, 200, 0, 0.00},
    {"fcw", et::kPermanent, "BRAKE!", "Risk of Collision", AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest, VisualAlert::Fcw, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"ldw", et::kPermanent, "Lane Departure Detected", "", AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Low, VisualAlert::Ldw, AudibleAlert::Prompt, 300, 0, 0.00},
    {"vehicleModelInvalid", et::kNoEntry | et::kSoftDisable, "TAKE CONTROL IMMEDIATELY", "Vehicle Parameter Identification Failed", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"steerTempUnavailableSilent", et::kWarning, "Steering Temporarily Unavailable", "", AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Low, VisualAlert::SteerRequired, AudibleAlert::Prompt, 180, 0, 0.00},
    {"preDriverDistracted", et::kWarning, "Pay Attention", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 10, 0, 0.00},
    {"promptDriverDistracted", et::kWarning, "Pay Attention", "Driver Distracted", AlertStatus::UserPrompt, AlertSize::Mid, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::None, 10, 0, 0.00},
    {"driverDistracted", et::kWarning, "DISENGAGE IMMEDIATELY", "Driver Distracted", AlertStatus::Critical, AlertSize::Full, AlertPriority::High, VisualAlert::SteerRequired, AudibleAlert::WarningImmediate, 10, 0, 0.00},
    {"preDriverUnresponsive", et::kWarning, "Touch Steering Wheel: No Face Detected", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::SteerRequired, AudibleAlert::None, 10, 0, 0.75},
    {"promptDriverUnresponsive", et::kWarning, "Touch Steering Wheel", "Driver Unresponsive", AlertStatus::UserPrompt, AlertSize::Mid, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::None, 10, 0, 0.00},
    {"driverUnresponsive", et::kWarning, "DISENGAGE IMMEDIATELY", "Driver Unresponsive", AlertStatus::Critical, AlertSize::Full, AlertPriority::High, VisualAlert::SteerRequired, AudibleAlert::WarningImmediate, 10, 0, 0.00},
    {"manualRestart", et::kWarning, "TAKE CONTROL", "Resume Driving Manually", AlertStatus::UserPrompt, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"resumeRequired", et::kWarning, "Press Resume to Exit Standstill", "", AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Mid, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"belowSteerSpeed", et::kWarning, "Below Steer Speed", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"preLaneChangeLeft", et::kWarning, "Steer Left to Start Lane Change Once Safe", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 10, 0, 0.75},
    {"preLaneChangeRight", et::kWarning, "Steer Right to Start Lane Change Once Safe", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 10, 0, 0.75},
    {"laneChangeBlocked", et::kWarning, "Car Detected in Blindspot", "", AlertStatus::UserPrompt, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::Prompt, 10, 0, 0.00},
    {"laneChange", et::kWarning, "Changing Lanes", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 10, 0, 0.00},
    {"steerSaturated", et::kWarning, "Take Control", "Turn Exceeds Steering Limit", AlertStatus::UserPrompt, AlertSize::Mid, AlertPriority::Low, VisualAlert::SteerRequired, AudibleAlert::PromptRepeat, 200, 0, 0.00},
    {"fanMalfunction", et::kPermanent, "Fan Malfunction", "Likely Hardware Issue", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"cameraMalfunction", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Camera Malfunction", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"cameraFrameRate", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Camera Frame Rate Low", "Reboot your Device", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"gpsMalfunction", et::kPermanent, "GPS Malfunction", "Likely Hardware Issue", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"localizerMalfunction", 0u, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"pcmEnable", et::kEnable, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Mid, VisualAlert::None, AudibleAlert::Engage, 20, 0, 0.00},
    {"buttonEnable", et::kEnable, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Mid, VisualAlert::None, AudibleAlert::Engage, 20, 0, 0.00},
    {"pcmDisable", et::kUserDisable, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Mid, VisualAlert::None, AudibleAlert::Disengage, 20, 0, 0.00},
    {"buttonCancel", et::kUserDisable | et::kNoEntry, "openpilot Unavailable", "Cancel Pressed", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"brakeHold", et::kUserDisable | et::kNoEntry, "openpilot Unavailable", "Brake Hold Active", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"parkBrake", et::kUserDisable | et::kNoEntry, "openpilot Unavailable", "Parking Brake Engaged", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"pedalPressed", et::kUserDisable | et::kNoEntry, "openpilot Unavailable", "Pedal Pressed", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"preEnableStandstill", et::kPreEnable, "Release Brake to Engage", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 10, 100, 0.00},
    {"gasPressedOverride", et::kOverrideLongitudinal, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 10, 0, 0.00},
    {"steerOverride", et::kOverrideLateral, "", "", AlertStatus::Normal, AlertSize::None, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 10, 0, 0.00},
    {"wrongCarMode", et::kUserDisable | et::kNoEntry, "Wrong Car Mode", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"resumeBlocked", et::kNoEntry, "openpilot Unavailable", "Press Set to Engage", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"wrongCruiseMode", et::kUserDisable | et::kNoEntry, "openpilot Unavailable", "Adaptive Cruise Disabled", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"steerTempUnavailable", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Steering Temporarily Unavailable", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"steerTimeLimit", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Vehicle Steering Time Limit", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"outOfSpace", et::kPermanent | et::kNoEntry, "Out Of Space", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"belowEngageSpeed", et::kNoEntry, "Below Engage Speed", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"sensorDataInvalid", et::kPermanent | et::kNoEntry | et::kSoftDisable, "Sensor Data Invalid", "Ensure device is mounted securely", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 100, 0.00},
    {"noGps", et::kPermanent, "No Gps", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"soundsUnavailable", et::kPermanent | et::kNoEntry, "Speaker not found", "Reboot your Device", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"tooDistracted", et::kNoEntry, "openpilot Unavailable", "Distraction Level Too High", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Low, VisualAlert::None, AudibleAlert::Refuse, 300, 0, 0.00},
    {"overheat", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Overheat", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"wrongGear", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL", "Gear not D", AlertStatus::UserPrompt, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"calibrationInvalid", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Calibration Invalid", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"calibrationIncomplete", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Calibration Incomplete", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"calibrationRecalibrating", et::kPermanent | et::kSoftDisable | et::kNoEntry, "Calibration Recalibrating", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"doorOpen", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL", "Door Open", AlertStatus::UserPrompt, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"seatbeltNotLatched", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL", "Seatbelt Unlatched", AlertStatus::UserPrompt, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"espDisabled", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Electronic Stability Control Disabled", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"lowBattery", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Low Battery", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"commIssue", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Communication Issue between Processes", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"commIssueAvgFreq", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Low Communication Rate between Processes", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"controlsdLagging", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Controls Lagging", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"processNotRunning", et::kNoEntry | et::kSoftDisable, "TAKE CONTROL IMMEDIATELY", "Process Not Running", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"radarFault", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Radar Error: Restart the Car", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"modeldLagging", et::kSoftDisable | et::kNoEntry | et::kPermanent, "Modeld Lagging", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"posenetInvalid", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Posenet Speed Invalid", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"deviceFalling", et::kSoftDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Device Fell Off Mount", AlertStatus::Critical, AlertSize::Full, AlertPriority::Mid, VisualAlert::SteerRequired, AudibleAlert::WarningSoft, 200, 0, 0.00},
    {"lowMemory", et::kSoftDisable | et::kPermanent | et::kNoEntry, "Low Memory", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"highCpuUsage", et::kNoEntry, "High Cpu Usage", "", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"accFaulted", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "Cruise Fault: Restart the car to engage", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"controlsMismatch", et::kImmediateDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Controls Mismatch", AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest, VisualAlert::SteerRequired, AudibleAlert::WarningImmediate, 300, 0, 0.00},
    {"roadCameraError", et::kPermanent, "Camera CRC Error - Road", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 100, 3000, 0.00},
    {"wideRoadCameraError", et::kPermanent, "Camera CRC Error - Road Fisheye", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 100, 3000, 0.00},
    {"driverCameraError", et::kPermanent, "Camera CRC Error - Driver", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 100, 3000, 0.00},
    {"usbError", et::kSoftDisable | et::kPermanent | et::kNoEntry, "USB Error: Reboot Your Device", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"canError", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "CAN Error: Check Connections", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 100, 100, 0.00},
    {"canBusMissing", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "CAN Bus Disconnected: Likely Faulty Cable", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Low, VisualAlert::None, AudibleAlert::None, 100, 100, 0.00},
    {"steerUnavailable", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "LKAS Fault: Restart the car to engage", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"reverseGear", et::kPermanent | et::kUserDisable | et::kNoEntry, "Reverse\nGear", "", AlertStatus::Normal, AlertSize::Full, AlertPriority::Lowest, VisualAlert::None, AudibleAlert::None, 20, 50, 0.00},
    {"cruiseDisabled", et::kImmediateDisable, "TAKE CONTROL IMMEDIATELY", "Cruise Is Off", AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest, VisualAlert::SteerRequired, AudibleAlert::WarningImmediate, 300, 0, 0.00},
    {"plannerError", et::kImmediateDisable | et::kNoEntry, "TAKE CONTROL IMMEDIATELY", "Planner Solution Error", AlertStatus::Critical, AlertSize::Full, AlertPriority::Highest, VisualAlert::SteerRequired, AudibleAlert::WarningImmediate, 300, 0, 0.00},
    {"relayMalfunction", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "Harness Relay Malfunction", "Check Hardware", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"speedTooLow", et::kImmediateDisable, "openpilot Canceled", "Speed too low", AlertStatus::Normal, AlertSize::Mid, AlertPriority::High, VisualAlert::None, AudibleAlert::Disengage, 300, 0, 0.00},
    {"speedTooHigh", et::kWarning | et::kNoEntry, "Speed Too High", "Model uncertain at this speed", AlertStatus::UserPrompt, AlertSize::Mid, AlertPriority::High, VisualAlert::SteerRequired, AudibleAlert::PromptRepeat, 400, 0, 0.00},
    {"lowSpeedLockout", et::kPermanent | et::kNoEntry, "Cruise Fault: Restart the car to engage", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"lkasDisabled", et::kPermanent | et::kNoEntry, "LKAS Disabled: Enable LKAS to engage", "", AlertStatus::Normal, AlertSize::Small, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
    {"vehicleSensorsInvalid", et::kImmediateDisable | et::kPermanent | et::kNoEntry, "Vehicle Sensors Calibrating", "Drive to Calibrate", AlertStatus::Normal, AlertSize::Mid, AlertPriority::Lower, VisualAlert::None, AudibleAlert::None, 20, 0, 0.00},
}};

inline constexpr const StockEventSpec& get_stock_event_spec(StockEventName ev) noexcept {
  const size_t i = static_cast<size_t>(ev);
  return kStockEventSpecs[i < kNumStockEvents ? i : 0];
}

}  // namespace lp
