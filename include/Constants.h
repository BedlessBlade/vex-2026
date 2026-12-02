#pragma once

#include <cstdint>

using namespace std;



static constexpr bool kClosedLoopDrive = true;

static constexpr bool kTeleopUsePointFollower = true;

static constexpr float kTeleopMaxSpeed = 0.40f;        // m/s
static constexpr float kTeleopMaxAngularSpeed = 0.75f; // rad/s

static constexpr float kTeleopMaxPositionError = 0.25f; // m
static constexpr float kTeleopMaxHeadingError = 0.25f;  // rad


static constexpr double kWheelDiameter = 0.1016; // meters
static constexpr double kWheelRadius = kWheelDiameter / 2.0;

static constexpr double kInverseSqrt2 = 0.70710678118654752440;

static constexpr double kPi = 3.14159265358979323846;

static constexpr float kDriveGearRatio = 1.0f;

static constexpr float kWheelCircumference = kPi * kWheelDiameter;

static constexpr float kMetersPerDegree = (kWheelCircumference / 360.0f) / kDriveGearRatio;

static constexpr int8_t kFrontLeftMotorPort = 1;
static constexpr int8_t kFrontRightMotorPort = 2;
static constexpr int8_t kBackLeftMotorPort = 3;
static constexpr int8_t kBackRightMotorPort = 4;
static constexpr int8_t kImuPort = 5;
static constexpr int8_t kAiVisionPort = 6;


static constexpr float kDegreesToRadians = kPi / 180.0f;
static constexpr float kRadiansToDegrees = 180.0f / kPi;

static constexpr float kJoystickScale = 1.0f / 127.0f;

static constexpr uint8_t kAIVisionPort = 6;
static constexpr uint16_t kVisionPeriodMs = 50;

static constexpr short kMaxRPM = 200;

static constexpr float kSlowTranslationScale = 0.35f;
static constexpr float kSlowRotationScale = 0.25f;

static constexpr float kTranslationExpo = 0.60f;
static constexpr float kRotationExpo = 0.75f;

static constexpr float kTranslationDeadband = 0.04f;
static constexpr float kRotationDeadband = 0.04f;

static constexpr float kDriveP = 40.0f;
static constexpr float kDriveI = 10.0f;
static constexpr float kDriveD = 0.0f;

static constexpr float kDriveTau = 0.5f;

static constexpr int16_t kMinVoltage = -12000;
static constexpr int16_t kMaxVoltage = 12000;

static constexpr uint8_t kLoopPeriodMs = 10;
static constexpr float kLoopPeriod = kLoopPeriodMs / 1000.0f;

static constexpr float kPathXP = 1.0f;
static constexpr float kPathXI = 0.0f;
static constexpr float kPathXD = 0.0f;

static constexpr float kPathYP = 1.0f;
static constexpr float kPathYI = 0.0f;
static constexpr float kPathYD = 0.0f;

static constexpr float kPathHeadingP = 2.0f;
static constexpr float kPathHeadingI = 0.0f;
static constexpr float kPathHeadingD = 0.0f;

static constexpr float kPathTau = 0.5f;

static constexpr float kMaxTranslationCorrection = 0.5f;
static constexpr float kMaxHeadingCorrection = 2.0f;

static constexpr float kPositionTolerance = 0.02f;
static constexpr float kHeadingTolerance = 0.035f;


static constexpr float kPointP = 0.5f;
static constexpr float kPointI = 0.0f;
static constexpr float kPointD = 0.0f;

static constexpr float kPointHeadingP = 0.8f;
static constexpr float kPointHeadingI = 0.0f;
static constexpr float kPointHeadingD = 0.0f;

static constexpr float kPointTau = 0.5f;

static constexpr float kPointMaxSpeed = 0.25f;
static constexpr float kPointMaxRotation = 0.20f;

static constexpr float kPointPositionTolerance = 0.02f;
static constexpr float kPointHeadingTolerance = 0.035f;

static constexpr uint16_t kPointTimeoutMs = 5000;

static constexpr float kWaypointTolerance = 0.10f;
static constexpr uint32_t kPathTimeoutMs = 15000;

