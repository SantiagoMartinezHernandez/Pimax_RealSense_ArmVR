using System;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using UnityEngine;

namespace PsychophysicsVR.Tracking
{
    /// <summary>
    /// v6.0 Dual-Arm + Dual-21-Finger Receiver with Continuous 90/120Hz Kalman Prediction
    /// and Background Torso-Axis Auto-Calibration.
    /// Eliminates 30-60 Hz sample-and-hold judder by predicting joint states every VR frame
    /// and updates measurements with adaptive confidence covariance when UDP packets arrive.
    /// </summary>
    public class RealSenseArmReceiver : MonoBehaviour
    {
        [Header("Network Settings")]
        public int udpPort = 5055;

        [Header("Coordinate Calibration & Continuous Auto-Alignment")]
        public Transform avatarShoulderAnchor;
        public Transform leftAvatarShoulderAnchor;
        public Transform cameraOrientationReference;

        [Tooltip("When enabled, automatically aligns camera yaw & arm scale in the background from both shoulders—no manual per-user calibration required!")]
        public bool continuousAutoCalibration = true;

        [Tooltip("Total upper + forearm length of the Unity avatar in meters (used for auto-scaling).")]
        public float avatarTargetTotalArmLength = 0.53f;

        [Tooltip("Horizontal angle offset (degrees) of the physical D455C camera relative to the user.")]
        [Range(-180f, 180f)]
        public float cameraYawOffsetDeg = 0f;

        [Tooltip("Vertical tilt angle (degrees) of the physical D455C camera (solved automatically by Guided 3D Path Calibration).")]
        [Range(-45f, 45f)]
        public float cameraPitchOffsetDeg = 0f;

        [Tooltip("Roll tilt angle (degrees) of the physical D455C camera (solved automatically by Guided 3D Path Calibration).")]
        [Range(-45f, 45f)]
        public float cameraRollOffsetDeg = 0f;

        [Tooltip("Scale multiplier to match the participant's real arm length to the Unity avatar's arm length.")]
        public float armScale = 1.0f;

        [Tooltip("Mirror X axis (keep true when the D455C camera is facing the user).")]
        public bool mirrorX = true;

        [Header("Extrinsic Camera-to-OpenXR Registration (Solved by 5-Stop 6-DOF Calibration)")]
        public bool useExtrinsicCameraRegistration = false;
        public Quaternion extrinsicCamToTrackingRot = Quaternion.identity;
        public Vector3 extrinsicCamToTrackingPos = Vector3.zero;
        public float extrinsicCamScale = 1.0f;
        public float measuredUpperArmLengthMeters = 0.28f;
        public float measuredForearmLengthMeters = 0.25f;

        [Header("Continuous-Discrete Kalman Filter Tuning")]
        [Tooltip("Process velocity noise (higher = faster response to sudden acceleration, lower = smoother).")]
        [Range(0.2f, 12.0f)]
        public float kalmanProcessNoiseVel = 2.8f;

        [Tooltip("Base measurement variance (higher = trusts Kalman model more over noisy sensor frames).")]
        [Range(0.00002f, 0.005f)]
        public float kalmanMeasurementNoiseBase = 0.00025f;

        [Tooltip("Biomechanical velocity damping rate (1/s) during inter-frame prediction.")]
        [Range(1.0f, 10.0f)]
        public float kalmanVelocityDamping = 3.5f;

        [Header("v7.3 Low-Latency Turbo Mode")]
        public bool lowLatencyTurboMode = true;

        [Tooltip("Forward kinematic velocity lead prediction (ms) to cancel camera + inference delay on brisk reaches.")]
        [Range(0f, 55f)]
        public float turboVelocityLeadMs = 30f;

        [Tooltip("Widened Huber innovation radius (m) during Turbo mode so fast swings do not hit a speed wall.")]
        [Range(0.08f, 0.40f)]
        public float turboHuberRadius = 0.28f;

        // Legacy fields kept serialized for compatibility
        [HideInInspector] public float filterMinCutoff = 2.2f;
        [HideInInspector] public float filterBeta = 0.22f;
        [HideInInspector] public float motionPredictionMs = 12f;

        [Header("Live Telemetry (Read-Only)")]
        [Range(0f, 1f)] public float trackingConfidence;
        [Range(0f, 1f)] public float leftTrackingConfidence;
        [Range(0f, 1f)] public float depthSensorValidRatio;
        public bool handFingersTracked;
        public bool leftHandFingersTracked;
        public float measuredRealArmLengthMeters;
        public int packetsReceivedCount;
        public int remotePythonArmMode = -1;
        public bool autoCalibrationLocked;
        public float pythonPipelineLatencyMs;
        public float udpPacketRateHz;
        public float packetAgeMs;
        public float rightWristSpeedMps;
        public float leftWristSpeedMps;

        public bool HasPendingUdpPacket
        {
            get
            {
                lock (_lock)
                {
                    return _newPacketAvailable;
                }
            }
        }

        // Right Arm filtered joint positions in Unity World Space (updated at full VR frame rate)
        public Vector3 ShoulderPos { get; private set; }
        public Vector3 ElbowPos { get; private set; }
        public Vector3 WristPos { get; private set; }
        public Vector3 IndexPos { get; private set; }
        public Vector3 PinkyPos { get; private set; }
        public readonly Vector3[] HandLandmarksWorld = new Vector3[21];

        // Left Arm filtered joint positions in Unity World Space
        public Vector3 LeftShoulderPos { get; private set; }
        public Vector3 LeftElbowPos { get; private set; }
        public Vector3 LeftWristPos { get; private set; }
        public Vector3 LeftIndexPos { get; private set; }
        public Vector3 LeftPinkyPos { get; private set; }
        public readonly Vector3[] LeftHandLandmarksWorld = new Vector3[21];

        // Un-rotated local vectors in Unity camera space
        public Vector3 LocalShoulderToWrist { get; private set; }
        public Vector3 LocalLeftShoulderToWrist { get; private set; }
        public Vector3 LocalOppositeToActiveShoulder { get; private set; }

        // Full 3D Kalman-filtered joint positions in Unity-LH Camera Space (meters)
        public Vector3 CamRightShoulderPos { get; private set; }
        public Vector3 CamRightElbowPos { get; private set; }
        public Vector3 CamRightWristPos { get; private set; }
        public Vector3 CamRightPalmPos { get; private set; }
        public Vector3 CamLeftShoulderPos { get; private set; }
        public Vector3 CamLeftElbowPos { get; private set; }
        public Vector3 CamLeftWristPos { get; private set; }
        public Vector3 CamLeftPalmPos { get; private set; }

        public bool HasValidTracking => trackingConfidence > 0.30f || leftTrackingConfidence > 0.30f;

        // Thread-safe raw receive buffer
        private readonly object _lock = new object();
        private Vector3 _rawShoulder, _rawElbow, _rawWrist, _rawIndex, _rawPinky, _rawOppShoulder;
        private readonly Vector3[] _rawHandRel = new Vector3[21];
        private bool _rawHandActive;
        private float _rawConfidence;
        private float _rawDepthRatio;

        private Vector3 _rawLeftShoulder, _rawLeftElbow, _rawLeftWrist, _rawLeftIndex, _rawLeftPinky;
        private readonly Vector3[] _rawLeftHandRel = new Vector3[21];
        private bool _rawLeftHandActive;
        private float _rawLeftConfidence;
        private int _rawPythonArmMode = -1;
        private float _rawPythonLatencyMs;
        private long _lastPacketTicksUtc;
        private float _emaPacketIntervalMs = 16.7f;
        private float _lastFilterStepTime = -1f;
        private bool _hasDualArmPacket;
        private bool _newPacketAvailable;

        // Continuous-Discrete 3D Kalman Filters (Right Arm)
        private KalmanFilter3D _kalmanCamRightShoulder;
        private KalmanFilter3D _kalmanRelElbow;
        private KalmanFilter3D _kalmanRelWrist;
        private KalmanFilter3D _kalmanRelIndex;
        private KalmanFilter3D _kalmanRelPinky;
        private KalmanFilter3D _kalmanChestAxis;
        private readonly OneEuroFilterVector3[] _fingerFilters = new OneEuroFilterVector3[21];
        private readonly Vector3[] _filteredHandRelOffsets = new Vector3[21];

        // Continuous-Discrete 3D Kalman Filters (Left Arm)
        private KalmanFilter3D _kalmanCamLeftShoulder;
        private KalmanFilter3D _leftKalmanRelElbow;
        private KalmanFilter3D _leftKalmanRelWrist;
        private KalmanFilter3D _leftKalmanRelIndex;
        private KalmanFilter3D _leftKalmanRelPinky;
        private readonly OneEuroFilterVector3[] _leftFingerFilters = new OneEuroFilterVector3[21];
        private readonly Vector3[] _filteredLeftHandRelOffsets = new Vector3[21];

        private int _autoCalibSampleCount;
        private Camera _vrCam;

        private UdpClient _udpClient;
        private Thread _receiveThread;
        private volatile bool _isRunning;

        private void Awake()
        {
            _kalmanCamRightShoulder = new KalmanFilter3D(0.8f, kalmanMeasurementNoiseBase * 2.0f, 4.5f, 0.12f);
            _kalmanRelElbow = new KalmanFilter3D(kalmanProcessNoiseVel, kalmanMeasurementNoiseBase, kalmanVelocityDamping, 0.08f);
            _kalmanRelWrist = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase, kalmanVelocityDamping, 0.10f);
            _kalmanRelIndex = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase * 1.5f, kalmanVelocityDamping, 0.10f);
            _kalmanRelPinky = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase * 1.5f, kalmanVelocityDamping, 0.10f);
            _kalmanChestAxis = new KalmanFilter3D(0.4f, 0.002f, 4.0f, 0.05f);

            _kalmanCamLeftShoulder = new KalmanFilter3D(0.8f, kalmanMeasurementNoiseBase * 2.0f, 4.5f, 0.12f);
            _leftKalmanRelElbow = new KalmanFilter3D(kalmanProcessNoiseVel, kalmanMeasurementNoiseBase, kalmanVelocityDamping, 0.08f);
            _leftKalmanRelWrist = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase, kalmanVelocityDamping, 0.10f);
            _leftKalmanRelIndex = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase * 1.5f, kalmanVelocityDamping, 0.10f);
            _leftKalmanRelPinky = new KalmanFilter3D(kalmanProcessNoiseVel * 1.25f, kalmanMeasurementNoiseBase * 1.5f, kalmanVelocityDamping, 0.10f);

            for (int i = 0; i < 21; i++)
            {
                _fingerFilters[i] = new OneEuroFilterVector3(3.2f, 0.25f, 1.0f, 4.0f);
                _leftFingerFilters[i] = new OneEuroFilterVector3(3.2f, 0.25f, 1.0f, 4.0f);
            }

            if (avatarShoulderAnchor == null)
                avatarShoulderAnchor = this.transform;
            if (cameraOrientationReference == null)
                cameraOrientationReference = this.transform;
        }

        private void Start()
        {
            _vrCam = Camera.main != null ? Camera.main : UnityEngine.Object.FindFirstObjectByType<Camera>();
            StartUdpReceiver();
        }

        private void OnValidate()
        {
            SyncKalmanParams();
        }

        private void SyncKalmanParams()
        {
            if (_kalmanRelElbow == null) return;

            if (_kalmanCamRightShoulder != null) _kalmanCamRightShoulder.measurementNoiseBase = kalmanMeasurementNoiseBase * 2.0f;
            if (_kalmanCamLeftShoulder != null) _kalmanCamLeftShoulder.measurementNoiseBase = kalmanMeasurementNoiseBase * 2.0f;

            ApplyKalmanTuning(_kalmanRelElbow, 1.0f);
            ApplyKalmanTuning(_kalmanRelWrist, 1.25f);
            ApplyKalmanTuning(_kalmanRelIndex, 1.25f);
            ApplyKalmanTuning(_kalmanRelPinky, 1.25f);

            ApplyKalmanTuning(_leftKalmanRelElbow, 1.0f);
            ApplyKalmanTuning(_leftKalmanRelWrist, 1.25f);
            ApplyKalmanTuning(_leftKalmanRelIndex, 1.25f);
            ApplyKalmanTuning(_leftKalmanRelPinky, 1.25f);
        }

        private void ApplyKalmanTuning(KalmanFilter3D kf, float velMultiplier)
        {
            if (lowLatencyTurboMode)
            {
                kf.enableAdaptiveTurbo = true;
                kf.processNoiseVel = Mathf.Max(kalmanProcessNoiseVel, 10.0f) * velMultiplier;
                kf.measurementNoiseBase = kalmanMeasurementNoiseBase;
                kf.velocityDampingRate = 1.4f;
                kf.huberInnovationRadius = turboHuberRadius;
            }
            else
            {
                kf.enableAdaptiveTurbo = false;
                kf.processNoiseVel = kalmanProcessNoiseVel * velMultiplier;
                kf.measurementNoiseBase = kalmanMeasurementNoiseBase;
                kf.velocityDampingRate = kalmanVelocityDamping;
                kf.huberInnovationRadius = velMultiplier > 1.05f ? 0.10f : 0.08f;
            }
        }

        private Vector3 ConvertRealSenseToUnityLocal(Vector3 rsPt)
        {
            float x = mirrorX ? -rsPt.x : rsPt.x;
            float y = -rsPt.y;
            float z = mirrorX ? -rsPt.z : rsPt.z;
            return new Vector3(x, y, z);
        }

        public void ResetAutoCalibrationLock()
        {
            _autoCalibSampleCount = 0;
            autoCalibrationLocked = false;
        }

        public Transform GetXRTrackingSpace()
        {
            return (_vrCam != null && _vrCam.transform.parent != null) ? _vrCam.transform.parent : null;
        }

        public Vector3 TransformCameraPointToWorld(Vector3 camPt)
        {
            Vector3 trackingPt = extrinsicCamToTrackingPos + extrinsicCamToTrackingRot * (camPt * extrinsicCamScale);
            Transform ts = GetXRTrackingSpace();
            return ts != null ? ts.TransformPoint(trackingPt) : trackingPt;
        }

        public Quaternion GetExtrinsicCameraToWorldRotation()
        {
            Transform ts = GetXRTrackingSpace();
            return ts != null ? ts.rotation * extrinsicCamToTrackingRot : extrinsicCamToTrackingRot;
        }

        public void ApplyExtrinsicCalibration(Quaternion camToTrackingRot, Vector3 camToTrackingPos, float scale)
        {
            extrinsicCamToTrackingRot = camToTrackingRot.normalized;
            extrinsicCamToTrackingPos = camToTrackingPos;
            extrinsicCamScale = Mathf.Clamp(scale, 0.55f, 1.85f);
            useExtrinsicCameraRegistration = true;
            continuousAutoCalibration = false;

            armScale = extrinsicCamScale;
            Vector3 euler = extrinsicCamToTrackingRot.eulerAngles;
            cameraPitchOffsetDeg = NormalizeSignedAngle(euler.x);
            cameraYawOffsetDeg = NormalizeSignedAngle(euler.y);
            cameraRollOffsetDeg = NormalizeSignedAngle(euler.z);
        }

        private static float NormalizeSignedAngle(float deg)
        {
            deg %= 360f;
            if (deg > 180f) deg -= 360f;
            if (deg < -180f) deg += 360f;
            return deg;
        }

        private static Vector3 ComputeAnatomicalPalmCenter(Vector3 wrist, Vector3 elbow, Vector3 idx, Vector3 pky)
        {
            Vector3 knuckleMid = (idx + pky) * 0.5f;
            Vector3 wristToKnuckle = knuckleMid - wrist;
            float dist = wristToKnuckle.magnitude;
            if (dist >= 0.03f && dist <= 0.15f)
            {
                return wrist + wristToKnuckle * 0.55f;
            }
            Vector3 foreDir = wrist - elbow;
            return foreDir.sqrMagnitude > 1e-5f ? wrist + foreDir.normalized * 0.065f : wrist;
        }

        public void CalibrateArmScaleToAvatar(float avatarTotalArmLength)
        {
            avatarTargetTotalArmLength = avatarTotalArmLength;
            if (measuredRealArmLengthMeters > 0.25f && avatarTotalArmLength > 0.1f)
            {
                armScale = Mathf.Clamp(avatarTotalArmLength / measuredRealArmLengthMeters, 0.55f, 1.85f);
                Debug.Log($"[RealSenseArmReceiver] Calibrated armScale = {armScale:F3} " +
                          $"(Real D455C arm = {measuredRealArmLengthMeters:F3}m, Avatar arm = {avatarTotalArmLength:F3}m)");
            }
        }

        private void Update()
        {
            float now = Time.unscaledTime;
            float dt = (_lastFilterStepTime < 0f)
                ? Mathf.Clamp(Time.unscaledDeltaTime, 0.001f, 0.05f)
                : Mathf.Clamp(now - _lastFilterStepTime, 0.0005f, 0.05f);
            _lastFilterStepTime = now;
            StepFiltersAndProject(dt);
        }

        /// <summary>
        /// Called in Application.onBeforeRender to ingest late-arriving UDP packets or advance Kalman
        /// velocity lead right before the Pimax HMD scanout, eliminating up to 1 full VR frame of lag.
        /// </summary>
        public bool RefreshForBeforeRender()
        {
            float now = Time.unscaledTime;
            float subDt = _lastFilterStepTime < 0f ? 0f : (now - _lastFilterStepTime);
            bool hasPending = HasPendingUdpPacket;
            if (!hasPending && subDt < 0.002f)
                return false;

            _lastFilterStepTime = now;
            StepFiltersAndProject(Mathf.Clamp(subDt, 0.0005f, 0.03f));
            return true;
        }

        private void StepFiltersAndProject(float dt)
        {
            SyncKalmanParams();

            for (int i = 0; i < 21; i++)
            {
                if (lowLatencyTurboMode)
                {
                    _fingerFilters[i].minCutoff = 5.2f;
                    _fingerFilters[i].beta = 0.65f;
                    _fingerFilters[i].maxSpeedMetersPerSec = 8.0f;
                    _leftFingerFilters[i].minCutoff = 5.2f;
                    _leftFingerFilters[i].beta = 0.65f;
                    _leftFingerFilters[i].maxSpeedMetersPerSec = 8.0f;
                }
                else
                {
                    _fingerFilters[i].minCutoff = 3.2f;
                    _fingerFilters[i].beta = 0.25f;
                    _fingerFilters[i].maxSpeedMetersPerSec = 4.0f;
                    _leftFingerFilters[i].minCutoff = 3.2f;
                    _leftFingerFilters[i].beta = 0.25f;
                    _leftFingerFilters[i].maxSpeedMetersPerSec = 4.0f;
                }
            }

            if (_vrCam == null)
                _vrCam = Camera.main;

            Vector3 s, e, w, idx, pky, oppS;
            Vector3 ls, le, lw, lidx, lpky;
            float conf, lConf, depthRatio, rawPyLat, emaIntervalMs;
            long pktTicks;
            bool handActive, lHandActive, hasDual, hasNew;

            lock (_lock)
            {
                hasNew = _newPacketAvailable;
                s = _rawShoulder;
                e = _rawElbow;
                w = _rawWrist;
                idx = _rawIndex;
                pky = _rawPinky;
                oppS = _rawOppShoulder;
                conf = _rawConfidence;
                depthRatio = _rawDepthRatio;
                handActive = _rawHandActive;

                ls = _rawLeftShoulder;
                le = _rawLeftElbow;
                lw = _rawLeftWrist;
                lidx = _rawLeftIndex;
                lpky = _rawLeftPinky;
                lConf = _rawLeftConfidence;
                lHandActive = _rawLeftHandActive;
                hasDual = _hasDualArmPacket;
                remotePythonArmMode = _rawPythonArmMode;
                rawPyLat = _rawPythonLatencyMs;
                pktTicks = _lastPacketTicksUtc;
                emaIntervalMs = _emaPacketIntervalMs;

                _newPacketAvailable = false;
            }

            if (pktTicks > 0)
            {
                packetAgeMs = Mathf.Clamp((float)((DateTime.UtcNow.Ticks - pktTicks) / (double)TimeSpan.TicksPerMillisecond), 0f, 500f);
                udpPacketRateHz = 1000f / Mathf.Max(4f, emaIntervalMs);
            }

            if (!hasNew && trackingConfidence <= 0f && leftTrackingConfidence <= 0f) return;

            float now = Time.unscaledTime;

            // --- 1. Predict Continuously at 90/120 Hz VR Frame Rate (Zero Sample-and-Hold Staircase!) ---
            _kalmanCamRightShoulder.Predict(dt);
            _kalmanRelElbow.Predict(dt);
            _kalmanRelWrist.Predict(dt);
            _kalmanRelIndex.Predict(dt);
            _kalmanRelPinky.Predict(dt);
            _kalmanChestAxis.Predict(dt);

            _kalmanCamLeftShoulder.Predict(dt);
            _leftKalmanRelElbow.Predict(dt);
            _leftKalmanRelWrist.Predict(dt);
            _leftKalmanRelIndex.Predict(dt);
            _leftKalmanRelPinky.Predict(dt);

            // --- 2. Apply Adaptive Kalman Measurement Update When UDP Packet Arrives ---
            if (hasNew)
            {
                packetsReceivedCount++;
                if (rawPyLat > 0.01f)
                {
                    pythonPipelineLatencyMs = pythonPipelineLatencyMs <= 0.01f
                        ? rawPyLat
                        : Mathf.Lerp(pythonPipelineLatencyMs, rawPyLat, 0.25f);
                }
                trackingConfidence = conf;
                leftTrackingConfidence = hasDual ? lConf : conf;
                depthSensorValidRatio = depthRatio;
                handFingersTracked = handActive;
                leftHandFingersTracked = hasDual ? lHandActive : false;

                float realUpper = Vector3.Distance(s, e);
                float realFore = Vector3.Distance(e, w);
                float leftUpper = Vector3.Distance(ls, le);
                float leftFore = Vector3.Distance(le, lw);

                bool useLeftLen = hasDual && (lConf > conf + 0.05f || conf < 0.35f) && leftUpper + leftFore > 0.25f;
                float activeUpper = useLeftLen ? leftUpper : realUpper;
                float activeFore = useLeftLen ? leftFore : realFore;

                if (activeUpper >= 0.18f && activeUpper <= 0.42f)
                    measuredUpperArmLengthMeters = Mathf.Lerp(measuredUpperArmLengthMeters, activeUpper, 0.08f);
                if (activeFore >= 0.16f && activeFore <= 0.38f)
                    measuredForearmLengthMeters = Mathf.Lerp(measuredForearmLengthMeters, activeFore, 0.08f);

                if (activeUpper + activeFore > 0.25f && activeUpper + activeFore < 1.1f)
                {
                    measuredRealArmLengthMeters = Mathf.Lerp(
                        measuredRealArmLengthMeters <= 0.01f ? (activeUpper + activeFore) : measuredRealArmLengthMeters,
                        activeUpper + activeFore,
                        0.10f
                    );
                }

                // Right Arm Kalman measurement update (both camera-space shoulder & shoulder-relative kinematics)
                _kalmanCamRightShoulder.UpdateMeasurement(s, conf);
                _kalmanRelElbow.UpdateMeasurement(e - s, conf);
                _kalmanRelWrist.UpdateMeasurement(w - s, conf);
                _kalmanRelIndex.UpdateMeasurement(idx - s, conf);
                _kalmanRelPinky.UpdateMeasurement(pky - s, conf);

                if (oppS.sqrMagnitude > 0.01f)
                {
                    _kalmanChestAxis.UpdateMeasurement(s - oppS, conf);
                }

                if (handActive)
                {
                    lock (_lock)
                    {
                        for (int i = 0; i < 21; i++)
                        {
                            _filteredHandRelOffsets[i] = _fingerFilters[i].Filter(_rawHandRel[i], now, 0f);
                        }
                    }
                }

                // Left Arm Kalman measurement update
                if (hasDual)
                {
                    _kalmanCamLeftShoulder.UpdateMeasurement(ls, lConf);
                    _leftKalmanRelElbow.UpdateMeasurement(le - ls, lConf);
                    _leftKalmanRelWrist.UpdateMeasurement(lw - ls, lConf);
                    _leftKalmanRelIndex.UpdateMeasurement(lidx - ls, lConf);
                    _leftKalmanRelPinky.UpdateMeasurement(lpky - ls, lConf);

                    if (lHandActive)
                    {
                        lock (_lock)
                        {
                            for (int i = 0; i < 21; i++)
                            {
                                _filteredLeftHandRelOffsets[i] = _leftFingerFilters[i].Filter(_rawLeftHandRel[i], now, 0f);
                            }
                        }
                    }
                }

                // --- 3. Continuous Background Torso-Axis Auto-Calibration ---
                if (!useExtrinsicCameraRegistration && continuousAutoCalibration && oppS.sqrMagnitude > 0.04f && conf > 0.55f)
                {
                    RunBackgroundAutoCalibration(dt);
                }
            }

            // --- 4. Compute Un-Predicted Camera-Space Coordinates (for Exact Static 5-Stop Calibration) ---
            Vector3 predRelElbow = _kalmanRelElbow.Position;
            Vector3 predRelWrist = _kalmanRelWrist.Position;
            Vector3 predRelIndex = _kalmanRelIndex.Position;
            Vector3 predRelPinky = _kalmanRelPinky.Position;

            rightWristSpeedMps = _kalmanRelWrist.Velocity.magnitude;
            leftWristSpeedMps = _leftKalmanRelWrist.Initialized ? _leftKalmanRelWrist.Velocity.magnitude : rightWristSpeedMps;

            LocalShoulderToWrist = predRelWrist;
            LocalOppositeToActiveShoulder = _kalmanChestAxis.Position;

            Vector3 camRS = _kalmanCamRightShoulder.Position;
            CamRightShoulderPos = camRS;
            CamRightElbowPos = camRS + predRelElbow;
            CamRightWristPos = camRS + predRelWrist;
            Vector3 camRIdx = camRS + predRelIndex;
            Vector3 camRPky = camRS + predRelPinky;
            CamRightPalmPos = ComputeAnatomicalPalmCenter(CamRightWristPos, CamRightElbowPos, camRIdx, camRPky);

            // Live world projection uses damped velocity lead prediction when Turbo Mode is enabled
            float leadSec = lowLatencyTurboMode ? (turboVelocityLeadMs * 0.001f) : 0f;
            Vector3 leadRelElbow = _kalmanRelElbow.PredictLead(leadSec * 0.7f);
            Vector3 leadRelWrist = _kalmanRelWrist.PredictLead(leadSec);
            Vector3 leadRelIndex = _kalmanRelIndex.PredictLead(leadSec);
            Vector3 leadRelPinky = _kalmanRelPinky.PredictLead(leadSec);

            Vector3 lPredElbow = _leftKalmanRelElbow.Position;
            Vector3 lPredWrist = _leftKalmanRelWrist.Position;
            Vector3 lPredIndex = _leftKalmanRelIndex.Position;
            Vector3 lPredPinky = _leftKalmanRelPinky.Position;

            Vector3 lLeadElbow = _leftKalmanRelElbow.PredictLead(leadSec * 0.7f);
            Vector3 lLeadWrist = _leftKalmanRelWrist.PredictLead(leadSec);
            Vector3 lLeadIndex = _leftKalmanRelIndex.PredictLead(leadSec);
            Vector3 lLeadPinky = _leftKalmanRelPinky.PredictLead(leadSec);

            Vector3 camLS = _kalmanCamLeftShoulder.Initialized
                ? _kalmanCamLeftShoulder.Position
                : (camRS - _kalmanChestAxis.Position);

            if (_leftKalmanRelWrist.Initialized)
            {
                LocalLeftShoulderToWrist = lPredWrist;
                CamLeftShoulderPos = camLS;
                CamLeftElbowPos = camLS + lPredElbow;
                CamLeftWristPos = camLS + lPredWrist;
                Vector3 camLIdx = camLS + lPredIndex;
                Vector3 camLPky = camLS + lPredPinky;
                CamLeftPalmPos = ComputeAnatomicalPalmCenter(CamLeftWristPos, CamLeftElbowPos, camLIdx, camLPky);
            }

            if (useExtrinsicCameraRegistration)
            {
                Quaternion camToWorldRot = GetExtrinsicCameraToWorldRotation();
                ShoulderPos = TransformCameraPointToWorld(CamRightShoulderPos);
                ElbowPos = TransformCameraPointToWorld(camRS + leadRelElbow);
                WristPos = TransformCameraPointToWorld(camRS + leadRelWrist);
                IndexPos = TransformCameraPointToWorld(camRS + leadRelIndex);
                PinkyPos = TransformCameraPointToWorld(camRS + leadRelPinky);

                if (handFingersTracked)
                {
                    for (int i = 0; i < 21; i++)
                    {
                        HandLandmarksWorld[i] = WristPos + camToWorldRot * (_filteredHandRelOffsets[i] * extrinsicCamScale);
                    }
                    IndexPos = HandLandmarksWorld[5];
                    PinkyPos = HandLandmarksWorld[17];
                }

                if (_leftKalmanRelWrist.Initialized)
                {
                    LeftShoulderPos = TransformCameraPointToWorld(CamLeftShoulderPos);
                    LeftElbowPos = TransformCameraPointToWorld(camLS + lLeadElbow);
                    LeftWristPos = TransformCameraPointToWorld(camLS + lLeadWrist);
                    LeftIndexPos = TransformCameraPointToWorld(camLS + lLeadIndex);
                    LeftPinkyPos = TransformCameraPointToWorld(camLS + lLeadPinky);

                    if (leftHandFingersTracked)
                    {
                        for (int i = 0; i < 21; i++)
                        {
                            LeftHandLandmarksWorld[i] = LeftWristPos + camToWorldRot * (_filteredLeftHandRelOffsets[i] * extrinsicCamScale);
                        }
                        LeftIndexPos = LeftHandLandmarksWorld[5];
                        LeftPinkyPos = LeftHandLandmarksWorld[17];
                    }
                }
            }
            else
            {
                Quaternion baseRot = cameraOrientationReference != null ? cameraOrientationReference.rotation : Quaternion.identity;
                Quaternion yawRot = Quaternion.Euler(cameraPitchOffsetDeg, cameraYawOffsetDeg, cameraRollOffsetDeg) * baseRot;

                Vector3 worldRightShoulder = avatarShoulderAnchor != null ? avatarShoulderAnchor.position : transform.position;
                Vector3 worldLeftShoulder = leftAvatarShoulderAnchor != null ? leftAvatarShoulderAnchor.position : worldRightShoulder + new Vector3(-0.34f, 0f, 0f);

                ShoulderPos = worldRightShoulder;
                ElbowPos = worldRightShoulder + yawRot * (leadRelElbow * armScale);
                WristPos = worldRightShoulder + yawRot * (leadRelWrist * armScale);
                IndexPos = worldRightShoulder + yawRot * (leadRelIndex * armScale);
                PinkyPos = worldRightShoulder + yawRot * (leadRelPinky * armScale);

                if (handFingersTracked)
                {
                    for (int i = 0; i < 21; i++)
                    {
                        HandLandmarksWorld[i] = WristPos + yawRot * _filteredHandRelOffsets[i];
                    }
                    IndexPos = HandLandmarksWorld[5];
                    PinkyPos = HandLandmarksWorld[17];
                }

                if (_leftKalmanRelWrist.Initialized)
                {
                    LeftShoulderPos = worldLeftShoulder;
                    LeftElbowPos = worldLeftShoulder + yawRot * (lLeadElbow * armScale);
                    LeftWristPos = worldLeftShoulder + yawRot * (lLeadWrist * armScale);
                    LeftIndexPos = worldLeftShoulder + yawRot * (lLeadIndex * armScale);
                    LeftPinkyPos = worldLeftShoulder + yawRot * (lLeadPinky * armScale);

                    if (leftHandFingersTracked)
                    {
                        for (int i = 0; i < 21; i++)
                        {
                            LeftHandLandmarksWorld[i] = LeftWristPos + yawRot * _filteredLeftHandRelOffsets[i];
                        }
                        LeftIndexPos = LeftHandLandmarksWorld[5];
                        LeftPinkyPos = LeftHandLandmarksWorld[17];
                    }
                }
            }
        }

        private void RunBackgroundAutoCalibration(float dt)
        {
            Vector3 chestRightXZ = new Vector3(_kalmanChestAxis.Position.x, 0f, _kalmanChestAxis.Position.z);
            if (_vrCam == null || chestRightXZ.magnitude < 0.14f) return;

            Vector3 vrRightXZ = new Vector3(_vrCam.transform.right.x, 0f, _vrCam.transform.right.z).normalized;
            float rawChestAngle = Mathf.Atan2(chestRightXZ.x, chestRightXZ.z) * Mathf.Rad2Deg;
            float targetRightAngle = Mathf.Atan2(vrRightXZ.x, vrRightXZ.z) * Mathf.Rad2Deg;
            float targetYaw = Mathf.DeltaAngle(rawChestAngle, targetRightAngle);

            _autoCalibSampleCount++;
            if (_autoCalibSampleCount <= 30)
            {
                // Initial fast lock within the first ~1 second of seating
                cameraYawOffsetDeg = Mathf.LerpAngle(cameraYawOffsetDeg, targetYaw, 0.15f);
                if (measuredRealArmLengthMeters > 0.28f && avatarTargetTotalArmLength > 0.1f)
                {
                    float targetScale = Mathf.Clamp(avatarTargetTotalArmLength / measuredRealArmLengthMeters, 0.65f, 1.50f);
                    armScale = Mathf.Lerp(armScale, targetScale, 0.12f);
                }
                if (_autoCalibSampleCount == 30)
                    autoCalibrationLocked = true;
            }
            else
            {
                // Gentle background drift compensation (max 0.5 deg/sec so trials are never disrupted)
                cameraYawOffsetDeg = Mathf.MoveTowardsAngle(cameraYawOffsetDeg, targetYaw, 0.5f * Mathf.Max(dt, 0.016f));
                if (measuredRealArmLengthMeters > 0.28f && avatarTargetTotalArmLength > 0.1f)
                {
                    float targetScale = Mathf.Clamp(avatarTargetTotalArmLength / measuredRealArmLengthMeters, 0.65f, 1.50f);
                    armScale = Mathf.MoveTowards(armScale, targetScale, 0.01f * Mathf.Max(dt, 0.016f));
                }
            }
        }

        private void StartUdpReceiver()
        {
            _isRunning = true;
            _receiveThread = new Thread(UdpListenLoop) { IsBackground = true };
            _receiveThread.Start();
        }

        private void UdpListenLoop()
        {
            try
            {
                _udpClient = new UdpClient(udpPort);
                _udpClient.Client.ReceiveBufferSize = 65536;
                IPEndPoint remoteEp = new IPEndPoint(IPAddress.Any, 0);

                while (_isRunning)
                {
                    byte[] data = _udpClient.Receive(ref remoteEp);
                    while (_udpClient.Available > 0)
                    {
                        data = _udpClient.Receive(ref remoteEp);
                    }

                    if (data != null && data.Length >= 64)
                    {
                        Vector3 s = ConvertRealSenseToUnityLocal(ReadVec3(data, 0));
                        Vector3 e = ConvertRealSenseToUnityLocal(ReadVec3(data, 12));
                        Vector3 w = ConvertRealSenseToUnityLocal(ReadVec3(data, 24));
                        Vector3 idx = ConvertRealSenseToUnityLocal(ReadVec3(data, 36));
                        Vector3 pky = ConvertRealSenseToUnityLocal(ReadVec3(data, 48));
                        float conf = BitConverter.ToSingle(data, 60);
                        float dRatio = data.Length >= 68 ? BitConverter.ToSingle(data, 64) : 1.0f;

                        Vector3 oppS = Vector3.zero;
                        bool handAct = false;

                        if (data.Length >= 336)
                        {
                            oppS = ConvertRealSenseToUnityLocal(ReadVec3(data, 68));
                            handAct = BitConverter.ToSingle(data, 80) > 0.5f;
                        }

                        bool hasDual = data.Length >= 656;
                        Vector3 ls = Vector3.zero, le = Vector3.zero, lw = Vector3.zero, lidx = Vector3.zero, lpky = Vector3.zero;
                        float lConf = 0f;
                        bool lHandAct = false;

                        if (hasDual)
                        {
                            ls = ConvertRealSenseToUnityLocal(ReadVec3(data, 336));
                            le = ConvertRealSenseToUnityLocal(ReadVec3(data, 348));
                            lw = ConvertRealSenseToUnityLocal(ReadVec3(data, 360));
                            lidx = ConvertRealSenseToUnityLocal(ReadVec3(data, 372));
                            lpky = ConvertRealSenseToUnityLocal(ReadVec3(data, 384));
                            lConf = BitConverter.ToSingle(data, 396);
                            lHandAct = BitConverter.ToSingle(data, 400) > 0.5f;
                        }

                        float pyLat = data.Length >= 664 ? BitConverter.ToSingle(data, 660) : 0f;
                        long nowTicks = DateTime.UtcNow.Ticks;

                        lock (_lock)
                        {
                            if (_lastPacketTicksUtc > 0)
                            {
                                float intervalMs = (float)((nowTicks - _lastPacketTicksUtc) / (double)TimeSpan.TicksPerMillisecond);
                                if (intervalMs >= 4f && intervalMs <= 250f)
                                {
                                    _emaPacketIntervalMs = Mathf.Lerp(_emaPacketIntervalMs, intervalMs, 0.2f);
                                }
                            }
                            _lastPacketTicksUtc = nowTicks;
                            _rawPythonLatencyMs = pyLat;
                            _rawShoulder = s;
                            _rawElbow = e;
                            _rawWrist = w;
                            _rawIndex = idx;
                            _rawPinky = pky;
                            _rawOppShoulder = oppS;
                            _rawConfidence = conf;
                            _rawDepthRatio = dRatio;
                            _rawHandActive = handAct;

                            if (handAct && data.Length >= 336)
                            {
                                int baseOff = 84;
                                for (int i = 0; i < 21; i++)
                                {
                                    _rawHandRel[i] = ConvertRealSenseToUnityLocal(ReadVec3(data, baseOff + i * 12));
                                }
                            }

                            _hasDualArmPacket = hasDual;
                            if (hasDual)
                            {
                                _rawLeftShoulder = ls;
                                _rawLeftElbow = le;
                                _rawLeftWrist = lw;
                                _rawLeftIndex = lidx;
                                _rawLeftPinky = lpky;
                                _rawLeftConfidence = lConf;
                                _rawLeftHandActive = lHandAct;

                                if (lHandAct)
                                {
                                    int lBaseOff = 404;
                                    for (int i = 0; i < 21; i++)
                                    {
                                        _rawLeftHandRel[i] = ConvertRealSenseToUnityLocal(ReadVec3(data, lBaseOff + i * 12));
                                    }
                                }

                                if (data.Length >= 660)
                                {
                                    _rawPythonArmMode = Mathf.RoundToInt(BitConverter.ToSingle(data, 656));
                                }
                            }

                            _newPacketAvailable = true;
                        }
                    }
                }
            }
            catch (SocketException)
            {
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[RealSenseArmReceiver] UDP Error: {ex.Message}");
            }
        }

        private static Vector3 ReadVec3(byte[] buf, int offset)
        {
            return new Vector3(
                BitConverter.ToSingle(buf, offset),
                BitConverter.ToSingle(buf, offset + 4),
                BitConverter.ToSingle(buf, offset + 8)
            );
        }

        private void OnDestroy()
        {
            _isRunning = false;
            _udpClient?.Close();
            if (_receiveThread != null && _receiveThread.IsAlive)
            {
                _receiveThread.Join(200);
            }
        }

        private void OnDrawGizmos()
        {
            if (!Application.isPlaying || !HasValidTracking) return;

            Gizmos.color = Color.Lerp(new Color(1f, 0.5f, 0f), Color.green, depthSensorValidRatio);
            Gizmos.DrawSphere(ShoulderPos, 0.025f);
            Gizmos.DrawSphere(ElbowPos, 0.025f);
            Gizmos.DrawSphere(WristPos, 0.02f);
            Gizmos.DrawLine(ShoulderPos, ElbowPos);
            Gizmos.DrawLine(ElbowPos, WristPos);

            if (leftTrackingConfidence > 0.30f)
            {
                Gizmos.color = Color.cyan;
                Gizmos.DrawSphere(LeftShoulderPos, 0.025f);
                Gizmos.DrawSphere(LeftElbowPos, 0.025f);
                Gizmos.DrawSphere(LeftWristPos, 0.02f);
                Gizmos.DrawLine(LeftShoulderPos, LeftElbowPos);
                Gizmos.DrawLine(LeftElbowPos, LeftWristPos);
            }
        }
    }
}
