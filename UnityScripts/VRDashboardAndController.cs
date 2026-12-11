using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;
using UnityEngine.InputSystem.XR;
#endif

namespace PsychophysicsVR.Tracking
{
    /// <summary>
    /// v7.0 Priority Always-Visible 6-DOF VR Controllers + Zero-Keyboard In-VR 5-Stop Extrinsic Calibration:
    ///   - Queries InputTracking.GetNodeStates + InputDevices + InputSystem, prioritizes true Live6DOF
    ///     positions over Orientation3DOF/Disconnected states, and locks controller visuals via
    ///     Application.onBeforeRender through Camera Offset (XR Tracking Space) with zero Euler gimbal flip.
    ///   - Precision controller crosshair centered directly at grip origin (0,0,0) with color-coded live
    ///     tracking status (Cyan/Orange = Live 6-DOF, Yellow = 3-DOF optical occluded, Red = Disconnected).
    ///   - Zero GPU material allocations per frame (Unlit sharedMaterial mutated in-place).
    ///   - Zero-keyboard In-VR 5-Stop Move &amp; Hold Extrinsic Calibration: Thumbstick-Click/Grip recenters
    ///     orbs in front of headset; Trigger/A/X or auto-hold captures strictly 6-DOF + D455C-valid pairs.
    /// </summary>
    public class VRDashboardAndController : MonoBehaviour
    {
        private enum GuidedCalibState
        {
            Idle = 0,
            WaitingForUserStart = 1,
            GlidingToStop = 2,
            HoldingAtStop = 3
        }

        private enum CtrlTrackingQuality
        {
            Disconnected = 0,
            Orientation3DOF = 1,
            Live6DOF = 2
        }

        private class WandVisualRefs
        {
            public Transform Root;
            public Color BaseColor;
            public readonly List<GameObject> StatusObjects = new List<GameObject>(4);
        }

        [Header("References")]
        public ArmAvatarController controller;
        public RealSenseArmReceiver receiver;

        [Header("In-Headset 3D VR Dashboard Settings")]
        public bool showVRDashboard = true;
        public float dashboardDistance = 0.72f;
        public float dashboardSideAngleDeg = -22f;
        public float dashboardHeightOffset = -0.04f;

        [Header("Hands-Free Gaze-Dwell Click")]
        [Range(1.0f, 5.0f)]
        public float gazeDwellSeconds = 3.0f;
        public bool enableGazeDwellClick = true;

        private Camera _vrCam;
        private GameObject _boardRoot;
        private TextMesh _headerText;
        private TextMesh _statusText;
        private LineRenderer _laserLine;
        private Transform _cursorDot;
        private Transform _rightCtrlMarker;
        private Transform _leftCtrlMarker;
        private WandVisualRefs _rightWandRefs;
        private WandVisualRefs _leftWandRefs;

        // Fast springs used only for smooth 3-DOF fallback transitions; Live 6-DOF renders 1:1
        private readonly CriticallyDampedSpring3D _rightWandPosSpring = new CriticallyDampedSpring3D();
        private readonly CriticallyDampedQuaternion _rightWandRotSpring = new CriticallyDampedQuaternion();
        private readonly CriticallyDampedSpring3D _leftWandPosSpring = new CriticallyDampedSpring3D();
        private readonly CriticallyDampedQuaternion _leftWandRotSpring = new CriticallyDampedQuaternion();
        private Vector3 _prevRawRightPos, _prevRawLeftPos;
        private float _rightCtrlSpeed, _leftCtrlSpeed;
        private bool _hasPrevRawRight, _hasPrevRawLeft;

        // 5-Stop Move & Hold Guided Extrinsic Calibration State
        private GuidedCalibState _guidedState = GuidedCalibState.Idle;
        private GameObject _guidedArenaRoot;
        private Transform _rightTargetOrb;
        private Transform _leftTargetOrb;
        private TextMesh _guidedBannerText;
        private LineRenderer _rightPathPreviewLine;
        private LineRenderer _leftPathPreviewLine;
        private LineRenderer _rightTetherLine;
        private LineRenderer _leftTetherLine;
        private Vector3 _guidedArenaOriginPos;
        private Quaternion _guidedArenaHeadYaw = Quaternion.identity;

        private int _currentStopIndex;
        private float _stopTransitionTimer;
        private float _stopHoldTimer;
        private float _orbHoldStartTimer;
        private float _recenterFlashTimer;
        private bool _manualForceCaptureActive;
        private const float StopGlideDuration = 0.65f;
        private const float StopHoldDuration = 1.25f;
        private const float SettleDiscardSeconds = 0.25f;
        private const int TotalStops = 5;
        private const float TargetOrbDiameter = 0.028f;
        private const float TargetCaptureRadius = 0.065f;

        private float _ctrlPingTimer;
        private string _ctrlPingStatusMsg = "";

        private readonly List<TrajectoryCalibSample> _recordedSamples = new List<TrajectoryCalibSample>(1024);
        private float _rightCtrlTravelDuringPath;
        private float _leftCtrlTravelDuringPath;
        private Vector3 _prevSampleRightCtrlPos;
        private Vector3 _prevSampleLeftCtrlPos;
        private bool _hasPrevSampleRightCtrl;
        private bool _hasPrevSampleLeftCtrl;

        // Cached controller states so markers never disappear on a momentary 3-DOF drop
        private bool _hasCachedRight;
        private Vector3 _cachedRightPos;
        private Vector3 _cachedRightTrackingPos;
        private Quaternion _cachedRightRot = Quaternion.identity;
        private Quaternion _cachedRightTrackingRot = Quaternion.identity;
        private bool _hasCachedLeft;
        private Vector3 _cachedLeftPos;
        private Vector3 _cachedLeftTrackingPos;
        private Quaternion _cachedLeftRot = Quaternion.identity;
        private Quaternion _cachedLeftTrackingRot = Quaternion.identity;
        private CtrlTrackingQuality _rightQuality = CtrlTrackingQuality.Disconnected;
        private CtrlTrackingQuality _leftQuality = CtrlTrackingQuality.Disconnected;
        private readonly List<UnityEngine.XR.InputDevice> _xrDeviceCache = new List<UnityEngine.XR.InputDevice>(8);
        private readonly List<XRNodeState> _xrNodeStates = new List<XRNodeState>(16);

        // Runtime 6-DOF Head-Tracking Failsafe & Live Diagnostics
        public bool HmdTracked { get; private set; }
        public Vector3 LastHmdLocalPos { get; private set; }
        public string TrackingDiagnosticsLine { get; private set; } = "XR HMD: Initializing...";
        private bool _driveHeadPoseAtRuntime;
        private Transform _runtimeCamOffset;
        private bool _runtimeOriginHeightAdjusted;
        private bool _recenteredDashboardOnFirstHmdPose;
        private float _headDriverWatchdogTimer;

#if ENABLE_INPUT_SYSTEM
        private class HandInputActions
        {
            public InputAction PosAction;
            public InputAction FallbackPosAction;
            public InputAction RotAction;
            public InputAction FallbackRotAction;
            public InputAction IsTrackedAction;
            public InputAction TrackingStateAction;
            public InputAction TriggerAction;
            public InputAction GripAction;
            public InputAction PrimaryAction;
            public InputAction SecondaryAction;
            public InputAction StickAction;
            public InputAction StickClickAction;

            public HandInputActions(string handTag)
            {
                PosAction = new InputAction($"{handTag}_Pos", InputActionType.Value, expectedControlType: "Vector3");
                PosAction.AddBinding($"<XRController>{{{handTag}}}/devicePosition");

                FallbackPosAction = new InputAction($"{handTag}_FallbackPos", InputActionType.Value, expectedControlType: "Vector3");
                FallbackPosAction.AddBinding($"<XRController>{{{handTag}}}/pointerPosition");

                RotAction = new InputAction($"{handTag}_Rot", InputActionType.Value, expectedControlType: "Quaternion");
                RotAction.AddBinding($"<XRController>{{{handTag}}}/deviceRotation");

                FallbackRotAction = new InputAction($"{handTag}_FallbackRot", InputActionType.Value, expectedControlType: "Quaternion");
                FallbackRotAction.AddBinding($"<XRController>{{{handTag}}}/pointerRotation");

                IsTrackedAction = new InputAction($"{handTag}_IsTracked", InputActionType.Button);
                IsTrackedAction.AddBinding($"<XRController>{{{handTag}}}/isTracked");

                TrackingStateAction = new InputAction($"{handTag}_TrackState", InputActionType.Value, expectedControlType: "Integer");
                TrackingStateAction.AddBinding($"<XRController>{{{handTag}}}/trackingState");

                TriggerAction = new InputAction($"{handTag}_Trig", InputActionType.Button);
                TriggerAction.AddBinding($"<XRController>{{{handTag}}}/triggerPressed");

                GripAction = new InputAction($"{handTag}_Grip", InputActionType.Button);
                GripAction.AddBinding($"<XRController>{{{handTag}}}/gripPressed");

                PrimaryAction = new InputAction($"{handTag}_Prim", InputActionType.Button);
                PrimaryAction.AddBinding($"<XRController>{{{handTag}}}/primaryButton");

                SecondaryAction = new InputAction($"{handTag}_Sec", InputActionType.Button);
                SecondaryAction.AddBinding($"<XRController>{{{handTag}}}/secondaryButton");

                StickAction = new InputAction($"{handTag}_Stick", InputActionType.Value, expectedControlType: "Vector2");
                StickAction.AddBinding($"<XRController>{{{handTag}}}/thumbstick");

                StickClickAction = new InputAction($"{handTag}_StickClick", InputActionType.Button);
                StickClickAction.AddBinding($"<XRController>{{{handTag}}}/thumbstickClicked");
            }

            public void Enable()
            {
                PosAction.Enable();
                FallbackPosAction.Enable();
                RotAction.Enable();
                FallbackRotAction.Enable();
                IsTrackedAction.Enable();
                TrackingStateAction.Enable();
                TriggerAction.Enable();
                GripAction.Enable();
                PrimaryAction.Enable();
                SecondaryAction.Enable();
                StickAction.Enable();
                StickClickAction.Enable();
            }

            public void Disable()
            {
                PosAction.Disable();
                FallbackPosAction.Disable();
                RotAction.Disable();
                FallbackRotAction.Disable();
                IsTrackedAction.Disable();
                TrackingStateAction.Disable();
                TriggerAction.Disable();
                GripAction.Disable();
                PrimaryAction.Disable();
                SecondaryAction.Disable();
                StickAction.Disable();
                StickClickAction.Disable();
            }

            public void Dispose()
            {
                PosAction.Dispose();
                FallbackPosAction.Dispose();
                RotAction.Dispose();
                FallbackRotAction.Dispose();
                IsTrackedAction.Dispose();
                TrackingStateAction.Dispose();
                TriggerAction.Dispose();
                GripAction.Dispose();
                PrimaryAction.Dispose();
                SecondaryAction.Dispose();
                StickAction.Dispose();
                StickClickAction.Dispose();
            }
        }

        private HandInputActions _rightActions;
        private HandInputActions _leftActions;
#endif

        private class VRButtonItem
        {
            public Collider HitCollider;
            public Renderer BgRenderer;
            public TextMesh Label;
            public Color NormalColor;
            public Color HoverColor;
            public Action OnClick;
            public Func<string> DynamicLabel;
        }
        private readonly List<VRButtonItem> _buttons = new List<VRButtonItem>();
        private VRButtonItem _hoveredButton;

        private float _dwellTimer;
        private float _dwellCooldownTimer;
        private VRButtonItem _flashButton;
        private float _flashTimer;
        private bool _anyControllerTracked;

        private bool _prevRPrimary, _prevLPrimary;
        private bool _prevRSecondary, _prevLSecondary;
        private bool _prevRGrip, _prevLGrip;
        private bool _prevRTrigger, _prevLTrigger;
        private bool _prevRStickClick, _prevLStickClick;

        private struct ControllerState
        {
            public CtrlTrackingQuality Quality;
            public bool Tracked => Quality != CtrlTrackingQuality.Disconnected;
            public bool IsLive6DOF => Quality == CtrlTrackingQuality.Live6DOF;
            public Vector3 WorldPos;
            public Quaternion WorldRot;
            public Vector3 TrackingPos;
            public Quaternion TrackingRot;
            public bool Primary;
            public bool Secondary;
            public bool Grip;
            public bool Trigger;
            public bool StickClick;
            public Vector2 Stick;
        }

        private void OnEnable()
        {
#if ENABLE_INPUT_SYSTEM
            if (_rightActions == null) _rightActions = new HandInputActions("RightHand");
            if (_leftActions == null) _leftActions = new HandInputActions("LeftHand");
            _rightActions.Enable();
            _leftActions.Enable();
#endif
            Application.onBeforeRender += OnBeforeRenderUpdateControllers;
        }

        private void OnDisable()
        {
            Application.onBeforeRender -= OnBeforeRenderUpdateControllers;
#if ENABLE_INPUT_SYSTEM
            _rightActions?.Disable();
            _leftActions?.Disable();
#endif
        }

        private void OnDestroy()
        {
#if ENABLE_INPUT_SYSTEM
            _rightActions?.Dispose();
            _leftActions?.Dispose();
#endif
        }

        private void Start()
        {
            if (controller == null) controller = GetComponent<ArmAvatarController>();
            if (receiver == null) receiver = GetComponent<RealSenseArmReceiver>();
            _vrCam = Camera.main != null ? Camera.main : UnityEngine.Object.FindFirstObjectByType<Camera>();

            EnsureCameraRigAndHeadTracking();
            UpdateRuntimeHeadPose();

            BuildWorldSpaceVRDashboard();
            BuildGuidedCalibrationArena();
            PositionDashboardInFrontOfUser(immediate: true);
            _boardRoot.SetActive(showVRDashboard);
            _guidedArenaRoot.SetActive(false);
        }

        private void EnsureCameraRigAndHeadTracking()
        {
            if (_vrCam == null) return;

            if (_vrCam.nearClipPlane > 0.05f)
                _vrCam.nearClipPlane = 0.05f;

            // Ensure Main Camera ALWAYS has a tracking-space parent (Camera Offset) at (0,0,0) so
            // HMD, controllers, and calibrated D455C camera share the exact same OpenXR origin.
            if (_vrCam.transform.parent == null)
            {
                GameObject offsetGo = GameObject.Find("RuntimeCameraOffset") ?? new GameObject("RuntimeCameraOffset");
                offsetGo.transform.position = Vector3.zero;
                offsetGo.transform.rotation = Quaternion.identity;

                _vrCam.transform.SetParent(offsetGo.transform, false);
                _vrCam.transform.localPosition = Vector3.zero;
                _vrCam.transform.localRotation = Quaternion.identity;
            }
            _runtimeCamOffset = _vrCam.transform.parent;

#if ENABLE_INPUT_SYSTEM
            var inputTpds = _vrCam.GetComponents<UnityEngine.InputSystem.XR.TrackedPoseDriver>();
            for (int i = 0; i < inputTpds.Length; i++)
            {
                var tpd = inputTpds[i];
                if (tpd == null || !tpd.enabled) continue;
                bool hasPos = tpd.positionInput.action != null && tpd.positionInput.action.bindings.Count > 0;
                bool hasRot = tpd.rotationInput.action != null && tpd.rotationInput.action.bindings.Count > 0;
                if (!hasPos || !hasRot)
                {
                    tpd.enabled = false;
                    Debug.LogWarning("[VRDashboardAndController] Disabled unbound InputSystem TrackedPoseDriver — enabling built-in 6-DOF OpenXR head tracking.");
                }
            }
#endif

            bool hasValidExternalDriver = false;
            MonoBehaviour[] behaviours = _vrCam.GetComponents<MonoBehaviour>();
            for (int i = 0; i < behaviours.Length; i++)
            {
                if (behaviours[i] == null || !behaviours[i].enabled) continue;
                string typeName = behaviours[i].GetType().Name;
                if (typeName.IndexOf("TrackedPoseDriver", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    hasValidExternalDriver = true;
                    break;
                }
            }

            if (!hasValidExternalDriver)
            {
                _driveHeadPoseAtRuntime = true;
                Debug.Log("[VRDashboardAndController] Using built-in 6-DOF OpenXR Head Tracking failsafe.");
            }
        }

        private bool ReadLiveHmdPose(out Vector3 hmdPos, out Quaternion hmdRot)
        {
            hmdPos = Vector3.zero;
            hmdRot = Quaternion.identity;

            _xrNodeStates.Clear();
            InputTracking.GetNodeStates(_xrNodeStates);
            for (int i = 0; i < _xrNodeStates.Count; i++)
            {
                XRNodeState ns = _xrNodeStates[i];
                if (ns.nodeType != XRNode.CenterEye && ns.nodeType != XRNode.Head) continue;
                bool hasP = ns.TryGetPosition(out Vector3 p);
                bool hasR = ns.TryGetRotation(out Quaternion r);
                if (ns.tracked && (hasP || hasR))
                {
                    if (hasP) hmdPos = p;
                    if (hasR) hmdRot = r;
                    if (ns.nodeType == XRNode.CenterEye) return true;
                }
            }

            if (TryGetHmdOpenXRPose(out Vector3 fallbackPos, out Quaternion fallbackRot))
            {
                hmdPos = fallbackPos;
                hmdRot = fallbackRot;
                return fallbackPos.sqrMagnitude > 0.00001f || Quaternion.Angle(fallbackRot, Quaternion.identity) > 0.05f;
            }

            return false;
        }

        private void UpdateRuntimeHeadPose()
        {
            if (_vrCam == null) return;

            bool gotPose = ReadLiveHmdPose(out Vector3 hmdPos, out Quaternion hmdRot);
            HmdTracked = gotPose;

            if (gotPose)
            {
                LastHmdLocalPos = hmdPos;

                // Watchdog: if an external TrackedPoseDriver is enabled yet leaves the camera frozen, take over cleanly!
                if (!_driveHeadPoseAtRuntime)
                {
                    bool camFrozen = _vrCam.transform.localRotation == Quaternion.identity
                                     && Quaternion.Angle(hmdRot, Quaternion.identity) > 0.5f;
                    if (camFrozen)
                    {
                        _headDriverWatchdogTimer += Time.unscaledDeltaTime;
                        if (_headDriverWatchdogTimer >= 0.25f)
                        {
                            MonoBehaviour[] behaviours = _vrCam.GetComponents<MonoBehaviour>();
                            for (int i = 0; i < behaviours.Length; i++)
                            {
                                if (behaviours[i] != null && behaviours[i].enabled
                                    && behaviours[i].GetType().Name.IndexOf("TrackedPoseDriver", StringComparison.OrdinalIgnoreCase) >= 0)
                                {
                                    behaviours[i].enabled = false;
                                }
                            }
                            _driveHeadPoseAtRuntime = true;
                            Debug.LogWarning("[VRDashboardAndController] Stagnant external TrackedPoseDriver detected by watchdog — taking over 6-DOF OpenXR head tracking!");
                        }
                    }
                    else
                    {
                        _headDriverWatchdogTimer = 0f;
                    }
                }

                if (!_runtimeOriginHeightAdjusted && _runtimeCamOffset != null)
                {
                    float offsetY = (hmdPos.y >= 0.35f) ? 0f : 1.2f;
                    _runtimeCamOffset.localPosition = new Vector3(_runtimeCamOffset.localPosition.x, offsetY, _runtimeCamOffset.localPosition.z);
                    _runtimeOriginHeightAdjusted = true;
                }

                if (_driveHeadPoseAtRuntime)
                {
                    _vrCam.transform.localPosition = hmdPos;
                    _vrCam.transform.localRotation = hmdRot;
                }

                if (!_recenteredDashboardOnFirstHmdPose && _boardRoot != null && showVRDashboard)
                {
                    _recenteredDashboardOnFirstHmdPose = true;
                    PositionDashboardInFrontOfUser(immediate: true);
                }

                TrackingDiagnosticsLine = $"XR HMD: LIVE ({LastHmdLocalPos.x:F2},{LastHmdLocalPos.y:F2},{LastHmdLocalPos.z:F2}) | Ctrl R:{_rightQuality} L:{_leftQuality}";
            }
            else
            {
                TrackingDiagnosticsLine = $"XR HMD: NO SIGNAL — Check Edit > Project Settings > XR Plug-in Management > OpenXR! | Ctrl R:{_rightQuality} L:{_leftQuality}";
            }
        }

        private void Update()
        {
            if (_vrCam == null)
                _vrCam = Camera.main != null ? Camera.main : UnityEngine.Object.FindFirstObjectByType<Camera>();

            UpdateRuntimeHeadPose();

            if (_dwellCooldownTimer > 0f)
                _dwellCooldownTimer -= Time.unscaledDeltaTime;

            if (_ctrlPingTimer > 0f)
            {
                _ctrlPingTimer -= Time.unscaledDeltaTime;
                if (_ctrlPingTimer <= 0f)
                    _ctrlPingStatusMsg = "";
            }

            if (_recenterFlashTimer > 0f)
                _recenterFlashTimer -= Time.unscaledDeltaTime;

            if (_flashTimer > 0f)
            {
                _flashTimer -= Time.unscaledDeltaTime;
                if (_flashTimer <= 0f && _flashButton != null && _flashButton.BgRenderer != null)
                {
                    Color restore = (_flashButton == _hoveredButton) ? _flashButton.HoverColor : _flashButton.NormalColor;
                    SetMaterialColor(_flashButton.BgRenderer.gameObject, restore);
                    _flashButton = null;
                }
            }

            if (WasForceCallPressedThisFrame())
            {
                ForceCallControllerPosition();
            }

            if (WasTabPressedThisFrame())
            {
                if (_guidedState != GuidedCalibState.Idle)
                {
                    CancelGuidedCalibration();
                }
                else
                {
                    ToggleVRDashboard();
                }
            }

            PollControllersAndUpdatePointer();
            RefreshDynamicButtonLabels();
        }

        private void OnBeforeRenderUpdateControllers()
        {
            if (!Application.isPlaying) return;
            if (_vrCam == null)
                _vrCam = Camera.main != null ? Camera.main : UnityEngine.Object.FindFirstObjectByType<Camera>();

            UpdateRuntimeHeadPose();

            ControllerState right = ReadControllerState(isLeft: false);
            ControllerState left = ReadControllerState(isLeft: true);

            ActiveArmMode mode = controller != null ? controller.activeArmMode : ActiveArmMode.RightArmOnly;
            bool inCalib = (_guidedState != GuidedCalibState.Idle);
            bool needRight = !inCalib || (mode == ActiveArmMode.RightArmOnly || mode == ActiveArmMode.BothArms);
            bool needLeft = !inCalib || (mode == ActiveArmMode.LeftArmOnly || mode == ActiveArmMode.BothArms);

            ApplyLiveControllerRenderState(right, isRight: true, needRight, inCalib);
            ApplyLiveControllerRenderState(left, isRight: false, needLeft, inCalib);
        }

        private void ApplyLiveControllerRenderState(ControllerState state, bool isRight, bool visible, bool requireVisible)
        {
            Transform marker = isRight ? _rightCtrlMarker : _leftCtrlMarker;
            WandVisualRefs refs = isRight ? _rightWandRefs : _leftWandRefs;
            if (marker == null) return;

            bool hasCache = isRight ? _hasCachedRight : _hasCachedLeft;
            Vector3 cachedPos = isRight ? _cachedRightPos : _cachedLeftPos;
            Quaternion cachedRot = isRight ? _cachedRightRot : _cachedLeftRot;

            Vector3 renderPos;
            Quaternion renderRot;
            CtrlTrackingQuality q = state.Quality;

            if (state.IsLive6DOF)
            {
                if (isRight)
                {
                    _hasCachedRight = true;
                    _cachedRightPos = state.WorldPos;
                    _cachedRightRot = state.WorldRot;
                    _cachedRightTrackingPos = state.TrackingPos;
                    _cachedRightTrackingRot = state.TrackingRot;
                    _rightQuality = CtrlTrackingQuality.Live6DOF;
                    _rightWandPosSpring.Snap(state.WorldPos);
                    _rightWandRotSpring.Snap(state.WorldRot);
                }
                else
                {
                    _hasCachedLeft = true;
                    _cachedLeftPos = state.WorldPos;
                    _cachedLeftRot = state.WorldRot;
                    _cachedLeftTrackingPos = state.TrackingPos;
                    _cachedLeftTrackingRot = state.TrackingRot;
                    _leftQuality = CtrlTrackingQuality.Live6DOF;
                    _leftWandPosSpring.Snap(state.WorldPos);
                    _leftWandRotSpring.Snap(state.WorldRot);
                }
                renderPos = state.WorldPos;
                renderRot = state.WorldRot;
            }
            else if (state.Quality == CtrlTrackingQuality.Orientation3DOF && hasCache)
            {
                // Keep last known 3D position + live 3-DOF IMU rotation so user never loses controller
                if (isRight)
                {
                    _cachedRightRot = state.WorldRot;
                    _cachedRightTrackingRot = state.TrackingRot;
                    _rightQuality = CtrlTrackingQuality.Orientation3DOF;
                }
                else
                {
                    _cachedLeftRot = state.WorldRot;
                    _cachedLeftTrackingRot = state.TrackingRot;
                    _leftQuality = CtrlTrackingQuality.Orientation3DOF;
                }
                renderPos = cachedPos;
                renderRot = state.WorldRot;
            }
            else if (hasCache)
            {
                if (isRight) _rightQuality = CtrlTrackingQuality.Disconnected;
                else _leftQuality = CtrlTrackingQuality.Disconnected;
                renderPos = cachedPos;
                renderRot = cachedRot;
            }
            else if (requireVisible && _vrCam != null)
            {
                Quaternion headYaw = Quaternion.Euler(0f, _vrCam.transform.eulerAngles.y, 0f);
                renderPos = _vrCam.transform.position + headYaw * new Vector3(isRight ? 0.14f : -0.14f, -0.22f, 0.38f);
                renderRot = headYaw;
                q = CtrlTrackingQuality.Disconnected;
            }
            else
            {
                marker.gameObject.SetActive(false);
                return;
            }

            if (!visible)
            {
                marker.gameObject.SetActive(false);
                return;
            }

            if (!marker.gameObject.activeSelf)
                marker.gameObject.SetActive(true);

            marker.position = renderPos;
            marker.rotation = renderRot;

            if (_ctrlPingTimer > 0f)
            {
                float s = 1.0f + 0.45f * Mathf.Abs(Mathf.Sin(_ctrlPingTimer * 12f));
                marker.localScale = Vector3.one * s;
            }
            else
            {
                marker.localScale = Vector3.one;
            }

            UpdateWandStatusColor(refs, q);
        }

        private static void UpdateWandStatusColor(WandVisualRefs refs, CtrlTrackingQuality q)
        {
            if (refs == null || refs.StatusObjects.Count == 0) return;

            Color c;
            if (q == CtrlTrackingQuality.Live6DOF)
            {
                c = refs.BaseColor;
            }
            else if (q == CtrlTrackingQuality.Orientation3DOF)
            {
                float pulse = 0.65f + 0.35f * Mathf.Sin(Time.unscaledTime * 10f);
                c = new Color(1.0f * pulse, 0.88f * pulse, 0.12f);
            }
            else
            {
                c = new Color(0.95f, 0.22f, 0.22f);
            }

            for (int i = 0; i < refs.StatusObjects.Count; i++)
            {
                SetMaterialColor(refs.StatusObjects[i], c);
            }
        }

        /// <summary>
        /// Re-polls OpenXR controller devices immediately and flashes the locator pulse.
        /// Note: Live6DOF controllers now render 1:1 on every frame &amp; BeforeRender automatically.
        /// </summary>
        public void ForceCallControllerPosition()
        {
            if (_vrCam == null)
                _vrCam = Camera.main != null ? Camera.main : UnityEngine.Object.FindFirstObjectByType<Camera>();

#if ENABLE_INPUT_SYSTEM
            InputSystem.Update();
#endif
            ControllerState right = ReadControllerState(isLeft: false);
            ControllerState left = ReadControllerState(isLeft: true);

            ApplyLiveControllerRenderState(right, isRight: true, visible: true, requireVisible: true);
            ApplyLiveControllerRenderState(left, isRight: false, visible: true, requireVisible: true);

            _ctrlPingTimer = 1.6f;
            if (right.IsLive6DOF && left.IsLive6DOF)
                _ctrlPingStatusMsg = "6-DOF Locked: Both Controllers Active!";
            else if (right.IsLive6DOF)
                _ctrlPingStatusMsg = "6-DOF Locked: Right Ctrl Active (Left=" + left.Quality + ")";
            else if (left.IsLive6DOF)
                _ctrlPingStatusMsg = "6-DOF Locked: Left Ctrl Active (Right=" + right.Quality + ")";
            else
                _ctrlPingStatusMsg = "Controllers " + right.Quality + "/" + left.Quality + " — hold in HMD view & press Trigger";
        }

        public void RecenterGuidedArenaInFrontOfUser()
        {
            if (_vrCam == null) return;
            _guidedArenaOriginPos = _vrCam.transform.position;
            _guidedArenaHeadYaw = Quaternion.Euler(0f, _vrCam.transform.eulerAngles.y, 0f);
            _recenterFlashTimer = 1.2f;
            UpdateGuidedPathPreviewLines();
        }

        public void ToggleVRDashboard()
        {
            if (_guidedState != GuidedCalibState.Idle) return;

            showVRDashboard = !showVRDashboard;
            _dwellTimer = 0f;
            if (_boardRoot != null)
            {
                _boardRoot.SetActive(showVRDashboard);
                if (showVRDashboard)
                {
                    PositionDashboardInFrontOfUser(immediate: true);
                }
            }
        }

        public void StartGuidedPathCalibrationPrompt()
        {
            if (_vrCam == null || controller == null) return;

            _guidedState = GuidedCalibState.WaitingForUserStart;
            _currentStopIndex = 0;
            _stopTransitionTimer = 0f;
            _stopHoldTimer = 0f;
            _orbHoldStartTimer = 0f;
            _recenterFlashTimer = 0f;
            _manualForceCaptureActive = false;

            _recordedSamples.Clear();
            _rightCtrlTravelDuringPath = 0f;
            _leftCtrlTravelDuringPath = 0f;
            _hasPrevSampleRightCtrl = false;
            _hasPrevSampleLeftCtrl = false;

            _guidedArenaOriginPos = _vrCam.transform.position;
            _guidedArenaHeadYaw = Quaternion.Euler(0f, _vrCam.transform.eulerAngles.y, 0f);

            if (_boardRoot != null) _boardRoot.SetActive(false);
            if (_laserLine != null) _laserLine.enabled = false;
            if (_cursorDot != null) _cursorDot.gameObject.SetActive(false);

            _guidedArenaRoot.SetActive(true);
            UpdateGuidedPathPreviewLines();
        }

        public void CancelGuidedCalibration()
        {
            _guidedState = GuidedCalibState.Idle;
            _recordedSamples.Clear();
            if (_guidedArenaRoot != null) _guidedArenaRoot.SetActive(false);
            if (_rightTetherLine != null) _rightTetherLine.enabled = false;
            if (_leftTetherLine != null) _leftTetherLine.enabled = false;
            showVRDashboard = true;
            if (_boardRoot != null)
            {
                _boardRoot.SetActive(true);
                PositionDashboardInFrontOfUser(immediate: true);
            }
        }

        private void PositionDashboardInFrontOfUser(bool immediate)
        {
            if (_vrCam == null || _boardRoot == null) return;

            float headYaw = _vrCam.transform.eulerAngles.y + dashboardSideAngleDeg;
            Quaternion yawRot = Quaternion.Euler(0f, headYaw, 0f);
            Vector3 targetPos = _vrCam.transform.position + yawRot * new Vector3(0f, dashboardHeightOffset, dashboardDistance);
            Quaternion targetRot = Quaternion.LookRotation((targetPos - _vrCam.transform.position).normalized, Vector3.up);

            if (immediate)
            {
                _boardRoot.transform.position = targetPos;
                _boardRoot.transform.rotation = targetRot;
            }
            else
            {
                _boardRoot.transform.position = Vector3.Lerp(_boardRoot.transform.position, targetPos, Time.unscaledDeltaTime * 6f);
                _boardRoot.transform.rotation = Quaternion.Slerp(_boardRoot.transform.rotation, targetRot, Time.unscaledDeltaTime * 6f);
            }
        }

        private void PollControllersAndUpdatePointer()
        {
            ControllerState right = ReadControllerState(isLeft: false);
            ControllerState left = ReadControllerState(isLeft: true);

            float dt = Mathf.Max(Time.unscaledDeltaTime, 0.001f);

            if (right.IsLive6DOF)
            {
                bool largeJump = !_hasCachedRight || Vector3.Distance(right.WorldPos, _cachedRightPos) > 0.20f;
                _hasCachedRight = true;
                _cachedRightPos = right.WorldPos;
                _cachedRightRot = right.WorldRot;
                _cachedRightTrackingPos = right.TrackingPos;
                _cachedRightTrackingRot = right.TrackingRot;
                _rightQuality = CtrlTrackingQuality.Live6DOF;
                if (largeJump)
                {
                    _rightWandPosSpring.Snap(right.WorldPos);
                    _rightWandRotSpring.Snap(right.WorldRot);
                }
                if (_hasPrevRawRight)
                {
                    float instSpd = Vector3.Distance(right.WorldPos, _prevRawRightPos) / dt;
                    _rightCtrlSpeed = Mathf.Lerp(_rightCtrlSpeed, instSpd, 0.35f);
                }
                _prevRawRightPos = right.WorldPos;
                _hasPrevRawRight = true;
            }
            else if (right.Quality == CtrlTrackingQuality.Orientation3DOF && _hasCachedRight)
            {
                _cachedRightRot = right.WorldRot;
                _cachedRightTrackingRot = right.TrackingRot;
                _rightQuality = CtrlTrackingQuality.Orientation3DOF;
                _rightCtrlSpeed = 0f;
            }
            else
            {
                _rightQuality = CtrlTrackingQuality.Disconnected;
                _rightCtrlSpeed *= 0.85f;
            }

            if (left.IsLive6DOF)
            {
                bool largeJump = !_hasCachedLeft || Vector3.Distance(left.WorldPos, _cachedLeftPos) > 0.20f;
                _hasCachedLeft = true;
                _cachedLeftPos = left.WorldPos;
                _cachedLeftRot = left.WorldRot;
                _cachedLeftTrackingPos = left.TrackingPos;
                _cachedLeftTrackingRot = left.TrackingRot;
                _leftQuality = CtrlTrackingQuality.Live6DOF;
                if (largeJump)
                {
                    _leftWandPosSpring.Snap(left.WorldPos);
                    _leftWandRotSpring.Snap(left.WorldRot);
                }
                if (_hasPrevRawLeft)
                {
                    float instSpd = Vector3.Distance(left.WorldPos, _prevRawLeftPos) / dt;
                    _leftCtrlSpeed = Mathf.Lerp(_leftCtrlSpeed, instSpd, 0.35f);
                }
                _prevRawLeftPos = left.WorldPos;
                _hasPrevRawLeft = true;
            }
            else if (left.Quality == CtrlTrackingQuality.Orientation3DOF && _hasCachedLeft)
            {
                _cachedLeftRot = left.WorldRot;
                _cachedLeftTrackingRot = left.TrackingRot;
                _leftQuality = CtrlTrackingQuality.Orientation3DOF;
                _leftCtrlSpeed = 0f;
            }
            else
            {
                _leftQuality = CtrlTrackingQuality.Disconnected;
                _leftCtrlSpeed *= 0.85f;
            }

            _anyControllerTracked = right.Tracked || left.Tracked || _hasCachedRight || _hasCachedLeft;

            bool primJustPressed = (right.Primary && !_prevRPrimary) || (left.Primary && !_prevLPrimary);
            bool secJustPressed = (right.Secondary && !_prevRSecondary) || (left.Secondary && !_prevLSecondary);
            bool rTrigJustPressed = right.Trigger && !_prevRTrigger;
            bool lTrigJustPressed = left.Trigger && !_prevLTrigger;
            bool stickClickJustPressed = (right.StickClick && !_prevRStickClick) || (left.StickClick && !_prevLStickClick);
            bool gripJustPressed = (right.Grip && !_prevRGrip) || (left.Grip && !_prevLGrip);

            // --- Handle Guided 5-Stop Move & Hold Extrinsic Calibration Routine if active ---
            if (_guidedState != GuidedCalibState.Idle)
            {
                bool recenterPressed = stickClickJustPressed || (gripJustPressed && !right.Trigger && !left.Trigger);
                UpdateGuidedCalibrationRoutine(
                    right, left,
                    primJustPressed || rTrigJustPressed || lTrigJustPressed || WasSpacePressedThisFrame(),
                    secJustPressed,
                    recenterPressed
                );

                _prevRPrimary = right.Primary;
                _prevLPrimary = left.Primary;
                _prevRSecondary = right.Secondary;
                _prevLSecondary = left.Secondary;
                _prevRGrip = right.Grip;
                _prevLGrip = left.Grip;
                _prevRTrigger = right.Trigger;
                _prevLTrigger = left.Trigger;
                _prevRStickClick = right.StickClick;
                _prevLStickClick = left.StickClick;
                return;
            }

            // Priority 1: Render controllers directly in world space (never hide active controllers)
            ApplyLiveControllerRenderState(right, isRight: true, right.Tracked || _hasCachedRight, requireVisible: false);
            ApplyLiveControllerRenderState(left, isRight: false, left.Tracked || _hasCachedLeft, requireVisible: false);

            if (primJustPressed)
            {
                ToggleVRDashboard();
            }

            if (secJustPressed)
            {
                controller?.CycleVisualStyle();
            }

            if (right.Grip && rTrigJustPressed && (right.IsLive6DOF || _hasCachedRight) && controller != null)
            {
                controller.CalibrateToVRController(right.IsLive6DOF ? right.WorldPos : _cachedRightPos, right.IsLive6DOF ? right.WorldRot : _cachedRightRot, isLeftController: false);
            }
            else if (left.Grip && lTrigJustPressed && (left.IsLive6DOF || _hasCachedLeft) && controller != null)
            {
                controller.CalibrateToVRController(left.IsLive6DOF ? left.WorldPos : _cachedLeftPos, left.IsLive6DOF ? left.WorldRot : _cachedLeftRot, isLeftController: true);
            }
            else if ((right.Grip && !_prevRGrip && !right.Trigger) || (left.Grip && !_prevLGrip && !left.Trigger))
            {
                controller?.CycleArmMode();
            }

            Vector2 stick = right.Stick.sqrMagnitude > left.Stick.sqrMagnitude ? right.Stick : left.Stick;
            if (controller != null && stick.sqrMagnitude > 0.06f)
            {
                if (Mathf.Abs(stick.y) > 0.25f)
                {
                    controller.shoulderOffsetFromHead.y = Mathf.Clamp(
                        controller.shoulderOffsetFromHead.y + stick.y * 0.20f * dt, -0.35f, 0.05f);
                }
                if (Mathf.Abs(stick.x) > 0.25f)
                {
                    if ((right.Grip || left.Grip) && receiver != null)
                    {
                        receiver.cameraYawOffsetDeg = Mathf.Clamp(
                            receiver.cameraYawOffsetDeg + stick.x * 45f * dt, -180f, 180f);
                    }
                    else
                    {
                        controller.movementGain = Mathf.Clamp(
                            controller.movementGain + stick.x * 0.60f * dt, 0.2f, 2.5f);
                    }
                }
            }

            bool manualClick = WasManualClickPressedThisFrame();
            bool rUse = right.Tracked || _hasCachedRight;
            bool lUse = left.Tracked || _hasCachedLeft;
            UpdateLaserPointerAndClicks(
                rUse, _rightCtrlMarker != null && rUse ? _rightCtrlMarker.position : _cachedRightPos, _rightCtrlMarker != null && rUse ? _rightCtrlMarker.rotation : _cachedRightRot, rTrigJustPressed && !right.Grip,
                lUse, _leftCtrlMarker != null && lUse ? _leftCtrlMarker.position : _cachedLeftPos, _leftCtrlMarker != null && lUse ? _leftCtrlMarker.rotation : _cachedLeftRot, lTrigJustPressed && !left.Grip,
                manualClick
            );

            _prevRPrimary = right.Primary;
            _prevLPrimary = left.Primary;
            _prevRSecondary = right.Secondary;
            _prevLSecondary = left.Secondary;
            _prevRGrip = right.Grip;
            _prevLGrip = left.Grip;
            _prevRTrigger = right.Trigger;
            _prevLTrigger = left.Trigger;
            _prevRStickClick = right.StickClick;
            _prevLStickClick = left.StickClick;
        }

        private void UpdateGuidedCalibrationRoutine(
            ControllerState right, ControllerState left,
            bool actionPressed, bool cancelPressed, bool recenterPressed)
        {
            if (cancelPressed)
            {
                CancelGuidedCalibration();
                return;
            }

            if (recenterPressed)
            {
                RecenterGuidedArenaInFrontOfUser();
            }

            ActiveArmMode mode = controller != null ? controller.activeArmMode : ActiveArmMode.RightArmOnly;
            bool needRight = (mode == ActiveArmMode.RightArmOnly || mode == ActiveArmMode.BothArms);
            bool needLeft = (mode == ActiveArmMode.LeftArmOnly || mode == ActiveArmMode.BothArms);

            _rightTargetOrb.gameObject.SetActive(needRight);
            _leftTargetOrb.gameObject.SetActive(needLeft);
            _rightPathPreviewLine.enabled = needRight;
            _leftPathPreviewLine.enabled = needLeft;

            // Priority: Always keep active controller crosshair visible (1:1 Live 6-DOF, Yellow 3-DOF, Red Disconnected)
            ApplyLiveControllerRenderState(right, isRight: true, needRight, requireVisible: true);
            ApplyLiveControllerRenderState(left, isRight: false, needLeft, requireVisible: true);

            Vector3 rMarkerPos = _rightCtrlMarker != null ? _rightCtrlMarker.position : _cachedRightPos;
            Quaternion rMarkerRot = _rightCtrlMarker != null ? _rightCtrlMarker.rotation : _cachedRightRot;
            Vector3 lMarkerPos = _leftCtrlMarker != null ? _leftCtrlMarker.position : _cachedLeftPos;
            Quaternion lMarkerRot = _leftCtrlMarker != null ? _leftCtrlMarker.rotation : _cachedLeftRot;

            bool rLive6DOF = right.IsLive6DOF;
            bool lLive6DOF = left.IsLive6DOF;
            bool ctrls6DOFReady = (!needRight || rLive6DOF) && (!needLeft || lLive6DOF);

            if (_guidedBannerText != null)
            {
                _guidedBannerText.transform.position = _guidedArenaOriginPos + _guidedArenaHeadYaw * new Vector3(0f, 0.25f, 0.66f);
                _guidedBannerText.transform.rotation = _guidedArenaHeadYaw;
            }

            string recenterNote = _recenterFlashTimer > 0f ? "  [RECENTERED!]" : "";

            // --- STATE 1: WAITING TO START AT STOP 1/5 ---
            if (_guidedState == GuidedCalibState.WaitingForUserStart)
            {
                Vector3 rStartWorld = _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(0, isRight: true);
                Vector3 lStartWorld = _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(0, isRight: false);
                _rightTargetOrb.position = rStartWorld;
                _leftTargetOrb.position = lStartWorld;
                _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;

                bool rInside = !needRight || (rLive6DOF && Vector3.Distance(rMarkerPos, rStartWorld) < TargetCaptureRadius);
                bool lInside = !needLeft || (lLive6DOF && Vector3.Distance(lMarkerPos, lStartWorld) < TargetCaptureRadius);

                SetMaterialColor(_rightTargetOrb.gameObject, rInside ? Color.green : Color.cyan);
                SetMaterialColor(_leftTargetOrb.gameObject, lInside ? Color.green : new Color(1f, 0.72f, 0.15f));

                UpdateTetherLine(_rightTetherLine, needRight, rMarkerPos, rStartWorld, rInside);
                UpdateTetherLine(_leftTetherLine, needLeft, lMarkerPos, lStartWorld, lInside);

                if (ctrls6DOFReady && rInside && lInside)
                    _orbHoldStartTimer += Time.unscaledDeltaTime;
                else
                    _orbHoldStartTimer = 0f;

                string armPrompt = mode == ActiveArmMode.BothArms
                    ? "BOTH Controller Crosshairs"
                    : (mode == ActiveArmMode.LeftArmOnly ? "LEFT Controller Crosshair" : "RIGHT Controller Crosshair");

                string statusBadge = ctrls6DOFReady
                    ? "6-DOF OPTICAL LOCKED"
                    : $"TRACKING ALERT (R={_rightQuality}, L={_leftQuality}) — Hold controllers in HMD view";

                string holdHint = !ctrls6DOFReady
                    ? "Bring controller(s) forward so headset sees them cleanly (Cyan/Orange)."
                    : (_orbHoldStartTimer > 0.1f
                        ? $"Locked on Stop 1/{TotalStops}! Starting in {Mathf.Max(0f, 1.1f - _orbHoldStartTimer):F1}s"
                        : "Place crosshair in 2.8cm Orb OR pull [Trigger / A / X]!");

                _guidedBannerText.text = $"5-STOP 6-DOF EXTRINSIC CALIBRATION ({statusBadge}){recenterNote}\nAlign {armPrompt} at Stop 1/{TotalStops}\n{holdHint}\n[Grip / Stick-Click] Recenter Orbs  |  [B / Y] Cancel";

                if (ctrls6DOFReady && (actionPressed || _orbHoldStartTimer >= 1.1f))
                {
                    _guidedState = GuidedCalibState.HoldingAtStop;
                    _currentStopIndex = 0;
                    _stopHoldTimer = 0f;
                    _manualForceCaptureActive = false;
                    _recordedSamples.Clear();
                    _rightCtrlTravelDuringPath = 0f;
                    _leftCtrlTravelDuringPath = 0f;
                    _hasPrevSampleRightCtrl = false;
                    _hasPrevSampleLeftCtrl = false;
                }
                return;
            }

            // --- STATE 2: SMOOTH GLIDE TO NEXT STOP ---
            if (_guidedState == GuidedCalibState.GlidingToStop)
            {
                _stopTransitionTimer += Time.unscaledDeltaTime;
                float u = Mathf.SmoothStep(0f, 1f, Mathf.Clamp01(_stopTransitionTimer / StopGlideDuration));

                int prevIdx = Mathf.Max(0, _currentStopIndex - 1);
                Vector3 rPos = _guidedArenaOriginPos + _guidedArenaHeadYaw * Vector3.Lerp(
                    GetGuidedStopLocalPosition(prevIdx, true),
                    GetGuidedStopLocalPosition(_currentStopIndex, true),
                    u
                );
                Vector3 lPos = _guidedArenaOriginPos + _guidedArenaHeadYaw * Vector3.Lerp(
                    GetGuidedStopLocalPosition(prevIdx, false),
                    GetGuidedStopLocalPosition(_currentStopIndex, false),
                    u
                );

                _rightTargetOrb.position = rPos;
                _leftTargetOrb.position = lPos;
                _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;

                SetMaterialColor(_rightTargetOrb.gameObject, Color.cyan);
                SetMaterialColor(_leftTargetOrb.gameObject, new Color(1f, 0.72f, 0.15f));

                UpdateTetherLine(_rightTetherLine, needRight, rMarkerPos, rPos, false);
                UpdateTetherLine(_leftTetherLine, needLeft, lMarkerPos, lPos, false);

                _guidedBannerText.text = $"Moving to Stop {_currentStopIndex + 1}/{TotalStops}: {GetStopName(_currentStopIndex)}{recenterNote}\nFollow smoothly — [Grip / Stick-Click] to Recenter";

                if (_stopTransitionTimer >= StopGlideDuration)
                {
                    _guidedState = GuidedCalibState.HoldingAtStop;
                    _stopHoldTimer = 0f;
                    _manualForceCaptureActive = false;
                }
                return;
            }

            // --- STATE 3: STATIONARY HOLD & CAPTURE AT CURRENT STOP ---
            if (_guidedState == GuidedCalibState.HoldingAtStop)
            {
                Vector3 rTargetWorld = _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(_currentStopIndex, true);
                Vector3 lTargetWorld = _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(_currentStopIndex, false);
                _rightTargetOrb.position = rTargetWorld;
                _leftTargetOrb.position = lTargetWorld;

                if (needRight && rLive6DOF)
                {
                    if (_hasPrevSampleRightCtrl)
                        _rightCtrlTravelDuringPath += Vector3.Distance(rMarkerPos, _prevSampleRightCtrlPos);
                    _prevSampleRightCtrlPos = rMarkerPos;
                    _hasPrevSampleRightCtrl = true;
                }
                if (needLeft && lLive6DOF)
                {
                    if (_hasPrevSampleLeftCtrl)
                        _leftCtrlTravelDuringPath += Vector3.Distance(lMarkerPos, _prevSampleLeftCtrlPos);
                    _prevSampleLeftCtrlPos = lMarkerPos;
                    _hasPrevSampleLeftCtrl = true;
                }

                if (actionPressed && ctrls6DOFReady)
                {
                    _manualForceCaptureActive = true;
                }

                bool camRightOk = !needRight || (receiver != null && receiver.trackingConfidence > 0.45f);
                bool camLeftOk = !needLeft || (receiver != null && receiver.leftTrackingConfidence > 0.45f);
                bool camReady = camRightOk && camLeftOk;

                bool rInside = !needRight || (rLive6DOF && Vector3.Distance(rMarkerPos, rTargetWorld) < TargetCaptureRadius);
                bool lInside = !needLeft || (lLive6DOF && Vector3.Distance(lMarkerPos, lTargetWorld) < TargetCaptureRadius);
                bool rSteady = !needRight || (_rightCtrlSpeed < 0.20f);
                bool lSteady = !needLeft || (_leftCtrlSpeed < 0.20f);

                bool readyToCapture = ctrls6DOFReady && camReady && (_manualForceCaptureActive || (rInside && lInside && rSteady && lSteady));

                if (!ctrls6DOFReady)
                {
                    _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    SetMaterialColor(_rightTargetOrb.gameObject, new Color(1f, 0.3f, 0.2f));
                    SetMaterialColor(_leftTargetOrb.gameObject, new Color(1f, 0.3f, 0.2f));
                    _guidedBannerText.text = $"STOP {_currentStopIndex + 1}/{TotalStops}: {GetStopName(_currentStopIndex)} [PAUSED — 3-DOF / LOST LOCK]\nBring controller into headset view until Cyan/Orange returns!\n[Grip / Stick-Click] Recenter Orbs  |  [B / Y] Cancel";
                }
                else if (!camReady)
                {
                    _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    SetMaterialColor(_rightTargetOrb.gameObject, Color.yellow);
                    SetMaterialColor(_leftTargetOrb.gameObject, Color.yellow);
                    _guidedBannerText.text = $"STOP {_currentStopIndex + 1}/{TotalStops}: {GetStopName(_currentStopIndex)} [PAUSED — D455C CAMERA LOST ARM]\nEnsure your arm is clearly visible to the D455C camera!\n[Grip / Stick-Click] Recenter Orbs  |  [B / Y] Cancel";
                }
                else if (readyToCapture)
                {
                    _stopHoldTimer += Time.unscaledDeltaTime;
                    float prog = Mathf.Clamp01(_stopHoldTimer / StopHoldDuration);
                    float pulse = TargetOrbDiameter + 0.008f * Mathf.Sin(prog * Mathf.PI);
                    _rightTargetOrb.localScale = Vector3.one * pulse;
                    _leftTargetOrb.localScale = Vector3.one * pulse;

                    SetMaterialColor(_rightTargetOrb.gameObject, Color.green);
                    SetMaterialColor(_leftTargetOrb.gameObject, Color.green);

                    // Discard first 0.25s settle period, then record ultra-clean 6-DOF + D455C pairs
                    if (_stopHoldTimer >= SettleDiscardSeconds && _vrCam != null && receiver != null)
                    {
                        Quaternion curHeadYaw = Quaternion.Euler(0f, _vrCam.transform.eulerAngles.y, 0f);
                        _recordedSamples.Add(new TrajectoryCalibSample
                        {
                            StopIndex = _currentStopIndex,
                            Timestamp = Time.unscaledTime,
                            HeadPos = _vrCam.transform.position,
                            HeadYawRot = curHeadYaw,
                            HasRight = needRight && receiver.trackingConfidence > 0.45f,
                            RightCamRelWrist = receiver.LocalShoulderToWrist,
                            RightCamPalmPos = receiver.CamRightPalmPos,
                            RightCtrlWorldPos = rMarkerPos,
                            RightCtrlWorldRot = rMarkerRot,
                            RightCtrlTrackingPos = right.TrackingPos,
                            RightCtrlLive6DOF = right.IsLive6DOF,
                            RightConfidence = receiver.trackingConfidence,
                            HasLeft = needLeft && receiver.leftTrackingConfidence > 0.45f,
                            LeftCamRelWrist = receiver.LocalLeftShoulderToWrist,
                            LeftCamPalmPos = receiver.CamLeftPalmPos,
                            LeftCtrlWorldPos = lMarkerPos,
                            LeftCtrlWorldRot = lMarkerRot,
                            LeftCtrlTrackingPos = left.TrackingPos,
                            LeftCtrlLive6DOF = left.IsLive6DOF,
                            LeftConfidence = receiver.leftTrackingConfidence
                        });
                    }

                    int filled = Mathf.Clamp(Mathf.RoundToInt(prog * 5f), 0, 5);
                    string bar = new string('●', filled) + new string('○', 5 - filled);
                    string phaseTxt = _stopHoldTimer < SettleDiscardSeconds ? "SETTLING..." : "SAMPLING STEADY!";
                    _guidedBannerText.text = $"STOP {_currentStopIndex + 1}/{TotalStops}: {GetStopName(_currentStopIndex)}\n{phaseTxt}  [{bar} {prog * 100f:F0}%]";
                }
                else
                {
                    _stopHoldTimer = Mathf.Max(0f, _stopHoldTimer - Time.unscaledDeltaTime * 2f);
                    _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
                    SetMaterialColor(_rightTargetOrb.gameObject, rInside ? Color.green : Color.cyan);
                    SetMaterialColor(_leftTargetOrb.gameObject, lInside ? Color.green : new Color(1f, 0.72f, 0.15f));

                    _guidedBannerText.text = $"STOP {_currentStopIndex + 1}/{TotalStops}: {GetStopName(_currentStopIndex)}{recenterNote}\nPlace crosshair inside 2.8cm Orb & hold steady\n([Trigger / A / X] Capture Here  |  [Grip / Stick-Click] Recenter)";
                }

                UpdateTetherLine(_rightTetherLine, needRight, rMarkerPos, rTargetWorld, rInside && rSteady && rLive6DOF);
                UpdateTetherLine(_leftTetherLine, needLeft, lMarkerPos, lTargetWorld, lInside && lSteady && lLive6DOF);

                if (_stopHoldTimer >= StopHoldDuration)
                {
                    if (_currentStopIndex < TotalStops - 1)
                    {
                        _currentStopIndex++;
                        _stopTransitionTimer = 0f;
                        _stopHoldTimer = 0f;
                        _manualForceCaptureActive = false;
                        _guidedState = GuidedCalibState.GlidingToStop;
                    }
                    else
                    {
                        _guidedState = GuidedCalibState.Idle;
                        _guidedArenaRoot.SetActive(false);
                        if (_rightTetherLine != null) _rightTetherLine.enabled = false;
                        if (_leftTetherLine != null) _leftTetherLine.enabled = false;
                        showVRDashboard = true;
                        if (_boardRoot != null)
                        {
                            _boardRoot.SetActive(true);
                            PositionDashboardInFrontOfUser(immediate: true);
                        }
                        controller.SolveGuidedTrajectoryCalibration(_recordedSamples);
                    }
                }
            }
        }

        private static void UpdateTetherLine(LineRenderer lr, bool active, Vector3 fromPos, Vector3 toPos, bool aligned)
        {
            if (lr == null) return;
            lr.enabled = active;
            if (active)
            {
                lr.SetPosition(0, fromPos);
                lr.SetPosition(1, toPos);
                if (lr.sharedMaterial != null)
                    lr.sharedMaterial.color = aligned ? Color.green : Color.yellow;
            }
        }

        /// <summary>
        /// 5 Non-Coplanar 3D Calibration Stops well-distributed across wide X, Y, and Z depth (+26cm Z baseline)
        /// inside both the Pimax HMD optical sweet spot and D455C camera FOV.
        /// </summary>
        private static Vector3 GetGuidedStopLocalPosition(int stopIdx, bool isRight)
        {
            float s = isRight ? 1f : -1f;
            switch (stopIdx)
            {
                case 0: return new Vector3(0.12f * s, -0.18f, 0.34f); // Stop 1: Center Chest Near
                case 1: return new Vector3(0.14f * s, -0.12f, 0.60f); // Stop 2: Far Forward Depth Reach (+26cm Z)
                case 2: return new Vector3(0.32f * s, 0.02f, 0.44f);  // Stop 3: High Outward Corner (+X, +Y)
                case 3: return new Vector3(0.02f * s, -0.32f, 0.38f); // Stop 4: Low Inward Rest (-X, -Y)
                default: return new Vector3(0.30f * s, -0.22f, 0.58f);// Stop 5: Outer Far Depth Check (+X, +Z)
            }
        }

        private static string GetStopName(int stopIdx)
        {
            switch (stopIdx)
            {
                case 0: return "Center Chest Neutral";
                case 1: return "Forward Depth Reach";
                case 2: return "Upper Outward Corner";
                case 3: return "Lower Inward Rest";
                default: return "Outer Mid-Depth Check";
            }
        }

        private void UpdateGuidedPathPreviewLines()
        {
            if (_rightPathPreviewLine != null)
            {
                _rightPathPreviewLine.positionCount = TotalStops;
                for (int i = 0; i < TotalStops; i++)
                {
                    _rightPathPreviewLine.SetPosition(i, _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(i, true));
                }
            }
            if (_leftPathPreviewLine != null)
            {
                _leftPathPreviewLine.positionCount = TotalStops;
                for (int i = 0; i < TotalStops; i++)
                {
                    _leftPathPreviewLine.SetPosition(i, _guidedArenaOriginPos + _guidedArenaHeadYaw * GetGuidedStopLocalPosition(i, false));
                }
            }
        }

        private void UpdateLaserPointerAndClicks(
            bool rTracked, Vector3 rPos, Quaternion rRot, bool rClick,
            bool lTracked, Vector3 lPos, Quaternion lRot, bool lClick,
            bool manualDesktopClick)
        {
            if (!showVRDashboard || _laserLine == null)
            {
                if (_laserLine != null) _laserLine.enabled = false;
                if (_cursorDot != null) _cursorDot.gameObject.SetActive(false);
                _dwellTimer = 0f;
                return;
            }

            Vector3 rayOrigin;
            Vector3 rayDir;
            bool clickRequested = manualDesktopClick;

            if (rTracked)
            {
                rayOrigin = rPos;
                rayDir = rRot * Vector3.forward;
                clickRequested |= rClick;
            }
            else if (lTracked)
            {
                rayOrigin = lPos;
                rayDir = lRot * Vector3.forward;
                clickRequested |= lClick;
            }
            else if (_vrCam != null)
            {
                rayOrigin = _vrCam.transform.position;
                rayDir = _vrCam.transform.forward;
            }
            else
            {
                _laserLine.enabled = false;
                return;
            }

            Ray ray = new Ray(rayOrigin, rayDir);
            VRButtonItem hitBtn = null;
            Vector3 endPt = rayOrigin + rayDir * 1.4f;

            if (Physics.Raycast(ray, out RaycastHit hit, 3.0f))
            {
                endPt = hit.point;
                for (int i = 0; i < _buttons.Count; i++)
                {
                    if (_buttons[i].HitCollider == hit.collider)
                    {
                        hitBtn = _buttons[i];
                        break;
                    }
                }
            }

            if (_hoveredButton != hitBtn)
            {
                if (_hoveredButton != null && _hoveredButton.BgRenderer != null && _hoveredButton != _flashButton)
                    SetMaterialColor(_hoveredButton.BgRenderer.gameObject, _hoveredButton.NormalColor);

                _hoveredButton = hitBtn;
                _dwellTimer = 0f;

                if (_hoveredButton != null && _hoveredButton.BgRenderer != null)
                    SetMaterialColor(_hoveredButton.BgRenderer.gameObject, _hoveredButton.HoverColor);
            }

            float dwellProgress = 0f;
            if (_hoveredButton != null && _hoveredButton.OnClick != null)
            {
                if (enableGazeDwellClick && _dwellCooldownTimer <= 0f)
                {
                    _dwellTimer += Time.unscaledDeltaTime;
                    dwellProgress = Mathf.Clamp01(_dwellTimer / Mathf.Max(0.5f, gazeDwellSeconds));

                    if (_hoveredButton.BgRenderer != null && _hoveredButton != _flashButton)
                    {
                        Color chargingCol = Color.Lerp(_hoveredButton.HoverColor, new Color(0.15f, 0.90f, 0.35f), dwellProgress);
                        SetMaterialColor(_hoveredButton.BgRenderer.gameObject, chargingCol);
                    }

                    if (_dwellTimer >= gazeDwellSeconds)
                    {
                        clickRequested = true;
                        _dwellTimer = 0f;
                        _dwellCooldownTimer = 1.0f;
                    }
                }
            }
            else
            {
                _dwellTimer = 0f;
            }

            if (clickRequested && _hoveredButton != null && _hoveredButton.OnClick != null)
            {
                _hoveredButton.OnClick.Invoke();
                _flashButton = _hoveredButton;
                _flashTimer = 0.35f;
                if (_flashButton.BgRenderer != null)
                    SetMaterialColor(_flashButton.BgRenderer.gameObject, new Color(0.2f, 1.0f, 0.4f));
            }

            bool showRay = rTracked || lTracked;
            _laserLine.enabled = showRay;
            if (showRay)
            {
                _laserLine.SetPosition(0, rayOrigin);
                _laserLine.SetPosition(1, endPt);
            }

            if (_cursorDot != null)
            {
                bool showDot = (hitBtn != null) || rTracked || lTracked || _vrCam != null;
                _cursorDot.gameObject.SetActive(showDot);
                Vector3 toUser = _vrCam != null ? (_vrCam.transform.position - endPt).normalized : -rayDir;
                _cursorDot.position = (hitBtn != null) ? (endPt + toUser * 0.006f) : (rayOrigin + rayDir * 0.68f);

                float dotScale = Mathf.Lerp(0.011f, 0.024f, dwellProgress);
                _cursorDot.localScale = Vector3.one * dotScale;
                SetMaterialColor(_cursorDot.gameObject, Color.Lerp(Color.yellow, new Color(0.2f, 1.0f, 0.35f), dwellProgress));
            }
        }

        private ControllerState ReadControllerState(bool isLeft)
        {
            ControllerState state = default;

            CtrlTrackingQuality bestQuality = CtrlTrackingQuality.Disconnected;
            Vector3 bestLocalPos = Vector3.zero;
            Quaternion bestLocalRot = Quaternion.identity;

            // --- Backend 1: Native UnityEngine.XR.InputTracking.GetNodeStates (matches TrackedPoseDriver) ---
            XRNode targetNode = isLeft ? XRNode.LeftHand : XRNode.RightHand;
            _xrNodeStates.Clear();
            InputTracking.GetNodeStates(_xrNodeStates);
            for (int i = 0; i < _xrNodeStates.Count; i++)
            {
                XRNodeState ns = _xrNodeStates[i];
                if (ns.nodeType != targetNode) continue;

                bool gotPos = ns.TryGetPosition(out Vector3 nsPos);
                bool gotRot = ns.TryGetRotation(out Quaternion nsRot);
                if (ns.tracked && gotPos && (gotRot || nsPos.sqrMagnitude > 0.00001f))
                {
                    bestQuality = CtrlTrackingQuality.Live6DOF;
                    bestLocalPos = nsPos;
                    bestLocalRot = gotRot ? nsRot : Quaternion.identity;
                }
                else if (gotRot && bestQuality < CtrlTrackingQuality.Orientation3DOF)
                {
                    bestQuality = CtrlTrackingQuality.Orientation3DOF;
                    bestLocalRot = nsRot;
                }
                break;
            }

            // --- Backend 2: Legacy/OpenXR InputDevices (trackingState + all button states) ---
            UnityEngine.XR.InputDevice dev = InputDevices.GetDeviceAtXRNode(targetNode);
            if (!dev.isValid)
            {
                InputDeviceCharacteristics sideChar = isLeft ? InputDeviceCharacteristics.Left : InputDeviceCharacteristics.Right;
                _xrDeviceCache.Clear();
                InputDevices.GetDevicesWithCharacteristics(InputDeviceCharacteristics.Controller | sideChar, _xrDeviceCache);
                if (_xrDeviceCache.Count > 0) dev = _xrDeviceCache[0];
            }

            if (dev.isValid)
            {
                state.Primary |= GetBoolUsage(dev, UnityEngine.XR.CommonUsages.primaryButton);
                state.Secondary |= GetBoolUsage(dev, UnityEngine.XR.CommonUsages.secondaryButton);
                state.Grip |= GetBoolUsage(dev, UnityEngine.XR.CommonUsages.gripButton);
                state.Trigger |= GetBoolUsage(dev, UnityEngine.XR.CommonUsages.triggerButton);
                state.StickClick |= GetBoolUsage(dev, UnityEngine.XR.CommonUsages.primary2DAxisClick);

                Vector2 devStick = GetVec2Usage(dev, UnityEngine.XR.CommonUsages.primary2DAxis);
                if (devStick.sqrMagnitude > state.Stick.sqrMagnitude) state.Stick = devStick;

                bool hasTs = dev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.trackingState, out InputTrackingState ts);
                bool hasTrackedFlag = dev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.isTracked, out bool isTracked);
                bool hasPos = dev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.devicePosition, out Vector3 devPos);
                bool hasRot = dev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.deviceRotation, out Quaternion devRot);

                bool posLive = hasPos && (!hasTrackedFlag || isTracked) && (!hasTs || (ts & InputTrackingState.Position) != 0);
                bool rotLive = hasRot && (!hasTrackedFlag || isTracked) && (!hasTs || (ts & InputTrackingState.Rotation) != 0);

                if (posLive && bestQuality < CtrlTrackingQuality.Live6DOF)
                {
                    bestQuality = CtrlTrackingQuality.Live6DOF;
                    bestLocalPos = devPos;
                    bestLocalRot = hasRot ? devRot : Quaternion.identity;
                }
                else if (rotLive && bestQuality < CtrlTrackingQuality.Orientation3DOF)
                {
                    bestQuality = CtrlTrackingQuality.Orientation3DOF;
                    bestLocalRot = devRot;
                }
            }

            // --- Backend 3: New Unity InputSystem OpenXR Actions & XRController ---
#if ENABLE_INPUT_SYSTEM
            HandInputActions actions = isLeft ? _leftActions : _rightActions;
            if (actions != null)
            {
                state.Primary |= actions.PrimaryAction.IsPressed();
                state.Secondary |= actions.SecondaryAction.IsPressed();
                state.Grip |= actions.GripAction.IsPressed();
                state.Trigger |= actions.TriggerAction.IsPressed();
                state.StickClick |= actions.StickClickAction.IsPressed();

                Vector2 actStick = actions.StickAction.ReadValue<Vector2>();
                if (actStick.sqrMagnitude > state.Stick.sqrMagnitude) state.Stick = actStick;

                Vector3 actPos = actions.PosAction.ReadValue<Vector3>();
                if (actPos.sqrMagnitude < 0.0001f && actions.FallbackPosAction != null)
                    actPos = actions.FallbackPosAction.ReadValue<Vector3>();

                Quaternion actRot = actions.RotAction.ReadValue<Quaternion>();
                if (actRot.x == 0f && actRot.y == 0f && actRot.z == 0f && actRot.w == 0f && actions.FallbackRotAction != null)
                    actRot = actions.FallbackRotAction.ReadValue<Quaternion>();
                if (actRot.x == 0f && actRot.y == 0f && actRot.z == 0f && actRot.w == 0f)
                    actRot = Quaternion.identity;

                bool actTracked = actions.IsTrackedAction != null && actions.IsTrackedAction.IsPressed();
                int tsInt = actions.TrackingStateAction != null ? actions.TrackingStateAction.ReadValue<int>() : 0;
                bool hasPosBit = (tsInt == 0 && actTracked) || ((tsInt & 1) != 0 && actTracked);
                bool hasRotBit = (tsInt & 2) != 0 || (actRot != Quaternion.identity && actTracked);

                if (hasPosBit && actPos.sqrMagnitude > 0.00001f && bestQuality < CtrlTrackingQuality.Live6DOF)
                {
                    bestQuality = CtrlTrackingQuality.Live6DOF;
                    bestLocalPos = actPos;
                    bestLocalRot = actRot;
                }
                else if (hasRotBit && bestQuality < CtrlTrackingQuality.Orientation3DOF)
                {
                    bestQuality = CtrlTrackingQuality.Orientation3DOF;
                    bestLocalRot = actRot;
                }
            }

            XRController xrCtrl = isLeft ? XRController.leftHand : XRController.rightHand;
            if (xrCtrl != null && xrCtrl.added)
            {
                state.Primary |= ReadInputSystemButton(xrCtrl, "primaryButton");
                state.Secondary |= ReadInputSystemButton(xrCtrl, "secondaryButton");
                state.Grip |= ReadInputSystemButton(xrCtrl, "gripPressed");
                state.Trigger |= ReadInputSystemButton(xrCtrl, "triggerPressed");
                state.StickClick |= ReadInputSystemButton(xrCtrl, "thumbstickClicked");

                StickControl stickCtrl = xrCtrl.TryGetChildControl<StickControl>("thumbstick");
                if (stickCtrl != null)
                {
                    Vector2 cStick = stickCtrl.ReadValue();
                    if (cStick.sqrMagnitude > state.Stick.sqrMagnitude) state.Stick = cStick;
                }

                bool trackedCtrl = xrCtrl.isTracked != null && xrCtrl.isTracked.isPressed;
                IntegerControl tsCtrl = xrCtrl.TryGetChildControl<IntegerControl>("trackingState");
                int tsVal = tsCtrl != null ? tsCtrl.ReadValue() : (trackedCtrl ? 3 : 0);

                Vector3 localPos = xrCtrl.devicePosition != null ? xrCtrl.devicePosition.ReadValue() : Vector3.zero;
                if (localPos.sqrMagnitude < 0.0001f)
                {
                    Vector3Control ptrPos = xrCtrl.TryGetChildControl<Vector3Control>("pointerPosition");
                    if (ptrPos != null) localPos = ptrPos.ReadValue();
                }
                Quaternion localRot = xrCtrl.deviceRotation != null ? xrCtrl.deviceRotation.ReadValue() : Quaternion.identity;

                if (trackedCtrl && (tsVal & 1) != 0 && localPos.sqrMagnitude > 0.00001f && bestQuality < CtrlTrackingQuality.Live6DOF)
                {
                    bestQuality = CtrlTrackingQuality.Live6DOF;
                    bestLocalPos = localPos;
                    bestLocalRot = localRot;
                }
                else if (trackedCtrl && (tsVal & 2) != 0 && bestQuality < CtrlTrackingQuality.Orientation3DOF)
                {
                    bestQuality = CtrlTrackingQuality.Orientation3DOF;
                    bestLocalRot = localRot;
                }
            }
#endif

            state.Quality = bestQuality;
            if (bestQuality != CtrlTrackingQuality.Disconnected)
            {
                state.TrackingPos = bestLocalPos;
                state.TrackingRot = bestLocalRot;
                TransformLocalPoseToWorld(bestLocalPos, bestLocalRot, out state.WorldPos, out state.WorldRot);
            }

            return state;
        }

        private bool TryGetHmdOpenXRPose(out Vector3 hmdPos, out Quaternion hmdRot)
        {
#if ENABLE_INPUT_SYSTEM
            XRHMD hmd = InputSystem.GetDevice<XRHMD>();
            if (hmd != null && hmd.added)
            {
                Vector3 pos = hmd.centerEyePosition != null ? hmd.centerEyePosition.ReadValue() : Vector3.zero;
                if (pos.sqrMagnitude < 0.00001f && hmd.devicePosition != null)
                    pos = hmd.devicePosition.ReadValue();
                Quaternion rot = hmd.centerEyeRotation != null ? hmd.centerEyeRotation.ReadValue() : Quaternion.identity;
                if (rot.x == 0f && rot.y == 0f && rot.z == 0f && rot.w == 0f && hmd.deviceRotation != null)
                    rot = hmd.deviceRotation.ReadValue();
                if (pos.sqrMagnitude > 0.00001f || (rot.x != 0f || rot.y != 0f || rot.z != 0f || rot.w != 0f))
                {
                    if (rot.x == 0f && rot.y == 0f && rot.z == 0f && rot.w == 0f) rot = Quaternion.identity;
                    hmdPos = pos;
                    hmdRot = rot;
                    return true;
                }
            }
#endif
            UnityEngine.XR.InputDevice hmdDev = InputDevices.GetDeviceAtXRNode(XRNode.CenterEye);
            if (!hmdDev.isValid)
                hmdDev = InputDevices.GetDeviceAtXRNode(XRNode.Head);
            if (hmdDev.isValid)
            {
                bool hasPos = hmdDev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.centerEyePosition, out hmdPos)
                           || hmdDev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.devicePosition, out hmdPos);
                bool hasRot = hmdDev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.centerEyeRotation, out hmdRot)
                           || hmdDev.TryGetFeatureValue(UnityEngine.XR.CommonUsages.deviceRotation, out hmdRot);
                if (hasPos)
                {
                    if (!hasRot) hmdRot = Quaternion.identity;
                    return true;
                }
            }

            hmdPos = Vector3.zero;
            hmdRot = Quaternion.identity;
            return false;
        }

        private void TransformLocalPoseToWorld(Vector3 localPos, Quaternion localRot, out Vector3 worldPos, out Quaternion worldRot)
        {
            // Camera Offset (parent of Main Camera) is the exact OpenXR tracking space used by TrackedPoseDriver
            Transform trackingSpace = (_vrCam != null && _vrCam.transform.parent != null) ? _vrCam.transform.parent : null;
            if (trackingSpace != null)
            {
                worldPos = trackingSpace.TransformPoint(localPos);
                worldRot = trackingSpace.rotation * localRot;
                return;
            }

            // Full 3D quaternion alignment if Main Camera has no XR Origin parent (never gimbal-flips on downward gaze)
            if (_vrCam != null && TryGetHmdOpenXRPose(out Vector3 hmdLocalPos, out Quaternion hmdLocalRot))
            {
                Quaternion worldFromXR = _vrCam.transform.rotation * Quaternion.Inverse(hmdLocalRot);
                worldPos = _vrCam.transform.position + worldFromXR * (localPos - hmdLocalPos);
                worldRot = worldFromXR * localRot;
                return;
            }

            worldPos = localPos;
            worldRot = localRot;
        }

#if ENABLE_INPUT_SYSTEM
        private static bool ReadInputSystemButton(XRController ctrl, string controlName)
        {
            ButtonControl btn = ctrl.TryGetChildControl<ButtonControl>(controlName);
            return btn != null && btn.isPressed;
        }
#endif

        private static bool GetBoolUsage(UnityEngine.XR.InputDevice dev, InputFeatureUsage<bool> usage)
        {
            return dev.isValid && dev.TryGetFeatureValue(usage, out bool val) && val;
        }

        private static Vector2 GetVec2Usage(UnityEngine.XR.InputDevice dev, InputFeatureUsage<Vector2> usage)
        {
            return dev.isValid && dev.TryGetFeatureValue(usage, out Vector2 val) ? val : Vector2.zero;
        }

        private static bool WasTabPressedThisFrame()
        {
#if ENABLE_INPUT_SYSTEM
            if (Keyboard.current != null && Keyboard.current.tabKey.wasPressedThisFrame)
                return true;
#endif
#if ENABLE_LEGACY_INPUT_MANAGER
            try { if (Input.GetKeyDown(KeyCode.Tab)) return true; } catch { }
#endif
            return false;
        }

        private static bool WasSpacePressedThisFrame()
        {
#if ENABLE_INPUT_SYSTEM
            if (Keyboard.current != null && Keyboard.current.spaceKey.wasPressedThisFrame)
                return true;
#endif
#if ENABLE_LEGACY_INPUT_MANAGER
            try { if (Input.GetKeyDown(KeyCode.Space)) return true; } catch { }
#endif
            return false;
        }

        private static bool WasForceCallPressedThisFrame()
        {
#if ENABLE_INPUT_SYSTEM
            if (Keyboard.current != null && Keyboard.current.fKey.wasPressedThisFrame)
                return true;
#endif
#if ENABLE_LEGACY_INPUT_MANAGER
            try { if (Input.GetKeyDown(KeyCode.F)) return true; } catch { }
#endif
            return false;
        }

        private static bool WasManualClickPressedThisFrame()
        {
#if ENABLE_INPUT_SYSTEM
            if (Keyboard.current != null && (Keyboard.current.enterKey.wasPressedThisFrame || Keyboard.current.numpadEnterKey.wasPressedThisFrame))
                return true;
            if (Mouse.current != null && Mouse.current.leftButton.wasPressedThisFrame)
                return true;
#endif
#if ENABLE_LEGACY_INPUT_MANAGER
            try
            {
                if (Input.GetKeyDown(KeyCode.Return) || Input.GetKeyDown(KeyCode.KeypadEnter))
                    return true;
            }
            catch { }
#endif
            return false;
        }

        private void RefreshDynamicButtonLabels()
        {
            if (!showVRDashboard || _boardRoot == null || _guidedState != GuidedCalibState.Idle) return;

            if (_headerText != null && controller != null && receiver != null)
            {
                string fStr = receiver.handFingersTracked ? "21-Fingers: ON" : "Arm Tracking";
                string ctrlStr = $"R:{_rightQuality} L:{_leftQuality}";
                _headerText.text = $"PIMAX + D455C v7.3  |  {fStr}  |  {ctrlStr}";
            }
            if (_statusText != null && controller != null)
            {
                string latLine = receiver != null
                    ? $" | Py:{receiver.pythonPipelineLatencyMs:F0}ms Filt:{controller.EstimatedFilterDelayMs:F0}ms Lead:{(controller.lowLatencyTurboMode ? receiver.turboVelocityLeadMs : 0f):F0}ms ({receiver.udpPacketRateHz:F0}Hz)"
                    : "";
                string hint = !string.IsNullOrEmpty(_ctrlPingStatusMsg)
                    ? _ctrlPingStatusMsg
                    : (_anyControllerTracked
                        ? $"[A/X] Menu | [B/Y] Mesh | [Grip+Trig] Quick Match{latLine}"
                        : $"Hold controller in HMD view OR Hold Gaze 3s{latLine}");
                _statusText.text = $"{controller.CalibrationStatusMessage}\n{hint}";
            }

            for (int i = 0; i < _buttons.Count; i++)
            {
                VRButtonItem btn = _buttons[i];
                if (btn.DynamicLabel == null || btn.Label == null) continue;

                string baseText = btn.DynamicLabel();
                if (btn == _hoveredButton && btn.OnClick != null && enableGazeDwellClick && _dwellCooldownTimer <= 0f && _dwellTimer > 0.05f)
                {
                    float remaining = Mathf.Max(0f, gazeDwellSeconds - _dwellTimer);
                    int filled = Mathf.Clamp(Mathf.RoundToInt((_dwellTimer / gazeDwellSeconds) * 5f), 0, 5);
                    string bar = new string('●', filled) + new string('○', 5 - filled);
                    btn.Label.text = $"{baseText}\n[{bar} {remaining:F1}s]";
                }
                else
                {
                    btn.Label.text = baseText;
                }
            }
        }

        private void BuildGuidedCalibrationArena()
        {
            _guidedArenaRoot = new GameObject("Guided_5Stop_Calibration_Arena");

            _guidedBannerText = CreateWorldText(_guidedArenaRoot.transform, "GuidedBannerText", Vector3.zero, 42, Color.white);

            _rightTargetOrb = GameObject.CreatePrimitive(PrimitiveType.Sphere).transform;
            _rightTargetOrb.name = "RightArmTargetOrb";
            Destroy(_rightTargetOrb.GetComponent<Collider>());
            _rightTargetOrb.SetParent(_guidedArenaRoot.transform, false);
            _rightTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
            InitUnlitMaterial(_rightTargetOrb.gameObject, Color.cyan);
            CreateBullseyeCore(_rightTargetOrb, Color.white);

            _leftTargetOrb = GameObject.CreatePrimitive(PrimitiveType.Sphere).transform;
            _leftTargetOrb.name = "LeftArmTargetOrb";
            Destroy(_leftTargetOrb.GetComponent<Collider>());
            _leftTargetOrb.SetParent(_guidedArenaRoot.transform, false);
            _leftTargetOrb.localScale = Vector3.one * TargetOrbDiameter;
            InitUnlitMaterial(_leftTargetOrb.gameObject, new Color(1f, 0.72f, 0.15f));
            CreateBullseyeCore(_leftTargetOrb, Color.white);

            _rightPathPreviewLine = CreatePathPreviewLine("RightGuidedPathLine", new Color(0.2f, 0.85f, 1.0f, 0.5f));
            _leftPathPreviewLine = CreatePathPreviewLine("LeftGuidedPathLine", new Color(1.0f, 0.72f, 0.2f, 0.5f));

            _rightTetherLine = CreatePathPreviewLine("RightTetherLine", Color.yellow);
            _rightTetherLine.startWidth = 0.006f;
            _rightTetherLine.endWidth = 0.003f;
            _rightTetherLine.positionCount = 2;
            _rightTetherLine.enabled = false;

            _leftTetherLine = CreatePathPreviewLine("LeftTetherLine", Color.yellow);
            _leftTetherLine.startWidth = 0.006f;
            _leftTetherLine.endWidth = 0.003f;
            _leftTetherLine.positionCount = 2;
            _leftTetherLine.enabled = false;
        }

        private static void CreateBullseyeCore(Transform parentOrb, Color coreColor)
        {
            GameObject core = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            core.name = "BullseyeCore";
            Destroy(core.GetComponent<Collider>());
            core.transform.SetParent(parentOrb, false);
            core.transform.localScale = Vector3.one * 0.285f; // ~8 mm inside 2.8 cm orb
            InitUnlitMaterial(core, coreColor);
        }

        private LineRenderer CreatePathPreviewLine(string name, Color color)
        {
            GameObject go = new GameObject(name);
            go.transform.SetParent(_guidedArenaRoot.transform, false);
            LineRenderer lr = go.AddComponent<LineRenderer>();
            lr.startWidth = 0.004f;
            lr.endWidth = 0.004f;
            lr.sharedMaterial = CreateUnlitMaterial(color);
            return lr;
        }

        private void BuildWorldSpaceVRDashboard()
        {
            _boardRoot = new GameObject("InHeadset_3D_VR_Dashboard");

            GameObject backdrop = GameObject.CreatePrimitive(PrimitiveType.Cube);
            backdrop.name = "DashboardBackdrop";
            Destroy(backdrop.GetComponent<Collider>());
            backdrop.transform.SetParent(_boardRoot.transform, false);
            backdrop.transform.localScale = new Vector3(0.58f, 0.60f, 0.008f);
            InitUnlitMaterial(backdrop, new Color(0.08f, 0.11f, 0.16f));

            _headerText = CreateWorldText(_boardRoot.transform, "HeaderText", new Vector3(0f, 0.268f, -0.008f), 40, Color.cyan);
            _statusText = CreateWorldText(_boardRoot.transform, "StatusText", new Vector3(0f, 0.220f, -0.008f), 26, new Color(0.85f, 0.92f, 1.0f));

            CreateVRButton(new Vector3(0.0f, 0.158f, -0.010f), new Vector2(0.54f, 0.048f),
                new Color(0.14f, 0.62f, 0.42f), () => "5-STOP 6-DOF EXTRINSIC CALIBRATION",
                () => StartGuidedPathCalibrationPrompt());

            CreateVRButton(new Vector3(-0.14f, 0.102f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.12f, 0.48f, 0.72f), () => "Quick Camera Snap (C)",
                () => controller?.PerformOneClickCalibration());

            CreateVRButton(new Vector3(0.14f, 0.102f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.16f, 0.52f, 0.56f), () => "Quick Match Ctrl (Grip+Trig)",
                () => TryCalibrateWithActiveController());

            CreateVRButton(new Vector3(-0.14f, 0.046f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.22f, 0.44f, 0.56f),
                () => $"Auto-Align: {(receiver != null && receiver.continuousAutoCalibration ? "ON" : "OFF")}",
                () => controller?.ToggleContinuousAutoCalibration());

            CreateVRButton(new Vector3(0.14f, 0.046f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.42f, 0.32f, 0.62f),
                () => $"Task: {(controller != null ? controller.experimentPreset.ToString() : "General")}",
                () => controller?.CycleExperimentPreset());

            CreateVRButton(new Vector3(-0.14f, -0.010f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.62f, 0.48f, 0.14f),
                () => $"Arm: {(controller != null ? controller.activeArmMode.ToString() : "Right")}",
                () => controller?.CycleArmMode());

            CreateVRButton(new Vector3(0.14f, -0.010f, -0.010f), new Vector2(0.26f, 0.044f),
                new Color(0.20f, 0.54f, 0.36f),
                () => $"Mesh: {(controller != null ? controller.handVisualStyle.ToString() : "Microsoft")}",
                () => controller?.CycleVisualStyle());

            CreateVRButton(new Vector3(-0.20f, -0.066f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "PD -",
                () => { if (controller != null) controller.pdNaturalFrequencyHz = Mathf.Max(1.5f, controller.pdNaturalFrequencyHz - 0.5f); });

            CreateVRButton(new Vector3(0.0f, -0.066f, -0.010f), new Vector2(0.24f, 0.040f),
                new Color(0.16f, 0.20f, 0.28f),
                () => controller != null && controller.lowLatencyTurboMode
                    ? $"Turbo PD: {controller.CurrentEffectivePdFreqHz:F1} Hz"
                    : $"PD Smooth: {(controller != null ? controller.pdNaturalFrequencyHz : 4.8f):F1} Hz", null);

            CreateVRButton(new Vector3(0.20f, -0.066f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "PD +",
                () => { if (controller != null) controller.pdNaturalFrequencyHz = Mathf.Min(22.0f, controller.pdNaturalFrequencyHz + 0.5f); });

            CreateVRButton(new Vector3(-0.20f, -0.116f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "Gain -",
                () => { if (controller != null) controller.movementGain = Mathf.Max(0.2f, controller.movementGain - 0.1f); });

            CreateVRButton(new Vector3(0.0f, -0.116f, -0.010f), new Vector2(0.24f, 0.040f),
                new Color(0.16f, 0.20f, 0.28f),
                () => $"Force Gain: {(controller != null ? controller.movementGain : 1.0f):F2}x", null);

            CreateVRButton(new Vector3(0.20f, -0.116f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "Gain +",
                () => { if (controller != null) controller.movementGain = Mathf.Min(2.5f, controller.movementGain + 0.1f); });

            CreateVRButton(new Vector3(-0.20f, -0.166f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "Sh.Y -",
                () => { if (controller != null) controller.shoulderOffsetFromHead.y = Mathf.Max(-0.35f, controller.shoulderOffsetFromHead.y - 0.02f); });

            CreateVRButton(new Vector3(0.0f, -0.166f, -0.010f), new Vector2(0.24f, 0.040f),
                new Color(0.18f, 0.44f, 0.28f),
                () => "Save Session",
                () => controller?.SavePersistentSettings());

            CreateVRButton(new Vector3(0.20f, -0.166f, -0.010f), new Vector2(0.12f, 0.040f),
                new Color(0.25f, 0.30f, 0.40f), () => "Sh.Y +",
                () => { if (controller != null) controller.shoulderOffsetFromHead.y = Mathf.Min(0.05f, controller.shoulderOffsetFromHead.y + 0.02f); });

            CreateVRButton(new Vector3(-0.14f, -0.216f, -0.010f), new Vector2(0.26f, 0.040f),
                new Color(0.10f, 0.56f, 0.58f),
                () => $"Turbo: {(controller != null && controller.lowLatencyTurboMode ? "ON (Fast)" : "OFF (Smooth)")}",
                () => controller?.ToggleLowLatencyTurboMode());

            CreateVRButton(new Vector3(0.14f, -0.216f, -0.010f), new Vector2(0.26f, 0.040f),
                new Color(0.18f, 0.42f, 0.62f),
                () => $"Lead: {(receiver != null ? receiver.turboVelocityLeadMs : 30f):F0}ms (+Step)",
                () => controller?.CycleTurboLeadMs());

            CreateVRButton(new Vector3(-0.14f, -0.264f, -0.010f), new Vector2(0.26f, 0.036f),
                new Color(0.68f, 0.36f, 0.10f), () => "Ping / Poll Controllers",
                () => ForceCallControllerPosition());

            CreateVRButton(new Vector3(0.14f, -0.264f, -0.010f), new Vector2(0.26f, 0.036f),
                new Color(0.55f, 0.22f, 0.22f), () => "Hide Menu (A/X, Tab)",
                () => ToggleVRDashboard());

            GameObject laserGo = new GameObject("VRLaserPointer");
            laserGo.transform.SetParent(this.transform, false);
            _laserLine = laserGo.AddComponent<LineRenderer>();
            _laserLine.positionCount = 2;
            _laserLine.startWidth = 0.003f;
            _laserLine.endWidth = 0.0015f;
            _laserLine.sharedMaterial = CreateUnlitMaterial(Color.cyan);
            _laserLine.enabled = false;

            GameObject dotGo = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            dotGo.name = "VRLaserCursorDot";
            Destroy(dotGo.GetComponent<Collider>());
            dotGo.transform.SetParent(this.transform, false);
            dotGo.transform.localScale = Vector3.one * 0.012f;
            InitUnlitMaterial(dotGo, Color.yellow);
            dotGo.SetActive(false);
            _cursorDot = dotGo.transform;

            _rightWandRefs = CreateControllerWand("RightPimaxControllerVisual", new Color(0.15f, 0.92f, 1.0f));
            _rightCtrlMarker = _rightWandRefs.Root;
            _leftWandRefs = CreateControllerWand("LeftPimaxControllerVisual", new Color(1.0f, 0.72f, 0.18f));
            _leftCtrlMarker = _leftWandRefs.Root;
        }

        private void TryCalibrateWithActiveController()
        {
            if (controller == null) return;
            ControllerState right = ReadControllerState(isLeft: false);
            if (right.IsLive6DOF || _hasCachedRight)
            {
                controller.CalibrateToVRController(right.IsLive6DOF ? right.WorldPos : _cachedRightPos, right.IsLive6DOF ? right.WorldRot : _cachedRightRot, false);
                return;
            }
            ControllerState left = ReadControllerState(isLeft: true);
            if (left.IsLive6DOF || _hasCachedLeft)
            {
                controller.CalibrateToVRController(left.IsLive6DOF ? left.WorldPos : _cachedLeftPos, left.IsLive6DOF ? left.WorldRot : _cachedLeftRot, true);
                return;
            }
            controller.PerformOneClickCalibration();
        }

        private WandVisualRefs CreateControllerWand(string name, Color col)
        {
            GameObject root = new GameObject(name);
            root.transform.SetParent(this.transform, false);

            WandVisualRefs refs = new WandVisualRefs
            {
                Root = root.transform,
                BaseColor = col
            };

            // Slim grip handle positioned below/behind grip origin so it never obscures the crosshair
            GameObject grip = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            grip.name = "Handle";
            Destroy(grip.GetComponent<Collider>());
            grip.transform.SetParent(root.transform, false);
            grip.transform.localPosition = new Vector3(0f, -0.045f, -0.025f);
            grip.transform.localRotation = Quaternion.Euler(35f, 0f, 0f);
            grip.transform.localScale = new Vector3(0.028f, 0.050f, 0.028f);
            InitUnlitMaterial(grip, new Color(0.16f, 0.18f, 0.24f));

            // 1.2 cm precision core centered EXACTLY at grip origin (0,0,0) used by OpenXR & calibration
            GameObject core = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            core.name = "PrecisionCore";
            Destroy(core.GetComponent<Collider>());
            core.transform.SetParent(root.transform, false);
            core.transform.localPosition = Vector3.zero;
            core.transform.localScale = Vector3.one * 0.012f;
            InitUnlitMaterial(core, col);
            refs.StatusObjects.Add(core);

            // 3 orthogonal 2.8 cm crosshair axes centered at grip origin (0,0,0)
            Vector3[] axisScales =
            {
                new Vector3(0.028f, 0.0022f, 0.0022f),
                new Vector3(0.0022f, 0.028f, 0.0022f),
                new Vector3(0.0022f, 0.0022f, 0.028f)
            };
            string[] axisNames = { "CrossX", "CrossY", "CrossZ" };
            for (int i = 0; i < 3; i++)
            {
                GameObject bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
                bar.name = axisNames[i];
                Destroy(bar.GetComponent<Collider>());
                bar.transform.SetParent(root.transform, false);
                bar.transform.localPosition = Vector3.zero;
                bar.transform.localScale = axisScales[i];
                InitUnlitMaterial(bar, col);
                refs.StatusObjects.Add(bar);
            }

            root.SetActive(false);
            return refs;
        }

        private void CreateVRButton(Vector3 localPos, Vector2 size, Color color, Func<string> labelFunc, Action onClick)
        {
            GameObject btnGo = GameObject.CreatePrimitive(PrimitiveType.Cube);
            btnGo.name = "VRBtn_" + labelFunc();
            btnGo.transform.SetParent(_boardRoot.transform, false);
            btnGo.transform.localPosition = localPos;
            btnGo.transform.localScale = new Vector3(size.x, size.y, 0.008f);
            InitUnlitMaterial(btnGo, color);

            TextMesh txt = CreateWorldText(btnGo.transform, "Label", new Vector3(0f, 0f, -0.6f), 32, Color.white);
            txt.transform.localScale = new Vector3(1f / size.x, 1f / size.y, 1f / 0.008f);
            txt.text = labelFunc();

            _buttons.Add(new VRButtonItem
            {
                HitCollider = btnGo.GetComponent<Collider>(),
                BgRenderer = btnGo.GetComponent<Renderer>(),
                Label = txt,
                NormalColor = color,
                HoverColor = Color.Lerp(color, Color.white, 0.38f),
                OnClick = onClick,
                DynamicLabel = labelFunc
            });
        }

        private static TextMesh CreateWorldText(Transform parent, string name, Vector3 localPos, int fontSize, Color color)
        {
            GameObject tGo = new GameObject(name);
            tGo.transform.SetParent(parent, false);
            tGo.transform.localPosition = localPos;
            TextMesh tm = tGo.AddComponent<TextMesh>();
            tm.fontSize = fontSize;
            tm.characterSize = 0.0040f;
            tm.anchor = TextAnchor.MiddleCenter;
            tm.alignment = TextAlignment.Center;
            tm.color = color;
            return tm;
        }

        private static Material CreateUnlitMaterial(Color color)
        {
            Shader unlit = Shader.Find("Universal Render Pipeline/Unlit")
                        ?? Shader.Find("Unlit/Color")
                        ?? Shader.Find("Sprites/Default");
            Material mat = new Material(unlit);
            mat.color = color;
            if (mat.HasProperty("_BaseColor"))
                mat.SetColor("_BaseColor", color);
            return mat;
        }

        private static void InitUnlitMaterial(GameObject go, Color color)
        {
            Renderer r = go.GetComponent<Renderer>();
            if (r != null)
            {
                r.sharedMaterial = CreateUnlitMaterial(color);
            }
        }

        private static void SetMaterialColor(GameObject go, Color color)
        {
            Renderer r = go.GetComponent<Renderer>();
            if (r != null && r.sharedMaterial != null)
            {
                Material mat = r.sharedMaterial;
                mat.color = color;
                if (mat.HasProperty("_BaseColor"))
                    mat.SetColor("_BaseColor", color);
            }
        }
    }
}
