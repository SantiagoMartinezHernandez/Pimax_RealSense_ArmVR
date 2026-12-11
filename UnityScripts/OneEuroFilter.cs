using System;
using System.Collections.Generic;
using UnityEngine;

namespace PsychophysicsVR.Tracking
{
    /// <summary>
    /// Smooth C-infinity biomechanical barrier functions to prevent hard clamp jumps
    /// when joints approach anatomical limits.
    /// </summary>
    public static class BiomechanicalMath
    {
        public static float SoftPlus(float x, float sharpness = 25f)
        {
            float sx = sharpness * x;
            if (sx > 20f) return x;
            if (sx < -20f) return 0f;
            return Mathf.Log(1f + Mathf.Exp(sx)) / sharpness;
        }

        public static float SoftMax(float x, float minVal, float sharpness = 25f)
        {
            return minVal + SoftPlus(x - minVal, sharpness);
        }

        public static float SoftMin(float x, float maxVal, float sharpness = 25f)
        {
            return maxVal - SoftPlus(maxVal - x, sharpness);
        }
    }

    /// <summary>
    /// Continuous-Discrete Constant-Velocity 3D Kalman Filter.
    /// - Predict(dt) runs on every 90/120 Hz VR render frame to eliminate 30-60 Hz sample-and-hold staircase judder.
    /// - UpdateMeasurement(z, confidence) runs when UDP packets arrive, using adaptive confidence noise R
    ///   and Huber innovation clamping to reject single-frame depth/landmark outliers.
    /// </summary>
    [Serializable]
    public class KalmanFilter3D
    {
        public float processNoisePos = 0.0005f;
        public float processNoiseVel = 2.8f;
        public float measurementNoiseBase = 0.00025f;
        public float velocityDampingRate = 3.5f;
        public float huberInnovationRadius = 0.08f;
        public bool enableAdaptiveTurbo = false;

        private KalmanAxis _kx, _ky, _kz;
        public Vector3 Position => new Vector3(_kx.p, _ky.p, _kz.p);
        public Vector3 Velocity => new Vector3(_kx.v, _ky.v, _kz.v);
        public bool Initialized { get; private set; }

        public KalmanFilter3D(
            float processNoiseVel = 2.8f,
            float measurementNoiseBase = 0.00025f,
            float velocityDampingRate = 3.5f,
            float huberInnovationRadius = 0.08f)
        {
            this.processNoiseVel = processNoiseVel;
            this.measurementNoiseBase = measurementNoiseBase;
            this.velocityDampingRate = velocityDampingRate;
            this.huberInnovationRadius = huberInnovationRadius;
            Reset();
        }

        public void Reset()
        {
            _kx = new KalmanAxis();
            _ky = new KalmanAxis();
            _kz = new KalmanAxis();
            Initialized = false;
        }

        public Vector3 Predict(float dt)
        {
            if (!Initialized) return Vector3.zero;
            dt = Mathf.Clamp(dt, 0.0005f, 0.05f);
            float drag = Mathf.Exp(-velocityDampingRate * dt);

            _kx.Predict(dt, drag, processNoisePos, processNoiseVel);
            _ky.Predict(dt, drag, processNoisePos, processNoiseVel);
            _kz.Predict(dt, drag, processNoisePos, processNoiseVel);
            return Position;
        }

        public void UpdateMeasurement(Vector3 z, float confidence)
        {
            if (!Initialized)
            {
                _kx.Init(z.x);
                _ky.Init(z.y);
                _kz.Init(z.z);
                Initialized = true;
                return;
            }

            float conf = Mathf.Clamp(confidence, 0.1f, 1.0f);
            float r = measurementNoiseBase / (conf * conf);

            Vector3 innov = z - Position;
            float mag = innov.magnitude;

            // Speed-adaptive Q boost: rapidly open velocity Kalman gain during genuine ballistic accelerations
            if (enableAdaptiveTurbo && mag > 0.025f && conf > 0.50f)
            {
                float boost = Mathf.Clamp01((mag - 0.025f) / 0.08f) * 0.45f;
                _kx.BoostVelocityUncertainty(boost);
                _ky.BoostVelocityUncertainty(boost);
                _kz.BoostVelocityUncertainty(boost);
            }

            // Huber-clamp the 3D innovation vector so a single glitch packet cannot kick the velocity state
            if (mag > huberInnovationRadius && huberInnovationRadius > 0.0001f)
            {
                z = Position + innov * (huberInnovationRadius / mag);
            }

            _kx.Update(z.x, r);
            _ky.Update(z.y, r);
            _kz.Update(z.z, r);
        }

        /// <summary>
        /// Damped speed-gated kinematic forward lead prediction for low-latency VR tracking.
        /// Adds zero displacement when the limb is nearly stationary, preserving rock-steady idle hold.
        /// </summary>
        public Vector3 PredictLead(float leadSeconds, float maxLeadOffsetMeters = 0.12f)
        {
            if (!Initialized || leadSeconds <= 0.0005f) return Position;

            Vector3 vel = Velocity;
            float speed = vel.magnitude;
            float gate = Mathf.SmoothStep(0.08f, 0.38f, speed);
            if (gate <= 0.0001f) return Position;

            float effDt = velocityDampingRate > 0.01f
                ? (1f - Mathf.Exp(-velocityDampingRate * leadSeconds)) / velocityDampingRate
                : leadSeconds;

            Vector3 offset = vel * (effDt * gate);
            float offMag = offset.magnitude;
            if (offMag > maxLeadOffsetMeters && offMag > 1e-5f)
            {
                offset *= (maxLeadOffsetMeters / offMag);
            }
            return Position + offset;
        }

        private struct KalmanAxis
        {
            public float p, v;
            public float p00, p01, p11;

            public void BoostVelocityUncertainty(float extraVar)
            {
                p11 = Mathf.Min(25f, p11 + extraVar);
            }

            public void Init(float val)
            {
                p = val;
                v = 0f;
                p00 = 0.01f;
                p01 = 0f;
                p11 = 0.25f;
            }

            public void Predict(float dt, float drag, float qPos, float qVel)
            {
                p += v * dt;
                v *= drag;

                float newP00 = p00 + 2f * dt * p01 + dt * dt * p11 + qPos * dt;
                float newP01 = drag * (p01 + dt * p11);
                float newP11 = drag * drag * p11 + qVel * dt;

                p00 = newP00;
                p01 = newP01;
                p11 = newP11;
            }

            public void Update(float z, float r)
            {
                float s = p00 + r;
                if (s < 1e-7f) return;

                float k0 = p00 / s;
                float k1 = p01 / s;
                float y = z - p;

                p += k0 * y;
                v += k1 * y;

                float oldP00 = p00;
                float oldP01 = p01;
                p00 = Mathf.Max(1e-6f, (1f - k0) * oldP00);
                p01 = (1f - k0) * oldP01;
                p11 = Mathf.Max(1e-6f, p11 - k1 * oldP01);
            }
        }
    }

    /// <summary>
    /// Critically Damped Second-Order (CDSO) PD Spring-Damper for 3D Vectors (zeta = 1.0).
    /// Closed-form exact analytical step: zero overshoot, finite acceleration, absorbs high-frequency noise.
    /// </summary>
    [Serializable]
    public class CriticallyDampedSpring3D
    {
        public Vector3 Value { get; private set; }
        public Vector3 Velocity { get; private set; }
        public bool Initialized { get; private set; }

        public void Reset()
        {
            Value = Vector3.zero;
            Velocity = Vector3.zero;
            Initialized = false;
        }

        public void Snap(Vector3 value)
        {
            Value = value;
            Velocity = Vector3.zero;
            Initialized = true;
        }

        public Vector3 Step(Vector3 target, float dt, float naturalFreqHz = 4.8f)
        {
            if (!Initialized)
            {
                Snap(target);
                return Value;
            }

            dt = Mathf.Clamp(dt, 0.0005f, 0.05f);
            float omega = 2f * Mathf.PI * Mathf.Max(0.5f, naturalFreqHz);
            float expTerm = Mathf.Exp(-omega * dt);

            Vector3 delta = Value - target;
            Vector3 temp = (Velocity + omega * delta) * dt;

            Value = target + expTerm * (delta + temp);
            Velocity = expTerm * (Velocity - omega * temp);
            return Value;
        }
    }

    /// <summary>
    /// Critically Damped Second-Order (CDSO) PD Controller for Quaternions (zeta = 1.0).
    /// </summary>
    [Serializable]
    public class CriticallyDampedQuaternion
    {
        public Quaternion Value { get; private set; } = Quaternion.identity;
        public Vector3 AngularVelocity { get; private set; }
        public bool Initialized { get; private set; }

        public void Reset()
        {
            Value = Quaternion.identity;
            AngularVelocity = Vector3.zero;
            Initialized = false;
        }

        public void Snap(Quaternion q)
        {
            Value = q;
            AngularVelocity = Vector3.zero;
            Initialized = true;
        }

        public Quaternion Step(Quaternion target, float dt, float naturalFreqHz = 5.5f)
        {
            if (!Initialized)
            {
                Snap(target);
                return Value;
            }

            dt = Mathf.Clamp(dt, 0.0005f, 0.05f);
            if (Quaternion.Dot(Value, target) < 0f)
            {
                target = new Quaternion(-target.x, -target.y, -target.z, -target.w);
            }

            Quaternion errQ = Value * Quaternion.Inverse(target);
            errQ.ToAngleAxis(out float angleDeg, out Vector3 axis);
            if (angleDeg > 180f) angleDeg -= 360f;

            Vector3 delta = (axis.sqrMagnitude > 1e-6f && Mathf.Abs(angleDeg) > 1e-4f)
                ? axis.normalized * (angleDeg * Mathf.Deg2Rad)
                : Vector3.zero;

            float omega = 2f * Mathf.PI * Mathf.Max(0.5f, naturalFreqHz);
            float expTerm = Mathf.Exp(-omega * dt);
            Vector3 temp = (AngularVelocity + omega * delta) * dt;

            Vector3 nextDelta = expTerm * (delta + temp);
            AngularVelocity = expTerm * (AngularVelocity - omega * temp);

            float nextDeg = nextDelta.magnitude * Mathf.Rad2Deg;
            if (nextDeg > 1e-4f)
            {
                Value = (Quaternion.AngleAxis(nextDeg, nextDelta.normalized) * target).normalized;
            }
            else
            {
                Value = target;
            }
            return Value;
        }
    }

    /// <summary>
    /// State-Informed 1-Euro Filter for Vector3 signals (retained for finger & auxiliary signals).
    /// </summary>
    [Serializable]
    public class OneEuroFilterVector3
    {
        public float minCutoff = 2.4f;
        public float beta = 0.25f;
        public float dCutoff = 1.0f;
        public float maxSpeedMetersPerSec = 5.5f;

        private LowPassFilter _x, _y, _z;
        private LowPassFilter _dx, _dy, _dz;
        private float _lastTime;
        private bool _initialized;

        public Vector3 LastVelocity { get; private set; }
        public Vector3 LastFilteredValue => new Vector3(_x.LastValue, _y.LastValue, _z.LastValue);

        public OneEuroFilterVector3(float minCutoff = 2.4f, float beta = 0.25f, float dCutoff = 1.0f, float maxSpeed = 5.5f)
        {
            this.minCutoff = minCutoff;
            this.beta = beta;
            this.dCutoff = dCutoff;
            this.maxSpeedMetersPerSec = maxSpeed;
            Reset();
        }

        public void Reset()
        {
            _x = new LowPassFilter();
            _y = new LowPassFilter();
            _z = new LowPassFilter();
            _dx = new LowPassFilter();
            _dy = new LowPassFilter();
            _dz = new LowPassFilter();
            _lastTime = -1f;
            _initialized = false;
            LastVelocity = Vector3.zero;
        }

        public Vector3 Filter(Vector3 value, float timestamp, float predictionSeconds = 0f)
        {
            if (!_initialized || timestamp <= _lastTime)
            {
                _initialized = true;
                _lastTime = timestamp;
                return new Vector3(
                    _x.Filter(value.x, 1f),
                    _y.Filter(value.y, 1f),
                    _z.Filter(value.z, 1f)
                );
            }

            float dt = Mathf.Clamp(timestamp - _lastTime, 0.001f, 0.2f);
            _lastTime = timestamp;
            float rate = 1.0f / dt;

            Vector3 prev = LastFilteredValue;
            Vector3 expected = prev + LastVelocity * (dt * 0.5f);
            Vector3 innovation = value - expected;
            float maxStep = maxSpeedMetersPerSec * dt;
            if (innovation.magnitude > maxStep && maxStep > 0.0001f)
            {
                value = expected + innovation.normalized * maxStep;
            }

            float dx = (value.x - _x.LastValue) * rate;
            float dy = (value.y - _y.LastValue) * rate;
            float dz = (value.z - _z.LastValue) * rate;

            float alphaD = Alpha(rate, dCutoff);
            float edx = _dx.Filter(dx, alphaD);
            float edy = _dy.Filter(dy, alphaD);
            float edz = _dz.Filter(dz, alphaD);

            LastVelocity = new Vector3(edx, edy, edz);

            float cutoffX = minCutoff + beta * Mathf.Abs(edx);
            float cutoffY = minCutoff + beta * Mathf.Abs(edy);
            float cutoffZ = minCutoff + beta * Mathf.Abs(edz);

            Vector3 filtered = new Vector3(
                _x.Filter(value.x, Alpha(rate, cutoffX)),
                _y.Filter(value.y, Alpha(rate, cutoffY)),
                _z.Filter(value.z, Alpha(rate, cutoffZ))
            );

            if (predictionSeconds > 0.0001f)
            {
                Vector3 lead = Vector3.ClampMagnitude(LastVelocity * predictionSeconds, 0.035f);
                filtered += lead;
            }

            return filtered;
        }

        private static float Alpha(float rate, float cutoff)
        {
            float tau = 1.0f / (2.0f * Mathf.PI * cutoff);
            float te = 1.0f / rate;
            return 1.0f / (1.0f + tau / te);
        }

        private class LowPassFilter
        {
            public float LastValue { get; private set; }
            private bool _hasValue;

            public float Filter(float value, float alpha)
            {
                if (!_hasValue)
                {
                    _hasValue = true;
                    LastValue = value;
                    return value;
                }
                LastValue = alpha * value + (1.0f - alpha) * LastValue;
                return LastValue;
            }
        }
    }

    public struct SimilarityRegistrationResult
    {
        public bool Success;
        public Quaternion Rotation;
        public Vector3 Translation;
        public float Scale;
        public float RmsErrorMeters;
        public float MaxErrorMeters;
        public Vector3 VrSpanMeters;
        public int PointCount;
        public string DiagnosticMessage;
    }

    /// <summary>
    /// Closed-form global 3D similarity registration:
    ///   - Weiszfeld geometric median per cluster (robust against transient outliers)
    ///   - Horn (1987) closed-form unit quaternion via exact 4x4 Jacobi eigensolver
    ///   - Umeyama (1991) isotropic scale + weighted centroid translation
    ///   - Huber IRLS (3 passes) to reject residual tracking glitches
    /// Solves p_vr = t + s * (R * p_cam) globally with zero 180-degree local minima.
    /// </summary>
    public static class SimilarityRegistrationSolver
    {
        public static Vector3 ComputeGeometricMedian(List<Vector3> pts)
        {
            if (pts == null || pts.Count == 0) return Vector3.zero;
            if (pts.Count == 1) return pts[0];

            Vector3 est = Vector3.zero;
            for (int i = 0; i < pts.Count; i++)
                est += pts[i];
            est /= pts.Count;

            for (int iter = 0; iter < 10; iter++)
            {
                Vector3 num = Vector3.zero;
                float den = 0f;
                for (int i = 0; i < pts.Count; i++)
                {
                    float d = Mathf.Max(Vector3.Distance(pts[i], est), 1e-4f);
                    float w = 1f / d;
                    num += pts[i] * w;
                    den += w;
                }
                if (den > 1e-6f)
                    est = num / den;
            }
            return est;
        }

        public static SimilarityRegistrationResult SolveHornUmeyamaIRLS(
            List<Vector3> camPts,
            List<Vector3> vrPts,
            List<float> baseWeights,
            bool solveScale = true,
            float minScale = 0.75f,
            float maxScale = 1.35f)
        {
            SimilarityRegistrationResult result = new SimilarityRegistrationResult
            {
                Rotation = Quaternion.identity,
                Translation = Vector3.zero,
                Scale = 1.0f
            };

            if (camPts == null || vrPts == null || camPts.Count != vrPts.Count || camPts.Count < 4)
            {
                result.DiagnosticMessage = "Calibration failed: need at least 4 non-coplanar stop pairs.";
                return result;
            }

            int n = camPts.Count;
            result.PointCount = n;

            Vector3 vMin = vrPts[0], vMax = vrPts[0];
            for (int i = 1; i < n; i++)
            {
                vMin = Vector3.Min(vMin, vrPts[i]);
                vMax = Vector3.Max(vMax, vrPts[i]);
            }
            result.VrSpanMeters = vMax - vMin;
            if (result.VrSpanMeters.magnitude < 0.15f)
            {
                result.DiagnosticMessage = $"Calibration rejected: 3D controller span too small ({result.VrSpanMeters.magnitude * 100f:F1}cm).";
                return result;
            }

            float[] weights = new float[n];
            for (int i = 0; i < n; i++)
            {
                float bw = (baseWeights != null && i < baseWeights.Count) ? Mathf.Max(0.05f, baseWeights[i]) : 1.0f;
                weights[i] = bw;
            }

            const float huberDelta = 0.035f;
            Quaternion bestQ = Quaternion.identity;
            float bestScale = 1.0f;
            Vector3 bestT = Vector3.zero;

            for (int pass = 0; pass < 3; pass++)
            {
                double wSum = 0.0;
                Vector3 cBar = Vector3.zero;
                Vector3 vBar = Vector3.zero;
                for (int i = 0; i < n; i++)
                {
                    float w = weights[i];
                    cBar += camPts[i] * w;
                    vBar += vrPts[i] * w;
                    wSum += w;
                }
                if (wSum < 1e-6)
                {
                    result.DiagnosticMessage = "Calibration failed: total sample weight is zero.";
                    return result;
                }
                float invW = (float)(1.0 / wSum);
                cBar *= invW;
                vBar *= invW;

                double sxx = 0, sxy = 0, sxz = 0;
                double syx = 0, syy = 0, syz = 0;
                double szx = 0, szy = 0, szz = 0;

                for (int i = 0; i < n; i++)
                {
                    float w = weights[i];
                    Vector3 c = camPts[i] - cBar;
                    Vector3 v = vrPts[i] - vBar;
                    sxx += w * c.x * v.x; sxy += w * c.x * v.y; sxz += w * c.x * v.z;
                    syx += w * c.y * v.x; syy += w * c.y * v.y; syz += w * c.y * v.z;
                    szx += w * c.z * v.x; szy += w * c.z * v.y; szz += w * c.z * v.z;
                }

                double[,] matN = new double[4, 4];
                matN[0, 0] = sxx + syy + szz;
                matN[0, 1] = syz - szy;
                matN[0, 2] = szx - sxz;
                matN[0, 3] = sxy - syx;

                matN[1, 0] = matN[0, 1];
                matN[1, 1] = sxx - syy - szz;
                matN[1, 2] = sxy + syx;
                matN[1, 3] = szx + sxz;

                matN[2, 0] = matN[0, 2];
                matN[2, 1] = matN[1, 2];
                matN[2, 2] = -sxx + syy - szz;
                matN[2, 3] = syz + szy;

                matN[3, 0] = matN[0, 3];
                matN[3, 1] = matN[1, 3];
                matN[3, 2] = matN[2, 3];
                matN[3, 3] = -sxx - syy + szz;

                bestQ = SolveMaxEigenvectorQuaternion(matN);

                double num = 0.0, den = 0.0;
                for (int i = 0; i < n; i++)
                {
                    float w = weights[i];
                    Vector3 rc = bestQ * (camPts[i] - cBar);
                    Vector3 vc = vrPts[i] - vBar;
                    num += w * Vector3.Dot(vc, rc);
                    den += w * (camPts[i] - cBar).sqrMagnitude;
                }

                bestScale = (solveScale && den > 1e-6)
                    ? Mathf.Clamp((float)(num / den), minScale, maxScale)
                    : 1.0f;

                bestT = vBar - (bestQ * cBar) * bestScale;

                if (pass < 2)
                {
                    for (int i = 0; i < n; i++)
                    {
                        float bw = (baseWeights != null && i < baseWeights.Count) ? Mathf.Max(0.05f, baseWeights[i]) : 1.0f;
                        Vector3 pred = bestT + (bestQ * camPts[i]) * bestScale;
                        float err = Vector3.Distance(vrPts[i], pred);
                        weights[i] = bw * (err <= huberDelta ? 1.0f : huberDelta / Mathf.Max(err, 1e-5f));
                    }
                }
            }

            double sqErrSum = 0.0;
            float maxErr = 0f;
            for (int i = 0; i < n; i++)
            {
                Vector3 pred = bestT + (bestQ * camPts[i]) * bestScale;
                float err = Vector3.Distance(vrPts[i], pred);
                sqErrSum += err * err;
                if (err > maxErr) maxErr = err;
            }

            result.Success = true;
            result.Rotation = bestQ;
            result.Translation = bestT;
            result.Scale = bestScale;
            result.RmsErrorMeters = Mathf.Sqrt((float)(sqErrSum / n));
            result.MaxErrorMeters = maxErr;
            result.DiagnosticMessage = $"OK (RMS={result.RmsErrorMeters * 100f:F1}cm, Max={maxErr * 100f:F1}cm, s={bestScale:F2}x)";
            return result;
        }

        private static Quaternion SolveMaxEigenvectorQuaternion(double[,] matN)
        {
            double[,] v = new double[4, 4];
            for (int i = 0; i < 4; i++) v[i, i] = 1.0;

            for (int sweep = 0; sweep < 14; sweep++)
            {
                double offDiag = 0.0;
                for (int p = 0; p < 3; p++)
                {
                    for (int q = p + 1; q < 4; q++)
                    {
                        offDiag += Math.Abs(matN[p, q]);
                    }
                }
                if (offDiag < 1e-12) break;

                for (int p = 0; p < 3; p++)
                {
                    for (int q = p + 1; q < 4; q++)
                    {
                        double npq = matN[p, q];
                        if (Math.Abs(npq) < 1e-13) continue;

                        double tau = (matN[q, q] - matN[p, p]) / (2.0 * npq);
                        double t = (tau >= 0.0)
                            ? (1.0 / (tau + Math.Sqrt(1.0 + tau * tau)))
                            : (-1.0 / (-tau + Math.Sqrt(1.0 + tau * tau)));
                        double c = 1.0 / Math.Sqrt(1.0 + t * t);
                        double s = t * c;

                        double npp = matN[p, p] - t * npq;
                        double nqq = matN[q, q] + t * npq;
                        matN[p, p] = npp;
                        matN[q, q] = nqq;
                        matN[p, q] = 0.0;
                        matN[q, p] = 0.0;

                        for (int k = 0; k < 4; k++)
                        {
                            if (k == p || k == q) continue;
                            double nkp = c * matN[k, p] - s * matN[k, q];
                            double nkq = s * matN[k, p] + c * matN[k, q];
                            matN[k, p] = nkp; matN[p, k] = nkp;
                            matN[k, q] = nkq; matN[q, k] = nkq;
                        }

                        for (int k = 0; k < 4; k++)
                        {
                            double vkp = c * v[k, p] - s * v[k, q];
                            double vkq = s * v[k, p] + c * v[k, q];
                            v[k, p] = vkp;
                            v[k, q] = vkq;
                        }
                    }
                }
            }

            int bestCol = 0;
            double bestVal = matN[0, 0];
            for (int cIdx = 1; cIdx < 4; cIdx++)
            {
                if (matN[cIdx, cIdx] > bestVal)
                {
                    bestVal = matN[cIdx, cIdx];
                    bestCol = cIdx;
                }
            }

            double qw = v[0, bestCol];
            double qx = v[1, bestCol];
            double qy = v[2, bestCol];
            double qz = v[3, bestCol];
            double norm = Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
            if (norm < 1e-8) return Quaternion.identity;
            return new Quaternion((float)(qx / norm), (float)(qy / norm), (float)(qz / norm), (float)(qw / norm));
        }

        /// <summary>
        /// Gravity-locked Upright (Yaw + Pitch, Roll = 0) 3D similarity solver with Huber IRLS.
        /// Eliminates Roll overfitting on compact Z-span stop constellations so camera-to-shoulder
        /// extrapolation remains rock-solid even with noisy stereo depth.
        /// </summary>
        public static SimilarityRegistrationResult SolveUprightYawPitchIRLS(
            List<Vector3> camPts,
            List<Vector3> vrPts,
            List<float> baseWeights,
            bool solveScale = true,
            float minScale = 0.88f,
            float maxScale = 1.15f)
        {
            SimilarityRegistrationResult result = new SimilarityRegistrationResult
            {
                Rotation = Quaternion.identity,
                Translation = Vector3.zero,
                Scale = 1.0f
            };

            if (camPts == null || vrPts == null || camPts.Count != vrPts.Count || camPts.Count < 4)
            {
                result.DiagnosticMessage = "Upright calibration failed: need at least 4 non-coplanar stop pairs.";
                return result;
            }

            int n = camPts.Count;
            result.PointCount = n;

            Vector3 vMin = vrPts[0], vMax = vrPts[0];
            for (int i = 1; i < n; i++)
            {
                vMin = Vector3.Min(vMin, vrPts[i]);
                vMax = Vector3.Max(vMax, vrPts[i]);
            }
            result.VrSpanMeters = vMax - vMin;
            if (result.VrSpanMeters.magnitude < 0.15f)
            {
                result.DiagnosticMessage = $"Upright calibration rejected: 3D controller span too small ({result.VrSpanMeters.magnitude * 100f:F1}cm).";
                return result;
            }

            float[] weights = new float[n];
            for (int i = 0; i < n; i++)
            {
                weights[i] = (baseWeights != null && i < baseWeights.Count) ? Mathf.Max(0.05f, baseWeights[i]) : 1.0f;
            }

            const float huberDelta = 0.035f;
            Quaternion bestQ = Quaternion.identity;
            float bestScale = 1.0f;
            Vector3 bestT = Vector3.zero;
            Vector3[] cCentered = new Vector3[n];
            Vector3[] vCentered = new Vector3[n];

            for (int pass = 0; pass < 3; pass++)
            {
                double wSum = 0.0;
                Vector3 cBar = Vector3.zero;
                Vector3 vBar = Vector3.zero;
                for (int i = 0; i < n; i++)
                {
                    float w = weights[i];
                    cBar += camPts[i] * w;
                    vBar += vrPts[i] * w;
                    wSum += w;
                }
                if (wSum < 1e-6)
                {
                    result.DiagnosticMessage = "Upright calibration failed: total sample weight is zero.";
                    return result;
                }
                float invW = (float)(1.0 / wSum);
                cBar *= invW;
                vBar *= invW;

                for (int i = 0; i < n; i++)
                {
                    cCentered[i] = camPts[i] - cBar;
                    vCentered[i] = vrPts[i] - vBar;
                }

                float bestPitch = 0f;
                float bestYaw = 0f;
                double bestScore = double.NegativeInfinity;

                for (int pInt = -55; pInt <= 55; pInt++)
                {
                    EvalPitchAndClosedFormYaw(pInt, cCentered, vCentered, weights, out double sc, out float yaw);
                    if (sc > bestScore)
                    {
                        bestScore = sc;
                        bestPitch = pInt;
                        bestYaw = yaw;
                    }
                }

                float coarsePitch = bestPitch;
                for (int step = -10; step <= 10; step++)
                {
                    float p = coarsePitch + step * 0.1f;
                    EvalPitchAndClosedFormYaw(p, cCentered, vCentered, weights, out double sc, out float yaw);
                    if (sc > bestScore)
                    {
                        bestScore = sc;
                        bestPitch = p;
                        bestYaw = yaw;
                    }
                }

                bestQ = Quaternion.Euler(bestPitch, bestYaw, 0f);

                double num = 0.0, den = 0.0;
                for (int i = 0; i < n; i++)
                {
                    float w = weights[i];
                    Vector3 rc = bestQ * cCentered[i];
                    num += w * Vector3.Dot(vCentered[i], rc);
                    den += w * cCentered[i].sqrMagnitude;
                }

                bestScale = (solveScale && den > 1e-6)
                    ? Mathf.Clamp((float)(num / den), minScale, maxScale)
                    : 1.0f;

                bestT = vBar - (bestQ * cBar) * bestScale;

                if (pass < 2)
                {
                    for (int i = 0; i < n; i++)
                    {
                        float bw = (baseWeights != null && i < baseWeights.Count) ? Mathf.Max(0.05f, baseWeights[i]) : 1.0f;
                        Vector3 pred = bestT + (bestQ * camPts[i]) * bestScale;
                        float err = Vector3.Distance(vrPts[i], pred);
                        weights[i] = bw * (err <= huberDelta ? 1.0f : huberDelta / Mathf.Max(err, 1e-5f));
                    }
                }
            }

            double sqErrSum = 0.0;
            float maxErr = 0f;
            for (int i = 0; i < n; i++)
            {
                Vector3 pred = bestT + (bestQ * camPts[i]) * bestScale;
                float err = Vector3.Distance(vrPts[i], pred);
                sqErrSum += err * err;
                if (err > maxErr) maxErr = err;
            }

            result.Success = true;
            result.Rotation = bestQ;
            result.Translation = bestT;
            result.Scale = bestScale;
            result.RmsErrorMeters = Mathf.Sqrt((float)(sqErrSum / n));
            result.MaxErrorMeters = maxErr;
            result.DiagnosticMessage = $"Upright OK (RMS={result.RmsErrorMeters * 100f:F1}cm, Max={maxErr * 100f:F1}cm, s={bestScale:F2}x)";
            return result;
        }

        private static void EvalPitchAndClosedFormYaw(
            float pitchDeg,
            Vector3[] cCentered,
            Vector3[] vCentered,
            float[] weights,
            out double score,
            out float yawDeg)
        {
            Quaternion rx = Quaternion.Euler(pitchDeg, 0f, 0f);
            double a = 0.0, b = 0.0, c = 0.0;
            for (int i = 0; i < cCentered.Length; i++)
            {
                float w = weights[i];
                Vector3 ap = rx * cCentered[i];
                Vector3 vp = vCentered[i];
                a += w * (vp.x * ap.x + vp.z * ap.z);
                b += w * (vp.x * ap.z - vp.z * ap.x);
                c += w * (vp.y * ap.y);
            }
            yawDeg = Mathf.Atan2((float)b, (float)a) * Mathf.Rad2Deg;
            score = Math.Sqrt(a * a + b * b) + c;
        }
    }
}
