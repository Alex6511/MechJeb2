extern alias JetBrainsAnnotations;
using JetBrainsAnnotations::JetBrains.Annotations;
using MechJebLib.Control;
using UnityEngine;
using static MechJebLib.Utils.Statics;
using static System.Math;

namespace MuMech.AttitudeControllers
{
    // BandwidthController - bandwidth-matched cascade PID controller.
    //
    // An alternative to BetterController that computes loop gains per-frame, per-axis
    // from the current plant parameters (torqueResponseSpeed -> gimbal time constant
    // tau_g) to target a user-configurable closed-loop bandwidth and damping ratio.
    //
    // Design principles, drawn from NASA (Jang et al. 2011 ASAT paper, Orr 2012
    // adaptive control) and MIT (Moreno 2003 MPC thesis) launch vehicle control
    // literature:
    //   1. Target a constant closed-loop bandwidth at each flight point. Compute
    //      gains rather than scheduling a fixed table against time or altitude.
    //   2. Inner (velocity) loop is P-only; outer (position) loop is PI.
    //   3. Outer loop integrator is frozen (same-sign-only) via PIDLoop2's
    //      HoldIntegrator flag when a downstream rate limiter clips the outer
    //      loop's output. This is the cascade-level anti-windup canonical in the
    //      industrial cascade-tuning literature.
    //   4. targetOmega is rate-limited to |dOmega/dt| <= maxAlpha so the outer
    //      loop never commands physically impossible gimbal slews.
    //   5. targetOmega is also capped by sqrt(2*maxAlpha*|error|) * soften to
    //      preserve time-optimal deceleration for large attitude errors (a
    //      generalization of BetterController's bang-bang formula, kept in-loop).
    //
    // Key formulas (continuous-time, per axis):
    //   tau_g     = -Ts / ln(1 - clamp(respSpeed * Ts, 0.01, 0.99))
    //   Kv        = 1 / (4 * damping^2 * tau_g)                  [P-only inner]
    //   omega_n_inner = 1 / (2 * damping * tau_g)
    //   Kp        = omega_n_inner / cascadeRatio                  [PI outer]
    //   Ti_outer  = outerTiFactor / (omega_n_inner / cascadeRatio)
    //               [outerTiFactor=10 places the PI zero one decade below outer
    //                crossover, preserving phase margin]
    //
    // Unlike BetterController, this controller uses the raw Ac.torque (not
    // SmoothTorque-filtered) for maxAlpha so the gain math is not corrupted by
    // the ~0.19s SmoothTorque lag (which would dominate the plant bandwidth on
    // fast-gimbal vessels).
    //
    // BandwidthController is opt-in and experimental. The repo default remains
    // BetterController until BandwidthController is validated in flight.
    internal class BandwidthController : BaseAttitudeController
    {
        private const int SETTINGS_VERSION = 2;

        // Target closed-loop dynamics defaults
        private const double TARGET_DAMPING_DEFAULT       = 0.707;
        private const double CASCADE_RATIO_DEFAULT        = 7.0;

        // Outer PI zero placement: Ti = OuterTiFactor / omegaNOuter.
        // TiFactor=10 places the zero one decade below the outer crossover, giving
        // ~6 degrees of phase contribution at crossover (vs ~62 degrees if the zero
        // were AT crossover). This is the standard PI compensator sizing rule.
        private const double OUTER_TI_FACTOR_DEFAULT      = 10.0;

        // Safety clamps on computed gains
        private const double KV_MIN_DEFAULT               = 0.5;
        private const double KV_MAX_DEFAULT               = 30.0;
        private const double KP_MIN_DEFAULT               = 0.1;
        private const double KP_MAX_DEFAULT               = 10.0;

        // Safety clamps on respSpeed before tau_g computation. Upper bound must
        // stay strictly below 50 to avoid the alpha=1 singularity in ln(1-alpha).
        private const double RESP_SPEED_MIN_DEFAULT       = 2.0;
        private const double RESP_SPEED_MAX_DEFAULT       = 49.0;

        // Stopping-distance soften factor (same semantics as BetterController.Soften)
        private const double STOPPING_DIST_SOFTEN_DEFAULT = 0.5;

        // Preserved from BetterController for behavioral compatibility
        private const double MAX_STOPPING_TIME_DEFAULT    = 2.0;
        private const double MIN_FLIP_TIME_DEFAULT        = 120.0;
        private const double ROLL_CONTROL_RANGE_DEFAULT   = 5.0;

        private readonly PIDLoop2[]       _velPID           = { new PIDLoop2(), new PIDLoop2(), new PIDLoop2() };
        private readonly PIDLoop2[]       _posPID           = { new PIDLoop2(), new PIDLoop2(), new PIDLoop2() };
        private readonly DirectionTracker _directionTracker = new DirectionTracker();

        // Per-axis rate-limiter memory and next-tick HoldIntegrator trigger.
        private readonly double[] _targetOmegaPrev       = new double[3];
        private readonly bool[]   _rateSaturatedLastTick = new bool[3];

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble TargetDamping = new EditableDouble(TARGET_DAMPING_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble CascadeRatio = new EditableDouble(CASCADE_RATIO_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble OuterTiFactor = new EditableDouble(OUTER_TI_FACTOR_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble KvMin = new EditableDouble(KV_MIN_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble KvMax = new EditableDouble(KV_MAX_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble KpMin = new EditableDouble(KP_MIN_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble KpMax = new EditableDouble(KP_MAX_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble RespSpeedMin = new EditableDouble(RESP_SPEED_MIN_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble RespSpeedMax = new EditableDouble(RESP_SPEED_MAX_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble StoppingDistSoften = new EditableDouble(STOPPING_DIST_SOFTEN_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble MaxStoppingTime = new EditableDouble(MAX_STOPPING_TIME_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble MinFlipTime = new EditableDouble(MIN_FLIP_TIME_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public readonly EditableDouble RollControlRange = new EditableDouble(ROLL_CONTROL_RANGE_DEFAULT);

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public bool UseControlRange = true;

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public bool UseStoppingTime = true;

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public bool UseFlipTime = true;

        [UsedImplicitly] [Persistent(pass = (int)(Pass.TYPE | Pass.GLOBAL))]
        public int Version = -1;

        private Vector3d _actuation = Vector3d.zero;
        private Vector3d _error     = Vector3d.zero;
        private Vector3d _current   = Vector3d.zero;
        private Vector3d _desired   = Vector3d.zero;
        private double   _distance;

        private Vector3d _maxAlpha      = Vector3d.zero;
        private Vector3d _targetOmega   = Vector3d.zero;
        private Vector3d _targetAlpha   = Vector3d.zero;
        private Vector3d _targetTorque  = Vector3d.zero;
        private Vector3d _controlTorque = Vector3d.zero;

        // Computed gains exposed for debug display (per axis).
        private Vector3d _dbgKv         = Vector3d.zero;
        private Vector3d _dbgKp         = Vector3d.zero;
        private Vector3d _dbgTauG       = Vector3d.zero;

        public BandwidthController(MechJebModuleAttitudeController controller) : base(controller)
        {
        }

        private Vessel _vessel => Ac.Vessel;

        // Reuse BetterController.DebugSnapshot so the FlightRecorder's BC_* columns
        // transparently capture whichever cascade controller is active. Branch is
        // always 1 (PID branch) for BandwidthController since it has no bang-bang
        // branch; the rate limiter + stopping-distance cap handle large errors inline.
        public BetterController.DebugSnapshot GetDebugSnapshot() => new BetterController.DebugSnapshot
        {
            Error             = _error,
            PosPTerm          = new Vector3d(_posPID[0].PTerm, _posPID[1].PTerm, _posPID[2].PTerm),
            PosITerm          = new Vector3d(_posPID[0].ITerm, _posPID[1].ITerm, _posPID[2].ITerm),
            PosDTerm          = new Vector3d(_posPID[0].DTerm, _posPID[1].DTerm, _posPID[2].DTerm),
            VelPTerm          = new Vector3d(_velPID[0].PTerm, _velPID[1].PTerm, _velPID[2].PTerm),
            VelITerm          = new Vector3d(_velPID[0].ITerm, _velPID[1].ITerm, _velPID[2].ITerm),
            VelDTerm          = new Vector3d(_velPID[0].DTerm, _velPID[1].DTerm, _velPID[2].DTerm),
            TargetOmega       = _targetOmega,
            Omega             = _vessel != null ? _vessel.angularVelocityD : Vector3d.zero,
            MaxAlpha          = _maxAlpha,
            ResponseSpeed     = Ac != null && Ac.VesselState != null ? Ac.VesselState.torqueResponseSpeed : Vector3d.zero,
            Actuation         = _actuation,
            Branch            = Vector3d.one,  // always PID-mode equivalent
            AxisControl       = Ac != null ? Ac.AxisControl : Vector3d.zero,
            ActuationControl  = Ac != null ? Ac.ActuationControl : Vector3d.zero,
            ControlTorque     = _controlTorque
        };

        private void Defaults()
        {
            TargetDamping.Val      = TARGET_DAMPING_DEFAULT;
            CascadeRatio.Val       = CASCADE_RATIO_DEFAULT;
            OuterTiFactor.Val      = OUTER_TI_FACTOR_DEFAULT;

            KvMin.Val              = KV_MIN_DEFAULT;
            KvMax.Val              = KV_MAX_DEFAULT;
            KpMin.Val              = KP_MIN_DEFAULT;
            KpMax.Val              = KP_MAX_DEFAULT;

            RespSpeedMin.Val       = RESP_SPEED_MIN_DEFAULT;
            RespSpeedMax.Val       = RESP_SPEED_MAX_DEFAULT;

            StoppingDistSoften.Val = STOPPING_DIST_SOFTEN_DEFAULT;

            MaxStoppingTime.Val    = MAX_STOPPING_TIME_DEFAULT;
            MinFlipTime.Val        = MIN_FLIP_TIME_DEFAULT;
            RollControlRange.Val   = ROLL_CONTROL_RANGE_DEFAULT;

            UseControlRange        = true;
            UseStoppingTime        = true;
            UseFlipTime            = true;

            Version = SETTINGS_VERSION;
        }

        public override void OnModuleEnabled()
        {
            if (Version < SETTINGS_VERSION)
                Defaults();
            Reset();
        }

        public override void DrivePre(FlightCtrlState s, out Vector3d act, out Vector3d deltaEuler)
        {
            UpdateControlLoop();

            deltaEuler = _error * Mathf.Rad2Deg;

            for (int i = 0; i < 3; i++)
                if (Abs(_actuation[i]) < EPS || double.IsNaN(_actuation[i]))
                    _actuation[i] = 0;

            act = _actuation;
        }

        private void UpdateControlLoop()
        {
            Transform   vesselTransform = _vessel.ReferenceTransform;
            QuaternionD currentAttitude = (QuaternionD)vesselTransform.transform.rotation * MathExtensions.Euler(-90, 0, 0);

            _current                      = _directionTracker.Update(currentAttitude);
            (_desired, _error, _distance) = _directionTracker.Desired(Ac.RequestedAttitude);

            // Use raw torque - no SmoothTorque low-pass. See class header for rationale.
            _controlTorque = Ac.torque;

            double Ts         = Ac.VesselState.deltaT;
            double warpFactor = Ts / 0.02;
            if (warpFactor < 1.0) warpFactor = 1.0;

            for (int i = 0; i < 3; i++)
            {
                _maxAlpha[i] = _controlTorque[i] / _vessel.MOI[i];
                if (_maxAlpha[i] <= 0 || double.IsNaN(_maxAlpha[i]) || double.IsInfinity(_maxAlpha[i]))
                    _maxAlpha[i] = 1.0;

                // Clamp respSpeed before tau_g computation. Upper clamp prevents the
                // ln(1-alpha) singularity at alpha=1.
                double respSpeed = Clamp(Ac.VesselState.torqueResponseSpeed[i], RespSpeedMin, RespSpeedMax);

                // Exact tau_g from the first-order IIR filter definition (VesselState.cs:315).
                // alpha = respSpeed * Ts, clamped to [0.01, 0.99] to keep ln finite.
                double alphaFilter = Clamp(respSpeed * Ts, 0.01, 0.99);
                double tauG        = -Ts / Log(1.0 - alphaFilter);

                // Inner loop P-only: Kv = 1 / (4 * damping^2 * tau_g)
                double kvRaw = 1.0 / (4.0 * TargetDamping * TargetDamping * tauG);
                double kv    = Clamp(kvRaw, KvMin, KvMax);

                // Outer loop PI: Kp = omega_n_inner / CascadeRatio; Ti from outer damping
                double omegaNInner = 1.0 / (2.0 * TargetDamping * tauG);
                double omegaNOuter = omegaNInner / CascadeRatio;
                double kpRaw       = omegaNOuter;
                double kp          = Clamp(kpRaw / warpFactor, KpMin, KpMax);

                // PI outer loop zero placement. Ti = OuterTiFactor / omegaNOuter puts
                // the zero (at 1/Ti = omegaNOuter/OuterTiFactor) a factor of
                // OuterTiFactor below the outer crossover. At the default 10, the zero
                // sits one decade below crossover, contributing ~6 degrees of phase at
                // crossover. Flight test of OuterTiFactor=1.8 (old formula with
                // damping=0.9) produced a sustained limit cycle on RP-1 upper stages
                // due to ~60 degrees of PI phase lag at crossover.
                double tiOuter     = OuterTiFactor / omegaNOuter;
                if (tiOuter < 0.1) tiOuter = 0.1;

                _dbgKv[i]   = kv;
                _dbgKp[i]   = kp;
                _dbgTauG[i] = tauG;

                // Maximum angular rate allowed by stopping-time / flip-time limits
                double maxOmega = double.PositiveInfinity;
                if (UseStoppingTime)
                {
                    maxOmega = _maxAlpha[i] * MaxStoppingTime;
                    if (UseFlipTime)
                        maxOmega = Max(maxOmega, PI / MinFlipTime.Val);
                }

                // OmegaTarget bypass: if an upstream module supplies a direct rate, honor it
                if (Ac.OmegaTarget[i].IsFinite())
                {
                    _targetOmega[i]            = Clamp(Ac.OmegaTarget[i], -maxOmega, maxOmega);
                    _targetOmegaPrev[i]        = _targetOmega[i];
                    _rateSaturatedLastTick[i]  = false;
                    _posPID[i].Reset();
                }
                else
                {
                    // Configure outer loop
                    _posPID[i].Kp               = kp;
                    _posPID[i].Ti               = tiOuter;
                    _posPID[i].Td               = 0;
                    _posPID[i].N                = 1.0;
                    _posPID[i].B                = 1.0;
                    _posPID[i].C                = 1.0;
                    _posPID[i].Ts               = Ts;
                    _posPID[i].SmoothIn         = 1.0;
                    _posPID[i].SmoothOut        = 1.0;
                    _posPID[i].MinOutput        = -maxOmega;
                    _posPID[i].MaxOutput        = maxOmega;
                    _posPID[i].IntegralDeadband = 0.0;
                    _posPID[i].Clegg            = false;
                    _posPID[i].HoldIntegrator   = _rateSaturatedLastTick[i];

                    double omegaRaw = _posPID[i].Update(_desired[i], _current[i]);

                    // Stopping-distance cap: |targetOmega| <= StoppingDistSoften * sqrt(2*alpha*|error|)
                    // This preserves the time-optimal deceleration envelope without a bang-bang branch.
                    double stopOmega   = Clamp01(StoppingDistSoften) * Sqrt(2.0 * _maxAlpha[i] * Abs(_error[i]));
                    double omegaCapped = Clamp(omegaRaw, -stopOmega, stopOmega);

                    // Rate limiter on targetOmega: |d(targetOmega)/dt| <= maxAlpha
                    // Prevents commanding omega changes faster than the gimbal can deliver.
                    double maxDelta      = _maxAlpha[i] * Ts;
                    double omegaLimited  = Clamp(omegaCapped, _targetOmegaPrev[i] - maxDelta, _targetOmegaPrev[i] + maxDelta);

                    // Flag saturation for next-frame HoldIntegrator
                    _rateSaturatedLastTick[i] =
                        Abs(omegaLimited - omegaRaw) > 1e-9 ||
                        (stopOmega > 0 && Abs(omegaLimited) >= stopOmega - 1e-9);

                    _targetOmega[i]     = omegaLimited;
                    _targetOmegaPrev[i] = omegaLimited;

                    // Roll control range: lock roll to zero rate while off by more than N degrees
                    if (UseControlRange && _distance * Mathf.Rad2Deg > RollControlRange && i == 1)
                    {
                        _targetOmega[1]       = 0;
                        _targetOmegaPrev[1]   = 0;
                        _posPID[1].Reset();
                    }
                }

                // Inner loop: P-only velocity controller
                _velPID[i].Kp               = kv;
                _velPID[i].Ti               = 0;
                _velPID[i].Td               = 0;
                _velPID[i].N                = 1.0;
                _velPID[i].B                = 1.0;
                _velPID[i].C                = 1.0;
                _velPID[i].Ts               = Ts;
                _velPID[i].SmoothIn         = 1.0;
                _velPID[i].SmoothOut        = 1.0;
                _velPID[i].MinOutput        = -_maxAlpha[i];
                _velPID[i].MaxOutput        =  _maxAlpha[i];
                _velPID[i].IntegralDeadband = 0.0;
                _velPID[i].Clegg            = false;
                _velPID[i].HoldIntegrator   = false;

                _targetAlpha[i]  = _velPID[i].Update(_targetOmega[i], _vessel.angularVelocityD[i]);
                _targetTorque[i] = _vessel.MOI[i] * _targetAlpha[i];

                // Sign convention from BetterController
                _actuation[i] = -_targetTorque[i] / _controlTorque[i];

                if (Ac.ActuationControl[i] == 0 || _controlTorque[i] == 0 || Ac.AxisControl[i] == 0)
                {
                    _actuation[i] = 0;
                    Reset(i);
                }

                if (Abs(_actuation[i]) < EPS || double.IsNaN(_actuation[i]))
                    _actuation[i] = 0;
            }
        }

        public override void Reset()
        {
            Reset(0);
            Reset(1);
            Reset(2);
            _directionTracker.Reset();
        }

        public override void Reset(int i)
        {
            _velPID[i].Reset();
            _posPID[i].Reset();
            _targetOmegaPrev[i]       = 0;
            _rateSaturatedLastTick[i] = false;
            _directionTracker.Reset(i);
        }

        public override void GUI()
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label("BandwidthController (experimental)", GUILayout.ExpandWidth(true));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            UseStoppingTime      = GUILayout.Toggle(UseStoppingTime, "Maximum Stopping Time", GUILayout.ExpandWidth(false));
            MaxStoppingTime.Text = GUILayout.TextField(MaxStoppingTime.Text, GUILayout.ExpandWidth(true), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            UseFlipTime      = GUILayout.Toggle(UseFlipTime, "Minimum Flip Time", GUILayout.ExpandWidth(false));
            MinFlipTime.Text = GUILayout.TextField(MinFlipTime.Text, GUILayout.ExpandWidth(true), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            if (!UseStoppingTime)
                UseFlipTime = false;

            GUILayout.BeginHorizontal();
            UseControlRange       = GUILayout.Toggle(UseControlRange, "Roll Control Range", GUILayout.ExpandWidth(false));
            RollControlRange.Text = GUILayout.TextField(RollControlRange.Text, GUILayout.ExpandWidth(true), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Target Damping (inner)", GUILayout.ExpandWidth(true));
            TargetDamping.Text = GUILayout.TextField(TargetDamping.Text, GUILayout.ExpandWidth(false), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Cascade Ratio", GUILayout.ExpandWidth(true));
            CascadeRatio.Text = GUILayout.TextField(CascadeRatio.Text, GUILayout.ExpandWidth(false), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Outer Ti Factor", GUILayout.ExpandWidth(true));
            OuterTiFactor.Text = GUILayout.TextField(OuterTiFactor.Text, GUILayout.ExpandWidth(false), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Stopping Dist Soften", GUILayout.ExpandWidth(true));
            StoppingDistSoften.Text = GUILayout.TextField(StoppingDistSoften.Text, GUILayout.ExpandWidth(false), GUILayout.Width(60));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Kv bounds", GUILayout.ExpandWidth(true));
            KvMin.Text = GUILayout.TextField(KvMin.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            KvMax.Text = GUILayout.TextField(KvMax.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Kp bounds", GUILayout.ExpandWidth(true));
            KpMin.Text = GUILayout.TextField(KpMin.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            KpMax.Text = GUILayout.TextField(KpMax.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("RespSpeed bounds", GUILayout.ExpandWidth(true));
            RespSpeedMin.Text = GUILayout.TextField(RespSpeedMin.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            RespSpeedMax.Text = GUILayout.TextField(RespSpeedMax.Text, GUILayout.ExpandWidth(false), GUILayout.Width(50));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Reset Tuning Values"))
                Defaults();
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("tau_g (per axis)", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(_dbgTauG), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Kv (computed)", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(_dbgKv), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Kp (computed)", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(_dbgKp), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Pos PTerm", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(new Vector3d(_posPID[0].PTerm, _posPID[1].PTerm, _posPID[2].PTerm)), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Pos ITerm", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(new Vector3d(_posPID[0].ITerm, _posPID[1].ITerm, _posPID[2].ITerm)), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Vel PTerm", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrintSci(new Vector3d(_velPID[0].PTerm, _velPID[1].PTerm, _velPID[2].PTerm)), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Error", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(_error), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("TargetOmega", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(_targetOmega), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Omega", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(_vessel.angularVelocityD), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Actuation", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(_actuation), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("MaxAlpha", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(_maxAlpha), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Response Speed", GUILayout.ExpandWidth(true));
            GUILayout.Label(MuUtils.PrettyPrint(Ac.VesselState.torqueResponseSpeed), GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();
        }
    }
}
