/*
 * Copyright Lamont Granquist, Sebastien Gaggini and the MechJeb contributors
 * SPDX-License-Identifier: LicenseRef-PD-hp OR Unlicense OR CC0-1.0 OR 0BSD OR MIT-0 OR MIT OR LGPL-2.1+
 */
using MechJebLib.Control;
using Xunit;
using static System.Math;

namespace MechJebLibTest.ControlTests
{
    public class PIDLoopTests
    {
        [Fact]
        public void ProportionalTest()
        {
            var pid = new PIDLoop { Kp = 2.0, Ts = 0.02 };

            Assert.Equal(2.0, pid.Update(0, -1), 8);
            Assert.Equal(-2.0, pid.Update(0, 1), 8);
        }

        [Fact]
        public void ProportionalTest2()
        {
            var pid = new PIDLoop2 { Kp = 2.0, Ts = 0.02 };

            Assert.Equal(2.0, pid.Update(0, -1), 8);
            Assert.Equal(-2.0, pid.Update(0, 1), 8);
        }

        [Fact]
        public void IntegralTest()
        {
            var pid = new PIDLoop { Kp = 2.0, Ki = 1.0, Ts = 0.02 };

            Assert.Equal(2.01, pid.Update(1, 0), 8);
            Assert.Equal(2.03, pid.Update(1, 0), 8);
            Assert.Equal(2.05, pid.Update(1, 0), 8);
            Assert.Equal(2.07, pid.Update(1, 0), 8);
        }

        [Fact]
        public void IntegralTest2()
        {
            var pid = new PIDLoop2 { Kp = 2.0, Ki = 1.0, Ts = 0.02 };

            Assert.Equal(2.01, pid.Update(1, 0), 8);
            Assert.Equal(2.03, pid.Update(1, 0), 8);
            Assert.Equal(2.05, pid.Update(1, 0), 8);
            Assert.Equal(2.07, pid.Update(1, 0), 8);
        }

        /// <summary>
        ///     This plant requires a PDF controller and tests the filtered derivative implementation.
        /// </summary>
        [Fact]
        public void FirstOrderLagWithIntegrator()
        {
            // From Matlab with pidtune() to reference-tracking
            var pid = new PIDLoop2
            {
                Kp = 2.10612233627086,
                Ti = 58.8041302675465,
                Td = 0.807330894982224,
                N  = 3.37809448105627,
                Ts = 0.02
            };

            pid.K.ShouldEqual(2.10612233627086);
            pid.Ti.ShouldEqual(58.8041302675465);
            pid.Td.ShouldEqual(0.807330894982224);
            pid.N.ShouldEqual(3.37809448105627);
            pid.Ts.ShouldEqual(0.02);
            pid.Ki.ShouldEqual(0.0358158912764876, 1e-14);
            pid.Kd.ShouldEqual(1.7003376306836, 1e-14);
            pid.Tf.ShouldEqual(0.238990028108919, 1e-14);

            // Discrete plant G(z) = (b1*z + b2) / (z^2 + a1*z + a2)
            // From MATLAB c2d of 1/(s*(s+1)) with ZOH, T=0.02
            var plant = new Biquad(
                0,
                0.000198673306755302,
                0.000197353227109592,
                -1.98019867330676,
                0.980198673306755
            );

            const double SETPOINT = 1.0;
            const double T_FINAL  = 10.0;

            double y     = 0;
            int    steps = (int)(T_FINAL / pid.Ts);

            double peakValue     = 0;
            double peakTime      = 0;
            double settlingTime  = 0;
            double riseTimeStart = -1;
            double riseTimeEnd   = -1;

            for (int i = 0; i < steps; i++)
            {
                double t = i * pid.Ts;
                double u = pid.Update(SETPOINT, y);
                y = plant.Process(u);

                if (y > peakValue)
                {
                    peakValue = y;
                    peakTime  = t;
                }

                if (riseTimeStart < 0 && y >= 0.1 * SETPOINT)
                    riseTimeStart = t;
                if (riseTimeEnd < 0 && y >= 0.9 * SETPOINT)
                    riseTimeEnd = t;

                // 2% settling time band
                if (Abs(y - SETPOINT) > 0.02 * SETPOINT)
                    settlingTime = t;
            }

            double overshoot = (peakValue - SETPOINT) / SETPOINT * 100.0;
            double riseTime  = riseTimeEnd - riseTimeStart;

            // Expected: Overshoot=4.22%, SettlingTime=1.85s, RiseTime=0.69s, PeakTime=1.42s
            Assert.True(overshoot > 3.0 && overshoot < 7.0,
                $"Overshoot {overshoot:F2}% outside expected range [3%, 7%]. Expected ~4.2%");

            Assert.True(settlingTime > 1.5 && settlingTime < 2.5,
                $"Settling time {settlingTime:F2}s outside expected range [1.5s, 2.5s]. Expected ~1.85s");

            Assert.True(riseTime > 0.5 && riseTime < 1.0,
                $"Rise time {riseTime:F2}s outside expected range [0.5s, 1.0s]. Expected ~0.69s");

            Assert.True(peakTime > 1.0 && peakTime < 2.0,
                $"Peak time {peakTime:F2}s outside expected range [1.0s, 2.0s]. Expected ~1.42s");
        }

        /// <summary>
        ///     This is the FirstOrderLagWithIntegrator test but with the D term turned off.
        /// </summary>
        [Fact]
        public void FirstOrderLagWithIntegratorNoDerivative()
        {
            // From Matlab with pidtune() to reference-tracking
            var pid = new PIDLoop2 { Kp = 2.10612233627086, Ti = 58.8041302675465, Ts = 0.02 };

            pid.K.ShouldEqual(2.10612233627086);
            pid.Ti.ShouldEqual(58.8041302675465);
            pid.Ts.ShouldEqual(0.02);
            pid.Ki.ShouldEqual(0.0358158912764876, 1e-14);

            // Discrete plant G(z) = (b1*z + b2) / (z^2 + a1*z + a2)
            // From MATLAB c2d of 1/(s*(s+1)) with ZOH, T=0.02
            var plant = new Biquad(
                0,
                0.000198673306755302,
                0.000197353227109592,
                -1.98019867330676,
                0.980198673306755
            );

            const double SETPOINT = 1.0;
            const double T_FINAL  = 10.0;

            double y     = 0;
            int    steps = (int)(T_FINAL / pid.Ts);

            double peakValue     = 0;
            double peakTime      = 0;
            double settlingTime  = 0;
            double riseTimeStart = -1;
            double riseTimeEnd   = -1;

            for (int i = 0; i < steps; i++)
            {
                double t = i * pid.Ts;
                double u = pid.Update(SETPOINT, y);
                y = plant.Process(u);

                if (y > peakValue)
                {
                    peakValue = y;
                    peakTime  = t;
                }

                if (riseTimeStart < 0 && y >= 0.1 * SETPOINT)
                    riseTimeStart = t;
                if (riseTimeEnd < 0 && y >= 0.9 * SETPOINT)
                    riseTimeEnd = t;

                // 2% settling time band
                if (Abs(y - SETPOINT) > 0.02 * SETPOINT)
                    settlingTime = t;
            }

            double overshoot = (peakValue - SETPOINT) / SETPOINT * 100.0;
            double riseTime  = riseTimeEnd - riseTimeStart;

            // Expected: Overshoot=34.02%, SettlingTime=7.89s, RiseTime=0.94s, PeakTime=2.38s
            Assert.True(overshoot > 30.0 && overshoot < 36.0,
                $"Overshoot {overshoot:F2}% outside expected range [30%, 36%]. Expected ~34.0%");

            Assert.True(settlingTime > 7.5 && settlingTime < 8.0,
                $"Settling time {settlingTime:F2}s outside expected range [7.5s, 8.5s]. Expected ~7.89s");

            Assert.True(riseTime > 0.5 && riseTime < 1.0,
                $"Rise time {riseTime:F2}s outside expected range [0.5s, 1.0s]. Expected ~0.94s");

            Assert.True(peakTime > 2.0 && peakTime < 3.0,
                $"Peak time {peakTime:F2}s outside expected range [2.0s, 3.0s]. Expected ~2.38s");
        }

        /// <summary>
        ///     HoldIntegrator is a cascade anti-windup hook used by BandwidthController and
        ///     potentially other cascade controllers. When set, the integrator update is skipped
        ///     on the CURRENT tick only if the new error has the same sign as the accumulated
        ///     ITerm. This prevents windup when the outer PID's output is being clipped by a
        ///     downstream rate limiter while still allowing the integrator to unwind when the
        ///     error sign flips.
        /// </summary>
        [Fact]
        public void HoldIntegratorSkipsIntegrationWhenSameSign()
        {
            var pid = new PIDLoop2 { Kp = 2.0, Ti = 2.0, Ts = 0.02 };

            // Build up positive ITerm with constant positive unit error.
            for (int i = 0; i < 100; i++)
                pid.Update(1, 0);

            double iBefore = pid.ITerm;
            double pBefore = pid.PTerm;
            Assert.True(iBefore > 0, $"Expected positive ITerm after accumulation, got {iBefore}");

            // Hold the integrator. Update with same positive error — ITerm must NOT advance.
            pid.HoldIntegrator = true;
            pid.Update(1, 0);

            // ITerm unchanged. PTerm should still reflect current error (= 2.0).
            pid.ITerm.ShouldEqual(iBefore, 1e-15);
            pid.PTerm.ShouldEqual(2.0, 1e-15);

            // Several more same-sign ticks — ITerm still frozen.
            for (int i = 0; i < 10; i++)
                pid.Update(1, 0);
            pid.ITerm.ShouldEqual(iBefore, 1e-15);

            // Release the hold — integrator resumes accumulating.
            pid.HoldIntegrator = false;
            pid.Update(1, 0);
            Assert.True(pid.ITerm > iBefore, $"Expected ITerm to resume advancing after release, got {pid.ITerm} vs prior {iBefore}");
        }

        /// <summary>
        ///     When HoldIntegrator is set but the error sign flips (opposite to the accumulated
        ///     ITerm), the integrator update must still run so the integrator can unwind.
        /// </summary>
        [Fact]
        public void HoldIntegratorAllowsUnwindOnOppositeSign()
        {
            var pid = new PIDLoop2 { Kp = 2.0, Ti = 2.0, Ts = 0.02 };

            // Build up positive ITerm.
            for (int i = 0; i < 100; i++)
                pid.Update(1, 0);

            double iBefore = pid.ITerm;
            Assert.True(iBefore > 0, $"Expected positive ITerm after accumulation, got {iBefore}");

            // Hold the integrator AND supply negative error. The trapezoidal rule averages
            // the previous error (+1) with the new error (-1) on the first opposite-sign
            // tick, which produces exactly zero change. On the SECOND same-direction tick,
            // the average is (-1 + -1)/2 = -1, and ITerm starts decreasing. What we're
            // testing is that HoldIntegrator does NOT block this unwinding.
            pid.HoldIntegrator = true;
            pid.Update(-1, 0);  // trapezoidal zero (average of +1 and -1)
            pid.Update(-1, 0);  // now integrator starts unwinding

            Assert.True(pid.ITerm < iBefore,
                $"Expected ITerm to decrease on opposite-sign error even with HoldIntegrator set; got {pid.ITerm} vs prior {iBefore}");

            // Continue pushing negative errors — integrator keeps unwinding past zero and
            // then into negative territory.
            for (int i = 0; i < 200; i++)
                pid.Update(-1, 0);

            Assert.True(pid.ITerm < 0,
                $"Expected ITerm to go negative after sustained opposite-sign error, got {pid.ITerm}");

            // Now the accumulated ITerm is negative. A same-sign (negative) error should be
            // frozen by HoldIntegrator, proving the conditional freeze works symmetrically.
            double iAtHoldStart = pid.ITerm;
            for (int i = 0; i < 50; i++)
                pid.Update(-1, 0);
            pid.ITerm.ShouldEqual(iAtHoldStart, 1e-15);
        }
    }
}
