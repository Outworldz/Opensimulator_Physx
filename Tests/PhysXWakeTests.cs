/*
 * Copyright (c) Contributors, http://opensimulator.org/
 * See CONTRIBUTORS.TXT for a full list of copyright holders.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the OpenSimulator Project nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE DEVELOPERS ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */


using System;
using NUnit.Framework;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    /// <summary>The wake model on its own: rings, life, owners, the V behind a boat.</summary>
    [TestFixture]
    public class PhysXWakeTests
    {
        private const double T0 = 1.8e9;    // a Unix time, as the scene uses

        [Test]
        public void ASplashRingMovesOutAtItsSpeed()
        {
            PhysXWakeField wake = new PhysXWakeField(20f);
            wake.AddSplash(1000, 1000, T0, 5f, 1f, 7, 1f);
            Assert.AreEqual(1, wake.Count);

            // Ripples spread at deep-water group speed, 0.5 * sqrt(g / k) = 1.08 m/s.
            double speed = 0.5 * Math.Sqrt(9.81 / (2 * Math.PI / PhysXWakeField.SplashLength));
            foreach (double age in new[] { 2.0, 5.0, 9.0 })
            {
                double bestR = 0, best = 0;
                for (double r = 0; r < 20; r += 0.05)
                {
                    double h = wake.HeightAt(1000 + r, 1000, T0 + age, 0);
                    if (h > best)
                    {
                        best = h;
                        bestR = r;
                    }
                }
                TestContext.WriteLine("age {0} s: crest {1:F3} m at {2:F2} m", age, best, bestR);
                Assert.AreEqual(speed * age, bestR, 0.3, "the crest is where the ring has spread to");
                Assert.Greater(best, 0.0);
            }
            Assert.AreEqual(0f, wake.HeightAt(1000 + 50, 1000, T0 + 2, 0), "nothing past the ring");
        }

        [Test]
        public void RingsFadeAndAreGoneAfterTheirLife()
        {
            PhysXWakeField wake = new PhysXWakeField(10f);
            wake.AddSplash(0, 0, T0, 5f, 1f, 7, 1f);
            double c = 0.5 * Math.Sqrt(9.81 / (2 * Math.PI / PhysXWakeField.SplashLength));
            float early = wake.HeightAt(c * 2, 0, T0 + 2, 0);
            float late = wake.HeightAt(c * 8, 0, T0 + 8, 0);
            Assert.Greater(early, late, "a ring gets lower as it spreads and ages");
            Assert.Greater(late, 0f);
            Assert.AreEqual(0f, wake.HeightAt(c * 10.5, 0, T0 + 10.5, 0), "gone after WakeLife");

            wake.Prune(T0 + 9);
            Assert.AreEqual(1, wake.Count, "kept while it lives");
            wake.Prune(T0 + 10.5);
            Assert.AreEqual(0, wake.Count, "pruned after");
            Assert.AreEqual(0f, wake.MaxHeight);
        }

        [Test]
        public void AnObjectDoesNotFeelItsOwnWake()
        {
            PhysXWakeField wake = new PhysXWakeField(20f);
            wake.AddSplash(0, 0, T0, 5f, 1f, 7, 1f);
            Assert.AreEqual(0f, wake.HeightAt(0, 0, T0, 7), "the owner sees flat water");
            Assert.AreNotEqual(0f, wake.HeightAt(0, 0, T0, 8), "everyone else sees the ring");
            Assert.AreNotEqual(0f, wake.HeightAt(0, 0, T0, 0));
        }

        [Test]
        public void AFullBufferReplacesTheOldestPing()
        {
            PhysXWakeField wake = new PhysXWakeField(100f);
            // The oldest: a splash far to the west. Its ring is 5.4 m out after 5 s.
            wake.AddSplash(-1000, 0, T0, 5f, 1f, 5, 1f);
            double front = 5 * 0.5 * Math.Sqrt(9.81 / (2 * Math.PI / PhysXWakeField.SplashLength));
            Assert.AreNotEqual(0f, wake.HeightAt(-1000 + front, 0, T0 + 5, 0));
            // Then a full buffer of wake pings far to the east.
            for (int i = 0; i < PhysXWakeField.Capacity; i++)
                wake.AddWake(1000 + i, 0, T0 + i * 0.01, 5f, 5f, 0.25f, 9, 1f);
            Assert.AreEqual(PhysXWakeField.Capacity, wake.Count);
            Assert.LessOrEqual(wake.MaxHeight, PhysXWakeField.MaxReportedHeight);
            Assert.AreEqual(0f, wake.HeightAt(-1000 + front, 0, T0 + 5, 0), "the splash made way for the newest ping");
        }

        [Test]
        public void ScaleZeroOrNoSpeedMakesNoWake()
        {
            PhysXWakeField wake = new PhysXWakeField(20f);
            wake.AddWake(0, 0, T0, 5f, 5f, 0.25f, 1, 0f);
            wake.AddSplash(0, 0, T0, 5f, 5f, 1, 0f);
            wake.AddWake(0, 0, T0, 0f, 5f, 0.25f, 1, 1f);
            Assert.AreEqual(0, wake.Count);
            Assert.AreEqual(0f, wake.HeightAt(0, 0, T0 + 1, 0));
        }

        [Test]
        public void NewPingsAreHandedOutOnce()
        {
            PhysXWakeField wake = new PhysXWakeField(20f);
            long cursor = 0;
            var got = new System.Collections.Generic.List<PhysXWakeField.WakeRecord>();
            wake.CopySince(ref cursor, got, 64);
            Assert.AreEqual(0, got.Count, "nothing yet");

            for (int i = 0; i < 5; i++)
                wake.AddWake(i, 0, T0 + i, 5f, 5f, 0.25f, 1, 1f);
            wake.CopySince(ref cursor, got, 3);
            Assert.AreEqual(3, got.Count, "no more than asked for");
            Assert.AreEqual(0.0, got[0].X, "oldest first");
            got.Clear();
            wake.CopySince(ref cursor, got, 64);
            Assert.AreEqual(2, got.Count, "the rest");
            Assert.AreEqual(4.0, got[1].X);
            got.Clear();
            wake.CopySince(ref cursor, got, 64);
            Assert.AreEqual(0, got.Count, "each ping once");

            // After a full buffer has gone round, only pings still kept come out.
            for (int i = 0; i < PhysXWakeField.Capacity + 10; i++)
                wake.AddWake(100 + i, 0, T0 + 10, 5f, 5f, 0.25f, 1, 1f);
            wake.CopySince(ref cursor, got, 1000);
            Assert.AreEqual(PhysXWakeField.Capacity, got.Count);
            Assert.AreEqual(110.0, got[0].X);
        }

        [TestCase(4f)]
        [TestCase(6f)]
        [TestCase(8f)]
        public void AMovingBoatLeavesAKelvinV(float speed)
        {
            // A 10 m boat heads east along y = 0 for 20 s, dropping a ping every 0.25 s.
            PhysXWakeField wake = new PhysXWakeField(30f);
            const double seconds = 20;
            for (int i = 0; i < (int)(seconds / 0.25); i++)
                wake.AddWake(speed * i * 0.25, 0, T0 + i * 0.25, speed, 10f, 0.25f, 1, 1f);
            double boatX = speed * seconds, now = T0 + seconds;

            // 40 m behind the boat, look across the wake for its highest point.
            const double behind = 40;
            double bestY = 0, best = 0;
            for (double y = 0; y < behind; y += 0.25)
            {
                double h = Math.Abs(wake.HeightAt(boatX - behind, y, now, 0));
                if (h > best)
                {
                    best = h;
                    bestY = y;
                }
            }
            double angle = Math.Atan2(bestY, behind) * 180 / Math.PI;
            TestContext.WriteLine("{0} m/s: wake {1:F2} m high, {2:F1} m out = {3:F1} deg", speed, best, bestY, angle);
            Assert.AreEqual(19.5, angle, 5.0, "the arms of the V are near the Kelvin angle");
            Assert.That(best, Is.InRange(0.15, 0.8), "a 10 m boat leaves a wake you can see");
            Assert.Less(Math.Abs(wake.HeightAt(boatX + 20, 0, now, 0)), 0.01f, "nothing ahead of the boat");
        }

        /// <summary>Highest point across the wake 40 m behind a boat of this length after 20 s at 6 m/s.</summary>
        private static double WakeBehind(float length)
        {
            PhysXWakeField wake = new PhysXWakeField(30f);
            const float speed = 6f;
            const double seconds = 20;
            for (int i = 0; i < (int)(seconds / 0.25); i++)
                wake.AddWake(speed * i * 0.25, 0, T0 + i * 0.25, speed, length, 0.25f, 1, 1f);
            double best = 0;
            for (double y = 0; y < 40; y += 0.25)
                best = Math.Max(best, Math.Abs(wake.HeightAt(speed * seconds - 40, y, T0 + seconds, 0)));
            return best;
        }

        [Test]
        public void ALongShipMakesABiggerWakeThanABoat()
        {
            double boat = WakeBehind(10f), ship = WakeBehind(30f), longer = WakeBehind(40f);
            TestContext.WriteLine("6 m/s: 10 m boat {0:F2} m, 30 m ship {1:F2} m, 40 m ship {2:F2} m", boat, ship, longer);
            Assert.Greater(ship, boat * 1.6, "a 30 m hull is no longer held to a 10 m hull's wake");
            Assert.AreEqual(ship, longer, 0.001, "past 30 m the wake stops growing");
            Assert.LessOrEqual(ship, PhysXWakeField.MaxReportedHeight, "the buoyancy early-out still sees the whole wake");
        }

        [Test]
        public void ShortHullsKeepTheirWake()
        {
            // 8 m and under: the old 2 m cap is never reached below 8 m, so these do not change.
            PhysXWakeField wake = new PhysXWakeField(30f);
            wake.AddWake(0, 0, T0, 6f, 8f, 0.25f, 1, 1f);
            var got = new System.Collections.Generic.List<PhysXWakeField.WakeRecord>();
            long cursor = 0;
            wake.CopySince(ref cursor, got, 10);
            // height 0.25 * 8 * 6/6 = 2 m, wave 12 m long, ping spacing 1.5 m: amp 2 * 1.5 / 12 = 0.25
            Assert.AreEqual(0.25, got[0].Amp, 1e-6);
        }
    }
}
