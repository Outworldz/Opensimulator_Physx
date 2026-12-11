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
using OpenMetaverse;
using OpenSim.Region.PhysicsModule.PhysX;

namespace OpenSim.Region.PhysicsModule.PhysX.Tests
{
    [TestFixture]
    public class PhysXWavesTests
    {
        private const double T0 = 1.8e9;   // a Unix time in 2027, to check precision at real clock values

        [Test]
        public void FlatWhenHeightIsZero()
        {
            PhysXWaves waves = new PhysXWaves(0f, 0.5f, 90f);
            Assert.That(waves.Enabled, Is.False);
            Assert.That(waves.HeightAt(1000, 2000, T0), Is.EqualTo(0f));
            Assert.That(waves.NormalAt(1000, 2000, T0), Is.EqualTo(Vector3.UnitZ));
        }

        [TestCase(0f)]
        [TestCase(0.5f)]
        [TestCase(1f)]
        public void HeightStaysWithinHalfTheWaveHeight(float style)
        {
            PhysXWaves waves = new PhysXWaves(2f, style, 45f);
            Random rnd = new Random(1);
            for (int i = 0; i < 5000; i++)
            {
                float h = waves.HeightAt(rnd.NextDouble() * 4096, rnd.NextDouble() * 4096, T0 + rnd.NextDouble() * 600);
                Assert.That(Math.Abs(h), Is.LessThanOrEqualTo(1.0001f));
            }
        }

        [TestCase(0f)]
        [TestCase(1f)]
        public void NormalPointsUpAndIsUnitLength(float style)
        {
            PhysXWaves waves = new PhysXWaves(3f, style, 200f);
            Random rnd = new Random(2);
            for (int i = 0; i < 2000; i++)
            {
                Vector3 n = waves.NormalAt(rnd.NextDouble() * 1024, rnd.NextDouble() * 1024, T0 + i * 0.1);
                Assert.That(n.Length(), Is.EqualTo(1f).Within(1e-4f));
                Assert.That(n.Z, Is.GreaterThan(0.5f));
            }
        }

        [TestCase(0.3f)]
        [TestCase(0.9f)]
        public void NormalMatchesTheSlopeOfTheHeight(float style)
        {
            PhysXWaves waves = new PhysXWaves(2f, style, 30f);
            double x = 300.25, y = 77.5, d = 0.01;
            double dhdx = (waves.HeightAt(x + d, y, T0) - waves.HeightAt(x - d, y, T0)) / (2 * d);
            double dhdy = (waves.HeightAt(x, y + d, T0) - waves.HeightAt(x, y - d, T0)) / (2 * d);
            Vector3 n = waves.NormalAt(x, y, T0);
            Assert.That(-n.X / n.Z, Is.EqualTo(dhdx).Within(0.01));
            Assert.That(-n.Y / n.Z, Is.EqualTo(dhdy).Within(0.01));
        }

        [Test]
        public void NeighbourRegionsMeetAtTheBorder()
        {
            // Region A at grid 1000,1000 and its east neighbour B at 1001,1000; both ask about the shared edge.
            PhysXWaves a = new PhysXWaves(1.5f, 0.6f, 90f);
            PhysXWaves b = new PhysXWaves(1.5f, 0.6f, 90f);
            double ax = 1000 * 256.0, bx = 1001 * 256.0, oy = 1000 * 256.0;
            for (float y = 0; y < 256; y += 7.3f)
                Assert.That(b.HeightAt(bx + 0, oy + y, T0), Is.EqualTo(a.HeightAt(ax + 256, oy + y, T0)).Within(1e-5f));
        }

        [Test]
        public void TheSeaMoves()
        {
            PhysXWaves waves = new PhysXWaves(1f, 0.2f, 0f);
            float h0 = waves.HeightAt(500, 500, T0);
            float h1 = waves.HeightAt(500, 500, T0 + 1.3);
            Assert.That(Math.Abs(h1 - h0), Is.GreaterThan(0.01f));
        }

        [Test]
        public void SwellIsLongerAndSlowerThanChop()
        {
            // Count zero crossings along a 512 m line: more crossings = shorter waves.
            Assert.That(Crossings(new PhysXWaves(1f, 0f, 0f)), Is.LessThan(Crossings(new PhysXWaves(1f, 1f, 0f))));
        }

        [TestCase(0f, -1f, 0f)]          // ripples scroll toward -wave1Dir: north
        [TestCase(-1f, 0f, 90f)]         // east
        [TestCase(0f, 1f, 180f)]         // south
        [TestCase(1.05f, -0.42f, 291.8f)] // the viewer's default water: west-north-west
        public void ViewerRippleDirectionBecomesACompassHeading(float x, float y, float expected)
        {
            Assert.That(PhysXWaves.CompassFromViewerWaveDir(new Vector2(x, y)), Is.EqualTo(expected).Within(0.1f));
        }

        [Test]
        public void NoRippleDirectionGivesNoHeading()
        {
            Assert.That(float.IsNaN(PhysXWaves.CompassFromViewerWaveDir(Vector2.Zero)), Is.True);
        }

        [Test]
        public void DefaultSteepnessIsTheOriginalSea()
        {
            // Before steepness was a setting the sea was four waves, the longest 120..12 m by style,
            // with a total steepness of 0.15..0.7 by style. The default must still be exactly that,
            // because the DreamStorm viewer draws that sea from height, style and direction alone.
            PhysXWaves waves = new PhysXWaves(1f, 0.2f, 90f);
            Assert.That(waves.Count, Is.EqualTo(4));
            Assert.That(waves.Steepness, Is.EqualTo(0.26f).Within(1e-6f));
            Assert.That(SumQkA(waves), Is.EqualTo(0.26).Within(1e-6));
            waves.GetWave(0, out double dx, out double dy, out double length, out _, out double speed, out _, out _);
            Assert.That(length, Is.EqualTo(98.4).Within(1e-5));
            Assert.That(dx, Is.EqualTo(1.0).Within(1e-12));     // travelling east
            Assert.That(dy, Is.EqualTo(0.0).Within(1e-12));
            Assert.That(speed, Is.EqualTo(Math.Sqrt(9.81 * 98.4 / (2 * Math.PI))).Within(1e-6));   // deep water
            PhysXWaves same = new PhysXWaves(1f, 0.2f, 90f, PhysXWaves.AutoSteepness, PhysXWaves.DefaultCount);
            Assert.That(same.HeightAt(1234.5, 678.9, T0), Is.EqualTo(waves.HeightAt(1234.5, 678.9, T0)));
        }

        [TestCase(0f)]
        [TestCase(0.5f)]
        [TestCase(1f)]
        public void SteepnessZeroIsASineSea(float style)
        {
            // No sideways motion: the height is the plain sum of A cos(k d.p - w t + phase).
            PhysXWaves waves = new PhysXWaves(2f, style, 45f, 0f, 4);
            Random rnd = new Random(3);
            for (int n = 0; n < 2000; n++)
            {
                double x = rnd.NextDouble() * 4096, y = rnd.NextDouble() * 4096, t = T0 + rnd.NextDouble() * 600;
                double h = 0;
                for (int i = 0; i < waves.Count; i++)
                {
                    waves.GetWave(i, out double dx, out double dy, out double length, out double amp, out double speed, out double phase, out double q);
                    Assert.That(q, Is.EqualTo(0.0));
                    double k = 2 * Math.PI / length;
                    h += amp * Math.Cos(k * (dx * x + dy * y) - k * speed * t + phase);
                }
                Assert.That(waves.HeightAt(x, y, t), Is.EqualTo(h).Within(1e-4));
            }
        }

        [Test]
        public void LowSteepnessStaysCloseToTheSineSea()
        {
            // The original swell (style 0.2, steepness 0.26) differs from a sine sea by centimetres, not metres.
            PhysXWaves gerstner = new PhysXWaves(1f, 0.2f, 0f);
            PhysXWaves sine = new PhysXWaves(1f, 0.2f, 0f, 0f, 4);
            for (double y = 0; y < 300; y += 1.7)
                Assert.That(gerstner.HeightAt(10, y, T0), Is.EqualTo(sine.HeightAt(10, y, T0)).Within(0.1));
        }

        [TestCase(1, 0.9f)]
        [TestCase(4, 0.95f)]
        public void HighSteepnessMakesCrestsSharperThanTroughs(int count, float steepness)
        {
            // Along the travel direction: a sine sea spends half its length above mean water and has
            // crests as round as its troughs. A steep Gerstner sea has narrow peaks over wide troughs.
            PhysXWaves sine = new PhysXWaves(2f, 0.2f, 0f, 0f, count);
            PhysXWaves peaked = new PhysXWaves(2f, 0.2f, 0f, steepness, count);
            Profile(sine, out double sineAbove, out double sineCrest, out double sineTrough);
            Profile(peaked, out double peakAbove, out double peakCrest, out double peakTrough);
            Assert.That(sineAbove, Is.EqualTo(0.5).Within(0.08));
            Assert.That(peakAbove, Is.LessThan(sineAbove - 0.05));
            Assert.That(sineCrest / sineTrough, Is.EqualTo(1.0).Within(0.3));
            Assert.That(peakCrest / peakTrough, Is.GreaterThan(3.0));
        }

        [TestCase(0.95f)]
        [TestCase(0.5f)]
        public void HeightIsFoundAtTheRightSurfacePoint(float steepness)
        {
            // Move a rest point the way the waves do, then ask for the height where it lands:
            // the inverse search must find that same point, even under a sharp crest.
            PhysXWaves waves = new PhysXWaves(3f, 0.4f, 30f, steepness, 5);
            Random rnd = new Random(4);
            double worst = 0;
            for (int n = 0; n < 5000; n++)
            {
                double sx = 256000 + rnd.NextDouble() * 512, sy = 256000 + rnd.NextDouble() * 512, t = T0 + rnd.NextDouble() * 60;
                double px = sx, py = sy, h = 0;
                for (int i = 0; i < waves.Count; i++)
                {
                    waves.GetWave(i, out double dx, out double dy, out double length, out double amp, out double speed, out double phase, out double q);
                    double k = 2 * Math.PI / length;
                    double th = k * (dx * sx + dy * sy) - k * speed * t + phase;
                    px -= dx * q * amp * Math.Sin(th);
                    py -= dy * q * amp * Math.Sin(th);
                    h += amp * Math.Cos(th);
                }
                worst = Math.Max(worst, Math.Abs(waves.HeightAt(px, py, t) - h));
            }
            Assert.That(worst, Is.LessThan(0.01));
        }

        [Test]
        public void SteepnessAndCountAreClamped()
        {
            PhysXWaves wild = new PhysXWaves(2f, 0.5f, 0f, 5f, 99);
            Assert.That(wild.Steepness, Is.EqualTo(PhysXWaves.MaxSteepness));
            Assert.That(wild.Count, Is.EqualTo(PhysXWaves.MaxCount));
            Assert.That(SumQkA(wild), Is.LessThanOrEqualTo(PhysXWaves.MaxSteepness + 1e-9));
            PhysXWaves one = new PhysXWaves(2f, 0.5f, 0f, 0.5f, -3);
            Assert.That(one.Count, Is.EqualTo(PhysXWaves.MinCount));
            Assert.That(new PhysXWaves(2f, 0.5f, 0f, float.NaN, 4).Steepness, Is.EqualTo(new PhysXWaves(2f, 0.5f, 0f).Steepness));
        }

        [TestCase(0f, 1)]
        [TestCase(0.5f, 3)]
        [TestCase(0.95f, 4)]
        [TestCase(0.95f, 5)]
        [TestCase(7f, 5)]
        public void NoNaNAnywhere(float steepness, int count)
        {
            foreach (float style in new[] { 0f, 0.5f, 1f })
            {
                PhysXWaves waves = new PhysXWaves(10f, style, 123f, steepness, count);
                Random rnd = new Random(5);
                for (int n = 0; n < 3000; n++)
                {
                    double x = rnd.NextDouble() * 1e6, y = rnd.NextDouble() * 1e6, t = T0 + rnd.NextDouble() * 1e4;
                    float h = waves.HeightAt(x, y, t);
                    Vector3 v = waves.NormalAt(x, y, t);
                    Assert.That(float.IsFinite(h), Is.True);
                    Assert.That(Math.Abs(h), Is.LessThanOrEqualTo(5.0001f));
                    Assert.That(float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z), Is.True);
                    Assert.That(v.Z, Is.GreaterThan(0f));
                }
            }
        }

        [TestCase(1f)]
        [TestCase(0.95f)]
        public void NormalMatchesTheSlopeOfASteepSea(float steepness)
        {
            PhysXWaves waves = new PhysXWaves(2f, 0.3f, 30f, steepness, 4);
            Random rnd = new Random(6);
            double d = 0.005;
            for (int n = 0; n < 200; n++)
            {
                double x = rnd.NextDouble() * 1000, y = rnd.NextDouble() * 1000;
                double dhdx = (waves.HeightAt(x + d, y, T0) - waves.HeightAt(x - d, y, T0)) / (2 * d);
                double dhdy = (waves.HeightAt(x, y + d, T0) - waves.HeightAt(x, y - d, T0)) / (2 * d);
                Vector3 v = waves.NormalAt(x, y, T0);
                // Steep crests are slopes of several metres per metre: compare angles, not raw slopes.
                Assert.That(Math.Atan(-v.X / v.Z), Is.EqualTo(Math.Atan(dhdx)).Within(0.02));
                Assert.That(Math.Atan(-v.Y / v.Z), Is.EqualTo(Math.Atan(dhdy)).Within(0.02));
            }
        }

        private static double SumQkA(PhysXWaves waves)
        {
            double sum = 0;
            for (int i = 0; i < waves.Count; i++)
            {
                waves.GetWave(i, out _, out _, out double length, out double amp, out _, out _, out double q);
                sum += q * amp * 2 * Math.PI / length;
            }
            return sum;
        }

        // Walk north (the travel direction) for 500 m: the share of the line above mean water, and the
        // mean curvature at the highest and lowest few percent of points (crests and troughs).
        private static void Profile(PhysXWaves waves, out double above, out double crest, out double trough)
        {
            const double step = 0.05;
            int n = 10000;
            double[] h = new double[n];
            for (int i = 0; i < n; i++)
                h[i] = waves.HeightAt(100, 1000 + i * step, T0);
            double max = double.MinValue, min = double.MaxValue, mean = 0;
            for (int i = 0; i < n; i++)
            {
                max = Math.Max(max, h[i]);
                min = Math.Min(min, h[i]);
                mean += h[i] / n;
            }
            int up = 0, crests = 0, troughs = 0;
            crest = trough = 0;
            double band = 0.03 * (max - min);
            for (int i = 1; i < n - 1; i++)
            {
                if (h[i] > 0)
                    up++;
                double curve = Math.Abs(h[i + 1] - 2 * h[i] + h[i - 1]) / (step * step);
                if (h[i] > max - band) { crest += curve; crests++; }
                if (h[i] < min + band) { trough += curve; troughs++; }
            }
            above = (double)up / n;
            crest /= Math.Max(1, crests);
            trough /= Math.Max(1, troughs);
        }

        private static int Crossings(PhysXWaves waves)
        {
            int count = 0;
            float last = waves.HeightAt(0, 0, T0);
            for (double y = 0.5; y < 512; y += 0.5)
            {
                float h = waves.HeightAt(0, y, T0);
                if (Math.Sign(h) != Math.Sign(last))
                    count++;
                last = h;
            }
            return count;
        }
    }
}
