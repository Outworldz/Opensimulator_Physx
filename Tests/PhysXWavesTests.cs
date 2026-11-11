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
