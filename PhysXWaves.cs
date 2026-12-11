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
using OpenMetaverse;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// Sea waves as a sum of Gerstner (trochoidal) waves: height and surface normal
    /// at any point, any time, with no grid. Positions are grid-wide metres
    /// (region origin + local) and time is Unix seconds, so neighbouring
    /// regions agree at their border without talking to each other.
    /// One style value runs from a long slow ocean swell (0) to a short
    /// choppy sea (1). Steepness sets how far surface points are pulled toward
    /// the crests: 0 is a plain sine sea with round crests and troughs, near 1
    /// the crests turn into sharp peaks over wide flat troughs, as surfers want.
    /// Everything that asks about the water (buoyancy, hover, boats, wakes,
    /// avatars, llWater) goes through <see cref="HeightAt"/> and <see cref="NormalAt"/>
    /// via PhysXScene.WaterHeightAt / WaterNormalAt, and the DreamStorm viewer draws
    /// the same sum from the numbers in PhysXScene.WaveFeatures.
    /// </summary>
    public sealed class PhysXWaves
    {
        /// <summary>Number of component waves when nobody asks for another count.</summary>
        public const int DefaultCount = 4;
        public const int MinCount = 1;
        public const int MaxCount = 5;

        /// <summary>Steepness value meaning "follow the style", as before steepness was a setting.</summary>
        public const float AutoSteepness = -1f;

        /// <summary>
        /// Highest steepness taken. At 1 the crests are true cusps: the surface slope there is
        /// infinite and the normal undefined, so stop just short of it.
        /// </summary>
        public const float MaxSteepness = 0.95f;

        private const double Gravity = 9.81;

        // Each wave's length and turn from the main direction, relative to the first wave.
        // The first four are the original sea; the fifth is a short cross chop for Count = 5.
        private static readonly double[] s_lengthRatio = { 1.0, 0.61, 0.37, 0.23, 0.14 };
        private static readonly double[] s_turnDegrees = { 0.0, 25.0, -35.0, 60.0, -80.0 };
        private static readonly double[] s_phase = { 0.0, 1.7, 4.1, 2.9, 5.3 };

        // Newton steps to find the rest point under a grid x,y. The loop stops when the point is
        // within 1 mm: two or three steps almost everywhere, up to four under the sharpest crests.
        private const int MaxNewtonSteps = 6;

        private readonly int m_count;
        private readonly double[] m_dirX;
        private readonly double[] m_dirY;
        private readonly double[] m_k;       // wave number, 2 pi / length
        private readonly double[] m_omega;   // angular speed, deep water sqrt(g k): speed sqrt(g L / 2 pi)
        private readonly double[] m_amp;
        private readonly double[] m_steep;   // Gerstner Q, horizontal pull toward crests
        private readonly double m_reach;     // farthest a surface point moves sideways, sum of Q A

        /// <summary>Highest crest above mean water, in metres.</summary>
        public float MaxHeight { get; }

        public bool Enabled { get { return MaxHeight > 0f; } }

        /// <summary>Steepness in use, 0..MaxSteepness: the sum of Q k A over the waves.</summary>
        public float Steepness { get; }

        /// <summary>Number of component waves in use.</summary>
        public int Count { get { return m_count; } }

        /// <param name="waveHeight">Crest-to-trough height of the biggest combined wave, metres.</param>
        /// <param name="waveStyle">0 = long slow swell, 1 = short choppy sea.</param>
        /// <param name="directionDegrees">Direction the waves travel, compass degrees (0 = north, 90 = east).</param>
        public PhysXWaves(float waveHeight, float waveStyle, float directionDegrees)
            : this(waveHeight, waveStyle, directionDegrees, AutoSteepness, DefaultCount)
        {
        }

        /// <param name="waveHeight">Crest-to-trough height of the biggest combined wave, metres.</param>
        /// <param name="waveStyle">0 = long slow swell, 1 = short choppy sea.</param>
        /// <param name="directionDegrees">Direction the waves travel, compass degrees (0 = north, 90 = east).</param>
        /// <param name="steepness">0 = sine sea .. 0.95 = sharp peaked crests; negative or NaN = from the
        /// style (0.15 for a swell up to 0.7 for chop), which is how the sea looked before this setting.</param>
        /// <param name="count">Component waves, 1..5; 4 is the original sea, 5 adds a short cross chop.</param>
        public PhysXWaves(float waveHeight, float waveStyle, float directionDegrees, float steepness, int count)
        {
            double style = Math.Clamp(float.IsNaN(waveStyle) ? 0f : waveStyle, 0f, 1f);
            double height = float.IsNaN(waveHeight) ? 0.0 : Math.Max(0f, waveHeight);
            m_count = Math.Clamp(count, MinCount, MaxCount);

            double mainLength = Lerp(120.0, 12.0, style);
            double steep = IsAuto(steepness) ? Lerp(0.15, 0.7, style) : Math.Min(steepness, MaxSteepness);
            double spread = Lerp(0.4, 1.0, style);

            m_dirX = new double[m_count];
            m_dirY = new double[m_count];
            m_k = new double[m_count];
            m_omega = new double[m_count];
            m_amp = new double[m_count];
            m_steep = new double[m_count];

            double ampSum = 0;
            for (int i = 0; i < m_count; i++)
                ampSum += s_lengthRatio[i];

            for (int i = 0; i < m_count; i++)
            {
                double length = mainLength * s_lengthRatio[i];
                double heading = (directionDegrees + s_turnDegrees[i] * spread) * Math.PI / 180.0;
                m_dirX[i] = Math.Sin(heading);
                m_dirY[i] = Math.Cos(heading);
                m_k[i] = 2.0 * Math.PI / length;
                m_omega[i] = Math.Sqrt(Gravity * m_k[i]);
                // Longer waves carry more height, as on a real sea.
                m_amp[i] = 0.5 * height * s_lengthRatio[i] / ampSum;
                // Q * k * A summed over the waves stays below 1, or the crests loop over:
                // each wave gets an equal share of the steepness.
                m_steep[i] = m_amp[i] > 0 ? steep / (m_k[i] * m_amp[i] * m_count) : 0;
                m_reach += m_steep[i] * m_amp[i];
            }
            MaxHeight = (float)(0.5 * height);
            Steepness = (float)steep;
        }

        /// <summary>True for a steepness that means "from the style": negative or NaN.</summary>
        public static bool IsAuto(float steepness)
        {
            return float.IsNaN(steepness) || steepness < 0f;
        }

        /// <summary>
        /// One component wave, for tests and for anyone drawing the same sea: travel direction
        /// (unit x,y), wavelength (m), amplitude (m), speed (m/s), phase (radians) and Gerstner Q.
        /// Height of the rest point s is A cos(k d.s - w t + phase); it moves sideways by -d Q A sin(same).
        /// </summary>
        public void GetWave(int i, out double dirX, out double dirY, out double length, out double amplitude,
            out double speed, out double phase, out double q)
        {
            dirX = m_dirX[i];
            dirY = m_dirY[i];
            length = 2.0 * Math.PI / m_k[i];
            amplitude = m_amp[i];
            speed = m_omega[i] / m_k[i];
            phase = s_phase[i];
            q = m_steep[i];
        }

        /// <summary>
        /// Compass direction (0 = north, 90 = east) the viewer's big water ripples
        /// travel for a region environment's wave1Dir. The viewer's water shader
        /// scrolls its big-wave texture by +wave1Dir * time, so the pattern moves
        /// toward -wave1Dir. Returns NaN for a zero vector.
        /// </summary>
        public static float CompassFromViewerWaveDir(Vector2 wave1Dir)
        {
            if (wave1Dir.X * wave1Dir.X + wave1Dir.Y * wave1Dir.Y < 1e-8f)
                return float.NaN;
            double deg = Math.Atan2(-wave1Dir.X, -wave1Dir.Y) * 180.0 / Math.PI;
            return (float)(deg < 0 ? deg + 360.0 : deg);
        }

        /// <summary>Unix time in seconds, the shared wave clock.</summary>
        public static double Now()
        {
            return (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
        }

        /// <summary>Water surface above (or below) mean water level at a grid-wide x,y.</summary>
        public float HeightAt(double x, double y, double time)
        {
            if (!Enabled)
                return 0f;
            FindSource(x, y, time, out double sx, out double sy);
            double h = 0;
            for (int i = 0; i < m_count; i++)
                h += m_amp[i] * Math.Cos(Phase(i, sx, sy, time));
            return (float)h;
        }

        /// <summary>Unit surface normal at a grid-wide x,y; straight up when the sea is flat.</summary>
        public Vector3 NormalAt(double x, double y, double time)
        {
            if (!Enabled)
                return Vector3.UnitZ;
            FindSource(x, y, time, out double sx, out double sy);
            // Exact normal: the cross product of the surface's slopes along x and y at the rest
            // point. GPU Gems 1 ch. 1 drops the terms between waves, which tilts a choppy sea.
            double xx = 1, xy = 0, xz = 0;   // slope along x
            double yx = 0, yy = 1, yz = 0;   // slope along y
            for (int i = 0; i < m_count; i++)
            {
                double phase = Phase(i, sx, sy, time);
                double wa = m_k[i] * m_amp[i];
                double qc = m_steep[i] * wa * Math.Cos(phase);
                double s = wa * Math.Sin(phase);
                xx -= qc * m_dirX[i] * m_dirX[i];
                xy -= qc * m_dirX[i] * m_dirY[i];
                xz -= s * m_dirX[i];
                yx -= qc * m_dirX[i] * m_dirY[i];
                yy -= qc * m_dirY[i] * m_dirY[i];
                yz -= s * m_dirY[i];
            }
            double nx = xy * yz - xz * yy;
            double ny = xz * yx - xx * yz;
            double nz = xx * yy - xy * yx;
            Vector3 n = new Vector3((float)nx, (float)ny, (float)nz);
            n.Normalize();
            return n;
        }

        private double Phase(int i, double x, double y, double time)
        {
            return m_k[i] * (m_dirX[i] * x + m_dirY[i] * y) - m_omega[i] * time + s_phase[i];
        }

        // Gerstner waves move surface points sideways toward the crests, so a question about a
        // grid x,y is about the rest point s that ends up there: solve s + D(s) = (x,y) by Newton.
        // The Jacobian I - sum(Q k A cos * d d^T) has eigenvalues of at least 1 - Steepness (> 0.05),
        // so it can always be inverted. Plain fixed-point steps shrink the error only by the
        // steepness each time (0.95^8 is still 66%), which is why the peaked sea needs Newton.
        private void FindSource(double x, double y, double time, out double sx, out double sy)
        {
            sx = x;
            sy = y;
            if (m_reach <= 0)
                return;
            for (int pass = 0; pass < MaxNewtonSteps; pass++)
            {
                double px = sx, py = sy;            // where the rest point sx,sy is carried to
                double jxx = 1, jxy = 0, jyy = 1;   // d(px,py)/d(sx,sy), symmetric
                for (int i = 0; i < m_count; i++)
                {
                    double phase = Phase(i, sx, sy, time);
                    // Height is A cos(phase), so the pull toward the crest is -Q A sin(phase).
                    double qa = m_steep[i] * m_amp[i];
                    double pull = qa * Math.Sin(phase);
                    px -= m_dirX[i] * pull;
                    py -= m_dirY[i] * pull;
                    double qkc = qa * m_k[i] * Math.Cos(phase);
                    jxx -= qkc * m_dirX[i] * m_dirX[i];
                    jxy -= qkc * m_dirX[i] * m_dirY[i];
                    jyy -= qkc * m_dirY[i] * m_dirY[i];
                }
                double ex = px - x, ey = py - y;
                if (ex * ex + ey * ey < 1e-6)
                    return;
                double det = jxx * jyy - jxy * jxy;
                double stepX = (jyy * ex - jxy * ey) / det;
                double stepY = (jxx * ey - jxy * ex) / det;
                // Near a sharp crest the surface is nearly vertical and a full step can overshoot:
                // never step farther than a point can move sideways.
                double step = Math.Sqrt(stepX * stepX + stepY * stepY);
                if (step > m_reach)
                {
                    stepX *= m_reach / step;
                    stepY *= m_reach / step;
                }
                sx -= stepX;
                sy -= stepY;
            }
        }

        private static double Lerp(double a, double b, double t)
        {
            return a + (b - a) * t;
        }
    }
}
