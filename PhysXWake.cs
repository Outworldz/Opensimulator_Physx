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

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// Wakes and ripples on top of the sea. A moving floating object drops a "ping" on the
    /// water a few times a second; each ping spreads out as a fading ring wave. The rings from
    /// a moving boat add up to a V-shaped wake (Huygens): a ring's edge moves at a third of the
    /// boat's speed, which gives the V the 19.5 degree Kelvin angle of a real wake. An object
    /// dropped in makes one ping, so one ring of ripples.
    /// Positions are grid-wide metres and time is Unix seconds, as in <see cref="PhysXWaves"/>.
    /// Thread safe: the physics step writes, scripts may read.
    /// </summary>
    public sealed class PhysXWakeField
    {
        /// <summary>Most pings a region keeps; a new one then replaces the oldest.</summary>
        public const int Capacity = 256;

        /// <summary>Highest wake reported to the buoyancy early-out, metres. A 30 m ship at WakeScale 5 makes about 5 m.</summary>
        public const float MaxReportedHeight = 6.0f;

        private const double Gravity = 9.81;
        // Shortest wake wave, metres. A real slow boat makes shorter ones, but the viewer draws the sea
        // with a point every 2 m, and a wave much under 8 m long comes out flat there.
        private const double MinLength = 8.0;
        // Longest wake wave. A real fast boat makes longer ones, but a 30 m wave half a metre high is a
        // gentle swell nobody sees; 12 m keeps a fast boat's wake steep enough to look like a wake.
        private const double MaxLength = 12.0;
        public const double SplashLength = 6.0;    // ripples from an object dropped in; long enough to draw
        private const float MaxAmp = 2.0f;       // the most one wake or splash can be, before WakeScale
        // Long hulls may go past MaxAmp, so a big ship out-wakes a small boat: the cap grows from MaxAmp
        // at ShortHull metres to MaxAmpLong at LongHull metres and stays there. Up to 8 m nothing changes,
        // because 0.25 * length never reaches MaxAmp below 8 m.
        private const double ShortHull = 8.0;
        private const double LongHull = 30.0;
        private const double MaxAmpLong = 4.0;
        private const double RingWidth = 0.35;     // ring thickness, in wavelengths; wider blurs the V

        /// <summary>One ping as a viewer needs it to draw the same ring.</summary>
        public struct WakeRecord
        {
            public double X, Y, Time, K, Speed, Width, Amp;
        }

        private struct Ping
        {
            public double X, Y, Time;
            public double K;        // wave number, 2 pi / length
            public double Speed;    // how fast the ring's edge moves out, m/s
            public double Width;    // ring thickness, metres
            public double Amp;
            public uint Owner;
        }

        private readonly Ping[] m_pings = new Ping[Capacity];
        private readonly object m_lock = new object();
        private int m_next;
        private int m_count;
        private double m_ampSum;
        private long m_added;      // pings ever added; the newest one's number

        /// <summary>Seconds a ring lasts.</summary>
        public float Life { get; }

        public PhysXWakeField(float life)
        {
            Life = Math.Clamp(life, 1f, 120f);
        }

        /// <summary>Live pings.</summary>
        public int Count { get { lock (m_lock) return m_count; } }

        /// <summary>Most the wakes can lift the water anywhere, for the buoyancy early-out; at most MaxReportedHeight.</summary>
        public float MaxHeight { get { lock (m_lock) return (float)Math.Min(m_ampSum, MaxReportedHeight); } }

        /// <summary>
        /// A moving object passing x,y. Speed is horizontal m/s, size its width in metres, interval
        /// the seconds since its last ping: the faster and bigger, the bigger the wake. Each ping
        /// carries a share of the wake's height, so the rings add up to about that height.
        /// </summary>
        public void AddWake(double x, double y, double time, float speed, float size, float interval, uint owner, float scale)
        {
            if (speed <= 0f || scale <= 0f)
                return;
            // The wave that keeps pace with the boat: phase speed sqrt(g / k) = boat speed.
            double length = Math.Clamp(2.0 * Math.PI * speed * speed / Gravity, MinLength, MaxLength);
            // The rings add up to about a fifth of this: a 4 m boat at 4 m/s leaves a wake about 0.12 m
            // high, a 10 m boat at 6 m/s or more about 0.4 m. Size is the hull's length.
            double height = Math.Min(MaxAmpFor(size), 0.25 * size * Math.Min(speed, 6f) / 6f) * scale;
            double spacing = Math.Max(0.05, speed * interval);
            double amp = height * Math.Min(1.0, spacing / length);
            Add(x, y, time, 2.0 * Math.PI / length, speed / 3.0, RingWidth * length, amp, owner);
        }

        /// <summary>The cap on a wake's height for a hull this long, before WakeScale.</summary>
        private static double MaxAmpFor(double length)
        {
            double t = Math.Clamp((length - ShortHull) / (LongHull - ShortHull), 0.0, 1.0);
            return MaxAmp + t * (MaxAmpLong - MaxAmp);
        }

        /// <summary>An object dropped into the water at fallSpeed m/s: one ring of ripples.</summary>
        public void AddSplash(double x, double y, double time, float fallSpeed, float size, uint owner, float scale)
        {
            if (fallSpeed <= 0f || scale <= 0f)
                return;
            double k = 2.0 * Math.PI / SplashLength;
            // A 0.5 m prim falling in at 5 m/s: a ring about 0.1 m high 2 m out.
            double amp = Math.Min(MaxAmp, 0.8 * size * Math.Min(fallSpeed, 10f) / 10f) * scale;
            // Deep-water group speed: ripples spread at half their phase speed.
            Add(x, y, time, k, 0.5 * Math.Sqrt(Gravity / k), RingWidth * SplashLength, amp, owner);
        }

        private void Add(double x, double y, double time, double k, double speed, double width, double amp, uint owner)
        {
            if (amp <= 0)
                return;
            lock (m_lock)
            {
                if (m_count == Capacity)
                    m_ampSum -= m_pings[m_next].Amp;
                else
                    m_count++;
                m_pings[m_next] = new Ping { X = x, Y = y, Time = time, K = k, Speed = speed, Width = width, Amp = amp, Owner = owner };
                m_ampSum += amp;
                m_next = (m_next + 1) % Capacity;
                m_added++;
            }
        }

        /// <summary>
        /// Live pings added after cursor, oldest first, at most max of them; cursor moves to the last
        /// one copied. Start with cursor 0. Pings already replaced or pruned are skipped.
        /// </summary>
        public void CopySince(ref long cursor, System.Collections.Generic.List<WakeRecord> into, int max)
        {
            lock (m_lock)
            {
                long oldest = m_added - m_count + 1;
                long first = Math.Max(cursor + 1, oldest);
                for (long n = first; n <= m_added && into.Count < max; n++)
                {
                    ref Ping p = ref m_pings[(int)((m_next - 1 - (m_added - n)) % Capacity + Capacity) % Capacity];
                    into.Add(new WakeRecord { X = p.X, Y = p.Y, Time = p.Time, K = p.K, Speed = p.Speed, Width = p.Width, Amp = p.Amp });
                    cursor = n;
                }
            }
        }

        /// <summary>Forget pings older than Life. Call once a frame.</summary>
        public void Prune(double time)
        {
            lock (m_lock)
            {
                // Pings are in time order from the oldest, at m_next - m_count.
                while (m_count > 0)
                {
                    int oldest = (m_next - m_count + Capacity) % Capacity;
                    if (time - m_pings[oldest].Time < Life)
                        break;
                    m_ampSum -= m_pings[oldest].Amp;
                    m_count--;
                }
                if (m_count == 0)
                    m_ampSum = 0;
            }
        }

        /// <summary>
        /// How far the wakes lift the water at a grid-wide x,y; 0 with no pings. Pings dropped by
        /// exclude are left out, so a boat does not ride its own wake (0 = leave none out).
        /// </summary>
        public float HeightAt(double x, double y, double time, uint exclude)
        {
            lock (m_lock)
            {
                double h = 0;
                for (int n = 0; n < m_count; n++)
                {
                    ref Ping p = ref m_pings[(m_next - 1 - n + Capacity) % Capacity];
                    if (exclude != 0 && p.Owner == exclude)
                        continue;
                    double age = time - p.Time;
                    if (age < 0)
                        age = 0;
                    if (age >= Life)
                        break;      // older ones follow
                    double front = p.Speed * age;
                    double outer = front + 2.0 * p.Width;
                    double dx = x - p.X, dy = y - p.Y;
                    double r2 = dx * dx + dy * dy;
                    if (r2 > outer * outer)
                        continue;
                    double off = Math.Sqrt(r2) - front;
                    if (off < -2.0 * p.Width)
                        continue;
                    double e = off / p.Width;
                    // A ring's energy spreads around a growing circle: height falls as 1 / sqrt(radius).
                    double fade = (1.0 - age / Life) / Math.Sqrt(1.0 + front);
                    h += p.Amp * fade * Math.Exp(-e * e) * Math.Cos(p.K * off);
                }
                return (float)h;
            }
        }
    }
}
