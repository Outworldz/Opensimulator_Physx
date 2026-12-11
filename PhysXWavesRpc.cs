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
using System.Collections;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.Net;
using System.Reflection;
using System.Threading;
using log4net;
using Nwc.XmlRpc;
using OpenMetaverse;
using OpenSim.Framework.Servers;

namespace OpenSim.Region.PhysicsModule.PhysX
{
    /// <summary>
    /// XML-RPC method physx_set_waves on the instance's HTTP port: change the sea waves of running
    /// regions without a restart. Parameters (one struct):
    ///   password    - the instance's [RemoteAdmin] access_password (required)
    ///   height      - wave height in metres, 0..10; 0 = flat sea
    ///   style       - 0 = long slow swell .. 1 = short choppy sea
    ///   steepness   - optional; 0 = round sine sea .. 0.95 = sharp peaked crests for surfing (more is
    ///                 taken as 0.95); negative or "auto" = from style, the original sea. Left out = unchanged.
    ///   count       - optional; number of component waves 1..5 (4 = the original sea). Left out = unchanged.
    ///   region_uuid - optional; left out, every PhysX region in this OpenSim process changes
    /// The change is live only: the ini files are not touched, so a restart goes back to them.
    /// </summary>
    public static class PhysXWavesRpc
    {
        public const string MethodName = "physx_set_waves";

        private static readonly ILog m_log = LogManager.GetLogger(MethodBase.GetCurrentMethod().DeclaringType);
        private static readonly ConcurrentDictionary<UUID, PhysXScene> s_scenes = new ConcurrentDictionary<UUID, PhysXScene>();
        private static int s_registered;

        internal static void Add(PhysXScene scene)
        {
            s_scenes[scene.RegionID] = scene;
            if (Interlocked.Exchange(ref s_registered, 1) != 0)
                return;
            try
            {
                if (MainServer.Instance == null)
                {
                    s_registered = 0;   // tests have no HTTP server; try again with the next scene
                    return;
                }
                MainServer.Instance.AddXmlRPCHandler(MethodName, SetWavesMethod, false);
                m_log.InfoFormat("[PHYSX]: XML-RPC {0} ready", MethodName);
            }
            catch (Exception e)
            {
                s_registered = 0;
                m_log.WarnFormat("[PHYSX]: could not register XML-RPC {0}: {1}", MethodName, e.Message);
            }
        }

        internal static void Remove(PhysXScene scene)
        {
            s_scenes.TryRemove(new KeyValuePair<UUID, PhysXScene>(scene.RegionID, scene));
        }

        public static XmlRpcResponse SetWavesMethod(XmlRpcRequest request, IPEndPoint client)
        {
            Hashtable reply = new Hashtable();
            try
            {
                Hashtable args = request.Params.Count > 0 ? request.Params[0] as Hashtable : null;
                int count = Apply(args, s_scenes.Values, out string message);
                reply["success"] = count > 0;
                reply["regions"] = count;
                reply["message"] = message;
            }
            catch (Exception e)
            {
                reply["success"] = false;
                reply["regions"] = 0;
                reply["message"] = e.Message;
            }
            XmlRpcResponse response = new XmlRpcResponse();
            response.Value = reply;
            return response;
        }

        /// <summary>
        /// Check the arguments and set the waves on every matching scene whose RemoteAdmin password
        /// matches. Returns how many regions changed; message says what happened.
        /// </summary>
        public static int Apply(Hashtable args, IEnumerable<PhysXScene> scenes, out string message)
        {
            if (args == null)
            {
                message = "no parameters";
                return 0;
            }
            string password = args["password"] as string ?? string.Empty;
            if (!TryGetFloat(args["height"], out float height) || !TryGetFloat(args["style"], out float style))
            {
                message = "height and style must be numbers";
                return 0;
            }
            float? steepness = null;
            object steepArg = args["steepness"];
            if (steepArg != null && !(steepArg is string blank && blank.Trim().Length == 0))
            {
                if (steepArg is string auto && string.Equals(auto.Trim(), "auto", StringComparison.OrdinalIgnoreCase))
                    steepness = PhysXWaves.AutoSteepness;
                else if (TryGetFloat(steepArg, out float steep))
                    steepness = steep;
                else
                {
                    message = "steepness must be a number 0..0.95, or auto";
                    return 0;
                }
            }
            int? waveCount = null;
            object countArg = args["count"];
            if (countArg != null && !(countArg is string empty && empty.Trim().Length == 0))
            {
                if (!TryGetFloat(countArg, out float countValue) || countValue != Math.Floor(countValue))
                {
                    message = "count must be a whole number 1..5";
                    return 0;
                }
                waveCount = (int)Math.Clamp(countValue, PhysXWaves.MinCount, PhysXWaves.MaxCount);
            }
            UUID only = UUID.Zero;
            if (args["region_uuid"] is string regionText && regionText.Length > 0 && !UUID.TryParse(regionText, out only))
            {
                message = "region_uuid is not a UUID";
                return 0;
            }

            int count = 0;
            bool refused = false;
            foreach (PhysXScene scene in scenes)
            {
                if (only != UUID.Zero && scene.RegionID != only)
                    continue;
                if (!scene.WavePasswordMatches(password))
                {
                    refused = true;
                    continue;
                }
                scene.SetWaves(height, style, steepness ?? scene.WaveSteepness, waveCount ?? scene.WaveCount);
                count++;
            }
            if (count == 0)
                message = refused ? "wrong password" : "no PhysX region found";
            else
                message = string.Format(CultureInfo.InvariantCulture, "waves set on {0} region(s)", count);
            if (refused)
                m_log.WarnFormat("[PHYSX]: {0} refused a wrong password", MethodName);
            return count;
        }

        /// <summary>A number from XML-RPC: a double, an int or invariant-culture text.</summary>
        public static bool TryGetFloat(object value, out float result)
        {
            switch (value)
            {
                case double d:
                    result = (float)d;
                    return !double.IsNaN(d) && !double.IsInfinity(d);
                case int i:
                    result = i;
                    return true;
                case float f:
                    result = f;
                    return !float.IsNaN(f) && !float.IsInfinity(f);
                case string s:
                    return float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out result)
                        && !float.IsNaN(result) && !float.IsInfinity(result);
                default:
                    result = 0f;
                    return false;
            }
        }
    }
}
