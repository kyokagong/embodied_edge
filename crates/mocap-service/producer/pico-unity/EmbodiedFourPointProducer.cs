// First-party additive XRoboToolkit producer. Backend/runtime remain Rust.
// Requires PICO Unity Integration SDK and LitJson already used by XRoboToolkit.
// Never falls back from an absent SDK measurement timestamp to an application timestamp.
using System;
using System.Globalization;
using LitJson;
using Unity.XR.PXR;
using UnityEngine;
using UnityEngine.XR;

namespace EmbodiedEdge.Pico
{
    [Serializable]
    public sealed class FourPointBinding
    {
        public string producer = "embodied-pico-four-point/v2";
        public string sourceId;
        public string deviceId;
        public string calibrationId;
        public string calibrationHash;
        public string calibrationEpoch;
        // Explicit deployment evidence; no valid defaults. SDK IMU time must be
        // in Android elapsedRealtimeNanos domain after this documented conversion.
        public long sdkTimestampUnitNs;
        public bool sdkClockRelationConfirmed;
        public long evidenceValidUntilUnixMs;
    }

    // Bind the operator input to the right controller's trigger. The source
    // must supply its own verified sample identity and time in the bound clock.
    public struct VerifiedDeadmanSample
    {
        public XRNode Controller;
        public ulong Sequence;
        public ulong SourceTimestampNs;
        public bool EvidenceVerified;
        public bool Focused;
        public bool Pressed;
    }
    public interface IVerifiedDeadmanSource
    {
        bool TryRead(out VerifiedDeadmanSample sample);
    }
    public sealed class EmbodiedFourPointProducer
    {
        public const string Profile = "pico-four-point-sdk-pelvis/v2";
        private static readonly int[] Slots = { 0, 7, 8, 20, 21 };
        private readonly FourPointBinding binding;
        private readonly string stream = Guid.NewGuid().ToString("N");
        private readonly ulong[] previous = new ulong[5];
        private ulong packet;
        private bool invalidated;
        private readonly IVerifiedDeadmanSource deadmanSource;
        private ulong previousDeadmanSequence;
        private ulong previousDeadmanTime;

        public EmbodiedFourPointProducer(FourPointBinding binding, IVerifiedDeadmanSource deadmanSource = null)
        { this.binding = binding; this.deadmanSource = deadmanSource; }
        // Call on a recenter, coordinate-origin change, tracker recalibration,
        // operator change or tracking-mode change. A new binding/instance is required.
        public void InvalidateCalibration() { invalidated = true; }

        public bool TryPoll(out JsonData frame, out string reason)
        {
            frame = null;
            reason = "not_android";
#if UNITY_ANDROID && !UNITY_EDITOR
            if (invalidated) { reason = "calibration_invalidated"; return false; }
            ulong epoch;
            if (binding == null || !ValidId(binding.sourceId) || !ValidId(binding.deviceId)
                || !ValidId(binding.producer) || !ValidId(binding.calibrationId)
                || binding.calibrationHash == null || binding.calibrationHash.Length != 64
                || !ulong.TryParse(binding.calibrationEpoch, NumberStyles.None, CultureInfo.InvariantCulture, out epoch)
                || epoch == 0 || !binding.sdkClockRelationConfirmed || binding.sdkTimestampUnitNs <= 0
                || DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() >= binding.evidenceValidUntilUnixMs)
            { reason = "local_binding_or_clock_evidence_missing"; return false; }

            bool isTracking = false;
            var status = new BodyTrackingStatus();
            if (PXR_MotionTracking.GetBodyTrackingState(ref isTracking, ref status) != 0
                || !isTracking || status.stateCode != BodyTrackingStatusCode.BT_VALID
                || PXR_MotionTracking.GetMotionTrackerMode() != MotionTrackerMode.BodyTracking)
            { reason = "sdk_body_tracking_not_valid"; return false; }
            var connections = new MotionTrackerConnectState();
            if (PXR_MotionTracking.GetMotionTrackerConnectStateWithSN(ref connections) != 0
                || connections.trackerSum != 2)
            { reason = "two_ankle_tracker_profile_mismatch"; return false; }
            var left = InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);
            var right = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
            bool lt, rt;
            if (!left.isValid || !right.isValid
                || !left.TryGetFeatureValue(CommonUsages.isTracked, out lt) || !lt
                || !right.TryGetFeatureValue(CommonUsages.isTracked, out rt) || !rt)
            { reason = "controllers_not_tracked"; return false; }
            var info = new BodyTrackingGetDataInfo(); // Current pose, no future horizon.
            var data = new BodyTrackingData();
            if (PXR_MotionTracking.GetBodyTrackingData(ref info, ref data) != 0
                || data.roleDatas == null || data.roleDatas.Length < 24)
            { reason = "sdk_body_query_failed"; return false; }
            // Clock is used only to bound SDK pose age. It cannot timestamp a
            // potentially cached Unity controller value as a new deadman sample.
            ulong nowSourceNs;
            using (var clock = new AndroidJavaClass("android.os.SystemClock"))
                nowSourceNs = checked((ulong)clock.CallStatic<long>("elapsedRealtimeNanos"));
            if (packet == ulong.MaxValue) { reason = "sequence_exhausted"; return false; }
            var points = new JsonData(); points.SetJsonType(JsonType.Array);
            var times = new ulong[5];
            for (int i = 0; i < Slots.Length; i++)
            {
                var role = data.roleDatas[Slots[i]];
                if ((int)role.role != Slots[i]) { reason = "sdk_joint_role_mismatch"; return false; }
                var pose = role.localPose;
                if (!TryMeasurementTime(pose.TimeStamp, binding.sdkTimestampUnitNs,
                    previous[i], nowSourceNs, out times[i], out reason)) return false;
                double[] p = { pose.PosX, pose.PosY, -pose.PosZ };
                double[] q = { pose.RotQx, pose.RotQy, -pose.RotQz, -pose.RotQw };
                if (!Finite(p) || !Finite(q) || Math.Abs(NormSquared(q) - 1.0) > 0.02)
                { reason = "sdk_pose_invalid"; return false; }
                var point = new JsonData(); point["source_slot"] = Slots[i];
                point["sample_sequence"] = (packet + 1).ToString(CultureInfo.InvariantCulture);
                point["sample_source_ns"] = times[i].ToString(CultureInfo.InvariantCulture);
                point["valid"] = true;
                // SDK body validity describes a solved anatomical pose, not five
                // independent sensors. Profile pins pelvis provenance as estimated.
                point["tracked"] = i != 0;
                point["position_m"] = JsonArray(p); point["quaternion_xyzw"] = JsonArray(q);
                points.Add(point);
            }
            if (packet == ulong.MaxValue) { reason = "sequence_exhausted"; return false; }
            VerifiedDeadmanSample input;
            if (deadmanSource == null || !deadmanSource.TryRead(out input))
            { reason = "verified_deadman_source_unconfigured"; return false; }
            if (input.Controller != XRNode.RightHand || !input.EvidenceVerified
                || input.Sequence == 0 || input.Sequence <= previousDeadmanSequence
                || input.SourceTimestampNs <= previousDeadmanTime || input.SourceTimestampNs > nowSourceNs
                || nowSourceNs - input.SourceTimestampNs >= 80_000_000UL)
            { reason = "deadman_measurement_invalid_or_not_new"; return false; }
            var deadman = new JsonData(); deadman["sample_sequence"] = input.Sequence.ToString(CultureInfo.InvariantCulture);
            deadman["sample_source_ns"] = input.SourceTimestampNs.ToString(CultureInfo.InvariantCulture);
            deadman["focused"] = input.Focused && Application.isFocused; deadman["pressed"] = input.Pressed;
            frame = new JsonData(); frame["schema"] = "embodied.mocap.frame/v2"; frame["profile"] = Profile;
            frame["producer"] = binding.producer; frame["source_id"] = binding.sourceId;
            frame["device_id"] = binding.deviceId; frame["stream_id"] = stream;
            frame["packet_sequence"] = (++packet).ToString(CultureInfo.InvariantCulture);
            frame["calibration_id"] = binding.calibrationId; frame["calibration_hash"] = binding.calibrationHash;
            frame["calibration_epoch"] = epoch.ToString(CultureInfo.InvariantCulture); frame["recentered"] = false;
            frame["points"] = points; frame["deadman"] = deadman;
            if (System.Text.Encoding.UTF8.GetByteCount(frame.ToJson()) > 12000)
            { frame = null; reason = "canonical_payload_too_large"; return false; }
            Array.Copy(times, previous, 5); previousDeadmanSequence = input.Sequence;
            previousDeadmanTime = input.SourceTimestampNs; reason = ""; return true;
#else
            return false;
#endif
        }

        // Kept pure for Unity Editor tests. Units and clock relation come from local
        // integration evidence; nonzero offsets or unknown clock domains are not guessed.
        public static bool TryMeasurementTime(long stamp, long unitNs, ulong previous,
            ulong nowSourceNs, out ulong sampleNs, out string reason)
        {
            sampleNs = 0; reason = "sdk_measurement_time_missing";
            if (stamp <= 0 || unitNs <= 0) return false;
            try { sampleNs = checked((ulong)stamp * (ulong)unitNs); }
            catch (OverflowException) { reason = "sdk_measurement_time_overflow"; return false; }
            if (sampleNs <= previous) { reason = "sdk_measurement_not_new"; return false; }
            if (sampleNs > nowSourceNs || nowSourceNs - sampleNs >= 80_000_000UL)
            { reason = "sdk_measurement_clock_or_age_invalid"; return false; }
            reason = ""; return true;
        }
        private static bool ValidId(string s) { return !String.IsNullOrWhiteSpace(s) && s.Length <= 128; }
        private static bool Finite(double[] values) { foreach (double x in values) if (Double.IsNaN(x) || Double.IsInfinity(x)) return false; return true; }
        private static double NormSquared(double[] q) { double n = 0; foreach (double x in q) n += x * x; return n; }
        private static JsonData JsonArray(double[] values) { var a = new JsonData(); a.SetJsonType(JsonType.Array); foreach (var x in values) a.Add(x); return a; }
    }
}
