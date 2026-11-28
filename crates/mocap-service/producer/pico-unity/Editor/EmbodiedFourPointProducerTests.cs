using NUnit.Framework;
using EmbodiedEdge.Pico;

public sealed class EmbodiedFourPointProducerTests
{
    [Test] public void ZeroSdkTimestampCannotBeReplacedWithPollTime()
    {
        ulong at; string reason;
        Assert.IsFalse(EmbodiedFourPointProducer.TryMeasurementTime(0, 1, 0, 1_000_000_000, out at, out reason));
        Assert.AreEqual("sdk_measurement_time_missing", reason);
        Assert.AreEqual(0UL, at);
    }
    [Test] public void CachedFutureOldAndOverflowedSamplesAreRejected()
    {
        ulong at; string reason;
        Assert.IsFalse(EmbodiedFourPointProducer.TryMeasurementTime(100, 1, 100, 200, out at, out reason));
        Assert.IsFalse(EmbodiedFourPointProducer.TryMeasurementTime(201, 1, 0, 200, out at, out reason));
        Assert.IsFalse(EmbodiedFourPointProducer.TryMeasurementTime(1, 1, 0, 80_000_001, out at, out reason));
        Assert.IsFalse(EmbodiedFourPointProducer.TryMeasurementTime(long.MaxValue, long.MaxValue, 0, ulong.MaxValue, out at, out reason));
        Assert.IsTrue(EmbodiedFourPointProducer.TryMeasurementTime(190, 1, 100, 200, out at, out reason));
        Assert.AreEqual(190UL, at);
    }
}
