using System.Globalization;

namespace Core;

public struct Timestamp(long Nanoseconds) : IComparable<Timestamp>
{
    public long Nanoseconds { get; init; } = Nanoseconds;
    
    public const long NanosecondsPerSecond = 1_000_000_000L;
    
    public static Timestamp Epoch => default;
    
    public static Timestamp MinValue => new(long.MinValue);
    
    public static Timestamp MaxValue => new(long.MaxValue);
    
    public double Seconds => Nanoseconds / (double)NanosecondsPerSecond;
    
    // ------------------------------------------------------------------
    // Factories
    // ------------------------------------------------------------------
    
    public static Timestamp FromNanoseconds(long nanoseconds) => new(nanoseconds);
    
    public static Timestamp FromSeconds(double seconds) =>
        new(checked((long)Math.Round(seconds * NanosecondsPerSecond)));
    
    public static Timestamp FromRos(int seconds, uint nanoseconds)
    {
        if (nanoseconds >= NanosecondsPerSecond)
        {
            throw new ArgumentOutOfRangeException(
                nameof(nanoseconds), nanoseconds, "Must be less than one second (1,000,000,000).");
        }
        
        return new((long)seconds * NanosecondsPerSecond + nanoseconds);
    }
    
    public (int Seconds, uint Nanoseconds) ToRos()
    {
        (long seconds, long nanoseconds) = SplitSeconds();
        return (checked((int)seconds), (uint)nanoseconds);
    }
    
    // ------------------------------------------------------------------
    // Differences
    // ------------------------------------------------------------------
    
    public double SecondsSince(Timestamp earlier) =>
        (Nanoseconds - earlier.Nanoseconds) / (double)NanosecondsPerSecond;
    
    // ------------------------------------------------------------------
    // Ordering
    // ------------------------------------------------------------------
    
    public int CompareTo(Timestamp other) => Nanoseconds.CompareTo(other.Nanoseconds);
    
    public static bool operator <(Timestamp a, Timestamp b) =>
        a.Nanoseconds < b.Nanoseconds;
    
    public static bool operator >(Timestamp a, Timestamp b) =>
        a.Nanoseconds > b.Nanoseconds;
    
    public static bool operator <=(Timestamp a, Timestamp b) =>
        a.Nanoseconds <= b.Nanoseconds;
    
    public static bool operator >=(Timestamp a, Timestamp b) =>
        a.Nanoseconds >= b.Nanoseconds;
    
    // ------------------------------------------------------------------
    // Arithmetic
    // ------------------------------------------------------------------
    
    public static TimeSpan operator -(Timestamp left, Timestamp right) =>
        TimeSpan.FromTicks(checked(left.Nanoseconds - right.Nanoseconds) / TimeSpan.NanosecondsPerTick);
    
    public static Timestamp operator +(Timestamp time, TimeSpan duration) =>
        new(checked(time.Nanoseconds + duration.Ticks * TimeSpan.NanosecondsPerTick));
    
    public static Timestamp operator -(Timestamp time, TimeSpan duration) =>
        new(checked(time.Nanoseconds - duration.Ticks * TimeSpan.NanosecondsPerTick));
    
    // ------------------------------------------------------------------
    // Formatting
    // ------------------------------------------------------------------
    
    public override string ToString()
    {
        (long seconds, long nanoseconds) = SplitSeconds();
        return seconds.ToString(CultureInfo.InvariantCulture) + "." +
               nanoseconds.ToString("D9", CultureInfo.InvariantCulture);
    }
    
    private (long Seconds, long Nanoseconds) SplitSeconds()
    {
        long seconds = Math.DivRem(Nanoseconds, NanosecondsPerSecond, out long remainder);
        if (remainder < 0)
        {
            seconds--;
            remainder += NanosecondsPerSecond;
        }
        
        return (seconds, remainder);
    }
}
