package dev.aaur1s.robots_mts.math.geometry

import kotlin.jvm.JvmInline
import kotlin.math.*


@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Angle(val radians: Double) : Comparable<Angle> {
    inline val degrees: Double inline get() = radians * 180 / PI

    inline operator fun plus(other: Angle) = fromRadians(radians + other.radians)
    inline operator fun minus(other: Angle) = fromRadians(radians - other.radians)
    inline operator fun times(other: Number) = fromRadians(radians * other.toDouble())
    inline operator fun div(other: Number) = fromRadians(radians / other.toDouble())
    inline operator fun div(other: Angle) = radians / other.radians
    inline operator fun unaryMinus() = fromRadians(-radians)
    override operator fun compareTo(other: Angle) = radians.compareTo(other.radians)

    override fun toString() = "$radians radians"

    companion object {
        val Zero = 0.radians
        inline fun fromDegrees(degrees: Double) = Angle(degrees * PI / 180)
        inline fun fromRadians(radians: Double) = Angle(radians)
        val Number.degrees inline get() = fromDegrees(toDouble())
        val Number.radians inline get() = fromRadians(toDouble())
    }
}