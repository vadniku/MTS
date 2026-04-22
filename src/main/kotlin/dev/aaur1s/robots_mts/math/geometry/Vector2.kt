package dev.aaur1s.robots_mts.math.geometry

import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import kotlin.jvm.JvmInline
import kotlin.math.atan2
import kotlin.math.sqrt

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Vector2 private constructor(private val data: FloatArray) {
    val x: Float get() = data[0]
    val y: Float get() = data[1]
    constructor(x: Float, y: Float) : this(floatArrayOf(x, y))
    constructor(x: Number, y: Number) : this(x.toFloat(), y.toFloat())

    inline operator fun plus(v: Vector2) = Vector2(x + v.x, y + v.y)
    inline operator fun minus(v: Vector2) = Vector2(x - v.x, y - v.y)
    inline operator fun times(scalar: Number) = scalar.toFloat().let { Vector2(x * it, y * it) }
    inline operator fun div(scalar: Number) = scalar.toFloat().let { Vector2(x / it, y / it) }
    inline operator fun unaryMinus() = Vector2(-x, -y)
    inline operator fun component1() = x
    inline operator fun component2() = y
    inline infix fun eq(other: Vector2) = x == other.x && y == other.y
    inline operator fun get(index: Int) = when (index) {
        0 -> x; 1 -> y
        else -> throw IndexOutOfBoundsException("Vector2 has only 2 components")
    }

    inline infix fun dot(v: Vector2): Float = x * v.x + y * v.y
    inline infix fun cross(v: Vector2): Float = x * v.y - y * v.x

    inline fun expand(z: Number) = Vector3(x, y, z.toFloat())
    inline fun angle(): Angle = atan2(y, x).radians
    inline fun length(): Float = sqrt(lengthSquared())
    inline fun lengthSquared(): Float = this dot this
    inline infix fun distance(v: Vector2): Float = sqrt(distanceSquared(v))
    inline infix fun distanceSquared(v: Vector2): Float = (this - v).lengthSquared()
    inline fun distanceToLineSegment(segA: Vector2, segB: Vector2): Float {
        val seg = segB - segA
        val t = ((this - segA) dot seg) / seg.lengthSquared()
        val closest = when {
            t < 0f -> segA
            t > 1f -> segB
            else -> segA + seg * t
        }
        return (this - closest).length()
    }
    inline fun normalized(): Vector2 {
        val len = length()
        require(len > 0) { "Cannot normalize a zero vector" }
        return this / len
    }

    override fun toString(): String = "Vector2[$x, $y]"

    companion object {
        val Null = null as Vector2?
        val Zero = Vector2(0f, 0f)
        val AxisX = Vector2(1f, 0f)
        val AxisY = Vector2(0f, 1f)
    }
}
