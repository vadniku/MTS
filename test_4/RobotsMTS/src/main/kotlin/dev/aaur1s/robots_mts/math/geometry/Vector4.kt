package dev.aaur1s.robots_mts.math.geometry

import kotlin.jvm.JvmInline
import kotlin.math.sqrt

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Vector4 private constructor(private val data: FloatArray) {
    val x: Float get() = data[0]
    val y: Float get() = data[1]
    val z: Float get() = data[2]
    val w: Float get() = data[3]
    constructor(x: Float, y: Float, z: Float, t: Float) : this(floatArrayOf(x, y, z, t))
    constructor(x: Number, y: Number, z: Number, t: Number) : this(x.toFloat(), y.toFloat(), z.toFloat(), t.toFloat())

    inline operator fun plus(v: Vector4) = Vector4(x + v.x, y + v.y, z + v.z, w + v.w)
    inline operator fun minus(v: Vector4) = Vector4(x - v.x, y - v.y, z - v.z, w - v.w)
    inline operator fun times(scalar: Number) = scalar.toFloat().let { Vector4(x * it, y * it, z * it, w * it) }
    inline operator fun div(scalar: Number) = scalar.toFloat().let { Vector4(x / it, y / it, z / it, w / it) }
    inline operator fun unaryMinus() = Vector4(-x, -y, -z, -w)
    inline operator fun component1() = x
    inline operator fun component2() = y
    inline operator fun component3() = z
    inline operator fun component4() = w
    inline infix fun eq(other: Vector4) = x == other.x && y == other.y && z == other.z && w == other.w
    inline operator fun get(index: Int) = when (index) {
        0 -> x; 1 -> y; 2 -> z; 3 -> w
        else -> throw IndexOutOfBoundsException("Vector4 has only 4 components")
    }

    inline infix fun dot(v: Vector4): Float = x * v.x + y * v.y + z * v.z + w * v.w

    inline operator fun times(m: Matrix4) = Vector4(
        m.m11 * x + m.m12 * y + m.m13 * z + m.m14 * w,
        m.m21 * x + m.m22 * y + m.m23 * z + m.m24 * w,
        m.m31 * x + m.m32 * y + m.m33 * z + m.m34 * w,
        m.m41 * x + m.m42 * y + m.m43 * z + m.m44 * w,
    )

    inline fun reduce(reducer: (Int, Float, Float) -> Float = { idx, value, extra -> value/extra }) =
        Vector3(reducer(0, x, w), reducer(1, y, w), reducer(2, z, w))
    inline fun length(): Float = sqrt(lengthSquared())
    inline fun lengthSquared(): Float = this dot this
    inline fun normalized(): Vector4 {
        val len = length()
        require(len > 0) { "Cannot normalize a zero vector" }
        return this / len
    }

    override fun toString(): String = "Vector4[$x, $y, $z, $w]"

    companion object {
        val Zero = Vector4(0f, 0f, 0f, 0f)
        val AxisX = Vector4(1f, 0f, 0f, 0f)
        val AxisY = Vector4(0f, 1f, 0f, 0f)
        val AxisZ = Vector4(0f, 0f, 1f, 0f)
        val AxisT = Vector4(0f, 0f, 0f, 1f)
    }
}