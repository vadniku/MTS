package dev.aaur1s.robots_mts.math.geometry

import dev.aaur1s.geometry.Quaternion
import kotlin.jvm.JvmInline
import kotlin.math.sqrt

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Vector3 private constructor(private val data: FloatArray) {
    val x: Float get() = data[0]
    val y: Float get() = data[1]
    val z: Float get() = data[2]
    constructor(x: Float, y: Float, z: Float) : this(floatArrayOf(x, y, z))
    constructor(x: Number, y: Number, z: Number) : this(x.toFloat(), y.toFloat(), z.toFloat())

    inline operator fun plus(v: Vector3) = Vector3(x + v.x, y + v.y, z + v.z)
    inline operator fun minus(v: Vector3) = Vector3(x - v.x, y - v.y, z - v.z)
    inline operator fun times(scalar: Number) = scalar.toFloat().let { Vector3(x * it, y * it, z * it) }
    inline operator fun div(scalar: Number) = scalar.toFloat().let { Vector3(x / it, y / it, z / it) }
    inline operator fun unaryMinus() = Vector3(-x, -y, -z)
    inline operator fun component1() = x
    inline operator fun component2() = y
    inline operator fun component3() = z
    inline infix fun eq(other: Vector3) = x == other.x && y == other.y && z == other.z
    inline operator fun get(index: Int) = when (index) {
        0 -> x; 1 -> y; 2 -> z
        else -> throw IndexOutOfBoundsException("Vector3 has only 3 components")
    }

    inline infix fun dot(v: Vector3): Float = x * v.x + y * v.y + z * v.z
    inline infix fun cross(v: Vector3): Vector3 = Vector3(
        y * v.z - z * v.y,
        z * v.x - x * v.z,
        x * v.y - y * v.x
    )

    inline operator fun times(m: Matrix3) = Vector3(
        m.m11 * x + m.m12 * y + m.m13 * z,
        m.m21 * x + m.m22 * y + m.m23 * z,
        m.m31 * x + m.m32 * y + m.m33 * z,
    )

    inline fun expand(w: Number) = Vector4(x, y, z, w.toFloat())
    inline fun reduce(reducer: (Int, Float, Float) -> Float = { _, value, extra -> value/extra }) =
        Vector2(reducer(0, x, z), reducer(1, y, z))
    inline fun length(): Float = sqrt(lengthSquared())
    inline fun lengthSquared(): Float = this dot this
    inline fun normalized(): Vector3 {
        val len = length()
        require(len > 0) { "Cannot normalize a zero vector" }
        return this / len
    }

    inline fun toVector2() = Vector2(x, y)
    override fun toString(): String = "Vector3[$x, $y, $z]"

    companion object {
        val Zero = Vector3(0f, 0f, 0f)
        val AxisX = Vector3(1f, 0f, 0f)
        val AxisY = Vector3(0f, 1f, 0f)
        val AxisZ = Vector3(0f, 0f, 1f)

        inline fun Quaternion.toAxisVector() = sqrt(1 - w * w).let { Vector3(x / it, y / it, z / it) }
    }
}