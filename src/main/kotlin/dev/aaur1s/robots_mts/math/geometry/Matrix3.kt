package dev.aaur1s.robots_mts.math.geometry

import dev.aaur1s.geometry.Quaternion
import kotlin.jvm.JvmInline
import kotlin.math.round

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Matrix3 private constructor(private val data: FloatArray) {
    val m11: Float get() = data[0]
    val m12: Float get() = data[3]
    val m13: Float get() = data[6]

    val m21: Float get() = data[1]
    val m22: Float get() = data[4]
    val m23: Float get() = data[7]

    val m31: Float get() = data[2]
    val m32: Float get() = data[5]
    val m33: Float get() = data[8]

    constructor(column1: Vector3, column2: Vector3, column3: Vector3) : this(floatArrayOf(
        column1.x, column2.x, column3.x,
        column1.y, column2.y, column3.y,
        column1.z, column2.z, column3.z,
    ))

    constructor(
        m11: Float, m21: Float, m31: Float,
        m12: Float, m22: Float, m32: Float,
        m13: Float, m23: Float, m33: Float,
    ) : this(floatArrayOf(
        m11, m21, m31,
        m12, m22, m32,
        m13, m23, m33,
    ))

    constructor(
        m11: Number, m21: Number, m31: Number,
        m12: Number, m22: Number, m32: Number,
        m13: Number, m23: Number, m33: Number,
    ) : this(floatArrayOf(
        m11.toFloat(), m21.toFloat(), m31.toFloat(),
        m12.toFloat(), m22.toFloat(), m32.toFloat(),
        m13.toFloat(), m23.toFloat(), m33.toFloat(),
    ))

    inline operator fun plus(other: Matrix3) = Matrix3(
        m11 + other.m11, m21 + other.m21, m31 + other.m31,
        m12 + other.m12, m22 + other.m22, m32 + other.m32,
        m13 + other.m13, m23 + other.m23, m33 + other.m33,
    )

    inline operator fun minus(other: Matrix3) = Matrix3(
        m11 - other.m11, m21 - other.m21, m31 - other.m31,
        m12 - other.m12, m22 - other.m22, m32 - other.m32,
        m13 - other.m13, m23 - other.m23, m33 - other.m33,
    )

    inline operator fun times(scalar: Number) = scalar.toFloat().let {
        Matrix3(
            m11 * it, m21 * it, m31 * it,
            m12 * it, m22 * it, m32 * it,
            m13 * it, m23 * it, m33 * it,
        )
    }

    inline operator fun div(scalar: Number) = scalar.toFloat().let {
        Matrix3(
            m11 / it, m21 / it, m31 / it,
            m12 / it, m22 / it, m32 / it,
            m13 / it, m23 / it, m33 / it,
        )
    }

    inline operator fun times(other: Matrix3): Matrix3 {
        val r11 = m11 * other.m11 + m21 * other.m12 + m31 * other.m13
        val r12 = m12 * other.m11 + m22 * other.m12 + m32 * other.m13
        val r13 = m13 * other.m11 + m23 * other.m12 + m33 * other.m13

        val r21 = m11 * other.m21 + m21 * other.m22 + m31 * other.m23
        val r22 = m12 * other.m21 + m22 * other.m22 + m32 * other.m23
        val r23 = m13 * other.m21 + m23 * other.m22 + m33 * other.m23

        val r31 = m11 * other.m31 + m21 * other.m32 + m31 * other.m33
        val r32 = m12 * other.m31 + m22 * other.m32 + m32 * other.m33
        val r33 = m13 * other.m31 + m23 * other.m32 + m33 * other.m33

        return Matrix3(
            r11, r21, r31,
            r12, r22, r32,
            r13, r23, r33
        )
    }

    inline operator fun times(vector: Vector3) = Vector3(
        m11 * vector.x + m21 * vector.y + m31 * vector.z,
        m12 * vector.x + m22 * vector.y + m32 * vector.z,
        m13 * vector.x + m23 * vector.y + m33 * vector.z,
    )

    inline fun transposed() = Matrix3(
        m11, m12, m13,
        m21, m22, m23,
        m31, m32, m33,
    )

    inline fun expand(
        m41: Float = 0f,
        m42: Float = 0f,
        m43: Float = 0f,
        m44: Float = 0f,
        m34: Float = 0f,
        m24: Float = 0f,
        m14: Float = 0f
    ) = Matrix4(
        m11, m21, m31, m41,
        m12, m22, m32, m42,
        m13, m23, m33, m43,
        m14, m24, m34, m44,
    )

    inline fun approximatedToInts() = Matrix3(
        round(m11), round(m21), round(m31),
        round(m12), round(m22), round(m32),
        round(m13), round(m23), round(m33),
    )

    inline val determinant: Float get() =
        m11 * (m22 * m33 - m32 * m23) -
        m21 * (m12 * m33 - m32 * m13) +
        m31 * (m12 * m23 - m22 * m13)

    inline val isIdentity: Boolean inline get() = (this - Identity).approximatedToInts() eq Zero

    inline val isInvertible: Boolean get() = determinant != 0f

    fun inverted(): Matrix3? {
        val det = determinant
        if (det == 0f) return null
        return Matrix3(
            (m22 * m33 - m32 * m23) / det, -(m21 * m33 - m31 * m23) / det, (m21 * m32 - m31 * m22) / det,
            -(m12 * m33 - m32 * m13) / det, (m11 * m33 - m31 * m13) / det, -(m11 * m32 - m31 * m12) / det,
            (m12 * m23 - m22 * m13) / det, -(m11 * m23 - m21 * m13) / det, (m11 * m22 - m21 * m12) / det,
        )
    }

    inline infix fun eq(other: Matrix3) =
        m11 == other.m11 && m21 == other.m21 && m31 == other.m31 &&
        m12 == other.m12 && m22 == other.m22 && m32 == other.m32 &&
        m13 == other.m13 && m23 == other.m23 && m33 == other.m33

    inline operator fun get(index: Int) = when (index) {
        0 -> Vector3(m11, m12, m13)
        1 -> Vector3(m21, m22, m23)
        2 -> Vector3(m31, m32, m33)
        else -> throw IndexOutOfBoundsException("Matrix3 has only 3 columns")
    }

    override fun toString(): String = "Matrix3[\n\t$m11\t$m21\t$m31\n\t$m12\t$m22\t$m32\n\t$m13\t$m23\t$m33\n]"

    companion object {
        val Zero = Matrix3(
            0f, 0f, 0f,
            0f, 0f, 0f,
            0f, 0f, 0f,
        )
        val Identity = Matrix3(
            1f, 0f, 0f,
            0f, 1f, 0f,
            0f, 0f, 1f,
        )

        inline fun Quaternion.toRotationMatrix(): Matrix3 = normalized().run {
            Matrix3(
                1 - 2 * (y * y + z * z),   2 * (x * y - z * w),       2 * (x * z + y * w),
                2 * (x * y + z * w),       1 - 2 * (x * x + z * z),   2 * (y * z - x * w),
                2 * (x * z - y * w),       2 * (y * z + x * w),       1 - 2 * (x * x + y * y)
            )
        }
    }
}