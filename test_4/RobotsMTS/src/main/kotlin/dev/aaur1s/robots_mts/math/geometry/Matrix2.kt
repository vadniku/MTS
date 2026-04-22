package dev.aaur1s.robots_mts.math.geometry

import kotlin.jvm.JvmInline
import kotlin.math.round

@JvmInline
@Suppress("NOTHING_TO_INLINE")
value class Matrix2 private constructor(private val data: FloatArray) {
    val m11: Float get() = data[0]
    val m12: Float get() = data[2]

    val m21: Float get() = data[1]
    val m22: Float get() = data[3]

    constructor(column1: Vector2, column2: Vector2) : this(floatArrayOf(
        column1.x, column2.x,
        column1.y, column2.y,
    ))

    constructor(
        m11: Float, m21: Float,
        m12: Float, m22: Float,
    ) : this(floatArrayOf(
        m11, m21,
        m12, m22,
    ))

    constructor(
        m11: Number, m21: Number,
        m12: Number, m22: Number,
    ) : this(floatArrayOf(
        m11.toFloat(), m21.toFloat(),
        m12.toFloat(), m22.toFloat(),
    ))

    inline operator fun plus(other: Matrix2) = Matrix2(
        m11 + other.m11, m21 + other.m21,
        m12 + other.m12, m22 + other.m22,
    )

    inline operator fun minus(other: Matrix2) = Matrix2(
        m11 - other.m11, m21 - other.m21,
        m12 - other.m12, m22 - other.m22,
    )

    inline operator fun times(scalar: Number) = scalar.toFloat().let {
        Matrix2(
            m11 * it, m21 * it,
            m12 * it, m22 * it,
        )
    }

    inline operator fun div(scalar: Number) = scalar.toFloat().let {
        Matrix2(
            m11 / it, m21 / it,
            m12 / it, m22 / it,
        )
    }

    inline operator fun times(other: Matrix2) = Matrix2(
        m11 * other.m11 + m21 * other.m12,
        m11 * other.m21 + m21 * other.m22,
        m12 * other.m11 + m22 * other.m12,
        m12 * other.m21 + m22 * other.m22,
    )

    inline operator fun times(vector: Vector2) = Vector2(
        m11 * vector.x + m21 * vector.y,
        m12 * vector.x + m22 * vector.y,
    )

    inline fun transposed() = Matrix2(
        m11, m12,
        m21, m22,
    )

    inline fun expand(
        m31: Float = 0f,
        m32: Float = 0f,
        m33: Float = 0f,
        m23: Float = 0f,
        m13: Float = 0f
    ) = Matrix3(
        m11, m21, m31,
        m12, m22, m32,
        m13, m23, m33,
    )

    inline fun approximatedToInts() = Matrix2(
        round(m11), round(m21),
        round(m12), round(m22),
    )

    inline val determinant: Float inline get() = m11 * m22 - m21 * m12

    inline val isIdentity: Boolean inline get() = (this - Identity).approximatedToInts() eq Zero

    inline val isInvertible: Boolean inline get() = determinant != 0f

    fun inverted(): Matrix2? {
        val det = determinant
        if (det == 0f) return null
        return Matrix2(
            m22, -m21,
            -m12, m11
        ) / det
    }

    inline infix fun eq(other: Matrix2) =
        m11 == other.m11 && m21 == other.m21 &&
        m12 == other.m12 && m22 == other.m22

    inline operator fun get(index: Int) = when (index) {
        0 -> Vector2(m11, m12)
        1 -> Vector2(m21, m22)
        else -> throw IndexOutOfBoundsException("Matrix2 has only 2 columns")
    }

    override fun toString(): String = "Matrix2[\n\t$m11\t$m21\n\t$m12\t$m22\n]"

    companion object {
        val Zero = Matrix2(
            0f, 0f,
            0f, 0f,
        )
        val Identity = Matrix2(
            1f, 0f,
            0f, 1f,
        )
    }
}