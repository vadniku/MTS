package dev.aaur1s.robots_mts.math


class PriorityQueue<T>(private val comparator: Comparator<T>) : Collection<T> {
    private val heap = mutableListOf<T>()
    override val size: Int get() = heap.size

    override fun containsAll(elements: Collection<T>) = heap.containsAll(elements)

    override fun contains(element: T) = heap.contains(element)

    override fun isEmpty(): Boolean = heap.isEmpty()

    override fun iterator() = heap.iterator()

    fun clear() = heap.clear()

    fun add(element: T) {
        heap.add(element)
        siftUp(heap.lastIndex)
    }

    fun poll(): T {
        if (heap.isEmpty()) throw NoSuchElementException("PriorityQueue is empty.")
        val result = heap.first()
        val last = heap.removeAt(heap.lastIndex)
        if (heap.isNotEmpty()) {
            heap[0] = last
            siftDown(0)
        }
        return result
    }

    fun peek(): T {
        if (heap.isEmpty()) throw NoSuchElementException("PriorityQueue is empty.")
        return heap.first()
    }

    fun remove(element: T): Boolean {
        val index = heap.indexOf(element)
        if (index == -1) return false
        val last = heap.removeAt(heap.lastIndex)
        if (index != heap.size) {
            heap[index] = last
            siftDown(index)
            siftUp(index)
        }
        return true
    }

    private fun siftUp(index: Int) {
        var i = index
        val element = heap[i]
        while (i > 0) {
            val parent = (i - 1) / 2
            val parentElement = heap[parent]
            if (comparator.compare(element, parentElement) >= 0) break
            heap[i] = parentElement
            i = parent
        }
        heap[i] = element
    }

    private fun siftDown(index: Int) {
        var i = index
        val element = heap[i]
        val half = heap.size / 2
        while (i < half) {
            var child = 2 * i + 1
            var childElement = heap[child]
            val right = child + 1
            if (right < heap.size && comparator.compare(heap[right], childElement) < 0) {
                child = right
                childElement = heap[child]
            }
            if (comparator.compare(element, childElement) <= 0) break
            heap[i] = childElement
            i = child
        }
        heap[i] = element
    }
}