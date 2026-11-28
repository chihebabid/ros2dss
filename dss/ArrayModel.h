//
// Created by chiheb on 19/12/24.
//

#ifndef ARRAYMODEL_H
#define ARRAYMODEL_H
#include <cstddef>
#include <vector>
#include <algorithm>

namespace dss {
    /*
     * Fixed size array (one element per module), e.g. the name of a metastate: one SCC name per module
     */
    template<typename T>
    class ArrayModel {
    public:
        explicit ArrayModel(size_t s = 0) : m_data(s ? new T[s]() : nullptr), m_size(s) {
        }

        ArrayModel(const ArrayModel &other) : m_data(other.m_size ? new T[other.m_size] : nullptr),
                                              m_size(other.m_size) {
            std::copy(other.m_data, other.m_data + m_size, m_data);
        }

        ArrayModel(ArrayModel &&other) noexcept : m_data(other.m_data), m_size(other.m_size) {
            other.m_data = nullptr;
            other.m_size = 0;
        }

        ArrayModel &operator=(const ArrayModel &other) {
            if (this == &other) return *this;
            if (m_size != other.m_size) {
                delete[] m_data;
                m_size = other.m_size;
                m_data = m_size ? new T[m_size] : nullptr;
            }
            std::copy(other.m_data, other.m_data + m_size, m_data);
            return *this;
        }

        ArrayModel &operator=(ArrayModel &&other) noexcept {
            if (this == &other) return *this;
            delete[] m_data;
            m_data = other.m_data;
            m_size = other.m_size;
            other.m_data = nullptr;
            other.m_size = 0;
            return *this;
        }

        ~ArrayModel() { delete[] m_data; }

        T &operator[](const size_t index) { return m_data[index]; }

        const T &operator[](const size_t index) const { return m_data[index]; }

        bool operator==(const ArrayModel &other) const {
            return m_size == other.m_size && std::equal(m_data, m_data + m_size, other.m_data);
        }

        bool operator!=(const ArrayModel &other) const { return !(*this == other); }

        operator std::vector<T>() const { return std::vector<T>(m_data, m_data + m_size); }

        [[nodiscard]] size_t size() const { return m_size; }

    private:
        T *m_data {nullptr};
        size_t m_size {0};
    };
}


#endif //ARRAYMODEL_H
