#include <algorithm>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include "Marking.h"

namespace dss {
    static_assert(sizeof(Marking) == 48);

    Marking::Marking(const size_t place_count) {
        allocate(static_cast<uint32_t>(place_count));
        std::fill_n(data(), m_size, token_t {});
    }

    Marking::Marking(const Marking &other) {
        allocate(other.m_size);
        std::copy_n(other.data(), m_size, data());
    }

    Marking &Marking::operator=(const Marking &other) {
        if (this == &other) return *this;
        if (m_size != other.m_size) allocate(other.m_size);
        std::copy_n(other.data(), m_size, data());
        return *this;
    }

    Marking::Marking(Marking &&other) noexcept
        : m_size(other.m_size), m_position(other.m_position), m_succ(other.m_succ), m_succ_size(other.m_succ_size),
          m_succ_capacity(other.m_succ_capacity), m_scc_container(other.m_scc_container) {
        if (isInline()) std::copy_n(other.m_inline, m_size, m_inline);
        else m_heap = other.m_heap;
        other.m_size = 0; // other keeps no token storage nor successors
        other.m_succ = nullptr;
        other.m_succ_size = other.m_succ_capacity = 0;
    }

    Marking &Marking::operator=(Marking &&other) noexcept {
        if (this == &other) return *this;
        releaseTokens();
        delete[] m_succ;
        m_size = other.m_size;
        if (isInline()) std::copy_n(other.m_inline, m_size, m_inline);
        else m_heap = other.m_heap;
        m_position = other.m_position;
        m_succ = other.m_succ;
        m_succ_size = other.m_succ_size;
        m_succ_capacity = other.m_succ_capacity;
        m_scc_container = other.m_scc_container;
        other.m_size = 0;
        other.m_succ = nullptr;
        other.m_succ_size = other.m_succ_capacity = 0;
        return *this;
    }

    Marking::~Marking() {
        releaseTokens();
        delete[] m_succ;
    }

    void Marking::allocate(const uint32_t size) {
        releaseTokens();
        m_size = size;
        if (!isInline()) m_heap = new token_t[size];
    }

    void Marking::releaseTokens() {
        if (!isInline()) delete[] m_heap;
        m_size = 0;
    }

    void Marking::setTokens(const size_t place, const uint32_t tokens) {
        if (tokens > std::numeric_limits<token_t>::max()) {
            throw std::overflow_error("Marking: " + std::to_string(tokens) + " tokens in place " + std::to_string(place)
                                      + " (at most " + std::to_string(std::numeric_limits<token_t>::max()) +
                                      " are supported)");
        }
        data()[place] = static_cast<token_t>(tokens);
    }

    size_t Marking::hash() const {
        return std::hash<std::string_view>{}({reinterpret_cast<const char *>(data()), m_size});
    }

    void Marking::addSucc(Transition *t, Marking *m) {
        if (m_succ_size == m_succ_capacity) {
            const uint32_t capacity {m_succ_capacity ? 2 * m_succ_capacity : 2};
            auto *succ = new succ_t[capacity];
            std::copy_n(m_succ, m_succ_size, succ);
            delete[] m_succ;
            m_succ = succ;
            m_succ_capacity = capacity;
        }
        m_succ[m_succ_size++] = {t, m};
    }

    void Marking::shrinkSucc() {
        if (m_succ_size == m_succ_capacity) return;
        succ_t *succ {nullptr};
        if (m_succ_size) {
            succ = new succ_t[m_succ_size];
            std::copy_n(m_succ, m_succ_size, succ);
        }
        delete[] m_succ;
        m_succ = succ;
        m_succ_capacity = m_succ_size;
    }

    std::ostream &operator<<(std::ostream &stream, const Marking &m) {
        stream << '(';
        for (size_t place {}; place < m.m_size; ++place) {
            if (place) stream << ',';
            stream << static_cast<unsigned>(m.getTokens(place));
        }
        return stream << ')';
    }
}
