#ifndef DSS_MARKING_H
#define DSS_MARKING_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iosfwd>
#include <span>
#include <utility>
#include <vector>

namespace dss {
    class Transition;
    class SCC;

    /*
     * A marking of the Petri net of the module: one token count per place, stored on 8 bits.
     * It is also a node of a local reachability graph (LocalGraph): it knows its successors by local transitions
     * and the SCC containing it.
     * Memory: the token counts are stored in the object itself up to inline_places places (no allocation, which also
     * makes the temporary markings of the firings cheap), and the successors in an array of their exact size once the
     * graph is complete (shrinkSucc()). A marking takes 48 bytes plus 16 bytes per successor.
     */
    class Marking {
    public:
        using token_t = unsigned char;
        using succ_t = std::pair<Transition *, Marking *>;
        static constexpr size_t inline_places {16};

        // Marking of place_count places, all empty
        explicit Marking(size_t place_count = 0);

        // Copy only copies the token counts: the copy is a new node without successors nor SCC
        Marking(const Marking &other);

        // Only assigns the token counts: successors and SCC of this node are left unchanged
        Marking &operator=(const Marking &other);

        Marking(Marking &&other) noexcept;

        Marking &operator=(Marking &&other) noexcept;

        ~Marking();

        [[nodiscard]] size_t getPlaceCount() const { return m_size; }

        [[nodiscard]] token_t getTokens(size_t place) const { return data()[place]; }

        // @throws std::overflow_error if tokens does not fit on 8 bits
        void setTokens(size_t place, uint32_t tokens);

        bool operator==(const Marking &other) const {
            return m_size == other.m_size && std::memcmp(data(), other.data(), m_size) == 0;
        }

        // Hash of the token counts (consistent with operator==)
        [[nodiscard]] size_t hash() const;

        void addSucc(Transition *t, Marking *m);

        // The successors are all added: their array is given its exact size
        void shrinkSucc();

        [[nodiscard]] std::span<const succ_t> getListSucc() const { return {m_succ, m_succ_size}; }

        [[nodiscard]] SCC *getSCCContainer() const { return m_scc_container; }

        void setSCCContainer(SCC *c) { m_scc_container = c; }

        // Position of the marking in its local graph (insertion order), set by LocalGraph::insertMarking()
        [[nodiscard]] uint32_t getPosition() const { return m_position; }

        void setPosition(uint32_t position) { m_position = position; }

        // Prints the token counts, e.g. (1,0,2)
        friend std::ostream &operator<<(std::ostream &stream, const Marking &m);

        // Functors to store Marking pointers in hashed containers, compared by token counts
        struct PtrHash {
            size_t operator()(const Marking *m) const { return m->hash(); }
        };

        struct PtrEqual {
            bool operator()(const Marking *a, const Marking *b) const { return *a == *b; }
        };

    private:
        [[nodiscard]] bool isInline() const { return m_size <= inline_places; }
        [[nodiscard]] const token_t *data() const { return isInline() ? m_inline : m_heap; }
        [[nodiscard]] token_t *data() { return isInline() ? m_inline : m_heap; }
        // Gives the marking size places (uninitialised token counts), freeing the previous ones
        void allocate(uint32_t size);
        void releaseTokens();

        union {
            token_t m_inline[inline_places];
            token_t *m_heap;
        };
        uint32_t m_size {};
        uint32_t m_position {};
        succ_t *m_succ {nullptr};
        uint32_t m_succ_size {};
        uint32_t m_succ_capacity {};
        SCC *m_scc_container {nullptr};
    };
}

#endif // DSS_MARKING_H
