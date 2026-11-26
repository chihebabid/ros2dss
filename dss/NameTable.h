#ifndef DSS_NAMETABLE_H
#define DSS_NAMETABLE_H

#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <unordered_map>

namespace dss {
    /*
     * Interned names (SCC names, transition names, "-"), shared by the whole process: the sync arcs store the ids of
     * their label and of the components of their source product instead of copies of the strings.
     * The id of "-" (ArcSync::tau) is tau_id.
     */
    class NameTable {
    public:
        static constexpr uint32_t tau_id {0};
        static constexpr uint32_t npos {UINT32_MAX};

        static NameTable &instance() {
            static NameTable table;
            return table;
        }

        // Id of name, added if it is not in the table yet
        uint32_t intern(const std::string &name) {
            if (const auto it {m_ids.find(name)}; it != m_ids.end()) return it->second;
            const auto id {static_cast<uint32_t>(m_names.size())};
            m_names.push_back(name);
            m_ids.emplace(m_names.back(), id);
            return id;
        }

        // Id of name, npos if it has never been interned
        [[nodiscard]] uint32_t find(const std::string &name) const {
            const auto it {m_ids.find(name)};
            return it == m_ids.end() ? npos : it->second;
        }

        [[nodiscard]] const std::string &name(const uint32_t id) const { return m_names[id]; }

        NameTable(const NameTable &) = delete;
        NameTable &operator=(const NameTable &) = delete;

    private:
        NameTable() { intern("-"); }

        std::deque<std::string> m_names; // A deque: the views in m_ids stay valid
        std::unordered_map<std::string_view, uint32_t> m_ids;
    };
}

#endif // DSS_NAMETABLE_H
