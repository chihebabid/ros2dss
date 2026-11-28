#ifndef DSS_NAMEUTILS_H
#define DSS_NAMEUTILS_H

#include <algorithm>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include "ArrayModel.h"
#include "NameTable.h"

namespace dss {
    /*
     * A metastate name (one SCC name per module) as NameTable ids, used as a key of hashed containers. It does not own
     * its ids: they belong to the container user (e.g. the metastate itself), so a name is never copied into a key.
     */
    struct NameKey {
        const uint32_t *ids;
        uint32_t size;
    };

    struct NameKeyHash {
        size_t operator()(const NameKey &key) const {
            size_t hash {0xcbf29ce484222325ULL}; // FNV-1a on the ids
            for (uint32_t i {}; i < key.size; ++i) hash = (hash ^ key.ids[i]) * 1099511628211ULL;
            return hash;
        }
    };

    struct NameKeyEqual {
        bool operator()(const NameKey &a, const NameKey &b) const {
            return a.size == b.size && std::equal(a.ids, a.ids + a.size, b.ids);
        }
    };

    template<typename V>
    using NameIndex = std::unordered_map<NameKey, V, NameKeyHash, NameKeyEqual>;

    inline NameKey nameKey(const ArrayModel<uint32_t> &name) {
        return {name.size() ? &name[0] : nullptr, static_cast<uint32_t>(name.size())};
    }

    // Ids of names in ids; false if one of them has never been interned: then no metastate has this name
    template<typename Names>
    bool findNameIds(const Names &names, std::vector<uint32_t> &ids) {
        ids.resize(names.size());
        for (size_t i {}; i < names.size(); ++i) {
            ids[i] = NameTable::instance().find(names[i]);
            if (ids[i] == NameTable::npos) return false;
        }
        return true;
    }
}

#endif // DSS_NAMEUTILS_H
